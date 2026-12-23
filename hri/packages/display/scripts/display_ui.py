#!/usr/bin/env python3
"""
Display UI - PyQt5 replacement for the Next.js HRI display.
Shows speech/interaction messages, audio state, camera feed, map and
question modals. Also saves per-run evidence for referee appeals (HRI
messages, task manager logs, snapshots) under logs/evidence/. Subscribes directly to ROS2 topics (no rosbridge /
web_video_server) to cut CPU usage vs the browser-based version.

The `task` ROS parameter selects the view, mirroring the Next.js routes:
default (/), gpsr, hric, laundry, ppc, restaurant, storing_groceries.
"""

import html
import json
import re
import signal
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.validate_topic_name import validate_topic_name
from rcl_interfaces.msg import Log
from std_msgs.msg import Empty, Float32, Int32, String
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from frida_constants.hri_constants import (
    DISPLAY_TOUCH_ANSWER_TOPIC,
    DISPLAY_TOUCH_QUESTION_TOPIC,
)
from frida_constants.vision_constants import (
    CHAIR_REMOVAL_IMAGE_TOPIC,
    IMAGE_TOPIC,
    IMAGE_TOPIC_HRIC,
    RESTAURANT_TABLES_TOPIC,
)

from PyQt5.QtCore import Qt, QObject, QTimer, pyqtSignal
from PyQt5.QtGui import QFont, QImage, QPixmap
from PyQt5.QtWidgets import (
    QApplication,
    QDialog,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMainWindow,
    QPushButton,
    QScrollArea,
    QStackedWidget,
    QTextEdit,
    QVBoxLayout,
    QWidget,
)

DEFAULT_VIDEO_TOPIC = "/vision/camera/image_oriented"

# Per-task default video topic (VideoFeed defaultTopic prop in the web app).
TASK_DEFAULT_VIDEO = {
    "ppc": "/vision/detections_image",
}

# Where each task's manager publishes its FSM step.
TASK_STEP_TOPICS = {
    "gpsr": "/gpsr/display/task_step",
    "hric": "/hri/display/task_step",
    "laundry": "/hri/display/task_step",
    "ppc": "/pickandplace/display/task_step",
}

# Colors lifted from the original Next.js app's globals.css (--bg-dark, --blue, etc).
BG_DARK = "#0a0a0a"
BG_DARKER = "#1a1a1a"
TEXT_LIGHT = "#fafafa"
TEXT_GRAY = "#b4b4b4"
BORDER_LIGHT = "#333333"
BLUE = "#3b6fe0"
BLUE_HOVER = "#5a8aea"
ORANGE = "#e8895a"
PURPLE = "#9d5fd6"
EMERALD = "#34d399"
AMBER = "#fbbf24"
RED = "#f87171"

MESSAGE_COLORS = {
    "heard": BLUE,
    "spoken": PURPLE,
    "text_spoken": PURPLE,
    "keyword": ORANGE,
    "answer": "#4caf50",
    "user_message": "#4caf50",
}

STYLESHEET = f"""
QMainWindow, QDialog, QWidget {{
    background-color: {BG_DARK};
    color: {TEXT_LIGHT};
}}
QScrollArea, QTextEdit {{
    background-color: {BG_DARK};
    border: 1px solid {BORDER_LIGHT};
    color: {TEXT_LIGHT};
}}
QLabel {{
    color: {TEXT_LIGHT};
}}
QPushButton {{
    background-color: {BLUE};
    color: white;
    border: none;
    border-radius: 8px;
    font-weight: bold;
    padding: 8px;
}}
QPushButton:hover {{
    background-color: {BLUE_HOVER};
}}
QPushButton:disabled {{
    background-color: {TEXT_GRAY};
    color: {BG_DARKER};
}}
"""

MESSAGE_ICONS = {
    "heard": "\U0001f3a4",  # mic
    "spoken": "\U0001f50a",  # speaker
    "text_spoken": "\U0001f50a",
    "keyword": "\U0001f3f7",  # tag
    "answer": "\U0001f4ac",  # speech bubble
    "user_message": "\U0001f4ac",
}

AUDIO_STATE_TIMEOUT_MS = 10_000
LISTENING_STATES = ("listening", "listening_silent")
HEARD_WATCHDOG_S = 5.0

# KWS keywords worth showing ("frida" and "stop" are no longer used by tasks).
DISPLAY_KEYWORDS = {"yes", "no"}

# Display modes shared by the GPSR/HRIC step machines.
MODE_BUTTON = "button"
MODE_CAMERA = "camera"
MODE_LOGS = "logs"
MODE_BOTH = "both"
MODE_GALLERY = "gallery"  # end-of-task summary: logs + captured snapshots

# Evidence for referee appeals: every run gets its own folder with the HRI
# messages, task manager logs (from /rosout) and snapshots requested on
# /hri/display/capture.
CAPTURE_TOPIC = "/hri/display/capture"
CAPTURE_FRAME_TIMEOUT_S = 3.0
# Annotated topics vision only publishes while serving a request (counts, seat,
# tables...): by the time the task manager asks for a capture that frame is
# gone, so the display keeps the latest one of each and uses it if fresh.
DEFAULT_EVIDENCE_IMAGE_TOPICS = [
    IMAGE_TOPIC,
    IMAGE_TOPIC_HRIC,
    RESTAURANT_TABLES_TOPIC,
    CHAIR_REMOVAL_IMAGE_TOPIC,
]
EVIDENCE_FRAME_MAX_AGE_S = 15.0
# /rosout node names (regex) whose logs are saved to task_manager.log.
DEFAULT_EVIDENCE_LOG_NODES = r"task_manager|manager"
ROSOUT_LEVELS = {10: "DEBUG", 20: "INFO", 30: "WARN", 40: "ERROR", 50: "FATAL"}
ANSI_ESCAPE = re.compile(r"\x1b\[[0-9;]*m")

# The docker containers mount the repo checkout at /workspace/src, so evidence
# saved there survives `docker compose down` and is visible on the host.
_WORKSPACE_SRC = Path("/workspace/src")


def evidence_root() -> Path:
    if _WORKSPACE_SRC.is_dir():
        return _WORKSPACE_SRC / "logs" / "evidence"
    return Path.home() / ".frida" / "evidence"


GPSR_PLAN_TOPIC = "/gpsr/display/plan"
# One color per source command (1-3) so interleaved steps are told apart.
GPSR_CMD_COLORS = [BLUE_HOVER, PURPLE, ORANGE]
# status -> (icon, text color, extra row style)
GPSR_PLAN_STATUS = {
    "done": ("\u2705", EMERALD, ""),
    "current": (
        "\u25b6",
        TEXT_LIGHT,
        "background-color: rgba(59,111,224,60); font-weight: bold;",
    ),
    "pending": ("\u25cb", TEXT_GRAY, ""),
    "failed": ("\u274c", RED, ""),
    "skipped": ("\u23ed", "rgba(180,180,180,110)", "text-decoration: line-through;"),
}

# (key, label, icon) — same order as FSM_STEPS in gpsr/page.tsx.
GPSR_FSM_STEPS = [
    ("waiting_for_button", "Wait Start", "\U0001f525"),
    ("start", "Start", "\U0001f916"),
    ("wait_button_command", "Ready", "\U0001f525"),
    ("waiting_for_command", "Listening", "\U0001f3a4"),
    ("plan_and_execute_batch", "Merged Plan", "\U0001f4ca"),
    ("executing", "Executing", "▶️"),
    ("done", "Done", "✅"),
]

GPSR_COMMAND_DISPLAY = {
    "go_to": MODE_CAMERA,
    "pick_object": MODE_CAMERA,
    "place_object": MODE_CAMERA,
    "say_with_context": MODE_LOGS,
    "say": MODE_LOGS,
    "answer_question": MODE_BOTH,
    "get_visual_info": MODE_CAMERA,
    "give_object": MODE_BOTH,
    "follow_person_until": MODE_CAMERA,
    "guide_person_to": MODE_CAMERA,
    "get_person_info": MODE_CAMERA,
    "count": MODE_CAMERA,
    "find_person": MODE_CAMERA,
    "find_person_by_name": MODE_CAMERA,
}

GPSR_COMMAND_INFO = {
    "go_to": ("Go To", "\U0001f9ed"),
    "pick_object": ("Pick Object", "\U0001f4e6"),
    "place_object": ("Place Object", "\U0001f4e6"),
    "say_with_context": ("Say", "\U0001f4ac"),
    "say": ("Say", "\U0001f4ac"),
    "answer_question": ("Answer", "\U0001f4ac"),
    "get_visual_info": ("Visual Info", "\U0001f441"),
    "give_object": ("Give Object", "\U0001f91d"),
    "follow_person_until": ("Follow Person", "\U0001f9cd"),
    "guide_person_to": ("Guide Person", "\U0001f9ed"),
    "get_person_info": ("Person Info", "\U0001faaa"),
    "count": ("Count", "\U0001f4ca"),
    "find_person": ("Find Person", "\U0001f50d"),
    "find_person_by_name": ("Find by Name", "\U0001faaa"),
}

# (key, label, icon, display_mode) — same order as TASK_STEPS in laundry/page.tsx.
LAUNDRY_TASK_STEPS = [
    ("wait_for_button", "Waiting for Start", "\U0001f525", MODE_BUTTON),
    ("start", "Starting", "\U0001f916", MODE_CAMERA),
    ("navigate_to_basket", "Navigate to Basket", "\U0001f9ed", MODE_CAMERA),
    ("pick_laundry_basket", "Picking Basket", "\U0001f9fa", MODE_CAMERA),
    ("navigate_to_laundry_table", "Navigate to Table", "\U0001f9ed", MODE_CAMERA),
    ("unload_laundry", "Unloading Basket", "\U0001f9fa", MODE_CAMERA),
    ("pick_clothes_basket", "Picking Clothes", "\U0001f455", MODE_CAMERA),
    ("place_clothes_table", "Placing Clothes on Table", "\U0001f455", MODE_CAMERA),
    ("navigate_to_laundry_machine", "Navigate to Machine", "\U0001f9ed", MODE_CAMERA),
    ("pick_clothes_wm", "Picking from Machine", "\U0001f9fc", MODE_CAMERA),
    ("close_laundry_machine", "Closing Machine", "\U0001f6aa", MODE_CAMERA),
    ("navigate_to_table_with_clothes", "Navigate to Table", "\U0001f9ed", MODE_CAMERA),
    ("end", "Finished", "✅", MODE_GALLERY),
]

# (key, label, icon, display_mode) — same order as TASK_STEPS in ppc/page.tsx.
PPC_TASK_STEPS = [
    ("wait_for_button", "Wait Start", "\U0001f525", MODE_BUTTON),
    ("start", "Starting", "▶️", MODE_CAMERA),
    ("perceive_table", "Perceive Table", "\U0001f441", MODE_BOTH),
    ("cleanup_phase", "Cleanup Phase", "\U0001f4e6", MODE_BOTH),
    ("breakfast_phase", "Breakfast Phase", "☕", MODE_BOTH),
    ("end", "Finished", "✅", MODE_GALLERY),
]

# Raw FSM state -> macro step shown in the pill bar (getStepKey in ppc/page.tsx).
PPC_STEP_KEYS = {
    "wait_for_button": "wait_for_button",
    "start": "start",
    "perceive_table": "perceive_table",
    "announce_objects": "perceive_table",
    "sort_objects": "perceive_table",
    "scan_cabinet_shelves": "cleanup_phase",
    "cleanup_loop": "cleanup_phase",
    "pick_object": "cleanup_phase",
    "determine_placement": "cleanup_phase",
    "check_dishwasher": "cleanup_phase",
    "request_dishwasher_help": "cleanup_phase",
    "navigate_to_placement": "cleanup_phase",
    "place_object": "cleanup_phase",
    "start_breakfast_prep": "breakfast_phase",
    "get_breakfast_items": "breakfast_phase",
    "navigate_to_item_source": "breakfast_phase",
    "pick_breakfast_item": "breakfast_phase",
    "navigate_to_dining": "breakfast_phase",
    "pour_into_bowl": "breakfast_phase",
    "place_breakfast_item": "breakfast_phase",
    "end": "end",
    "debug": "end",
}

# (key, label, icon, display_mode) — same order as TASK_STEPS in hric/page.tsx.
HRIC_TASK_STEPS = [
    ("wait_for_button", "Waiting for Start", "\U0001f525", MODE_BUTTON),
    ("start", "Starting", "\U0001f4f7", MODE_CAMERA),
    ("wait_for_guest", "Waiting for Guest", "\U0001f441", MODE_CAMERA),
    ("greeting", "Greeting", "\U0001f4ac", MODE_BOTH),
    ("save_face", "Saving Face", "\U0001faaa", MODE_CAMERA),
    ("take_bag", "Taking Bag", "\U0001f6cd", MODE_BOTH),
    ("navigate_to_living_room", "Navigate to Living Room", "\U0001f9ed", MODE_CAMERA),
    ("find_seat", "Finding Seat", "\U0001fa91", MODE_CAMERA),
    ("navigate_to_entrance", "Navigate to Entrance", "\U0001f9ed", MODE_CAMERA),
    ("introduction", "Introduction", "\U0001f9cd", MODE_BOTH),
    ("take_bag_deliver", "Deliver Bag", "\U0001f91d", MODE_BOTH),
    ("end", "Finished", "\U00002705", MODE_GALLERY),
]


class DisplaySignals(QObject):
    """Bridge between ROS callbacks (spin thread) and Qt widgets (main thread)."""

    audio_state_changed = pyqtSignal(str)
    vad_level_changed = pyqtSignal(float)
    message_received = pyqtSignal(str, str)  # type, content
    question_received = pyqtSignal(str)  # empty string closes the modal
    task_status_changed = pyqtSignal(bool)
    video_topic_changed = pyqtSignal(str)
    frame_received = pyqtSignal(QImage)
    task_step_changed = pyqtSignal(str)
    command_index_changed = pyqtSignal(int)
    plan_changed = pyqtSignal(list)  # GPSR checklist items
    heard_buffered = pyqtSignal(str)  # "heard" text held back while listening
    capture_added = pyqtSignal(str, QImage)  # label, snapshot
    keyword_detected = pyqtSignal(str)  # also shown on the overlay while listening
    touch_question = pyqtSignal(object)  # {id, question, suggestions, timeout}
    touch_close = pyqtSignal(str)  # question id


class EvidenceRecorder:
    """Writes this run's evidence folder: messages.log, task_manager.log,
    captures.jsonl and the snapshot PNGs.

    Only touched from the ROS spin thread (single-threaded executor), so no
    locking is needed. The folder is created on the first write.
    """

    def __init__(self, task: str, logger):
        self.dir = (
            evidence_root() / f"{task}_{datetime.now().strftime('%Y%m%d_%H%M%S')}"
        )
        self._logger = logger
        self._files = {}

    def _append(self, name: str, line: str):
        try:
            f = self._files.get(name)
            if f is None:
                self.dir.mkdir(parents=True, exist_ok=True)
                f = self._files[name] = open(self.dir / name, "a", encoding="utf-8")
            f.write(line + "\n")
            f.flush()
        except (OSError, ValueError) as e:
            self._logger.warn(f"Could not write {name}: {e}")

    def log_message(self, kind: str, text: str):
        now = datetime.now().strftime("%H:%M:%S")
        self._append("messages.log", f"{now} [{kind.upper()}] {text}")

    def log_rosout(self, msg: Log):
        stamp = datetime.fromtimestamp(msg.stamp.sec + msg.stamp.nanosec / 1e9)
        level = ROSOUT_LEVELS.get(msg.level, str(msg.level))
        text = ANSI_ESCAPE.sub("", msg.msg)
        self._append(
            "task_manager.log",
            f"{stamp.strftime('%H:%M:%S.%f')[:-3]} [{level}] [{msg.name}] {text}",
        )

    def save_capture(self, label: str, qimg: QImage, topic: str, data) -> bool:
        now = datetime.now()
        slug = re.sub(r"[^\w-]+", "_", label).strip("_")[:40] or "capture"
        name = f"{now.strftime('%H%M%S')}_{slug}.png"
        try:
            self.dir.mkdir(parents=True, exist_ok=True)
        except OSError as e:
            self._logger.warn(f"Could not create {self.dir}: {e}")
            return False
        if not qimg.save(str(self.dir / name)):
            self._logger.warn(f"Could not save capture to {self.dir / name}")
            return False
        record = {
            "time": now.isoformat(timespec="seconds"),
            "label": label,
            "topic": topic,
            "file": name,
            "data": data,
        }
        self._append("captures.jsonl", json.dumps(record, ensure_ascii=False))
        self.log_message("capture", f"{label} -> {name}")
        self._logger.info(f"Saved capture: {self.dir / name}")
        return True

    def close(self):
        files, self._files = self._files, {}
        for f in files.values():
            f.close()


class DisplayRosNode(Node):
    def __init__(self, signals: DisplaySignals):
        super().__init__("display_ui")
        self.signals = signals
        self.bridge = CvBridge()
        self.task = self.declare_parameter("task", "default").value
        video_param = self.declare_parameter("default_video_topic", "").value
        self.video_topic = video_param or TASK_DEFAULT_VIDEO.get(
            self.task, DEFAULT_VIDEO_TOPIC
        )
        self._video_sub = None
        self._audio_state = "idle"
        self._pending_heard = None
        self._heard_watchdog = None
        # Keywords already shown in the current listening window (dedupes KWS
        # false positives that fire the same keyword over and over).
        self._shown_keywords = set()
        self._last_qimg = None
        self._ignored_video = None
        self.evidence = EvidenceRecorder(self.task, self.get_logger())
        self._evidence_nodes = re.compile(
            self.declare_parameter(
                "evidence_log_nodes", DEFAULT_EVIDENCE_LOG_NODES
            ).value
        )

        self.create_subscription(String, "/AudioState", self._on_audio_state, 10)
        self.create_subscription(Float32, "/hri/speech/vad", self._on_vad, 10)
        self.create_subscription(
            String, "/speech/raw_command", lambda m: self._on_message("heard", m), 10
        )
        self.create_subscription(
            String, "/speech/text_spoken", lambda m: self._on_message("spoken", m), 10
        )
        self.create_subscription(String, "/hri/speech/kws", self._on_kws, 10)
        self.create_subscription(String, "/hri/display/keyword", self._on_kws, 10)
        self.create_subscription(
            String, "/hri/display/answers", lambda m: self._on_message("answer", m), 10
        )
        self.create_subscription(
            String, "/hri/display/frida_questions", self._on_question, 10
        )
        self.create_subscription(
            String, DISPLAY_TOUCH_QUESTION_TOPIC, self._on_touch_question, 10
        )
        # Logged from the topic so evidence is only written from the spin thread
        self.create_subscription(
            String, DISPLAY_TOUCH_ANSWER_TOPIC, self._on_touch_answer, 10
        )
        self._touch_shown_id = None
        self.create_subscription(
            String, "/hri/display/task_status", self._on_task_status, 10
        )
        self.create_subscription(
            String, "/hri/display/change_video", self._on_change_video, 10
        )
        self.create_subscription(String, CAPTURE_TOPIC, self._on_capture, 10)
        self._evidence_frames = {}  # topic -> (Image msg, monotonic receive time)
        for topic in self.declare_parameter(
            "evidence_image_topics", DEFAULT_EVIDENCE_IMAGE_TOPICS
        ).value:
            self.create_subscription(
                Image,
                topic,
                lambda m, t=topic: self._evidence_frames.__setitem__(
                    t, (m, time.monotonic())
                ),
                1,
            )
        self.create_subscription(Log, "/rosout", self._on_rosout, 200)

        step_topic = TASK_STEP_TOPICS.get(self.task)
        if step_topic is not None:
            self.create_subscription(String, step_topic, self._on_task_step, 10)
        if self.task == "gpsr":
            self.create_subscription(
                Int32, "/gpsr/display/command_index", self._on_command_index, 10
            )
            self.create_subscription(String, GPSR_PLAN_TOPIC, self._on_plan, 10)

        self.button_pub = self.create_publisher(Empty, "/hri/display/button_press", 10)
        self.speaker_test_pub = self.create_publisher(
            Empty, "/hri/display/speaker_test", 10
        )
        self.answer_pub = self.create_publisher(String, "/hri/display/answers", 10)
        self.touch_answer_pub = self.create_publisher(
            String, DISPLAY_TOUCH_ANSWER_TOPIC, 10
        )

        self._subscribe_video(self.video_topic)

    def _subscribe_video(self, topic: str):
        if self._video_sub is not None:
            self.destroy_subscription(self._video_sub)
        self._video_sub = self.create_subscription(Image, topic, self._on_frame, 1)
        self.video_topic = topic
        self.signals.video_topic_changed.emit(topic)

    def _on_audio_state(self, msg: String):
        if msg.data in LISTENING_STATES and self._audio_state not in LISTENING_STATES:
            self._shown_keywords.clear()
        self._audio_state = msg.data
        self.signals.audio_state_changed.emit(msg.data)
        if msg.data not in LISTENING_STATES:
            self._flush_pending_heard()

    def _on_vad(self, msg: Float32):
        self.signals.vad_level_changed.emit(msg.data)

    def _on_message(self, msg_type: str, msg: String):
        if msg_type == "heard" and self._audio_state in LISTENING_STATES:
            # Hold back "heard" text while listening: shown big via the audio
            # overlay instead of the message list, flushed once idle (or
            # after HEARD_WATCHDOG_S if /AudioState never reports idle).
            self._pending_heard = msg.data
            self.signals.heard_buffered.emit(msg.data)
            if self._heard_watchdog is not None:
                self._heard_watchdog.cancel()
            self._heard_watchdog = self.create_timer(
                HEARD_WATCHDOG_S, self._on_heard_watchdog
            )
            return
        self._emit_message(msg_type, msg.data)

    def _emit_message(self, msg_type: str, text: str):
        self.evidence.log_message(msg_type, text)
        self.signals.message_received.emit(msg_type, text)

    def _on_heard_watchdog(self):
        self._heard_watchdog.cancel()
        self._heard_watchdog = None
        if self._audio_state in LISTENING_STATES:
            self._audio_state = "idle"
            self.signals.audio_state_changed.emit("idle")
        self._flush_pending_heard()

    def _flush_pending_heard(self):
        if self._pending_heard is None:
            return
        text, self._pending_heard = self._pending_heard, None
        if self._heard_watchdog is not None:
            self._heard_watchdog.cancel()
            self._heard_watchdog = None
        self._emit_message("heard", text)

    def _on_kws(self, msg: String):
        try:
            data = json.loads(msg.data)
            keyword = str(data.get("keyword") or "").strip().lower()
            # Only show yes/no while a task is listening for them, once per window.
            if (
                keyword in DISPLAY_KEYWORDS
                and self._audio_state in LISTENING_STATES
                and keyword not in self._shown_keywords
            ):
                self._shown_keywords.add(keyword)
                self._emit_message("keyword", keyword)
                self.signals.keyword_detected.emit(keyword)
        except (json.JSONDecodeError, AttributeError) as e:
            self.get_logger().warn(f"Error parsing KWS message: {e}")

    def _on_question(self, msg: String):
        if msg.data.strip():
            self.evidence.log_message("question", msg.data)
        self.signals.question_received.emit(msg.data)

    def _on_touch_question(self, msg: String):
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            self.get_logger().warn(f"Bad touch question JSON: {msg.data!r}")
            return
        if not isinstance(data, dict) or not data.get("id"):
            return
        qid = str(data["id"])
        if data.get("close"):
            self.signals.touch_close.emit(qid)
            return
        if qid != self._touch_shown_id:  # the robot republishes it every second
            self._touch_shown_id = qid
            self.evidence.log_message("touch_question", str(data.get("question", "")))
        self.signals.touch_question.emit(data)

    def _on_touch_answer(self, msg: String):
        try:
            answer = str(json.loads(msg.data).get("answer") or "")
        except (json.JSONDecodeError, AttributeError):
            return
        if answer:
            self._emit_message("user_message", answer)

    def _on_task_status(self, msg: String):
        self.signals.task_status_changed.emit(msg.data == "active")

    def _on_task_step(self, msg: String):
        step = msg.data.strip().lower()
        self.evidence.log_message("step", step)
        self.signals.task_step_changed.emit(step)

    def _on_command_index(self, msg: Int32):
        self.signals.command_index_changed.emit(msg.data)

    def _on_plan(self, msg: String):
        try:
            items = json.loads(msg.data)
        except ValueError:
            self.get_logger().warn(f"Bad GPSR plan JSON: {msg.data!r}")
            return
        if isinstance(items, list):
            self.signals.plan_changed.emit(items)

    def _on_change_video(self, msg: String):
        if msg.data == self.video_topic:
            return  # hri_tasks re-publishes the current topic at 1 Hz
        try:
            validate_topic_name(msg.data)
        except Exception:
            # e.g. "take_bag.mp4" from HRIC: a video file the web display used to
            # play. Not a topic, so keep the current feed instead of crashing.
            if msg.data != self._ignored_video:
                self._ignored_video = msg.data
                self.get_logger().warn(f"Ignoring non-topic video source '{msg.data}'")
            return
        self._subscribe_video(msg.data)

    def _to_qimage(self, msg: Image):
        try:
            cv_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding="rgb8")
        except Exception as e:
            self.get_logger().warn(f"Error converting frame: {e}")
            return None
        h, w, ch = cv_img.shape
        return QImage(cv_img.data, w, h, ch * w, QImage.Format_RGB888).copy()

    def _on_frame(self, msg: Image):
        qimg = self._to_qimage(msg)
        if qimg is None:
            return
        self._last_qimg = qimg
        self.signals.frame_received.emit(qimg)

    def _on_rosout(self, msg: Log):
        if msg.name != self.get_name() and self._evidence_nodes.search(msg.name):
            self.evidence.log_rosout(msg)

    def _on_capture(self, msg: String):
        """Snapshot request: plain-text label, or JSON {"label", "topic", "data"}.

        With a topic, grab one frame from it (annotated feeds keep publishing
        even when the display shows another topic); otherwise use the frame
        currently on screen. `data` (counts, labels, ...) is stored as-is in
        captures.jsonl next to the image.
        """
        label, topic, data = msg.data, "", None
        try:
            payload = json.loads(msg.data)
            if isinstance(payload, dict):
                label = payload.get("label") or "capture"
                topic = payload.get("topic") or ""
                data = payload.get("data")
        except json.JSONDecodeError:
            pass

        if not topic or topic == self.video_topic:
            self._finish_capture(label, self._last_qimg, self.video_topic, data)
            return

        cached = self._evidence_frames.get(topic)
        if (
            cached is not None
            and time.monotonic() - cached[1] < EVIDENCE_FRAME_MAX_AGE_S
        ):
            self._finish_capture(label, self._to_qimage(cached[0]), topic, data)
            return

        state = {"done": False}

        def finish(qimg, source):
            if state["done"]:
                return
            state["done"] = True
            self.destroy_subscription(state["sub"])
            state["timer"].cancel()
            self.destroy_timer(state["timer"])
            self._finish_capture(label, qimg, source, data)

        # Fall back to the on-screen frame if the topic stays silent.
        state["sub"] = self.create_subscription(
            Image, topic, lambda m: finish(self._to_qimage(m), topic), 1
        )
        state["timer"] = self.create_timer(
            CAPTURE_FRAME_TIMEOUT_S, lambda: finish(self._last_qimg, self.video_topic)
        )

    def _finish_capture(self, label: str, qimg, topic: str, data):
        if qimg is None:
            self.get_logger().warn(f"Capture '{label}' skipped: no frame available")
            self.evidence.log_message("capture", f"{label} (no frame available)")
            return
        if self.evidence.save_capture(label, qimg, topic, data):
            self.signals.capture_added.emit(label, qimg)

    def publish_button_press(self):
        self.button_pub.publish(Empty())

    def publish_speaker_test(self):
        self.speaker_test_pub.publish(Empty())

    def publish_answer(self, text: str):
        self.answer_pub.publish(String(data=text))

    def publish_touch_answer(self, qid: str, text: str):
        self.touch_answer_pub.publish(
            String(data=json.dumps({"id": qid, "answer": text}))
        )


class QuestionDialog(QDialog):
    answered = pyqtSignal(str)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setWindowTitle("Question")
        self.resize(500, 300)

        layout = QVBoxLayout(self)
        self.question_label = QLabel()
        self.question_label.setWordWrap(True)
        self.question_label.setFont(QFont("Sans Serif", 13))
        layout.addWidget(self.question_label)

        self.answer_edit = QTextEdit()
        self.answer_edit.setPlaceholderText("Type your answer here...")
        layout.addWidget(self.answer_edit)

        send_btn = QPushButton("Send Answer (Ctrl+Enter)")
        send_btn.clicked.connect(self._send)
        layout.addWidget(send_btn)

    def _send(self):
        text = self.answer_edit.toPlainText().strip()
        if text:
            self.answered.emit(text)
            self.answer_edit.clear()
            self.accept()

    def ask(self, question: str):
        self.question_label.setText(question)
        self.answer_edit.clear()
        self.show()
        self.raise_()

    def keyPressEvent(self, event):
        if (
            event.key() in (Qt.Key_Return, Qt.Key_Enter)
            and event.modifiers() & Qt.ControlModifier
        ):
            self._send()
        else:
            super().keyPressEvent(event)


TOUCH_KEY_ROWS = ("QWERTYUIOP", "ASDFGHJKL", "ZXCVBNM")
TOUCH_MAX_SUGGESTIONS = 6
TOUCH_KEY_SIZE = 80


def match_suggestions(text: str, suggestions, limit: int = TOUCH_MAX_SUGGESTIONS):
    """Case-insensitive: options starting with the text, then any word starting with it
    ("juice" finds "orange juice", but "an" doesn't find "Morgan")."""
    typed = text.strip().lower()
    if not typed:
        return []
    prefix = [s for s in suggestions if s.lower().startswith(typed)]
    word = [
        s
        for s in suggestions
        if s not in prefix and any(w.startswith(typed) for w in s.lower().split())
    ]
    return (prefix + word)[:limit]


class TouchInputOverlay(QWidget):
    """Full-window touch keyboard used when speech failed (hri_tasks.ask_on_display).

    Hides itself on Send, on a close message or when its countdown ends; the
    robot waits for the same timeout, so a guest who walks away never blocks it.
    """

    answered = pyqtSignal(str, str)  # question id, text

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setAttribute(Qt.WA_StyledBackground, True)
        self.setStyleSheet(f"TouchInputOverlay {{ background-color: {BG_DARK}; }}")
        self._id = None
        self._suggestions = []
        self._remaining = 0

        layout = QVBoxLayout(self)
        layout.setContentsMargins(32, 24, 32, 24)
        layout.setSpacing(14)

        self.question_label = QLabel()
        self.question_label.setAlignment(Qt.AlignCenter)
        self.question_label.setWordWrap(True)
        self.question_label.setFont(QFont("Sans Serif", 32, QFont.Bold))
        layout.addWidget(self.question_label)

        hint = QLabel("Tap the letters or a suggestion, then press Send")
        hint.setAlignment(Qt.AlignCenter)
        hint.setStyleSheet(f"color: {TEXT_GRAY}; font-size: 20px;")
        layout.addWidget(hint)

        self.edit = QLineEdit()
        self.edit.setAlignment(Qt.AlignCenter)
        self.edit.setFont(QFont("Sans Serif", 36, QFont.Bold))
        self.edit.setMinimumHeight(96)
        self.edit.setStyleSheet(
            f"background-color: {BG_DARKER}; color: {TEXT_LIGHT};"
            f"border: 2px solid {BLUE}; border-radius: 12px; padding: 4px 16px;"
        )
        self.edit.textChanged.connect(self._on_text_changed)
        self.edit.returnPressed.connect(self._send)
        layout.addWidget(self.edit)

        # Fixed pool of chips, shown/hidden as the guest types
        suggestion_row = QHBoxLayout()
        suggestion_row.addStretch()
        self._chips = []
        for _ in range(TOUCH_MAX_SUGGESTIONS):
            chip = QPushButton()
            chip.setFocusPolicy(Qt.NoFocus)
            chip.setMinimumHeight(72)
            chip.setStyleSheet(
                f"color: {AMBER}; background-color: rgba(245,158,11,38);"
                "border: 2px solid rgba(245,158,11,120); border-radius: 14px;"
                "padding: 6px 22px; font-size: 26px; font-weight: bold;"
            )
            chip.clicked.connect(lambda _c=False, b=chip: self._pick(b.text()))
            chip.hide()
            self._chips.append(chip)
            suggestion_row.addWidget(chip)
        suggestion_row.addStretch()
        self._suggestion_area = QWidget()
        self._suggestion_area.setMinimumHeight(80)
        self._suggestion_area.setLayout(suggestion_row)
        layout.addWidget(self._suggestion_area)

        for row in TOUCH_KEY_ROWS:
            row_layout = QHBoxLayout()
            row_layout.addStretch()
            for letter in row:
                row_layout.addWidget(
                    self._key(letter, lambda _c=False, ch=letter: self._type(ch))
                )
            row_layout.addStretch()
            layout.addLayout(row_layout)

        bottom = QHBoxLayout()
        bottom.addStretch()
        clear = self._key("Clear", self.edit.clear, width=170)
        clear.setStyleSheet(f"background-color: {BORDER_LIGHT};")
        bottom.addWidget(clear)
        bottom.addWidget(self._key("Space", lambda: self.edit.insert(" "), width=340))
        bottom.addWidget(self._key("\u232b Delete", self.edit.backspace, width=240))
        self.send_button = self._key("Send \u2714", self._send, width=260)
        self.send_button.setStyleSheet(
            "QPushButton { background-color: #059669; }"
            f"QPushButton:disabled {{ background-color: {TEXT_GRAY}; color: {BG_DARKER}; }}"
        )
        bottom.addWidget(self.send_button)
        bottom.addStretch()
        layout.addLayout(bottom)

        self.countdown_label = QLabel()
        self.countdown_label.setAlignment(Qt.AlignCenter)
        self.countdown_label.setStyleSheet(f"color: {TEXT_GRAY}; font-size: 18px;")
        layout.addWidget(self.countdown_label)

        self._timer = QTimer(self)
        self._timer.setInterval(1000)
        self._timer.timeout.connect(self._tick)
        self.hide()

    def _key(self, text: str, slot, width: int = TOUCH_KEY_SIZE) -> QPushButton:
        button = QPushButton(text)
        button.setFocusPolicy(Qt.NoFocus)  # keep the cursor in the text field
        button.setFixedSize(width, TOUCH_KEY_SIZE)
        button.setFont(QFont("Sans Serif", 26, QFont.Bold))
        button.clicked.connect(slot)
        return button

    def _type(self, letter: str):
        # Capitalize the first letter of each word, lowercase the rest (names read naturally)
        before = self.edit.text()[: self.edit.cursorPosition()]
        self.edit.insert(
            letter if not before or before.endswith(" ") else letter.lower()
        )

    def _pick(self, text: str):
        self.edit.setText(text)
        self.edit.setFocus()

    def _on_text_changed(self, text: str):
        self.send_button.setEnabled(bool(text.strip()))
        matches = match_suggestions(text, self._suggestions)
        # Already picked: no need to keep offering it
        if len(matches) == 1 and matches[0].lower() == text.strip().lower():
            matches = []
        for chip, match in zip(self._chips, matches + [None] * len(self._chips)):
            chip.setVisible(match is not None)
            if match is not None:
                chip.setText(match)

    def ask(self, data: dict):
        qid = str(data.get("id"))
        # The robot republishes each second until it gets the answer: never reopen or reset it
        if qid == self._id:
            return
        self._id = qid
        self._suggestions = [str(s) for s in data.get("suggestions") or []]
        self.question_label.setText(str(data.get("question", "")))
        self._remaining = max(1, int(float(data.get("timeout") or 30)))
        self.edit.clear()
        self._on_text_changed("")
        self._update_countdown()
        self._timer.start()
        self.setGeometry(self.parent().rect())
        self.show()
        self.raise_()
        self.edit.setFocus()

    def close_question(self, qid: str):
        if qid == self._id:
            self._dismiss()

    def _send(self):
        text = self.edit.text().strip()
        if text and self._id:
            self.answered.emit(self._id, text)
            self._dismiss()

    def _tick(self):
        self._remaining -= 1
        if self._remaining <= 0:
            self._dismiss()
        else:
            self._update_countdown()

    def _update_countdown(self):
        self.countdown_label.setText(f"Closes in {self._remaining} s")

    def _dismiss(self):
        self._timer.stop()
        self.hide()


class AudioOverlay(QWidget):
    """Full-window overlay for listening/thinking/loading states.

    Also shows a live mic-level ring (from /hri/speech/vad) and, while
    listening, the "heard" text buffered by DisplayRosNode before it lands
    in the permanent message list.
    """

    VAD_RING_BASE = 24

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setAttribute(Qt.WA_TransparentForMouseEvents)
        layout = QVBoxLayout(self)
        self.label = QLabel()
        self.label.setAlignment(Qt.AlignCenter)
        self.label.setFont(QFont("Sans Serif", 28, QFont.Bold))
        self.label.setStyleSheet(f"color: {TEXT_LIGHT}; background: rgba(0,0,0,150);")
        layout.addWidget(self.label)

        self.vad_ring = QLabel()
        self.vad_ring.setFixedSize(self.VAD_RING_BASE, self.VAD_RING_BASE)
        layout.addWidget(self.vad_ring, 0, Qt.AlignCenter)

        self.heard_label = QLabel()
        self.heard_label.setAlignment(Qt.AlignCenter)
        self.heard_label.setWordWrap(True)
        self.heard_label.setFont(QFont("Sans Serif", 28, QFont.Bold))
        self.heard_label.setStyleSheet(
            f"color: {TEXT_LIGHT}; background: rgba(0,0,0,150);"
        )
        layout.addWidget(self.heard_label)

        self.keyword_label = QLabel()
        self.keyword_label.setStyleSheet(
            f"color: {ORANGE}; background-color: rgba(232,137,90,50);"
            "border-radius: 12px; padding: 6px 16px; font-size: 22px; font-weight: bold;"
        )
        self.keyword_label.hide()
        layout.addWidget(self.keyword_label, 0, Qt.AlignCenter)

        self.hide()

    def show_state(self, text: str):
        self.label.setText(text)
        self.setGeometry(self.parent().rect())
        self.show()
        self.raise_()

    def show_heard(self, text: str):
        self.heard_label.setText(text)

    def show_keyword(self, keyword: str):
        # Only while the overlay is up; otherwise the label would stay visible
        # and reappear with a stale keyword on the next listening state.
        if not self.isVisible():
            return
        self.keyword_label.setText(f"{MESSAGE_ICONS['keyword']} {keyword}")
        self.keyword_label.show()

    def set_vad_level(self, level: float):
        level = max(0.0, min(level, 1.0))
        size = int(self.VAD_RING_BASE * (1 + level))
        alpha = int(level * 0.8 * 255)
        self.vad_ring.setFixedSize(size, size)
        self.vad_ring.setStyleSheet(
            f"background-color: rgba(59,111,224,{alpha}); border-radius: {size // 2}px;"
        )

    def clear(self):
        self.hide()
        self.heard_label.setText("")
        self.keyword_label.hide()
        self.set_vad_level(0.0)


class AudioPill(QLabel):
    """Small header pill mirroring AudioStateIndicator's idle/saying chips."""

    def __init__(self, signals: DisplaySignals):
        super().__init__()
        signals.audio_state_changed.connect(self.set_state)
        self.set_state("idle")

    def set_state(self, state: str):
        if state == "saying":
            self.setText("\U0001f50a Speaking")
            self.setStyleSheet(
                f"color: {PURPLE}; background-color: rgba(157,95,214,50);"
                "border-radius: 12px; padding: 6px 16px; font-weight: bold; font-size: 18px;"
            )
            self.show()
        elif state == "idle":
            self.setText("\U0001f507 Idle")
            self.setStyleSheet(
                f"color: {TEXT_GRAY}; background-color: transparent;"
                "border-radius: 12px; padding: 6px 16px; font-size: 18px;"
            )
            self.show()
        else:
            # listening/thinking/loading are shown by the full-window overlay.
            self.hide()


def make_speaker_test_button(ros_node: DisplayRosNode, size: int) -> QPushButton:
    """Small button that makes the robot play 3 chimes to check its speaker."""
    button = QPushButton("\U0001f50a")
    button.setFixedSize(size, size)
    button.setToolTip("Test speaker (plays 3 chimes)")
    font = button.font()
    font.setPointSize(max(12, size // 3))
    button.setFont(font)
    button.clicked.connect(ros_node.publish_speaker_test)
    return button


class StartButton(QStackedWidget):
    """Shrinks to a floating FAB while the task is active (old web app parity)."""

    def __init__(
        self, ros_node: DisplayRosNode, xl: bool = False, speaker_test: bool = False
    ):
        super().__init__()
        self.ros_node = ros_node
        self._task_active = False
        self._maximized = True

        self.button = QPushButton("\U0001f525 Start")
        self.button.setFixedHeight(128 if xl else 60)
        self.button.setMinimumWidth(360 if xl else 220)
        font = self.button.font()
        font.setPointSize(24 if xl else 12)
        font.setBold(True)
        self.button.setFont(font)
        self.button.clicked.connect(self._on_start_clicked)

        fab_size = 80 if xl else 56
        self.fab = QPushButton("\U0001f525")
        self.fab.setFixedSize(fab_size, fab_size)
        fab_font = self.fab.font()
        fab_font.setPointSize(20 if xl else 14)
        self.fab.setFont(fab_font)
        self.fab.setStyleSheet(
            f"border-radius: {fab_size // 2}px; background-color: rgba(59,111,224,204);"
        )
        self.fab.clicked.connect(self._on_restore_clicked)

        fab_wrap = QWidget()
        fab_layout = QHBoxLayout(fab_wrap)
        fab_layout.setContentsMargins(0, 0, 0, 0)
        fab_layout.addStretch()
        fab_layout.addWidget(self.fab)

        button_wrap = QWidget()
        button_layout = QHBoxLayout(button_wrap)
        button_layout.setContentsMargins(0, 0, 0, 0)
        button_layout.addWidget(self.button, 1)
        if speaker_test:
            button_layout.addWidget(
                make_speaker_test_button(ros_node, 80 if xl else 48),
                0,
                Qt.AlignVCenter,
            )

        self.addWidget(button_wrap)
        self.addWidget(fab_wrap)

        ros_node.signals.task_status_changed.connect(self._on_task_status)
        self._sync_view()

    def _on_start_clicked(self):
        self.ros_node.publish_button_press()
        self._maximized = False
        self._sync_view()

    def _on_restore_clicked(self):
        self._maximized = True
        self._sync_view()

    def _on_task_status(self, active: bool):
        self._task_active = active
        if active:
            self._maximized = False
        self._sync_view()

    def _sync_view(self):
        shrunk = self._task_active and not self._maximized
        self.setCurrentIndex(1 if shrunk else 0)


VIDEO_STALE_TIMEOUT_MS = 4_000


class VideoView(QWidget):
    """Topic label + live frame, fed by the shared ROS video subscription.

    Shows a "No video signal" warning if no frame arrives for a while — the
    closest equivalent to the old <img onError> auto-retry, since a DDS
    subscription has no error event to hook when its publisher goes away.
    """

    def __init__(self, signals: DisplaySignals, initial_topic: str):
        super().__init__()
        layout = QVBoxLayout(self)
        self.topic_label = QLabel(f"Video feed at {initial_topic}")
        self.topic_label.setAlignment(Qt.AlignCenter)
        layout.addWidget(self.topic_label)

        self.video_label = QLabel()
        self.video_label.setAlignment(Qt.AlignCenter)
        self.video_label.setMinimumSize(480, 360)
        self.video_label.setStyleSheet(
            f"background-color: {BG_DARKER}; border: 1px solid {BORDER_LIGHT}; border-radius: 8px;"
        )
        layout.addWidget(self.video_label, 1)

        self.signal_label = QLabel("⚠ No video signal")
        self.signal_label.setAlignment(Qt.AlignCenter)
        self.signal_label.setStyleSheet(f"color: {ORANGE}; font-weight: bold;")
        self.signal_label.hide()
        layout.addWidget(self.signal_label)

        self._stale_timer = QTimer(self)
        self._stale_timer.setSingleShot(True)
        self._stale_timer.setInterval(VIDEO_STALE_TIMEOUT_MS)
        self._stale_timer.timeout.connect(self.signal_label.show)

        signals.video_topic_changed.connect(self._on_topic_changed)
        signals.frame_received.connect(self._on_frame)
        self._stale_timer.start()

    def _on_topic_changed(self, topic: str):
        self.topic_label.setText(f"Video feed at {topic}")
        self.signal_label.hide()
        self._stale_timer.start()

    def _on_frame(self, qimg: QImage):
        self.signal_label.hide()
        self._stale_timer.start()
        pixmap = QPixmap.fromImage(qimg).scaled(
            self.video_label.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation
        )
        self.video_label.setPixmap(pixmap)


class MessagesPanel(QScrollArea):
    def __init__(self, signals: DisplaySignals = None):
        super().__init__()
        self.setWidgetResizable(True)
        self._container = QWidget()
        self._layout = QVBoxLayout(self._container)
        self._layout.setAlignment(Qt.AlignTop)
        self.setWidget(self._container)

        self._placeholder = QLabel("Waiting for messages...")
        self._placeholder.setAlignment(Qt.AlignCenter)
        self._placeholder.setStyleSheet(f"color: {TEXT_GRAY};")
        self._layout.addWidget(self._placeholder)

        if signals is not None:
            signals.message_received.connect(self.add_message)

    def add_message(self, msg_type: str, content: str):
        self._placeholder.hide()
        color = MESSAGE_COLORS.get(msg_type, "#9ca3af")
        icon = MESSAGE_ICONS.get(msg_type, "")
        timestamp = datetime.now().strftime("%H:%M:%S")

        entry = QLabel(
            f"<span style='color:{color}; font-size:16px;'><b>{icon} {msg_type.upper()}</b></span> "
            f"<span style='color:#9ca3af; font-size:14px;'>{timestamp}</span>"
            f"<br><span style='font-size:22px;'>{content}</span>"
        )
        entry.setWordWrap(True)
        entry.setStyleSheet(
            f"padding:10px; border:1px solid {BORDER_LIGHT}; border-radius:8px;"
            f"margin-bottom:6px; background-color:{BG_DARKER};"
        )
        self._layout.insertWidget(0, entry)


class GalleryPanel(QScrollArea):
    """Grid of snapshots taken during the run via /hri/display/capture."""

    THUMB_WIDTH = 320

    def __init__(self, signals: DisplaySignals, evidence_dir: Path, columns: int = 3):
        super().__init__()
        self._columns = columns
        self.setWidgetResizable(True)
        container = QWidget()
        outer = QVBoxLayout(container)
        outer.setAlignment(Qt.AlignTop)

        # Zero-width spaces after each "/" let the long path wrap.
        path_label = QLabel("\U0001f4c1 " + str(evidence_dir).replace("/", "/\u200b"))
        path_label.setWordWrap(True)
        path_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
        path_label.setStyleSheet(f"color: {TEXT_GRAY}; font-size: 12px; border: none;")
        outer.addWidget(path_label)

        self._grid = QGridLayout()
        self._grid.setSpacing(10)
        outer.addLayout(self._grid)
        self.setWidget(container)

        self._count = 0
        self._placeholder = QLabel("\U0001f4f7 No captures yet")
        self._placeholder.setAlignment(Qt.AlignCenter)
        self._placeholder.setStyleSheet(
            f"color: {TEXT_GRAY}; font-size: 14px; border: none;"
        )
        self._grid.addWidget(self._placeholder, 0, 0)
        signals.capture_added.connect(self.add_capture)

    def add_capture(self, label: str, qimg: QImage):
        if self._count == 0:
            self._placeholder.hide()

        cell = QWidget()
        cell.setStyleSheet(
            f"background-color: {BG_DARKER}; border: 1px solid {BORDER_LIGHT};"
            "border-radius: 8px;"
        )
        layout = QVBoxLayout(cell)

        img_label = QLabel()
        img_label.setAlignment(Qt.AlignCenter)
        img_label.setPixmap(
            QPixmap.fromImage(qimg).scaledToWidth(
                self.THUMB_WIDTH, Qt.SmoothTransformation
            )
        )
        img_label.setStyleSheet("border: none;")
        layout.addWidget(img_label)

        caption = QLabel(f"{label} — {datetime.now().strftime('%H:%M:%S')}")
        caption.setAlignment(Qt.AlignCenter)
        caption.setWordWrap(True)
        caption.setStyleSheet(f"color: {TEXT_GRAY}; font-size: 13px; border: none;")
        layout.addWidget(caption)

        self._grid.addWidget(
            cell, self._count // self._columns, self._count % self._columns
        )
        self._count += 1


class GalleryDialog(QDialog):
    def __init__(self, signals: DisplaySignals, evidence_dir: Path, parent=None):
        super().__init__(parent)
        self.setWindowTitle("Captures")
        self.resize(1100, 700)
        layout = QVBoxLayout(self)
        layout.addWidget(GalleryPanel(signals, evidence_dir))


class GalleryButton(QPushButton):
    """Header chip counting captures; opens the gallery dialog."""

    def __init__(self, signals: DisplaySignals, dialog: GalleryDialog):
        super().__init__("\U0001f4f7 0")
        self._count = 0
        self.setStyleSheet(
            f"color: {AMBER}; background-color: rgba(245,158,11,38);"
            "border: 1px solid rgba(245,158,11,77); border-radius: 12px;"
            "padding: 6px 16px; font-size: 18px; font-weight: bold;"
        )
        self.clicked.connect(lambda: (dialog.show(), dialog.raise_()))
        signals.capture_added.connect(self._on_capture)

    def _on_capture(self, _label: str, _qimg: QImage):
        self._count += 1
        self.setText(f"\U0001f4f7 {self._count}")


class StepPillBar(QWidget):
    """Horizontal done/active/pending progress pills (StepPill in the web app)."""

    def __init__(self, steps):
        super().__init__()
        self._pills = []
        layout = QHBoxLayout(self)
        layout.setContentsMargins(8, 6, 8, 6)
        layout.setSpacing(6)
        for _key, label, icon in steps:
            pill = QLabel(f"{icon} {label}")
            self._pills.append(pill)
            layout.addWidget(pill)
        layout.addStretch()
        self.set_active_index(0)  # first step (e.g. "wait for button") starts active

    def set_active_index(self, active: int):
        for i, pill in enumerate(self._pills):
            if active >= 0 and i < active:
                style = f"color: {EMERALD}; background-color: rgba(16,185,129,50);"
            elif i == active:
                style = (
                    f"color: {BLUE_HOVER}; background-color: rgba(59,111,224,50);"
                    f"border: 1px solid {BLUE};"
                )
            else:
                style = "color: rgba(180,180,180,150); background-color: rgba(255,255,255,13);"
            pill.setStyleSheet(
                style + "border-radius: 11px; padding: 3px 10px; font-size: 11px;"
            )


class CommandBadge(QLabel):
    """Amber chip naming the GPSR command currently executing."""

    def __init__(self):
        super().__init__()
        self.setStyleSheet(
            f"color: {AMBER}; background-color: rgba(245,158,11,38);"
            "border: 1px solid rgba(245,158,11,77); border-radius: 11px;"
            "padding: 3px 10px; font-size: 11px; font-weight: bold;"
        )
        self.set_command(None)

    def set_command(self, command):
        info = GPSR_COMMAND_INFO.get(command) if command else None
        if info is None:
            self.hide()
        else:
            label, icon = info
            self.setText(f"{icon} {label}")
            self.show()


class CommandCounter(QWidget):
    """CMD 1-2-3 progress circles for the GPSR command index."""

    def __init__(self, count: int = 3):
        super().__init__()
        layout = QHBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(4)
        caption = QLabel("CMD")
        caption.setStyleSheet(f"color: {TEXT_GRAY}; font-size: 10px;")
        layout.addWidget(caption)
        self._circles = []
        for i in range(count):
            circle = QLabel(str(i + 1))
            circle.setFixedSize(22, 22)
            circle.setAlignment(Qt.AlignCenter)
            self._circles.append(circle)
            layout.addWidget(circle)
        self.set_index(0)

    def set_index(self, index: int):
        for i, circle in enumerate(self._circles):
            if i < index:
                style = f"color: {EMERALD}; background-color: rgba(16,185,129,50);"
            elif i == index:
                style = (
                    f"color: {BLUE_HOVER}; background-color: rgba(59,111,224,50);"
                    f"border: 1px solid {BLUE};"
                )
            else:
                style = "color: rgba(180,180,180,100); background-color: rgba(255,255,255,13);"
            circle.setStyleSheet(
                style + "border-radius: 11px; font-size: 10px; font-weight: bold;"
            )


class PlanChecklistPanel(QScrollArea):
    """GPSR plan steps with done/current/pending/failed marks, colored by command."""

    def __init__(self, signals: DisplaySignals):
        super().__init__()
        self.setWidgetResizable(True)
        self.setFixedWidth(380)
        content = QWidget()
        self._layout = QVBoxLayout(content)
        self._layout.setAlignment(Qt.AlignTop)
        self.setWidget(content)
        signals.plan_changed.connect(self.set_items)
        self.hide()  # until the first plan arrives

    def set_items(self, items: list):
        while self._layout.count():
            self._layout.takeAt(0).widget().deleteLater()
        title = QLabel("Plan")
        title.setStyleSheet("font-size: 18px; font-weight: bold; padding: 4px;")
        self._layout.addWidget(title)
        current = None
        for item in items:
            cmd = item.get("cmd", 1)
            icon, color, extra = GPSR_PLAN_STATUS.get(
                item.get("status"), GPSR_PLAN_STATUS["pending"]
            )
            text = html.escape(str(item.get("target") or item.get("step", "?")))
            row = QLabel(f"{icon}  <b>C{cmd}</b>  {text}")
            row.setWordWrap(True)
            cmd_color = GPSR_CMD_COLORS[(int(cmd) - 1) % len(GPSR_CMD_COLORS)]
            row.setStyleSheet(
                f"color: {color}; border-left: 5px solid {cmd_color};"
                f"border-radius: 4px; padding: 6px 8px; font-size: 15px; {extra}"
            )
            self._layout.addWidget(row)
            if item.get("status") == "current":
                current = row
        self.setVisible(bool(items))
        if current is not None:
            QTimer.singleShot(0, lambda: self.ensureWidgetVisible(current))


def horizontal_separator():
    line = QFrame()
    line.setFrameShape(QFrame.HLine)
    line.setStyleSheet(f"color: {BORDER_LIGHT};")
    return line


class BaseWindow(QMainWindow):
    """Common wiring: audio overlay + timeout, optional map/question dialogs."""

    def __init__(self, ros_node: DisplayRosNode, title: str, with_dialogs: bool = True):
        super().__init__()
        self.ros_node = ros_node
        self.setWindowTitle(title)
        self.resize(1100, 700)

        self._central = QWidget()
        self.setCentralWidget(self._central)

        self.audio_overlay = AudioOverlay(self._central)
        self._audio_timeout_timer = QTimer(self)
        self._audio_timeout_timer.setSingleShot(True)
        self._audio_timeout_timer.timeout.connect(lambda: self._on_audio_state("idle"))
        ros_node.signals.audio_state_changed.connect(self._on_audio_state)
        ros_node.signals.vad_level_changed.connect(self.audio_overlay.set_vad_level)
        ros_node.signals.heard_buffered.connect(self.audio_overlay.show_heard)
        ros_node.signals.keyword_detected.connect(self.audio_overlay.show_keyword)

        self.gallery_dialog = GalleryDialog(
            ros_node.signals, ros_node.evidence.dir, self
        )

        self.touch_overlay = TouchInputOverlay(self._central)
        self.touch_overlay.answered.connect(ros_node.publish_touch_answer)
        ros_node.signals.touch_question.connect(self.touch_overlay.ask)
        ros_node.signals.touch_close.connect(self.touch_overlay.close_question)

        if with_dialogs:
            self.question_dialog = QuestionDialog(self)
            self.question_dialog.answered.connect(ros_node.publish_answer)
            ros_node.signals.question_received.connect(self._on_question)

    def make_header(self, title: str, extra_left=(), extra_right=()):
        header = QWidget()
        layout = QHBoxLayout(header)
        layout.setContentsMargins(12, 8, 12, 8)
        title_label = QLabel(title)
        title_label.setStyleSheet("font-size: 26px; font-weight: bold;")
        layout.addWidget(title_label)
        for widget in extra_left:
            layout.addWidget(widget)
        layout.addStretch()
        for widget in extra_right:
            layout.addWidget(widget)
        layout.addWidget(GalleryButton(self.ros_node.signals, self.gallery_dialog))
        layout.addWidget(AudioPill(self.ros_node.signals))
        return header

    def _on_audio_state(self, state: str):
        if state in ("thinking", "loading", *LISTENING_STATES):
            label = {
                "thinking": "Thinking...",
                "loading": "Loading...",
                "listening": "Listening...",
                "listening_silent": "Listening...",
            }[state]
            self.audio_overlay.show_state(label)
            self._audio_timeout_timer.start(AUDIO_STATE_TIMEOUT_MS)
            if self.touch_overlay.isVisible():
                self.touch_overlay.raise_()  # the keyboard stays on top while open
        else:
            self.audio_overlay.clear()
            self._audio_timeout_timer.stop()

    def _on_question(self, question: str):
        if question.strip():
            self.question_dialog.ask(question)
        else:
            self.question_dialog.hide()

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self.audio_overlay.setGeometry(self._central.rect())
        self.touch_overlay.setGeometry(self._central.rect())


class SplitWindow(BaseWindow):
    """Messages on the left, start button + video on the right.

    Layout of the default (/), ppc and restaurant pages.
    """

    def __init__(self, ros_node: DisplayRosNode, title: str):
        super().__init__(ros_node, title)
        signals = ros_node.signals

        root = QVBoxLayout(self._central)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(0)
        root.addWidget(self.make_header(title))
        root.addWidget(horizontal_separator())

        content = QHBoxLayout()
        content.addWidget(MessagesPanel(signals), 1)

        right = QVBoxLayout()
        right.addWidget(StartButton(ros_node))
        right.addWidget(VideoView(signals, ros_node.video_topic), 1)
        content.addLayout(right, 1)
        root.addLayout(content, 1)


class CenteredWindow(BaseWindow):
    """Start button above a centered video feed (laundry / storing groceries)."""

    def __init__(self, ros_node: DisplayRosNode, title: str):
        super().__init__(ros_node, title, with_dialogs=False)
        signals = ros_node.signals

        root = QVBoxLayout(self._central)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(0)
        root.addWidget(self.make_header(title))
        root.addWidget(horizontal_separator())

        body = QVBoxLayout()
        body.setContentsMargins(24, 24, 24, 24)
        start = StartButton(ros_node)
        start.setMaximumWidth(500)
        body.addWidget(start, 0, Qt.AlignHCenter)
        body.addWidget(VideoView(signals, ros_node.video_topic), 1)
        root.addLayout(body, 1)


class StartOverlay(QWidget):
    """Floating Start prompt shown over whatever page is currently visible.

    Unlike navigating the step stack to the button page, this never touches
    the underlying content — closing it (X or pressing Start) returns you to
    exactly what was on screen before.
    """

    def __init__(self, ros_node: DisplayRosNode, parent=None):
        super().__init__(parent)
        self.ros_node = ros_node
        self.setStyleSheet("background-color: rgba(0,0,0,190);")

        close_row = QHBoxLayout()
        close_row.addStretch()
        close_btn = QPushButton("✕ Close")
        close_btn.setStyleSheet(
            "background: transparent; color: #b4b4b4; font-weight: normal; font-size: 14px;"
        )
        close_btn.clicked.connect(self.hide)
        close_row.addWidget(close_btn)

        button = QPushButton("\U0001f525 Start")
        button.setFixedHeight(110)
        button.setMinimumWidth(340)
        font = button.font()
        font.setPointSize(26)
        font.setBold(True)
        button.setFont(font)
        button.clicked.connect(self._on_start_clicked)

        center_row = QHBoxLayout()
        center_row.addStretch()
        center_row.addWidget(button)
        center_row.addStretch()

        layout = QVBoxLayout(self)
        layout.addLayout(close_row)
        layout.addStretch()
        layout.addLayout(center_row)
        layout.addStretch()

        self.hide()

    def _on_start_clicked(self):
        self.ros_node.publish_button_press()
        self.hide()


class SteppedWindow(BaseWindow):
    """Step pill bar + button/camera/logs/both stacked content (gpsr / hric)."""

    MODES = (MODE_BUTTON, MODE_CAMERA, MODE_LOGS, MODE_BOTH, MODE_GALLERY)

    def __init__(
        self, ros_node: DisplayRosNode, title: str, steps, extra_right=(), side=None
    ):
        super().__init__(ros_node, title)
        signals = ros_node.signals
        self.steps = steps

        root = QVBoxLayout(self._central)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(0)
        root.addWidget(self.make_header(title, extra_right=extra_right))
        root.addWidget(horizontal_separator())

        self.pill_bar = StepPillBar(steps)
        root.addWidget(self.pill_bar)
        root.addWidget(horizontal_separator())

        self.stack = QStackedWidget()

        button_page = QWidget()
        button_layout = QVBoxLayout(button_page)
        start = StartButton(ros_node, xl=True, speaker_test=True)
        start.setMaximumWidth(500)
        button_layout.addWidget(start, 0, Qt.AlignCenter)
        self.stack.addWidget(button_page)

        self.stack.addWidget(VideoView(signals, ros_node.video_topic))
        self.stack.addWidget(MessagesPanel(signals))

        both_page = QWidget()
        both_layout = QHBoxLayout(both_page)
        both_layout.addWidget(MessagesPanel(signals), 1)
        both_layout.addWidget(VideoView(signals, ros_node.video_topic), 1)
        self.stack.addWidget(both_page)

        gallery_page = QWidget()
        gallery_layout = QHBoxLayout(gallery_page)
        gallery_layout.addWidget(MessagesPanel(signals), 1)
        # Half the window next to the messages: only two thumbnails fit per row.
        gallery_layout.addWidget(
            GalleryPanel(signals, ros_node.evidence.dir, columns=2), 2
        )
        self.stack.addWidget(gallery_page)

        if side is None:
            root.addWidget(self.stack, 1)
        else:
            body = QHBoxLayout()
            body.addWidget(side)
            body.addWidget(self.stack, 1)
            root.addLayout(body, 1)

        fab_size = 84
        self.restore_fab = QPushButton("\U0001f525", self._central)
        self.restore_fab.setFixedSize(fab_size, fab_size)
        fab_font = self.restore_fab.font()
        fab_font.setPointSize(30)
        self.restore_fab.setFont(fab_font)
        self.restore_fab.setStyleSheet(
            f"border-radius: {fab_size // 2}px; background-color: rgba(59,111,224,230);"
        )
        self.restore_fab.clicked.connect(self._show_start_overlay)
        self._position_restore_fab()
        self.restore_fab.hide()

        self.start_overlay = StartOverlay(ros_node, self._central)

        signals.task_step_changed.connect(self._on_task_step)
        self.set_mode(MODE_BUTTON)

    def set_mode(self, mode: str):
        self.stack.setCurrentIndex(self.MODES.index(mode))
        if mode == MODE_BUTTON:
            self.restore_fab.hide()
        else:
            self._position_restore_fab()
            self.restore_fab.show()
            self.restore_fab.raise_()
        if self.touch_overlay.isVisible():
            self.touch_overlay.raise_()

    def _show_start_overlay(self):
        self.start_overlay.setGeometry(self._central.rect())
        self.start_overlay.show()
        self.start_overlay.raise_()

    def _position_restore_fab(self):
        margin = 24
        rect = self._central.rect()
        self.restore_fab.move(
            rect.width() - self.restore_fab.width() - margin,
            rect.height() - self.restore_fab.height() - margin,
        )

    def resizeEvent(self, event):
        super().resizeEvent(event)
        if self.restore_fab.isVisible():
            self._position_restore_fab()
        if self.start_overlay.isVisible():
            self.start_overlay.setGeometry(self._central.rect())

    def step_index(self, key: str) -> int:
        for i, (step_key, _label, _icon) in enumerate(self.steps):
            if step_key == key:
                return i
        return -1

    def _on_task_step(self, step: str):
        raise NotImplementedError


class GpsrWindow(SteppedWindow):
    def __init__(self, ros_node: DisplayRosNode):
        self.command_badge = CommandBadge()
        self.command_counter = CommandCounter()
        super().__init__(
            ros_node,
            "\U0001f916 GPSR",
            GPSR_FSM_STEPS,
            extra_right=(self.command_badge, self.command_counter),
            side=PlanChecklistPanel(ros_node.signals),
        )
        ros_node.signals.command_index_changed.connect(self.command_counter.set_index)

    def _on_task_step(self, step: str):
        # gpsr publishes "executing:<command>" while running a parsed command.
        if step.startswith("executing:"):
            fsm_state, command = "executing", step[len("executing:") :]
        else:
            fsm_state, command = step, None

        self.command_badge.set_command(command)
        self.pill_bar.set_active_index(self.step_index(fsm_state))
        self.set_mode(self._display_mode(fsm_state, command))

    @staticmethod
    def _display_mode(fsm_state: str, command) -> str:
        if fsm_state in ("waiting_for_button", "wait_button_command"):
            return MODE_BUTTON
        if fsm_state == "start":
            return MODE_CAMERA
        if fsm_state == "done":
            return MODE_GALLERY
        if fsm_state in (
            "waiting_for_command",
            "plan_and_execute_batch",
            "finished_command",
        ):
            return MODE_LOGS
        if fsm_state == "executing" and command:
            return GPSR_COMMAND_DISPLAY.get(command, MODE_CAMERA)
        return MODE_CAMERA


class KeyedStepsWindow(SteppedWindow):
    """Stepped view driven by exact step keys, ignoring unknown ones (hric / laundry)."""

    def __init__(self, ros_node: DisplayRosNode, title: str, steps_with_modes):
        self._modes = {key: mode for key, _l, _i, mode in steps_with_modes}
        steps = [(key, label, icon) for key, label, icon, _mode in steps_with_modes]
        super().__init__(ros_node, title, steps)

    def _on_task_step(self, step: str):
        if step not in self._modes:
            return  # only accept valid step keys, like the web page
        self.pill_bar.set_active_index(self.step_index(step))
        self.set_mode(self._modes[step])


class PpcWindow(SteppedWindow):
    """PPC groups many FSM states into macro pill steps via PPC_STEP_KEYS."""

    def __init__(self, ros_node: DisplayRosNode):
        self._modes = {key: mode for key, _l, _i, mode in PPC_TASK_STEPS}
        steps = [(key, label, icon) for key, label, icon, _mode in PPC_TASK_STEPS]
        super().__init__(ros_node, "\U0001f4ac Pick and Place Challenge", steps)

    def _on_task_step(self, step: str):
        key = PPC_STEP_KEYS.get(step, "wait_for_button")
        self.pill_bar.set_active_index(self.step_index(key))
        self.set_mode(self._modes[key])


TASK_WINDOWS = {
    "default": lambda node: SplitWindow(node, "\U0001f4ac ROS2 Messages"),
    "gpsr": GpsrWindow,
    "hric": lambda node: KeyedStepsWindow(
        node, "\U0001f4ac HRI Challenge", HRIC_TASK_STEPS
    ),
    "laundry": lambda node: KeyedStepsWindow(
        node, "\U0001f9fa Doing Laundry", LAUNDRY_TASK_STEPS
    ),
    "ppc": PpcWindow,
    "restaurant": lambda node: SplitWindow(node, "\U0001f4ac Restaurant Task"),
    "storing_groceries": lambda node: CenteredWindow(
        node, "\U0001f4ac Storing Groceries"
    ),
}


def _spin(executor: SingleThreadedExecutor, logger):
    # A failing callback must not kill the spin thread: the window would stay
    # up but frozen and the rest of the run's evidence would be lost.
    while True:
        try:
            executor.spin()
            return
        except ExternalShutdownException:
            return
        except Exception as e:  # noqa: BLE001
            logger.error(f"Callback failed: {e!r}")


def main():
    # Qt owns the main thread, so rclpy's default SIGINT handler would only
    # shut the ROS context down (killing the spin thread) and leave the window
    # open. Ctrl+C / SIGTERM (ros2 launch, docker stop) quit Qt instead.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signals = DisplaySignals()
    ros_node = DisplayRosNode(signals)

    executor = SingleThreadedExecutor()
    executor.add_node(ros_node)
    spin_thread = threading.Thread(
        target=_spin, args=(executor, ros_node.get_logger()), daemon=True
    )
    spin_thread.start()

    app = QApplication(sys.argv)
    app.setApplicationName("Display UI")
    app.setStyleSheet(STYLESHEET)

    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: app.quit())
    # Python signal handlers only run when the interpreter gets control back;
    # Qt's C++ event loop never gives it, so tick a no-op timer.
    signal_tick = QTimer()
    signal_tick.timeout.connect(lambda: None)
    signal_tick.start(200)

    factory = TASK_WINDOWS.get(ros_node.task)
    if factory is None:
        ros_node.get_logger().warn(
            f"Unknown task '{ros_node.task}', falling back to default view. "
            f"Valid tasks: {', '.join(TASK_WINDOWS)}"
        )
        factory = TASK_WINDOWS["default"]
    window = factory(ros_node)
    window.showMaximized()

    ret = app.exec_()
    # Stop callbacks before closing the evidence files they write to.
    executor.shutdown()
    spin_thread.join(timeout=2.0)
    ros_node.evidence.close()
    ros_node.destroy_node()
    rclpy.try_shutdown()
    sys.exit(ret)


if __name__ == "__main__":
    main()
