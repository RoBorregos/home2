"""Speech stack of the HRIC sim: the guests' voices, the robot's voice and the language model."""

import json
import os
import time
import urllib.request

import rclpy
from frida_constants.hri_constants import (
    KEYWORD_TOPIC,
    LLM_WRAPPER_SERVICE,
    MODEL,
    SPEAK_SERVICE,
    STOP_SPEAKING_SERVICE,
    STT_ACTION_SERVER_NAME,
)
from frida_interfaces.action import SpeechStream
from frida_interfaces.srv import LLMWrapper, Speak
from nlp.assets.dialogs import (
    NO_THINKING,
    get_previous_command_answer,
    strip_thinking,
)
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.duration import Duration
from std_msgs.msg import String
from std_srvs.srv import Trigger

TEXT_SPOKEN_TOPIC = "/speech/text_spoken"
# Speaking time per character at speed 1.0 (s)
SECONDS_PER_CHAR = 0.06
# Pause before a guest answers (s)
REACTION = 0.8
# Delay of the keyword detector (s)
KEYWORD_DELAY = 0.4
# Speech left after an interruption starts, so stopping can be told from ending (s)
MIN_LEFT = 1.5
LLM_URL = os.getenv("HRIC_LLM_URL", "http://localhost:11434/v1")
LLM_TIMEOUT = 30.0


class GuestSpeech:
    """Speak, STT, keyword and LLM servers on a node that owns the active conversation.

    The node provides: talk (Conversation or None), note(), robot_speaks(text),
    guest_speaks(who, text) and limits.
    """

    def __init__(self, node, run_dir: str, llm: str):
        self.node = node
        self.llm = llm
        # What a guest said over the robot, still to be heard by the STT
        self.over = ""
        self.transcript = os.path.join(run_dir, "transcript.jsonl") if run_dir else ""
        self.llm_log = os.path.join(run_dir, "llm.jsonl") if run_dir else ""
        self.speaking = False
        self.cut = False
        group = ReentrantCallbackGroup()
        self.spoken = node.create_publisher(String, TEXT_SPOKEN_TOPIC, 10)
        self.keywords = node.create_publisher(String, KEYWORD_TOPIC, 10)
        # One sentence at a time, like the real speech node
        node.create_service(
            Speak,
            SPEAK_SERVICE,
            self._speak,
            callback_group=MutuallyExclusiveCallbackGroup(),
        )
        node.create_service(
            Trigger, STOP_SPEAKING_SERVICE, self._stop, callback_group=group
        )
        node.create_service(
            LLMWrapper, LLM_WRAPPER_SERVICE, self._answer, callback_group=group
        )
        self.stt = ActionServer(
            node,
            SpeechStream,
            STT_ACTION_SERVER_NAME,
            self._listen,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=group,
        )
        if llm == "real":
            self._check_model()

    def now(self) -> float:
        return self.node.get_clock().now().nanoseconds / 1e9

    def sleep(self, seconds: float):
        end = self.now() + seconds
        while rclpy.ok() and self.now() < end:
            self.node.get_clock().sleep_for(Duration(seconds=0.05))

    def _write(self, path: str, row: dict):
        if path:
            with open(path, "a") as f:
                f.write(json.dumps({"t": self.now(), **row}) + "\n")

    def log(self, who: str, text: str):
        self.spoken.publish(String(data=json.dumps({"who": who, "text": text})))
        self._write(self.transcript, {"who": who, "text": text})

    def keyword(self, word: str):
        self.keywords.publish(String(data=json.dumps({"keyword": word})))

    # ── Robot voice ──

    def _speak(self, request, response):
        text = request.text
        self.log("robot", text)
        self.node.robot_speaks(text)
        talk = self.node.talk
        length = len(text) * SECONDS_PER_CHAR / max(request.speed, 0.1)
        fraction = talk.onset(text) if talk else None
        start = self.now()
        onset = detected = None
        if fraction is not None:
            onset = start + min(fraction * length, max(length - MIN_LEFT, 0.2 * length))
        self.cut, self.speaking = False, True
        interrupting = False
        while rclpy.ok() and self.now() < start + length and not self.cut:
            now = self.now()
            if onset is not None and now >= onset and not interrupting:
                interrupting = True
                self.over = words = talk.interruption()
                self.node.guest_speaks(talk.step["who"], words)
                self.log(talk.step["who"], words)
                if not talk.natural:
                    detected = now + KEYWORD_DELAY
            if detected is not None and now >= detected:
                detected = None
                self.keyword("stop")
            self.node.get_clock().sleep_for(Duration(seconds=0.05))
        self.speaking = False
        if not self.cut:
            self.over = ""
        stopped = None
        if onset is not None:
            limit = self.node.limits["stop_time"]
            stopped = self.cut and self.now() - onset <= limit
        if talk:
            talk.robot_said(text, stopped)
            self.node.after_robot_speech()
        response.success = not self.cut
        return response

    def _stop(self, request, response):
        response.success = self.speaking
        self.cut = self.speaking
        return response

    # ── Guests' voices ──

    def _listen(self, goal_handle):
        goal, result = goal_handle.request, SpeechStream.Result()
        talk = self.node.talk
        line = talk.listen() if talk else None
        if line is None:
            self._wait(goal_handle, goal.start_silence_time)
        else:
            who, text = line
            self._wait(goal_handle, REACTION)
            self.node.guest_speaks(who, text)
            if text != self.over:
                self.log(who, text)
            self.over = ""
            self.sleep(len(text) * SECONDS_PER_CHAR + goal.silence_time)
            goal_handle.publish_feedback(
                SpeechStream.Feedback(current_transcription=text)
            )
            result.transcription = text
            result.words = text.split()
            result.confidences = [0.95] * len(result.words)
        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
        else:
            goal_handle.succeed()
        return result

    def _wait(self, goal_handle, seconds: float):
        end = self.now() + seconds
        while rclpy.ok() and self.now() < end and not goal_handle.is_cancel_requested:
            self.sleep(0.05)

    # ── Language model ──

    def _check_model(self):
        """Fail at startup when nobody serves the model."""
        with urllib.request.urlopen(f"{LLM_URL}/models", timeout=5) as reply:
            served = [m["id"] for m in json.load(reply)["data"]]
        if MODEL.LLM_WRAPPER.value not in served:
            raise RuntimeError(
                f"{LLM_URL} serves {served}, not {MODEL.LLM_WRAPPER.value}"
            )

    def _answer(self, request, response):
        started, sim_start = time.monotonic(), self.now()
        tokens = 0
        if self.llm == "scripted":
            talk = self.node.talk
            response.answer = json.dumps(talk.expected()) if talk else ""
        else:
            response.answer, tokens = self._ask(request)
            # A sim slower than real time must not make the model look faster
            latency = time.monotonic() - started
            self.sleep(latency - (self.now() - sim_start))
        latency = time.monotonic() - started
        self.node.note("llm", latency=round(latency, 2), tokens=tokens)
        row = {"question": request.question, "context": request.context}
        self._write(
            self.llm_log,
            {**row, "answer": response.answer, "latency": latency, "tokens": tokens},
        )
        return response

    def _ask(self, request) -> tuple[str, int]:
        """(answer, prompt tokens) with the same request as llm_utils.py."""
        body = {
            "model": MODEL.LLM_WRAPPER.value,
            "temperature": 0.0,
            "messages": get_previous_command_answer(request.context, request.question),
            **NO_THINKING,
        }
        http = urllib.request.Request(
            f"{LLM_URL}/chat/completions",
            data=json.dumps(body).encode(),
            headers={"Content-Type": "application/json"},
        )
        try:
            with urllib.request.urlopen(http, timeout=LLM_TIMEOUT) as reply:
                data = json.load(reply)
        except OSError as e:
            self.node.get_logger().error(f"LLM request failed: {e}")
            return "", 0
        answer = strip_thinking(data["choices"][0]["message"]["content"]) or ""
        return answer, data.get("usage", {}).get("prompt_tokens", 0)
