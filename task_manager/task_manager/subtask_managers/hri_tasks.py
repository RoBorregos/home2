#!/usr/bin/env python3

"""
HRI Subtask manager
"""

import json
import math
import os
import re
import time

# from datetime import datetime
from typing import Callable, List, Optional, Union

import rclpy
from ament_index_python.packages import get_package_share_directory
from frida_constants.hri_constants import (
    ADD_ENTRY_SERVICE,
    ANSWER_PUBLISHER,
    COMMAND_INTERPRETER_SERVICE,
    DEFAULT_HOTWORDS,
    DISPLAY_CAPTURE_TOPIC,
    DISPLAY_IMAGE_TOPIC,
    DISPLAY_PUBLISHER,
    EXTRACT_DATA_SERVICE,
    FIND_CLOSEST_SERVICE,
    GRAMMAR_SERVICE,
    IS_COHERENT_SERVICE,
    IS_NEGATIVE_SERVICE,
    IS_POSITIVE_SERVICE,
    LLM_WRAPPER_SERVICE,
    QUERY_ENTRY_SERVICE,
    RAG_SERVICE,
    RESPEAKER_LIGHT_TOPIC,
    ASK_TO_REPEAT_TEXT,
    CONFIDENCE_LOG_ENABLED,
    CONFIDENCE_MAX_REPEATS,
    CONFIDENCE_MODEL_PATH,
    CONFIDENCE_POLICY,
    CONFIDENCE_THRESHOLDS,
    SKIP_CONFIRMATION_CONFIDENCE_THRESHOLD,
    SKIP_CONFIRMATION_SIMILARITY_THRESHOLD,
    SPEAK_SERVICE,
    START_BUTTON_CLIENT,
    STOP_SPEAKING_SERVICE,
    STT_ACTION_SERVER_NAME,
    TASK_STATUS_TOPIC,
    TASK_STEP_TOPIC,
    TIMEOUT,
    KEYWORD_TOPIC,
    LOCATION_HOTWORDS_RETRY,
    DISPLAY_KEYWORD_TOPIC,
    EI_DETECTION_TOPIC,
    DOORBELL_ARMED_TOPIC,
)
from frida_interfaces.action import SpeechStream
from frida_interfaces.srv import (
    AddEntry,
    CommandInterpreter,
    ExtractInfo,
    FindClosest,
    Grammar,
    HearMultiThread,
    IsCoherent,
    IsNegative,
    IsPositive,
    LLMWrapper,
    QueryEntry,
    Speak,
)
from frida_interfaces.srv import AnswerQuestion as AnswerQuestionLLM
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.task import Future
from std_msgs.msg import Bool, Empty, String
from std_srvs.srv import Trigger

from task_manager.subtask_managers.hri_dataclasses import (
    AudioStates,
    CommandHistory,
    FindClosestResult,
    Location,
)
from task_manager.utils.baml_client.sync_client import b
from task_manager.utils.baml_client.types import (
    AnswerQuestion,
    CommandListLLM,
    Count,
    FindPerson,
    FindPersonByName,
    FollowPersonUntil,
    GetPersonInfo,
    GetVisualInfo,
    GiveObject,
    GoTo,
    GuidePersonTo,
    PickObject,
    PlaceObject,
    SayWithContext,
)
from task_manager.utils import confidence_policy
from task_manager.utils.decorators import mockable, service_check
from task_manager.utils.logger import Logger
from task_manager.utils.status import Status
from task_manager.utils.task import Task
from task_manager.utils.time_budget import Priority

InterpreterAvailableCommands = Union[
    CommandListLLM,
    GoTo,
    PickObject,
    FindPersonByName,
    FindPerson,
    Count,
    GetPersonInfo,
    GetVisualInfo,
    AnswerQuestion,
    FollowPersonUntil,
    GuidePersonTo,
    GiveObject,
    PlaceObject,
    SayWithContext,
]


def split_sentences(text: str) -> List[str]:
    return [s for s in re.split(r"(?<=[.!?])\s+", text.strip()) if s]


def confirm_query(interpreted_text, target_info):
    return f"Did you say {target_info}? Yes or no?"


def contains_any(text: List[str], keywords: List[str]) -> bool:
    """
    Check if any of the keywords are present in the text.

    Args:
        text (List[str]): The text to check.
        keywords (List[str]): The list of keywords to search for.

    Returns:
        bool: True if any keyword is found in the text, False otherwise.
    """

    for keyword in keywords:
        for word in text:
            if keyword.lower() == word.lower():
                return keyword
    return None


def remove_punctuation(text: str) -> str:
    """
    Remove punctuation from the text.

    Args:
        text (str): The text to process.

    Returns:
        str: The text without punctuation.
    """
    return re.sub(r"[^\w\s]", "", text).strip().lower()


def format_transcription(text: str) -> str:
    """Format the interpreted text to remove punctuation and convert to lowercase."""
    return remove_punctuation(text).split(" ")


def _words(s: str) -> str:
    return " ".join(re.sub(r"[^\w\s]", " ", s.lower()).split())


def is_hotword_echo(text: str, hotwords: str) -> bool:
    """True if text looks like Whisper echoing (part of) the hotword prompt on silence.

    That is the full hotword string, or 2+ hotwords with no other words ("living room, office").
    A single echoed hotword can't be told apart from the user saying it.
    """
    text, hotwords = text.strip(), hotwords.strip()
    if not text or text == hotwords:
        return bool(text)
    keys = {_words(h) for h in hotwords.split(",")} - {""}
    said = f" {_words(text)} "
    found = [k for k in keys if f" {k} " in said]
    vocab = {w for k in keys for w in k.split()}
    return len(found) >= 2 and set(said.split()) <= vocab


def match_hotwords(text: str, hotwords: str, exclude: str = "") -> str:
    """Return the only hotword (comma-separated list) said in text, "" if none or several.

    Hyphens and punctuation count as spaces so "coca-cola" matches "coca cola", and a hotword
    contained in a longer matched one ("tea" in "iced tea") is not counted twice.
    """
    words = _words
    said = f" {words(text)} "
    excluded = words(exclude)
    found = {}
    for hotword in hotwords.split(","):
        key = words(hotword)
        if key and key != excluded and f" {key} " in said:
            found[key] = hotword.strip()
    keys = [k for k in found if not any(k != o and f" {k} " in f" {o} " for o in found)]
    return found[keys[0]] if len(keys) == 1 else ""


class HRITasks:
    """Class to manage the HRI tasks"""

    remove_punctuation = staticmethod(remove_punctuation)
    format_transcription = staticmethod(format_transcription)

    def __init__(self, task_manager: Node, task: Task.HRIC, mock_data=False) -> None:
        self.node = task_manager
        self.mock_data = mock_data
        self.start_button_clicked = False
        # Set when the doorbell (DSP node) is heard at the door.
        self.door_event_detected = False
        self.last_door_event = ""
        self.keyword = ""
        # Every keyword since the caller last cleared it; self.keyword only keeps the latest
        self.keywords_heard = set()
        # Keywords that cut the current speech, set by say_interruptible
        self._stop_keywords = ()
        # TimeBudget set by the task manager; None = no deadline, nothing is ever skipped
        self.budget = None
        self.speak_service = self.node.create_client(Speak, SPEAK_SERVICE)
        self.stop_speaking_service = self.node.create_client(Trigger, STOP_SPEAKING_SERVICE)
        self.extract_data_service = self.node.create_client(ExtractInfo, EXTRACT_DATA_SERVICE)
        self.task = task
        self.initial_prompt = ""
        self._setup_confidence_policy()
        self.grammar_service = self.node.create_client(Grammar, GRAMMAR_SERVICE)

        self.is_positive_service = self.node.create_client(IsPositive, IS_POSITIVE_SERVICE)
        self.is_negative_service = self.node.create_client(IsNegative, IS_NEGATIVE_SERVICE)
        self.is_coherent_service = self.node.create_client(IsCoherent, IS_COHERENT_SERVICE)
        self.display_publisher = self.node.create_publisher(String, DISPLAY_IMAGE_TOPIC, 10)
        self.display_capture_publisher = self.node.create_publisher(
            String, DISPLAY_CAPTURE_TOPIC, 10
        )
        self.answers_publisher = self.node.create_publisher(String, ANSWER_PUBLISHER, 10)
        self.questions_publisher = self.node.create_publisher(String, DISPLAY_PUBLISHER, 10)
        self.add_entry_service = self.node.create_client(AddEntry, ADD_ENTRY_SERVICE)
        self.query_entry_service = self.node.create_client(QueryEntry, QUERY_ENTRY_SERVICE)
        self.find_closest_service = self.node.create_client(FindClosest, FIND_CLOSEST_SERVICE)
        self.items = self.get_items_embeddings()
        self.llm_wrapper_service = self.node.create_client(LLMWrapper, LLM_WRAPPER_SERVICE)
        self.keyword_client = self.node.create_subscription(
            String, KEYWORD_TOPIC, self._get_keyword, 10
        )
        self.ei_detection_sub = self.node.create_subscription(
            String, EI_DETECTION_TOPIC, self._get_door_event, 10
        )
        # Arms/disarms the door-event detectors (knock + doorbell). The detectors
        # are brought up at system startup, long before a guest is awaited, so
        # they are subscribed by the time we publish.
        self.door_armed_publisher = self.node.create_publisher(Bool, DOORBELL_ARMED_TOPIC, 10)

        self.current_transcription = ""
        self.last_hotwords = ""
        self._active_goals = []
        self.hear_multi_service = self.node.create_client(
            HearMultiThread, "/integration/multi_stop"
        )

        self.answer_question_service = self.node.create_client(AnswerQuestionLLM, RAG_SERVICE)

        self.command_interpreter_service = self.node.create_client(
            CommandInterpreter, COMMAND_INTERPRETER_SERVICE
        )
        self.audio_state_publisher = self.node.create_publisher(String, "AudioState", 10)
        self.respeaker_light_publisher = self.node.create_publisher(
            String, RESPEAKER_LIGHT_TOPIC, 10
        )
        self.task_status_publisher = self.node.create_publisher(String, TASK_STATUS_TOPIC, 10)
        self.task_step_publisher = self.node.create_publisher(String, TASK_STEP_TOPIC, 10)
        self.display_keyword_publisher = self.node.create_publisher(
            String, DISPLAY_KEYWORD_TOPIC, 10
        )

        self._action_client = ActionClient(self.node, SpeechStream, STT_ACTION_SERVER_NAME)

        self._start_button_sub = self.node.create_subscription(
            Empty,
            START_BUTTON_CLIENT,
            self.start_button_callback,
            10,
            callback_group=rclpy.callback_groups.ReentrantCallbackGroup(),
        )

        all_services = {
            "say": {
                "client": self.speak_service,
                "type": "service",
            },
            "extract_data_service": {
                "client": self.extract_data_service,
                "type": "service",
            },
        }

        gpsr_services = {
            "command_interpreter_service": {
                "client": self.command_interpreter_service,
                "type": "service",
            },
        }

        self.services = {
            Task.HRIC: all_services,
            Task.GPSR: all_services | gpsr_services,
            Task.HELP_ME_CARRY: all_services,
            Task.STORING_GROCERIES: all_services,
            Task.DOING_LAUNDRY: all_services,
            Task.DEMO: all_services,
            Task.RESTAURANT: all_services,
            Task.FINALS: all_services,
            Task.DEBUG: all_services,
        }

        package_share_directory = get_package_share_directory("frida_constants")
        file_path = os.path.join(package_share_directory, "data/positive.json")
        with open(file_path, "r") as file:
            self.positive = json.load(file)["affirmations"]
        file_path = os.path.join(package_share_directory, "data/negative.json")
        with open(file_path, "r") as file:
            self.negation_words = set(json.load(file)["negations"])
        # Phrases like "thats right" never equal a single word, so they are harmless here
        self.affirmation_words = set(self.positive)

        file_path = os.path.join(package_share_directory, "data/objects.json")
        with open(file_path, "r") as file:
            self.objects_data = json.load(file)

        file_path = os.path.join(package_share_directory, "data/names.json")
        with open(file_path, "r") as file:
            self.names = json.load(file)["names"]

        self.names_hotwords = ", ".join(self.names)
        # Set by SubtaskManager; navigation's areas are the source of truth for location hotwords.
        self.nav = None
        self._location_hotwords = ""
        self._location_hotwords_expiry = 0.0  # when to ask nav again; inf once nav answered

        if not self.mock_data:
            self.setup_services()
        Logger.success(self.node, f"hri_tasks initialized with task {self.task}")

    def _setup_confidence_policy(self):
        """Decision log + calibrated model for ask_and_confirm (#1384)."""
        self.task_name = getattr(self.task, "name", str(self.task)).lower()
        self.decision_logger = confidence_policy.DecisionLogger(
            self.task_name, enabled=CONFIDENCE_LOG_ENABLED
        )
        model_path = CONFIDENCE_MODEL_PATH
        if model_path and not os.path.isabs(model_path):
            try:
                model_path = os.path.join(
                    get_package_share_directory("frida_constants"), "data", model_path
                )
            except Exception:
                model_path = ""
        self.confidence_model = confidence_policy.CalibratedModel.load(model_path)
        if self.confidence_policy() != "legacy" and self.confidence_model is None:
            Logger.warn(
                self.node,
                f"Confidence policy '{self.confidence_policy()}' needs a model at {model_path}, using legacy",
            )
        # Ordered STT output of the last hear() call (the word_confidences dict collapses repeated words)
        self.last_stt_words = []
        self.last_stt_confidences = []
        self.last_stt_meta = {}

    def confidence_policy(self) -> str:
        return CONFIDENCE_POLICY.get(self.task_name, CONFIDENCE_POLICY["default"])

    def setup_services(self):
        """Initialize services and actions"""

        if self.task not in self.services:
            Logger.error(self.node, "Task not available")
            return

        for key, service in self.services[self.task].items():
            if service["type"] == "service":
                if not service["client"].wait_for_service(timeout_sec=TIMEOUT):
                    Logger.warn(self.node, f"{key} service not initialized. ({self.task})")
            elif service["type"] == "action":
                if not service["client"].wait_for_server(timeout_sec=TIMEOUT):
                    Logger.warn(self.node, f"{key} action server not initialized. ({self.task})")

    @mockable(return_value=Status.EXECUTION_SUCCESS)
    @service_check("speak_service", Status.SERVICE_CHECK, TIMEOUT)
    def say(
        self, text: str, wait: bool = True, speed: float = 1.15, priority: Priority = Priority.MUST
    ) -> Status:
        """Method to publish directly text to the speech node. Non-MUST messages are dropped
        when the time budget can no longer afford them (~15 chars per second of speech)."""
        if self.budget and not self.budget.allows(priority, len(text) / 15):
            Logger.warn(self.node, f"Out of time, skipping {priority.name} message: {text}")
            return Status.EXECUTION_SUCCESS
        Logger.info(self.node, f"Sending to saying service: {text}")
        self.set_light_state(AudioStates.SAYING)

        request = Speak.Request(text=text, speed=float(speed))
        future = self.speak_service.call_async(request)

        if wait:
            rclpy.spin_until_future_complete(self.node, future)
            return Status.EXECUTION_SUCCESS if future.result().success else Status.EXECUTION_ERROR

        Logger.info(self.node, "Saying service finished executing")
        return Status.EXECUTION_SUCCESS

    @mockable(return_value=(Status.EXECUTION_SUCCESS, ""))
    def say_interruptible(
        self, text: str, keywords: tuple = ("stop",), speed: float = 1.15
    ) -> tuple[Status, str]:
        """Speak until the guest says one of keywords. Returns (status, unsaid): on an
        interruption the status is TARGET_NOT_FOUND and unsaid starts at the sentence that was cut."""
        sentences = split_sentences(text)
        try:
            for i, sentence in enumerate(sentences):
                # The robot's own voice must not cut itself
                own = format_transcription(sentence)
                self._stop_keywords = tuple(k for k in keywords if k not in own)
                self.keywords_heard.difference_update(keywords)
                self.say(sentence, speed=speed)
                if self.keywords_heard.intersection(self._stop_keywords):
                    return Status.TARGET_NOT_FOUND, " ".join(sentences[i:])
        finally:
            self._stop_keywords = ()
            self.set_light_state(AudioStates.IDLE)
        return Status.EXECUTION_SUCCESS, ""

    @mockable(return_value=True)
    @service_check("is_coherent_service", (Status.SERVICE_CHECK, False), TIMEOUT)
    def check_coherence(self, text: str, is_async: bool = False) -> bool | Future:
        """Check if the command is coherent and possible for the robot.

        If is_async is True, returns a Future that resolves to the bool instead of waiting.
        """
        Logger.info(self.node, f"Checking coherence: {text}")
        request = IsCoherent.Request(text=text)
        future = self.is_coherent_service.call_async(request)
        if is_async:
            result = Future()
            future.add_done_callback(
                lambda f: result.set_result(
                    f.result().is_coherent if f.result() is not None else False
                )
            )
            return result
        rclpy.spin_until_future_complete(self.node, future)
        if future.result() is not None:
            return future.result().is_coherent
        return False

    @mockable(return_value=(Status.EXECUTION_SUCCESS, "mocked_extracted_data"))
    @service_check("extract_data_service", (Status.SERVICE_CHECK, ""), TIMEOUT)
    def extract_data(self, query, complete_text, context="", is_async=False) -> str | Future:
        """
        Extracts data from the given query and complete text.

        Args:
            query (str): specifies what to extract from complete_text.
            complete_text (str): The complete text from which data is to be extracted.
            is_async (bool): If True, the method will return a Future object instead of waiting for the result.

        Returns:
            str: The extracted data as a string. If no data is found, an empty string is returned.
        """
        Logger.info(
            self.node,
            f"Sending to extract data service: query={query}, text={complete_text}",
        )

        if is_async:
            future = Future()

            request = ExtractInfo.Request(data=query, full_text=complete_text, context=context)
            extract_data_future = self.extract_data_service.call_async(request)

            def callback(f):
                future.set_result(
                    (
                        Status.EXECUTION_SUCCESS
                        if len(f.result().result) > 0
                        else Status.TARGET_NOT_FOUND,
                        f.result().result,
                    )
                )

            extract_data_future.add_done_callback(callback)
            return future

        request = ExtractInfo.Request(data=query, full_text=complete_text, context=context)
        future = self.extract_data_service.call_async(request)
        rclpy.spin_until_future_complete(self.node, future)

        execution_status = (
            Status.EXECUTION_SUCCESS if len(future.result().result) > 0 else Status.TARGET_NOT_FOUND
        )

        if execution_status == Status.EXECUTION_SUCCESS:
            Logger.info(
                self.node,
                f"extract_data result: {future.result().result}",
            )
        else:
            Logger.warn(self.node, "extract_data: no data found")

        return execution_status, future.result().result

    def execute_command(self, command: str, complement: str, characteristic: str) -> None:
        if command == "speak":
            self.say(complement)
            return Status.EXECUTION_SUCCESS
        elif command == "clarification":
            self.say("Sorry, I don't undestand your command.")
            self.say(complement)
            return Status.EXECUTION_SUCCESS
        else:
            self.say(f"Sorry, I don't know how to {command}")
            return Status.TARGET_NOT_FOUND

    @mockable(return_value=True)
    def hear_multi(self, status: int) -> bool:
        request = HearMultiThread.Request()
        if status == 0:
            request.stop_service = True
            request.start_service = False
        elif status == 1:
            request.stop_service = False
            request.start_service = True
        else:
            request.stop_service = False
            request.start_service = False

        future = self.hear_multi_service.call_async(request)
        Logger.info(
            self.node,
            "Checking if stopped",
        )

        rclpy.spin_until_future_complete(self.node, future)
        if future.result() is None:
            Logger.error(self.node, "Failed receiving status word")
            return False

        return future.result().stopped

    def _get_keyword(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            self.keyword = data.get("keyword", "")
            self.keywords_heard.add(self.keyword)
            if self.keyword in self._stop_keywords:
                self.stop_speaking_service.call_async(Trigger.Request())
        except Exception as e:
            self.node.get_logger().error(f"Error parsing KWS JSON: {e}")
            self.keyword = ""

    @mockable()
    def arm_door_detection(self, armed: bool) -> None:
        """Enable/disable the doorbell detector.

        It only listens while armed, so the doorbell can only fire in the window
        where the robot waits at the door — party speech at any other time cannot
        produce a false door event.
        """
        self.door_armed_publisher.publish(Bool(data=armed))

    def _get_door_event(self, msg: String) -> None:
        """Doorbell (DSP node) heard at the door."""
        try:
            data = json.loads(msg.data)
            self.last_door_event = data.get("keyword", "")
            self.door_event_detected = True
        except Exception as e:
            self.node.get_logger().error(f"Error parsing door event JSON: {e}")

    def location_hotwords(self) -> str:
        """Area and sublocation names from navigation's areas (rooms first, so they survive the STT budget)."""
        if self.nav is None:
            return self._location_hotwords
        now = time.monotonic()
        if now < self._location_hotwords_expiry:
            retry = self._location_hotwords_expiry - now
            Logger.info(
                self.node,
                "Location hotwords cached"
                + ("" if retry == float("inf") else f", asking nav again in {retry:.0f}s"),
            )
            return self._location_hotwords
        status, areas = self.nav.retrieve_areas()
        areas = areas if isinstance(areas, dict) else {}
        places = [
            sub
            for subs in areas.values()
            if isinstance(subs, dict)
            for sub in subs
            if sub not in ("safe_place", "polygon", "description")
        ]
        self._location_hotwords = ", ".join(
            dict.fromkeys(n.replace("_", " ") for n in [*areas, *places])
        )
        # Nav down costs ~2 s of silence before the question, so keep the areas.json fallback
        # for a while instead of waiting again on every location question.
        self._location_hotwords_expiry = (
            float("inf")
            if status == Status.EXECUTION_SUCCESS
            else time.monotonic() + LOCATION_HOTWORDS_RETRY
        )
        source = "nav" if status == Status.EXECUTION_SUCCESS else "areas.json fallback"
        Logger.info(self.node, f"Location hotwords from {source} in {time.monotonic() - now:.1f}s")
        return self._location_hotwords

    @mockable(return_value=(Status.EXECUTION_SUCCESS, "mocked speech", {}))
    @service_check("_action_client", (Status.SERVICE_CHECK, "", []), TIMEOUT)
    def hear(
        self,
        hotwords="",
        silence_time=1.0,
        start_silence_time=4.0,
        max_audio_length=13.0,
        initial_prompt="",
    ) -> str:
        Logger.info(
            self.node,
            "Hearing from the user...",
        )

        accepted_future = self.hear_streaming(
            initial_prompt=initial_prompt or self.initial_prompt,
            hotwords=hotwords,
            silence_time=silence_time,
            start_silence_time=start_silence_time,
            timeout=max_audio_length,
        )

        rclpy.spin_until_future_complete(
            self.node, accepted_future, timeout_sec=max_audio_length + 1
        )

        goal_future = accepted_future.result().get_result_async()

        # Add an extra second to ensure the action server has enough time to process the request
        rclpy.spin_until_future_complete(
            self.node, goal_future, timeout_sec=start_silence_time + max_audio_length + 1
        )
        self.cancel_hear_action()

        result = goal_future.result().result
        # On silence or too-short audio the transcription can come back as the hotwords themselves.
        transcription = result.transcription.strip()
        heard_text = "" if is_hotword_echo(transcription, self.last_hotwords) else transcription
        execution_status = (
            Status.EXECUTION_SUCCESS if len(heard_text) > 0 else Status.TARGET_NOT_FOUND
        )

        word_confidences = (
            {w.strip(".,!?;:\"'()-"): c for w, c in zip(result.words, result.confidences)}
            if result.words
            else {}
        )
        self.last_stt_words = list(result.words) if heard_text else []
        self.last_stt_confidences = list(result.confidences) if heard_text else []
        self.last_stt_meta = {
            key: getattr(result, key)
            for key in ("avg_logprob", "no_speech_prob")
            if not math.isnan(getattr(result, key, math.nan))
        }

        if execution_status == Status.EXECUTION_SUCCESS:
            Logger.info(
                self.node,
                f"hearing result: {heard_text}",
            )
            if word_confidences:
                Logger.info(
                    self.node,
                    "word confidences: "
                    + ", ".join(f"{w}({c:.2f})" for w, c in word_confidences.items()),
                )
        else:
            Logger.warn(self.node, "hearing result: no text heard")

        return execution_status, heard_text, word_confidences

    @mockable(return_value=lambda self: Future())
    def hear_streaming(
        self,
        timeout: float = 13.0,
        hotwords: str = "",
        initial_prompt: str = "",
        silence_time: float = 2.0,
        start_silence_time: float = 4.0,
        play_chime: bool = True,
    ):
        """Method to hear streaming audio from the user.

        Note: the caller must also call `self.cancel_hear_action()` or `self.set_light_state(AudioStates.IDLE)` to update respeaker light state.

        Args:
            timeout (float): The maximum time to stop the transcription.
            hotwords (str): Hotwords passed to faster-whisper to improve transcription accuracy.
            initial_prompt (str): Initial prompt to improve the transcription accuracy. It could be used to prime the model with the context of the question or the expected answer.
            silence_time (float): The time to wait after the last interpreted word to stop the transcription. i.e. if no words are heard for this time, the transcription will stop.
            start_silence_time (float): The minimum duration of the transcription before hearing any words. Useful to handle initial silence in audio.
            play_chime (bool): If True (default), play the listening chime when starting to listen. Set to False to listen silently (e.g. when polling for the "stop" keyword while following a person).
        """
        # Cancel other actions if they are running
        self.cancel_hear_action()
        self.set_light_state(AudioStates.LISTEN, play_chime=play_chime)

        self.current_transcription = ""

        goal_msg = SpeechStream.Goal()
        goal_msg.timeout = float(timeout)
        goal_msg.hotwords = hotwords
        goal_msg.initial_prompt = initial_prompt
        self.last_hotwords = hotwords or DEFAULT_HOTWORDS
        goal_msg.silence_time = float(silence_time)
        goal_msg.start_silence_time = float(start_silence_time)

        Logger.info(
            self.node,
            f"Sending goal with timeout={timeout}, silence_time={silence_time}",
        )

        future = self._action_client.send_goal_async(
            goal_msg,
            feedback_callback=self.feedback_callback,
        )

        def goal_response_callback(goal_future):
            goal_handle = goal_future.result()
            Logger.info(self.node, f"Goal response received. Accepted: {goal_handle.accepted}")
            if goal_handle.accepted:
                self._active_goals.append(goal_handle)
                # Add a callback to remove the goal when it's done
                result_future = goal_handle.get_result_async()
                result_future.add_done_callback(
                    lambda _: (
                        self._active_goals.remove(goal_handle)
                        if goal_handle in self._active_goals
                        else None
                    )
                )

        future.add_done_callback(goal_response_callback)

        return future

    def feedback_callback(self, feedback_msg):
        self.current_transcription = feedback_msg.feedback.current_transcription
        self.node.get_logger().info("Received feedback: {0}".format(self.current_transcription))

    @mockable()
    def set_light_state(self, state: AudioStates, play_chime: bool = True):
        """
        Method to set the light state of the respeaker.
        Args:
            state: The state of the light.
            play_chime: If True (default), publishing the LISTEN state triggers the
                listening chime in the audio_feedback node. Set to False to update the
                respeaker light to "listen" without playing the chime (e.g. when polling
                for a keyword like "stop" repeatedly).
        """
        self.respeaker_light_publisher.publish(String(data=AudioStates.respeaker_light(state)))
        if state == AudioStates.LISTEN and not play_chime:
            self.audio_state_publisher.publish(String(data="listening_silent"))
        else:
            self.audio_state_publisher.publish(String(data=state.value))

    @mockable(return_value=(Status.EXECUTION_SUCCESS, "yes"))
    def confirm(
        self,
        question: str,
        use_keyword: bool = True,
        retries: int = 3,
        wait_between_retries: float = 10,
        query: str = "",
        context: str = "",
        target: str = "",
        hotwords: str = "",
    ):
        """
        Method to confirm a specific question. Could be used for deus ex machina, to confirm a specific action.

        Args:
            question: the inquiry to confirm
            use_keyword: if True, the robot will only react if 'yes' or 'no' is mentioned. Otherwise, it will hear any type of answer and interpret it with an llm.
            retries: the amount of times to try before returning false
            wait_between_retries: the amount of time to wait between retries
            query: if set, the user may correct the value being confirmed (e.g. "No, I said Andres"); the correction is extracted with this query. "yes" is still caught by the keyword filter while listening; a "no" waits for the rest of the reply to look for a correction.
            context: context for the correction extraction
            target: the value being confirmed, used to tell a correction apart from a repetition
            hotwords: hotwords for the STT when listening for a correction
        Returns:
            Status: the status of the execution
            str: "yes" (user confirms), "no" (user doesn't confirm), "" (no response interpreted),
                or the corrected value (only when query is set).
        """
        Logger.info(
            self.node,
            "Asking for confirmation: " + question,
        )
        current_attempt = 0
        while current_attempt < retries:
            current_attempt += 1

            self.say(question)

            if query:
                self.keyword = ""
                accepted_future = self.hear_streaming(
                    timeout=wait_between_retries, hotwords=hotwords, silence_time=1.0
                )
                rclpy.spin_until_future_complete(
                    self.node, accepted_future, timeout_sec=wait_between_retries + 1
                )
                goal_future = accepted_future.result().get_result_async()

                heard_no = False
                # Deadline in case the STT server dies mid-listen and never resolves the goal
                deadline = time.monotonic() + wait_between_retries + 1
                while not goal_future.done() and time.monotonic() < deadline:
                    words = format_transcription(self.current_transcription)
                    if self.negation_words.intersection(words) or self.keyword == "no":
                        # Keep listening: "No, I said Andres" carries the correction after the "no"
                        heard_no = True
                    # A partial "yes" can be Whisper hallucinating on noise ("Oh, okay."):
                    # only the keyword spotter ends early, a text yes waits for the final.
                    elif not heard_no and self.keyword == "yes":
                        self.cancel_hear_action()
                        return Status.EXECUTION_SUCCESS, "yes"
                    rclpy.spin_once(self.node, timeout_sec=0.1)
                self.cancel_hear_action()

                text = (
                    goal_future.result().result.transcription.strip() if goal_future.done() else ""
                )
                if is_hotword_echo(text, self.last_hotwords):
                    text = ""
                keyword = "no" if heard_no else self.keyword
                answer = self._interpret_confirmation(
                    text, target, query, context, hotwords, keyword=keyword
                )
                if answer:
                    return Status.EXECUTION_SUCCESS, answer
            elif use_keyword:
                # self.say("Please confirm by saying yes or no")

                s, keyword = self.interpret_keyword(["yes", "no"], timeout=wait_between_retries)
                if s == Status.EXECUTION_SUCCESS:
                    return Status.EXECUTION_SUCCESS, keyword
            else:
                accepted_future = self.hear_streaming(timeout=wait_between_retries)

                rclpy.spin_until_future_complete(
                    self.node, accepted_future, timeout_sec=wait_between_retries + 1
                )
                goal_future = accepted_future.result().get_result_async()

                deadline = time.monotonic() + wait_between_retries + 1
                while not goal_future.done() and time.monotonic() < deadline:
                    words = format_transcription(self.current_transcription)
                    # Negations first, so "not sure" is a no
                    if self.negation_words.intersection(words):
                        self.cancel_hear_action()
                        return Status.EXECUTION_SUCCESS, "no"
                    # Yes only from the final transcription below, not from a partial one
                    rclpy.spin_once(self.node, timeout_sec=0.1)

                self.cancel_hear_action()

                # If the transcription is equal to the last hotwords, consider that no text was heard: when the audio is too short or only silence, the transcription can be equal to the hotwords.
                if (
                    goal_future.done()
                    and len(goal_future.result().result.transcription.strip()) > 0
                    and not is_hotword_echo(
                        goal_future.result().result.transcription, self.last_hotwords
                    )
                ):
                    words = format_transcription(self.current_transcription)
                    if not self.negation_words.intersection(words) and (
                        contains_any(words, self.positive)
                        or self.is_positive(self.current_transcription)[1]
                    ):
                        return Status.EXECUTION_SUCCESS, "yes"

                    return Status.EXECUTION_SUCCESS, "no"

        Logger.info(
            self.node,
            "Confirmation timed out for: " + question,
        )
        return Status.TIMEOUT, ""

    def _interpret_confirmation(
        self,
        text: str,
        target: str,
        query: str,
        context: str = "",
        hotwords: str = "",
        keyword: str = "",
    ) -> str:
        """Classify a reply to "Did you say <target>?".

        The yes/no keyword decides first; the query only turns a "no" (or a reply with no
        keyword) into a correction when it extracts a value different from the target.

        Args:
            keyword: "yes"/"no" from the keyword spotter while listening, "" if none was heard.
        Returns:
            str: "yes", "no", "" (nothing heard or unclear, ask again) or the corrected value.
        """
        text = (text or "").strip()
        if is_hotword_echo(text, hotwords):
            text = ""
        words = format_transcription(text) if text else []

        # The transcription's keyword wins over the keyword spotter, like interpret_keyword
        if self.negation_words.intersection(words):
            keyword = "no"
        elif self.affirmation_words.intersection(words):
            keyword = "yes"

        if keyword == "yes":
            return "yes"
        if not words or self.negation_words.issuperset(words):
            return keyword

        corrected = match_hotwords(text, hotwords, exclude=target)
        if corrected:
            return corrected

        s, value = self.extract_data(query, text, context)
        value = value.strip() if s == Status.EXECUTION_SUCCESS else ""
        yes_no = self.negation_words | self.affirmation_words
        value = " ".join(w for w in value.split() if remove_punctuation(w) not in yes_no)
        if value and remove_punctuation(value) != remove_punctuation(target):
            target_words = set(format_transcription(target))
            corrected = " ".join(
                w for w in value.split() if remove_punctuation(w) not in target_words
            )
            return corrected or value
        if keyword == "no":
            return "no"
        if value:
            return "yes"

        return ""

    def _match_answer(
        self, target_info: str, options: list[str] | None = None, remap: dict | None = None
    ):
        """Map an answer to the closest option and apply the remap.

        Returns:
            str: the matched (and remapped) answer
            bool: whether an option was found (True when no options are given)
            float: similarity to the matched option
            bool: whether the match was exact
        """
        target_found = options is None
        similarity = 1
        found_exact = False
        if options is not None:
            normalized_target_info = remove_punctuation(target_info)
            for option in options:
                normalized_option = remove_punctuation(option)
                if (
                    normalized_option == normalized_target_info
                    or normalized_option in normalized_target_info
                ):
                    target_info = option
                    found_exact = True
                    target_found = True
                    break

            if not found_exact:
                s, similarity_list = self.find_closest(options, target_info)
                if s == Status.EXECUTION_SUCCESS:
                    target_found = True
                    target_info = similarity_list.results[0]
                    similarity = similarity_list.similarities[0]

        if remap is not None:
            normalized_target_info = remove_punctuation(target_info)
            for remap_key, remap_value in remap.items():
                if remove_punctuation(remap_key) == normalized_target_info:
                    target_info = remap_value
                    break

        return target_info, target_found, similarity, found_exact

    def _log_decision(
        self,
        question,
        query,
        transcription,
        extracted_value,
        features,
        decision,
        p_correct,
        attempt_idx,
        options,
        confirm_answer=None,
        corrected_to=None,
    ):
        """One record of the ask_and_confirm decision log (#1384), see confidence_policy.DecisionLogger."""
        self.decision_logger.log(
            {
                "task": self.task_name,
                "policy": self.confidence_policy(),
                "question": question,
                "query": query,
                "transcription": transcription,
                "extracted_value": extracted_value,
                "words": list(self.last_stt_words),
                "confidences": [float(c) for c in self.last_stt_confidences],
                "stt_meta": self.last_stt_meta,
                "options": options,
                "features": features,
                "decision": decision,
                "p_correct": p_correct,
                "confirm_answer": confirm_answer,
                "corrected_to": corrected_to,
                "attempt_idx": attempt_idx,
            }
        )

    @mockable(return_value=(Status.EXECUTION_SUCCESS, "mocked_answer"))
    def ask_and_confirm(
        self,
        question: str,
        query: str,
        context: str = "",
        confirm_question: Union[str, callable] = confirm_query,
        use_keyword: bool = True,
        hotwords="",
        retries: int = 3,
        min_wait_between_retries: float = 5,
        skip_extract_data: bool = False,
        skip_confirmation: bool = False,
        always_confirm: bool = False,
        options: list[str] = None,
        remap: dict = None,
        initial_prompt: str = "",
        silence_time: float = 1.0,
        max_audio_length: float = 13.0,
        priority: Priority = Priority.MUST,
        on_answer: Optional[Callable[[str], None]] = None,
    ):
        """
        Method to confirm a specific question. It includes auto-retry.

        Args:
            question: the inquiry to ask
            query: the data to extract from the interpreted text
            context: the context of the question. It could be used to help the extraction.
            confirm_question: a string or a callable function that returns a string used confirm the answer
            use_keyword: if True, the robot will only react if 'yes' or 'no' is the confirmations. Otherwise, it will hear any type of answer and interpret it with an llm.
            retries: the amount of times to try before returning false
            min_wait_between_retries: the minimum amount of time to wait between retries
            initial_prompt: prompt sent to the STT model to prime transcription accuracy with expected context
            silence_time: the time to wait for silence before considering the speech complete
            max_audio_length: the maximum length of seconds to listen to the user
            priority: with a time budget, non-MUST dialogs stop retrying (and skip the
                confirmation when behind schedule) to save time for more important steps
            on_answer: called with each answer right before it is confirmed (and again after a
                correction), so work that depends on it can start while the robot asks for
                confirmation
        Returns:
            Status: the status of the execution
            str: answer to the question
        """
        places = ""  # set when the answer must be one of navigation's places
        if not hotwords and query == "location":
            hotwords = places = self.location_hotwords()
            # Whisper can echo a single injected place on silence with high confidence
            always_confirm = always_confirm or bool(hotwords)
        current_attempt = 0
        attempt_cost = 0.0  # duration of the last attempt, the estimate for the next one
        start_time = self.node.get_clock().now()
        repeats = 0
        repeat_requested = False
        while current_attempt < retries:
            if current_attempt:
                attempt_cost = (self.node.get_clock().now() - start_time).nanoseconds / 1e9
            # the first ask is the step itself, retries are extra work (a repeat was already checked)
            if (
                self.budget
                and not repeat_requested
                and not self.budget.allows(priority, attempt_cost, extra=current_attempt > 0)
            ):
                Logger.warn(self.node, f"Out of time, skipping {priority.name} dialog: {question}")
                break
            if self.budget and priority != Priority.MUST and self.budget.behind():
                skip_confirmation = True
            current_attempt += 1

            start_time = self.node.get_clock().now()

            # After "could you repeat?" listen again without asking the question again
            if not repeat_requested:
                self.say(question)
            repeat_requested = False
            self.last_stt_words, self.last_stt_confidences, self.last_stt_meta = [], [], {}
            hear_status, interpreted_text, word_confidences = self.hear(
                hotwords=hotwords,
                initial_prompt=initial_prompt,
                silence_time=silence_time,
                max_audio_length=max_audio_length,
            )

            if hear_status == Status.EXECUTION_SUCCESS:
                target_info = interpreted_text
                target_found = options is None
                similarity = 1
                found_exact = False
                decision = confidence_policy.CONFIRM
                p_correct = None
                features = {}
                try:
                    # If no options provided, directly extract the data without looking for matches
                    if not skip_extract_data and not options:
                        # A single hotword said without negation ("I don't like coke") is the answer, no LLM needed
                        negated = (self.negation_words | {"dont", "never"}).intersection(
                            format_transcription(interpreted_text)
                        )
                        matched = "" if negated else match_hotwords(interpreted_text, hotwords)
                        if matched:
                            s, target_info = Status.EXECUTION_SUCCESS, matched
                        else:
                            s, target_info = self.extract_data(query, interpreted_text, context)
                        yes_no = self.negation_words | self.affirmation_words
                        target_info = " ".join(
                            w for w in target_info.split() if remove_punctuation(w) not in yes_no
                        )
                        if places:
                            # Only a known place is a destination: "The Kitt." must not become "Kitt"
                            target_info = match_hotwords(target_info, places)
                        if s != Status.EXECUTION_SUCCESS or not target_info:
                            self._log_decision(
                                question,
                                query,
                                interpreted_text,
                                "",
                                {},
                                "extract_failed",
                                None,
                                current_attempt,
                                options,
                            )
                            self.say("Sorry, I couldn't understand.")
                            continue
                        target_found = True

                    # If extracted data options provided look for exact or closest match
                    target_info, target_found, similarity, found_exact = self._match_answer(
                        target_info, options
                    )

                    # Accept / repeat / confirm depending on the similarity to an option and on transcription confidence
                    features = confidence_policy.compute_features(
                        target_info,
                        interpreted_text,
                        self.last_stt_words or list(word_confidences.keys()),
                        self.last_stt_confidences or list(word_confidences.values()),
                        similarity=similarity,
                        exact_match=found_exact,
                        options_used=options is not None,
                        stt_meta=self.last_stt_meta,
                    )
                    decision, p_correct = confidence_policy.decide(
                        features,
                        self.confidence_policy(),
                        CONFIDENCE_THRESHOLDS.get(self.task_name, CONFIDENCE_THRESHOLDS["default"]),
                        self.confidence_model,
                        SKIP_CONFIRMATION_SIMILARITY_THRESHOLD,
                        SKIP_CONFIRMATION_CONFIDENCE_THRESHOLD,
                    )

                    # Remap the target_info if a remap dictionary is provided
                    target_info = self._match_answer(target_info, remap=remap)[0]

                except Exception as e:
                    print("Failed matching result:", e)

                if always_confirm:
                    decision = confidence_policy.CONFIRM
                elif skip_confirmation:
                    decision = confidence_policy.ACCEPT

                if decision == confidence_policy.ACCEPT:
                    self._log_decision(
                        question,
                        query,
                        interpreted_text,
                        target_info,
                        features,
                        decision,
                        p_correct,
                        current_attempt,
                        options,
                    )
                    return Status.EXECUTION_SUCCESS, target_info

                # Free "please repeat" (not a non-essential question), only if there is another attempt left
                attempt_cost = (self.node.get_clock().now() - start_time).nanoseconds / 1e9
                can_repeat = (
                    repeats < CONFIDENCE_MAX_REPEATS
                    and current_attempt < retries
                    and (not self.budget or self.budget.allows(priority, attempt_cost, extra=True))
                )
                if decision == confidence_policy.REPEAT and can_repeat:
                    self._log_decision(
                        question,
                        query,
                        interpreted_text,
                        target_info,
                        features,
                        decision,
                        p_correct,
                        current_attempt,
                        options,
                    )
                    self.say(ASK_TO_REPEAT_TEXT)
                    repeats += 1
                    repeat_requested = True
                    continue

                if on_answer is not None and target_info and target_found:
                    on_answer(target_info)

                # Determine the confirmation question
                if callable(confirm_question):
                    confirmation_text = confirm_question(interpreted_text, target_info)
                else:
                    confirmation_text = confirm_question

                # Ask for confirmation, letting the user correct the value without repeating the question
                extracted_value, confirm_answer, corrected_to = target_info, None, None
                confirmed = False
                for _ in range(retries):
                    if target_info == "" or not target_found:
                        break
                    s, confirmation = self.confirm(
                        confirmation_text,
                        use_keyword,
                        3,
                        query="" if skip_extract_data else query,
                        context=context,
                        target=target_info,
                        hotwords=hotwords,
                    )
                    if confirm_answer is None:
                        # A correction means the extracted value was wrong
                        confirm_answer = confirmation if confirmation in ("yes", "no", "") else "no"
                    if s == Status.EXECUTION_SUCCESS and confirmation == "yes":
                        confirmed = True
                        break
                    if s != Status.EXECUTION_SUCCESS or confirmation in ("no", ""):
                        break
                    Logger.info(self.node, f"User corrected the answer to: {confirmation}")
                    try:
                        target_info, target_found, _, _ = self._match_answer(
                            confirmation, options, remap
                        )
                        if places:
                            target_info = match_hotwords(target_info, places)
                    except Exception as e:
                        print("Failed matching result:", e)
                        break
                    corrected_to = target_info
                    if on_answer is not None and target_info and target_found:
                        on_answer(target_info)
                    if callable(confirm_question):
                        confirmation_text = confirm_question(confirmation, target_info)
                self._log_decision(
                    question,
                    query,
                    interpreted_text,
                    extracted_value,
                    features,
                    confidence_policy.CONFIRM,
                    p_correct,
                    current_attempt,
                    options,
                    confirm_answer,
                    corrected_to,
                )
                if confirmed:
                    return Status.EXECUTION_SUCCESS, target_info
            else:
                self._log_decision(
                    question,
                    query,
                    interpreted_text,
                    "",
                    {},
                    "not_heard",
                    None,
                    current_attempt,
                    options,
                )

            # Wait for the minimum time between retries
            while (
                (self.node.get_clock().now() - start_time).nanoseconds / 1e9
            ) < min_wait_between_retries:
                rclpy.spin_once(self.node, timeout_sec=0.1)

        Logger.warn(
            self.node,
            "Ask and confirm timed out for question: " + question,
        )
        return Status.TIMEOUT, None

    @mockable(
        _mock_callback=lambda self, keywords, *args, **kwargs: (
            Status.EXECUTION_SUCCESS,
            keywords[0],
        )
    )
    def interpret_keyword(
        self, keywords: list[str], timeout: float, play_chime: bool = True
    ) -> str:
        self.cancel_hear_action()

        self.hear_streaming(timeout=timeout, silence_time=timeout, play_chime=play_chime)

        start_time = self.node.get_clock().now()
        self.keyword = ""

        Logger.info(
            self.node,
            f"Listening for keywords: {str(keywords)}",
        )

        while (
            self.keyword not in keywords
            and not contains_any(format_transcription(self.current_transcription), keywords)
            and ((self.node.get_clock().now() - start_time).nanoseconds / 1e9) < timeout
        ):
            rclpy.spin_once(self.node, timeout_sec=0.1)

        keyword_listened = contains_any(format_transcription(self.current_transcription), keywords)

        if keyword_listened in keywords:
            self.display_keyword_publisher.publish(
                String(data=json.dumps({"keyword": keyword_listened, "source": "stt"}))
            )
        else:
            keyword_listened = self.keyword

        execution_status = (
            Status.EXECUTION_SUCCESS if keyword_listened in keywords else Status.TARGET_NOT_FOUND
        )

        if execution_status == Status.EXECUTION_SUCCESS:
            Logger.info(
                self.node,
                f"Keyword recognized: {keyword_listened}",
            )
        else:
            Logger.warn(
                self.node,
                "interpret_keyword: no keyword recognized",
            )

        self.cancel_hear_action()
        return execution_status, keyword_listened

    @mockable(_mock_callback=lambda self, text: (Status.EXECUTION_SUCCESS, text))
    @service_check("grammar_service", (Status.SERVICE_CHECK, ""), TIMEOUT)
    def refactor_text(self, text: str) -> str:
        request = Grammar.Request(text=text)
        future = self.grammar_service.call_async(request)
        rclpy.spin_until_future_complete(self.node, future)
        return Status.EXECUTION_SUCCESS, future.result().corrected_text

    @mockable(return_value=(Status.EXECUTION_SUCCESS, []))
    def command_interpreter(
        self, text: str, is_async=False
    ) -> List[InterpreterAvailableCommands] | Future:
        """
        Interprets a command and returns a list of actions to be executed.

        Args:
            text (str): The command text to interpret.
            is_async (bool): Whether to run the interpretation asynchronously.
        Returns:
            Status: The status of the execution.
            List[InterpreterAvailableCommands]: The list of interpreted commands.

        If is_async is True, returns a Future object that can be used to get the result later.
        """
        Logger.info(
            self.node,
            "Received command for interpretation: " + text,
        )

        if is_async:
            self.set_light_state(AudioStates.THINKING)
            future = Future()

            request = CommandInterpreter.Request(text=text)
            command_interpreter_future = self.command_interpreter_service.call_async(request)

            def callback(f):
                # A raise here would leave `future` pending forever
                try:
                    parsed = b.parse.GenerateCommandList(f.result().unparsed_response)
                except Exception as e:
                    Logger.warn(self.node, f"command_interpreter async failed: {e}")
                    future.set_result((Status.EXECUTION_ERROR, []))
                    return

                future.set_result(
                    (
                        Status.EXECUTION_SUCCESS
                        if isinstance(parsed, CommandListLLM)
                        else Status.EXECUTION_ERROR,
                        parsed.commands if isinstance(parsed, CommandListLLM) else [],
                    )
                )

            command_interpreter_future.add_done_callback(callback)
            self.node.get_logger().info("Command interpreter service called asynchronously")

            return future

        # Legacy synchronous call
        self.set_light_state(AudioStates.THINKING)
        command_list = b.GenerateCommandList(request=text)

        Logger.info(
            self.node,
            "command_interpreter result: " + str(command_list.commands),
        )

        return Status.EXECUTION_SUCCESS, command_list.commands

    def parse_plan_to_text(self, commands: list) -> str:
        """
        Converts a list of interpreted commands into a human-readable plan description.

        Args:
            commands: list of command objects (GoTo, PickObject, etc.)

        Returns:
            str: A human-readable sentence describing the plan.
        """
        steps = []
        for cmd in commands:
            action = getattr(cmd, "action", None)
            if action == "go_to":
                location = getattr(cmd, "location_to_go", "somewhere")
                if location == "start_location":
                    steps.append("return to the start location")
                else:
                    steps.append(f"go to the {location}")
            elif action == "pick_object":
                obj = getattr(cmd, "object_to_pick", "object")
                steps.append(f"pick the {obj}")
            elif action == "find_person_by_name":
                name = getattr(cmd, "name", "person")
                steps.append(f"find {name}")
            elif action == "find_person":
                attr = getattr(cmd, "attribute_value", "")
                if attr:
                    steps.append(f"find a person who is {attr}")
                else:
                    steps.append("find a person")
            elif action == "count":
                target = getattr(cmd, "target_to_count", "objects")
                steps.append(f"count the {target}")
            elif action == "get_person_info":
                info = getattr(cmd, "info_type", "information")
                steps.append(f"get the {info} of the person")
            elif action == "get_visual_info":
                measure = getattr(cmd, "measure", "")
                category = getattr(cmd, "object_category", "object")
                steps.append(f"find the {measure} {category}".strip())
            elif action == "answer_question":
                steps.append("answer a question from the person")
            elif action == "follow_person_until":
                destination = getattr(cmd, "destination", "cancelled")
                if destination in ("", "cancelled", "canceled"):
                    steps.append("follow the person until told to stop")
                else:
                    steps.append(f"follow the person to {destination}")
            elif action == "guide_person_to":
                destination = getattr(cmd, "destination_room", "destination")
                steps.append(f"guide the person to {destination}")
            elif action == "give_object":
                steps.append("give the object to the person")
            elif action == "place_object":
                steps.append("place the object")
            elif action == "say_with_context":
                instruction = getattr(cmd, "user_instruction", "")
                steps.append(f"say: {instruction}")
            else:
                steps.append(action.replace("_", " ") if action else "unknown action")

        if not steps:
            return "I have no steps to execute."

        if len(steps) == 1:
            return f"My plan is to {steps[0]}."

        plan = ", then ".join(steps[:-1]) + f", and finally {steps[-1]}"
        return f"My plan is to {plan}."

    @mockable(return_value=(Status.EXECUTION_SUCCESS, True))
    @service_check("is_positive_service", (Status.SERVICE_CHECK, False), TIMEOUT)
    def is_positive(self, text, async_call=False):
        Logger.info(self.node, f"Checking if text is positive: {text}")
        request = IsPositive.Request(text=text)
        future = self.is_positive_service.call_async(request)
        if async_call:
            return future
        rclpy.spin_until_future_complete(self.node, future)
        Logger.info(self.node, f"is_positive result ({text}): {future.result().is_positive}")
        return Status.EXECUTION_SUCCESS, future.result().is_positive

    @mockable(return_value=(Status.EXECUTION_SUCCESS, False))
    @service_check("is_negative_service", (Status.SERVICE_CHECK, False), TIMEOUT)
    def is_negative(self, text, async_call=False):
        Logger.info(self.node, f"Checking if text is negative: {text}")
        request = IsNegative.Request(text=text)
        future = self.is_negative_service.call_async(request)
        if async_call:
            return future
        rclpy.spin_until_future_complete(self.node, future)
        Logger.info(self.node, f"is_negative result ({text}): {future.result().is_negative}")
        return Status.EXECUTION_SUCCESS, future.result().is_negative

    @mockable()
    def cancel_hear_action(self):
        # Cancel all goals sent by this action client
        self.set_light_state(AudioStates.IDLE)

        cancel_future = []
        for goal_handle in self._active_goals:
            future = goal_handle.cancel_goal_async()
            cancel_future.append(future)

        if len(cancel_future) == 0:
            Logger.warn(self.node, "No active goals to cancel")
            return
        else:
            Logger.info(self.node, f"Cancelling {len(cancel_future)} active goals")

        for f in cancel_future:
            rclpy.spin_until_future_complete(self.node, f, timeout_sec=1)

    @mockable(return_value=(Status.EXECUTION_SUCCESS, "mocked_answer", 1.0))
    @service_check("answer_question_service", (Status.SERVICE_CHECK, "", 0.5), TIMEOUT)
    def answer_question(
        self,
        question: str,
        top_k: int = 3,
        threshold: float = 0.1,
        collections: list = [
            "frida_knowledge",
            "roborregos_knowledge",
            "tec_knowledge",
        ],
    ) -> tuple[Status, str, float]:
        """
        Method to answer a question using the RAG service.

        Args:
            question: The question to answer
            top_k: Number of top results to consider (default: use service default)
            threshold: Similarity threshold for including context (default: use service default)
            collections: List of collections to search in (default: use service default)

        Returns:
            Status: The status of the execution
            str: The answer to the question
            float: Confidence score of the answer
        """
        Logger.info(self.node, f"Sending question to RAG service: {question}")

        request = AnswerQuestionLLM.Request(
            question=question,
            topk=top_k if top_k is not None else 0,
            threshold=threshold if threshold is not None else 0.0,
            knowledge_type=collections if collections is not None else [],
        )

        future = self.answer_question_service.call_async(request)
        rclpy.spin_until_future_complete(self.node, future)

        result = future.result()
        if result.success:
            Logger.info(self.node, f"RAG answer received with score: {result.score}")
            return Status.EXECUTION_SUCCESS, result.response, result.score
        else:
            Logger.warn(self.node, f"RAG service failed: {result.response}")
            return Status.EXECUTION_ERROR, result.response, result.score

    # Restaurant
    def take_order(
        self,
        retries: int = 3,
    ) -> tuple[Status, list[str]]:
        """Ask the customer for their order and return the matched menu items.
        Flow per attempt:
        1. Ask for the first item and confirm it.
        2. Ask for the second item and confirm it.
        Returns:
            (Status.EXECUTION_SUCCESS, list[str]) on success, or
            (Status.TIMEOUT, []) if the customer never confirms.
        """

        items = list(self.items)
        context = f"Extract one of these items: {items}"

        s_first, first_item = self.ask_and_confirm(
            question="What would you like to order first?",
            query="LLM_ordered_items",
            context=context,
            use_keyword=False,
            options=items,
            retries=retries,
        )

        if s_first != Status.EXECUTION_SUCCESS or not first_item:
            Logger.warn(self.node, "take_order: max retries reached, giving up")
            return Status.TIMEOUT, []

        s_second, second_item = self.ask_and_confirm(
            question="And what would you like as your second item?",
            query="LLM_ordered_items",
            context=context,
            use_keyword=False,
            options=items,
            retries=retries,
        )

        if s_second != Status.EXECUTION_SUCCESS or not second_item:
            # Keep the confirmed first item: delivering one object still scores.
            Logger.warn(self.node, "take_order: second item failed, keeping partial order")
            self.say(f"I will bring you the {first_item}.")
            return Status.EXECUTION_SUCCESS, [first_item]

        raw_items = [first_item, second_item]
        Logger.success(self.node, f"take_order confirmed: {raw_items}")
        return Status.EXECUTION_SUCCESS, raw_items

    # Embeddings services — delegate to HRI postgres_service node via ROS

    @mockable(return_value=True)
    def _call_add_entry(self, collection: str, documents: list, metadata: dict = None) -> bool:
        """Fire-and-forget AddEntry service call."""
        req = AddEntry.Request()
        req.document = documents
        req.collection = collection
        req.metadata = json.dumps(metadata) if metadata else ""
        self.add_entry_service.call_async(req)
        return True

    @mockable(return_value=[])
    def _call_query_entry(
        self, collection: str, query_texts: list, top_k: int, metadata: dict = None
    ) -> list[str]:
        """Synchronous QueryEntry service call. Returns list of JSON strings."""
        if not self.query_entry_service.service_is_ready():
            self.node.get_logger().warn(f"QueryEntry service not ready (collection={collection})")
            return []
        req = QueryEntry.Request()
        req.query = query_texts
        req.collection = collection
        req.topk = top_k
        req.metadata = json.dumps(metadata) if metadata else ""
        future = self.query_entry_service.call_async(req)
        rclpy.spin_until_future_complete(self.node, future)
        result = future.result()
        if not result or not result.success:
            return []
        return list(result.results)

    def add_command_history(self, command: InterpreterAvailableCommands, result, status):
        self._call_add_entry(
            collection="command_history",
            documents=[str(command)],
            metadata={
                "action": str(command.action),
                "result": result,
                "status": str(status),
                "context": type(command).__name__,
            },
        )
        return Status.EXECUTION_SUCCESS

    def add_item(self, document: list, metadata: dict) -> list[str]:
        for doc in document:
            self._call_add_entry(
                collection="items",
                documents=[doc],
                metadata={"context": metadata.get("context", "") if metadata else ""},
            )
        return list(document)

    def add_location(self, document: list, metadata: dict) -> list[str]:
        for doc in document:
            self._call_add_entry(
                collection="locations",
                documents=[doc],
                metadata={"context": metadata.get("context", "") if metadata else ""},
            )
        return list(document)

    def query_location(
        self, query: str, top_k: int = 1, use_context: bool = False
    ) -> list[Location]:
        raw = self._call_query_entry(
            collection="locations",
            query_texts=[query],
            top_k=top_k,
            metadata={"use_context": use_context},
        )
        return [Location(**json.loads(r)) for r in raw]

    @mockable(
        return_value=(
            Status.EXECUTION_SUCCESS,
            FindClosestResult(results=["mocked_closest"], similarities=[1.0]),
        )
    )
    def find_closest(
        self, documents: list, query: str, top_k: int = 1, threshold: float = 0.0
    ) -> tuple[Status, FindClosestResult]:
        """
        Find the closest item to the query using the HRI FindClosest service.
        documents can be list[str] or list[tuple[str, embedding]] (embeddings are ignored).
        """
        if not documents:
            return Status.TARGET_NOT_FOUND, FindClosestResult(results=[], similarities=[])

        if not self.find_closest_service.service_is_ready():
            self.node.get_logger().warn("FindClosest service not ready")
            return Status.SERVICE_CHECK, FindClosestResult(results=[], similarities=[])

        doc_texts = (
            [text for text, _ in documents] if isinstance(documents[0], tuple) else list(documents)
        )

        req = FindClosest.Request()
        req.documents = doc_texts
        req.query = query
        req.top_k = top_k
        req.threshold = threshold

        future = self.find_closest_service.call_async(req)
        rclpy.spin_until_future_complete(self.node, future)
        msg = future.result()

        if not msg or not msg.success:
            return Status.TARGET_NOT_FOUND, FindClosestResult(results=[], similarities=[])

        result = FindClosestResult(results=list(msg.results), similarities=list(msg.similarities))
        s = Status.EXECUTION_SUCCESS if result.results else Status.TARGET_NOT_FOUND
        return s, result

    @mockable(return_value=[])
    def find_closest_raw(self, documents: list, query: str, top_k: int = 4) -> list[str]:
        """Find the closest items to the query, returning (text, similarity) pairs."""
        if not documents:
            return []

        req = FindClosest.Request()
        req.documents = list(documents)
        req.query = query
        req.top_k = top_k
        req.threshold = 0.0

        future = self.find_closest_service.call_async(req)
        rclpy.spin_until_future_complete(self.node, future)
        msg = future.result()

        if not msg or not msg.success:
            return []

        results = list(zip(msg.results, msg.similarities))
        Logger.info(self.node, f"FIND CLOSEST RAW RESULTS: {results}")
        return results

    def get_items_embeddings(self) -> list[str]:
        """
        Fetch all item texts from the postgres service.
        Returns:
            list[str]: List of item text strings.
        """
        raw = self._call_query_entry(collection="items", query_texts=[], top_k=10000)
        return [json.loads(r)["text"] for r in raw]

    # TODO: Make async
    @mockable(return_value=(Status.EXECUTION_SUCCESS, "mocked_llm_answer"))
    @service_check("llm_wrapper_service", (Status.SERVICE_CHECK, ""), TIMEOUT)
    def answer_with_context(
        self, question: str, context: str, is_async: bool = False
    ) -> tuple[Status, str] | Future:
        """
        Method to answer a question with context.
        Args:
            question: the question to answer
            context: the context to use
            is_async: If True, the method will return a Future object instead of waiting for the result.
        Returns:
            Status: the status of the execution
            str: the answer to the question
        """
        self.node.get_logger().info(f"answer_with_context called with: {question}, {context}")

        request = LLMWrapper.Request(question=question, context=context)

        if is_async:
            future = Future()
            answer_future = self.llm_wrapper_service.call_async(request)

            def callback(f):
                try:
                    future.set_result((Status.EXECUTION_SUCCESS, f.result().answer))
                except Exception as e:
                    Logger.error(self.node, f"Error in answer_with_context async callback: {e}")
                    future.set_result((Status.EXECUTION_ERROR, ""))

            answer_future.add_done_callback(callback)
            return future

        future = self.llm_wrapper_service.call_async(request)
        rclpy.spin_until_future_complete(self.node, future)
        return Status.EXECUTION_SUCCESS, future.result().answer

    @mockable(return_value=(Status.EXECUTION_SUCCESS, 1))
    @service_check("llm_wrapper_service", (Status.SERVICE_CHECK, 0), TIMEOUT)
    def count_from_detections(
        self, detected_labels: list[str], target_object: str
    ) -> tuple[int, int]:
        """
        Count how many detections match the target object using LLM reasoning.

        Args:
            detected_labels: list of classnames from detect_objects
            target_object: the type of object to count (e.g., "drinks", "fruits", "cups")

        Returns:
            Status, count (int)
        """
        if not detected_labels:
            return Status.TARGET_NOT_FOUND, 0

        context = f"Detected objects: {', '.join(detected_labels)}"
        question = (
            f"From the detected objects listed in the context, how many of them are '{target_object}' "
            f"or belong to the category '{target_object}'? "
            f"Consider synonyms and subcategories. Reply with ONLY a number."
        )
        status, answer = self.answer_with_context(question, context)
        if status != Status.EXECUTION_SUCCESS:
            return status, 0

        try:
            count = int("".join(filter(str.isdigit, answer)))
        except ValueError:
            count = 0
        return Status.EXECUTION_SUCCESS, count

    def query_command_history(self, query: str, action: str, top_k: int = 1):
        raw = self._call_query_entry(
            collection="command_history",
            query_texts=[query],
            top_k=top_k,
            metadata={"action": action},
        )
        results = [CommandHistory(**json.loads(r)) for r in raw]
        return Status.EXECUTION_SUCCESS, results

    def categorize_objects(
        self, table_objects: list[str], shelves: dict[int, list[str]]
    ) -> tuple[Status, dict[int, list[str]], dict[int, list[str]], dict[int, list[str]]]:
        """
        Categorize objects based on their shelf levels.

        Args:
            table_objects (list[str]): List of objects on the table.
            shelves (dict[int, list[str]]): Dictionary mapping shelf levels to object names.

        Returns:
            Status: Execution status.
            dict[int, list[str]]: Dictionary mapping shelf levels to categories.
            dict[int, list[str]]: Dictionary mapping shelf levels to objects to add.
            dict[int, list[str]]: Dictionary mapping shelf levels to categorized objects.
        """
        Logger.info(self.node, "Categorizing objects...")

        try:
            categorized_shelves = {level: [] for level in shelves}
            category_to_level = {}
            empty_levels = []

            # Step 1: Analyze existing shelf contents
            for level in shelves:
                shelf_objects = shelves[level]
                if not shelf_objects:
                    empty_levels.append(level)
                else:
                    for object_name in shelf_objects:
                        category = self.deterministic_categorization(object_name)
                        if category not in categorized_shelves[level]:
                            categorized_shelves[level].append(category)
                        # Keep track of which category is on which shelf
                        category_to_level[category] = level

            # Group table objects by category
            table_objects_by_category = {}
            for obj in table_objects:
                cat = self.deterministic_categorization(obj)
                if cat not in table_objects_by_category:
                    table_objects_by_category[cat] = []
                table_objects_by_category[cat].append(obj)

            objects_to_add = {level: [] for level in shelves}

            new_categories = []
            for cat, objs in table_objects_by_category.items():
                if cat in category_to_level:
                    # Case 1: Category already exists on a shelf
                    target_level = category_to_level[cat]
                    objects_to_add[target_level].extend(objs)
                else:
                    new_categories.append(cat)

            # Step 2: Assign new categories to shelves
            if new_categories:
                if empty_levels:
                    # Case 2: Distribute new categories across empty shelves
                    for i, cat in enumerate(new_categories):
                        target_level = empty_levels[i % len(empty_levels)]
                        if cat not in categorized_shelves[target_level]:
                            categorized_shelves[target_level].append(cat)
                        category_to_level[cat] = target_level
                        objects_to_add[target_level].extend(table_objects_by_category[cat])
                else:
                    # Case 3: No empty shelves, distribute across all shelves
                    shelf_levels = sorted(list(shelves.keys()))
                    for i, cat in enumerate(new_categories):
                        target_level = shelf_levels[i % len(shelf_levels)]
                        if cat not in categorized_shelves[target_level]:
                            categorized_shelves[target_level].append(cat)
                        category_to_level[cat] = target_level
                        objects_to_add[target_level].extend(table_objects_by_category[cat])

        except Exception as e:
            self.node.get_logger().error(f"Error in categorize_objects: {e}")
            return Status.EXECUTION_ERROR, {}, {}, {}

        # Remove duplicated categories (should already be unique, but for safety)
        for level in categorized_shelves:
            categorized_shelves[level] = list(set(categorized_shelves[level]))

        Logger.info(self.node, "Finished executing categorize_objects")

        return Status.EXECUTION_SUCCESS, categorized_shelves, objects_to_add, categorized_shelves

    def publish_display_capture(self, label: str, topic: str = "", data: dict = None) -> None:
        """Ask the display to snapshot a frame (from `topic`, or its current feed).

        The display saves it under logs/evidence/<run>/ (with `data` in
        captures.jsonl) and shows it in the end-of-task gallery.
        """
        self.display_capture_publisher.publish(
            String(data=json.dumps({"label": label, "topic": topic, "data": data}))
        )
        Logger.info(self.node, f"Published display capture: {label} ({topic or 'current feed'})")

    @mockable()
    def publish_display_topic(self, topic: str):
        self.display_publisher.publish(String(data=topic))
        Logger.info(self.node, f"Published display topic: {topic}")
        # The change_video topic is volatile: a display page that (re)connects
        # after this publish (refresh, rosbridge reconnect, late start) never
        # sees it and falls back to its default feed. Re-publishing the last
        # topic at 1 Hz lets it recover; the page's setState is idempotent so
        # repeats are free.
        self._last_display_topic = topic
        if not hasattr(self, "_display_refresh_timer"):
            self._display_refresh_timer = self.node.create_timer(1.0, self._republish_display_topic)

    def _republish_display_topic(self):
        if getattr(self, "_last_display_topic", None):
            self.display_publisher.publish(String(data=self._last_display_topic))

    @mockable()
    def publish_display_step(self, step: str, topic: str = TASK_STEP_TOPIC) -> None:
        if topic == TASK_STEP_TOPIC:
            self.task_step_publisher.publish(String(data=step))
            Logger.info(self.node, f"Published display step: {step} → {topic}")
            return

        if not hasattr(self, "_step_publishers"):
            self._step_publishers: dict = {}
        if topic not in self._step_publishers:
            self._step_publishers[topic] = self.node.create_publisher(String, topic, 10)
        self._step_publishers[topic].publish(String(data=step))
        Logger.info(self.node, f"Published display step: {step} → {topic}")

    def deterministic_categorization(self, object_name: str) -> str:
        """
        Note: it seems each object is mapped to a specific category, so no clustering is needed to group the objects.
        See "frida_constants/data/objects.md"
        """
        # Fast path: direct lookup in object_to_category (works even
        # without the FindClosest embeddings service).
        obj_lower = object_name.lower().replace(" ", "_")
        direct = self.objects_data.get("object_to_category", {})
        if obj_lower in direct:
            return direct[obj_lower]

        # Slow path: semantic similarity via embeddings service.
        try:
            s, closest = self.find_closest(self.objects_data["all_objects"], object_name, top_k=1)
            closest = closest.results[0]
            return self.objects_data["object_to_category"][closest]
        except Exception as e:
            self.node.get_logger().error(f"Error finding closest object: {e}")
            return "unknown"

    @mockable(return_value=True)
    def send_display_answer(self, answer: str) -> bool:
        try:
            msg = String()
            msg.data = answer
            self.answers_publisher.publish(msg)
            self.node.get_logger().info(f"Answer sent to display: {answer}")
            return True
        except Exception as e:
            self.node.get_logger().error(f"Error sending answer: {str(e)}")
            return False

    def start_button_callback(self, msg: Empty):
        """
        Callback for the start button press.
        This method is called when the start button is pressed.
        """
        self.start_button_clicked = True
        self.task_status_publisher.publish(String(data="active"))

    def reset_task_status(self):
        """
        Reset the task status to idle and the start button clicked flag.
        """
        self.start_button_clicked = False
        self.door_event_detected = False
        self.last_door_event = ""
        self.task_status_publisher.publish(String(data="idle"))


if __name__ == "__main__":
    rclpy.init()
    node = Node("hri_tasks")
    vision_tasks = HRITasks(node)

    try:
        rclpy.spin(node)
    except Exception as e:
        print(f"Error: {e}")
