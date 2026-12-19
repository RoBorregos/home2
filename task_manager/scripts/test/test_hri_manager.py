#!/usr/bin/env python3

"""
Task Manager for testing the subtask managers
"""

import csv
import json
import os
import random
import subprocess
import sys
import time
from datetime import datetime
from types import SimpleNamespace
from typing import Union

import rclpy
from rclpy.node import Node

from _merger_helpers import (
    build_commands,
    describe_plan,
    evaluate_expectations,
    make_locator,
)
from task_manager.subtask_managers.hri_tasks import HRITasks, format_transcription, match_hotwords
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
from task_manager.utils.status import Status
from task_manager.utils.task import Task
from task_manager.utils.time_budget import Priority, Step, TimeBudget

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


def confirm_preference(interpreted_text, extracted_data):
    return "I heard you like " + extracted_data + ". Is that correct?"


DATA_DIR = "/workspace/src/hri/packages/nlp/test/"
OUTPUT_DIR = os.path.join(DATA_DIR, "output")
BENCHMARK_DIR = "/workspace/src/hri/benchmarks/nlp"

COMMAND_INTERPRETER_SUCCESS_THRESHOLD = 0.9  # Higher than 1 for exact match only

# When TEST_NLP=true, hardcoded TEST_* booleans below are ignored. Tasks come
# from NLP_TASKS (comma-separated) and a benchmark JSON is emitted alongside
# the per-task CSVs.
TEST_NLP = os.getenv("TEST_NLP", "false").lower() == "true"
NLP_MODEL_ALIAS = os.getenv("NLP_MODEL_ALIAS", "")
NLP_MODEL_NAME = os.getenv("NLP_MODEL_NAME", "")
NLP_MODEL_FILE = os.getenv("NLP_MODEL_FILE", "")
NLP_OLLAMA_URL = os.getenv("NLP_OLLAMA_URL", "")
NLP_TASKS = [t for t in os.getenv("NLP_TASKS", "").split(",") if t]
NLP_BACKEND = os.getenv("NLP_BACKEND", "")
NLP_RUNS = int(os.getenv("NLP_RUNS") or "20")  # keep in sync with run.sh RUNS
NLP_RESULTS_DIR = os.getenv("NLP_RESULTS_DIR") or OUTPUT_DIR

# Choose which tests to perform (used only when TEST_NLP is unset)
TEST_ASK_AND_CONFIRM = False
TEST_COUNTDOWN = False
TEST_INDIVIDUAL_FUNCTIONS = False
TEST_CATEGORIZE_SHELVES = False
TEST_ASYNC_LLM = False
TEST_STREAMING = False
TEST_OBJECT_LOCATION = False
TEST_IS_POSITIVE = False
TEST_IS_NEGATIVE = False
TEST_CONFIRM = False
TEST_DATA_EXTRACTOR = False
TEST_COMMAND_INTERPRETER = False
TEST_COMMAND_INTERPRETER_BAML = False
TEST_HOTWORDS = False
TEST_WORD_CONFIDENCES = False
TEST_TAKE_ORDER = False
TEST_MERGER = False
TEST_FALLBACK_RESUME = False
TEST_MERGED_PLAN_SPEECH = False
TEST_DOOR = False
TEST_EXTRACT_DATA_LIVE = False
TEST_TIME_BUDGET = False
TEST_HRIC_BUDGET = False

EXTRACT_DATA_LIVE_ROUNDS = 3
# TEST_HRIC_BUDGET: seconds from the start button; lower it to force skipping
HRIC_BUDGET_TIME_LIMIT = 420.0
HOT_DRINKS = "fanta, water, lipton, coca-cola, soda, lemonade, pepsi, orange juice, milk, sidral mundet, iced tea, coke, red bull, soju"

MERGED_PLAN_SPEECH_CASES = [
    {
        # Report batched with a fetch, so the say lands mid-plan, not at the end.
        "name": "count_report_batched_with_fetch",
        "commands": [
            [
                {"action": "go_to", "location_to_go": "tv_stand"},
                {"action": "count", "target_to_count": "drinks"},
                {"action": "go_to", "location_to_go": "start_location"},
                {
                    "action": "say_with_context",
                    "user_instruction": "tell me how many drinks there are on the tv stand",
                    "previous_command_info": ["count"],
                },
            ],
            [
                {"action": "go_to", "location_to_go": "kitchen"},
                {"action": "pick_object", "object_to_pick": "apple"},
                {"action": "go_to", "location_to_go": "living_room"},
                {"action": "place_object"},
            ],
        ],
    },
    {
        "name": "two_reports_in_one_batch",
        "commands": [
            [
                {"action": "go_to", "location_to_go": "kitchen"},
                {"action": "count", "target_to_count": "foods"},
                {"action": "go_to", "location_to_go": "start_location"},
                {
                    "action": "say_with_context",
                    "user_instruction": "tell me how many foods there are in the kitchen",
                    "previous_command_info": ["count"],
                },
            ],
            [
                {"action": "go_to", "location_to_go": "bedroom"},
                {"action": "find_person", "attribute_value": "waving"},
                {"action": "get_person_info", "info_type": "gesture"},
                {"action": "go_to", "location_to_go": "start_location"},
                {
                    "action": "say_with_context",
                    "user_instruction": "tell me the gesture of the person in the bedroom",
                    "previous_command_info": ["get_person_info"],
                },
            ],
        ],
    },
    {
        "name": "single_command_trailing_say",
        "commands": [
            [
                {"action": "go_to", "location_to_go": "sofa"},
                {"action": "get_visual_info", "measure": "biggest", "object_category": "object"},
                {"action": "go_to", "location_to_go": "start_location"},
                {
                    "action": "say_with_context",
                    "user_instruction": "tell me which is the biggest object on the sofa",
                    "previous_command_info": ["get_visual_info"],
                },
            ]
        ],
    },
    {
        "name": "no_say_steps",
        "commands": [
            [
                {"action": "go_to", "location_to_go": "storage_rack"},
                {"action": "pick_object", "object_to_pick": "pringles"},
                {"action": "go_to", "location_to_go": "living_room"},
                {"action": "give_object"},
            ],
            [
                {"action": "go_to", "location_to_go": "bathroom"},
                {"action": "find_person_by_name", "name": "adel"},
                {"action": "guide_person_to", "destination_room": "kitchen"},
            ],
        ],
    },
]

MERGED_PLAN_SPEECH_COORDS = {
    "start_location": [0.0, 0.0],
    "tv_stand": [0.5, 0.5],
    "kitchen": [5.0, 5.0],
    "living_room": [6.0, 5.0],
    "bedroom": [-2.0, 3.0],
    "sofa": [3.0, 2.0],
    "storage_rack": [-1.0, -2.0],
    "bathroom": [-3.0, 1.0],
}

# Values that must survive the rewrite; dropping one means a step was lost.
_SPEECH_TOKEN_FIELDS = (
    "location_to_go",
    "object_to_pick",
    "name",
    "target_to_count",
    "destination",
    "destination_room",
)


class TestHriManager(Node):
    def __init__(self):
        super().__init__("test_hri_task_manager")
        self.hri_manager = HRITasks(self, task=Task.DEBUG, mock_data=False)
        rclpy.spin_once(self, timeout_sec=1.0)
        os.makedirs(OUTPUT_DIR, exist_ok=True)
        self.get_logger().info("TestTaskManager has started.")
        self.run()

    def run(self):
        if TEST_NLP:
            self.run_nlp_benchmark()
            exit(0)

        if TEST_ASK_AND_CONFIRM:
            self.test_ask_and_confirm()

        if TEST_COUNTDOWN:
            self.test_countdown()

        if TEST_INDIVIDUAL_FUNCTIONS:
            self.individual_functions()

        if TEST_CATEGORIZE_SHELVES:
            self.test_categorize_shelves()

        if TEST_ASYNC_LLM:
            self.async_llm_test()

        if TEST_STREAMING:
            self.test_streaming()

        if TEST_OBJECT_LOCATION:
            self.test_object_location()

        if TEST_IS_POSITIVE:
            self.test_is_positive()

        if TEST_IS_NEGATIVE:
            self.test_is_negative()

        if TEST_CONFIRM:
            self.test_confirm()

        if TEST_DATA_EXTRACTOR:
            self.test_data_extractor()

        if TEST_COMMAND_INTERPRETER:
            self.test_command_interpreter()

        if TEST_COMMAND_INTERPRETER_BAML:
            self.test_command_interpreter_baml()

        if TEST_HOTWORDS:
            self.test_hotwords()

        if TEST_WORD_CONFIDENCES:
            self.test_word_confidences()

        if TEST_TAKE_ORDER:
            self.test_take_order()

        if TEST_MERGER:
            self.test_merger()

        if TEST_FALLBACK_RESUME:
            self.test_fallback_resume()

        if TEST_MERGED_PLAN_SPEECH:
            self.test_merged_plan_speech()

        if TEST_DOOR:
            self.test_door()

        if TEST_EXTRACT_DATA_LIVE:
            self.test_extract_data_live()

        if TEST_TIME_BUDGET:
            self.test_time_budget()

        if TEST_HRIC_BUDGET:
            self.test_hric_budget()

        exit(0)

    def detect_door(self, timeout: float = 60.0) -> str:
        """Block until the HRI subtask reports a door event (knock or doorbell).

        Listens through HRITasks, which subscribes to the EI detection topic
        (doorbell from Edge Impulse, knock from the DSP node) and sets
        ``door_event_detected`` / ``last_door_event``. Returns the event label,
        or "" on timeout.
        """
        self.hri_manager.door_event_detected = False
        self.hri_manager.last_door_event = ""

        self.get_logger().info(
            f"Waiting up to {timeout:.0f}s for a knock or doorbell at the door..."
        )
        deadline = time.time() + timeout
        while not self.hri_manager.door_event_detected and time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)

        if self.hri_manager.door_event_detected:
            event = self.hri_manager.last_door_event or "door event"
            self.get_logger().info(f"Detected door event: {event}")
            return event

        self.get_logger().warn("Timed out without detecting a door event.")
        return ""

    def test_door(self):
        """Integration test: detect knock / doorbell through the HRI subtask."""
        self.get_logger().info("Running test_door (knock / doorbell detection)...")
        event = self.detect_door(timeout=60.0)
        if event:
            self.hri_manager.say(f"I heard a {event} at the door.", wait=True)
            self.get_logger().info(f"test_door PASSED: heard '{event}'")
        else:
            self.get_logger().error("test_door FAILED: no door event detected.")

    def individual_functions(self):
        # Test say
        self.hri_manager.say("Hi, my name is frida. What is your favorite drink?", wait=True)
        self.get_logger().info("Hearing from the user...")

        # Test hear
        s, user_request, _ = self.hri_manager.hear()
        self.get_logger().info(f"Heard: {user_request}")

        # Test extract_data
        s, drink = self.hri_manager.extract_data("Drink", user_request)
        self.get_logger().info(f"Extracted data: {drink}")

        self.hri_manager.say("Hi, my name is frida. What is your name?", wait=True)
        self.get_logger().info("Hearing from the user...")

        # Test hear
        s, user_request, _ = self.hri_manager.hear()
        self.get_logger().info(f"Heard: {user_request}")

        # Test extract_data
        s, drink = self.hri_manager.extract_data("name", user_request)
        self.get_logger().info(f"Extracted data: {drink}")

    def test_streaming(self):
        s, user_request, _ = self.hri_manager.hear()
        self.get_logger().info(f"Heard: {user_request}")

        s, keyword = self.hri_manager.interpret_keyword(["yes", "no", "maybe"], timeout=5.0)
        self.get_logger().info(f"Interpreted keyword: {keyword}")

    def test_hotwords(self):
        hotwords = "Kuat, orange juice, iced tea, Coca-Cola"
        self.hri_manager.say("Please say: My favorite drink is Kuat.", wait=True)
        status, transcription, _ = self.hri_manager.hear(
            hotwords=hotwords,
            initial_prompt="The speaker is naming a favorite drink.",
        )

        if status == Status.EXECUTION_SUCCESS and "kuat" in transcription.casefold():
            self.get_logger().info(f"Hotwords test passed: {transcription}")
        else:
            self.get_logger().error(f"Hotwords test failed: {transcription}")

    def test_word_confidences(self):
        self.hri_manager.say("Please say something.", wait=True)
        s, transcription, word_confidences = self.hri_manager.hear()

        if s != Status.EXECUTION_SUCCESS:
            self.get_logger().warn("No speech detected.")
            return

        self.get_logger().info(f"Transcription: {transcription}")
        self.get_logger().info("Word confidences:")
        for word, confidence in word_confidences.items():
            self.get_logger().info(f"  {word:20s} -> {confidence:.4f}")

        if word_confidences:
            avg_confidence = sum(word_confidences.values()) / len(word_confidences)
            self.get_logger().info(f"Average confidence: {avg_confidence:.4f}")

    def test_extract_data_live(self):
        """Spoken answers through hear -> hotword match -> extract_data, timed against LLM-only."""
        cases = [
            ("What is your name?", "name", self.hri_manager.names_hotwords),
            ("What is your favorite drink?", "LLM_drink", HOT_DRINKS),
        ]
        rows = []
        for question, query, hotwords in cases:
            context = f"The question '{question}' was asked, full_text corresponds to the response."
            for _ in range(EXTRACT_DATA_LIVE_ROUNDS):
                self.hri_manager.say(question, wait=True)
                s, text, _ = self.hri_manager.hear(
                    hotwords=hotwords, initial_prompt=f"The question '{question}' was asked"
                )
                if s != Status.EXECUTION_SUCCESS:
                    self.get_logger().warn("No speech detected.")
                    continue

                t = time.perf_counter()
                negated = (self.hri_manager.negation_words | {"dont", "never"}).intersection(
                    format_transcription(text)
                )
                hotword = "" if negated else match_hotwords(text, hotwords)
                t_hotword = time.perf_counter() - t

                t = time.perf_counter()
                _, extracted = self.hri_manager.extract_data(query, text, context)
                t_extract = time.perf_counter() - t

                llm_query = query if query.startswith("LLM_") else f"LLM_{query}"
                t = time.perf_counter()
                _, llm = self.hri_manager.extract_data(llm_query, text, context)
                t_llm = time.perf_counter() - t

                answer, t_used = (hotword, t_hotword) if hotword else (extracted, t_extract)
                rows.append((t_used, t_llm))
                self.get_logger().info(
                    f"[{query}] heard={text!r} hotword={hotword!r} extract={extracted!r} "
                    f"({1000 * t_extract:.0f} ms) llm={llm!r} ({1000 * t_llm:.0f} ms) "
                    f"=> {answer!r} via {'hotword' if hotword else 'extract_data'} "
                    f"in {1000 * t_used:.0f} ms"
                )

        if rows:
            avg_used = 1000 * sum(r[0] for r in rows) / len(rows)
            avg_llm = 1000 * sum(r[1] for r in rows) / len(rows)
            self.get_logger().info(
                f"Extract data live: {len(rows)} answers, avg {avg_used:.0f} ms vs {avg_llm:.0f} ms LLM only"
            )

    def test_time_budget(self):
        """TimeBudget self-check with a fake clock."""
        now = [0.0]
        chain = [
            Step("greet", 30, Priority.HIGH),
            Step("nav", 40, Priority.MUST),
            Step("chat", 20, Priority.LOW),
            Step("intro", 30, Priority.MUST),
        ]
        b = TimeBudget(120, chain, clock=lambda: now[0])

        assert b.enter("greet") == 0
        assert b.reserve(Priority.LOW) == 70  # nav + intro (chat is not more important than LOW)
        assert b.reserve(Priority.HIGH) == 70
        assert b.allows(Priority.HIGH, cost=50)  # 120 - 50 >= 70
        assert not b.allows(Priority.HIGH, cost=51)
        assert b.allows(Priority.MUST, cost=1000)  # MUST is never skipped
        assert not b.behind()

        now[0] = 60  # greeting dialog dragged on
        assert b.behind()  # 60s left < nav + chat + intro
        assert not b.allows(Priority.HIGH, cost=10)  # another retry would eat into nav + intro

        assert b.enter("nav") == 30  # 30s behind plan
        assert b.enter("nav") == 30  # repeated state keeps the cursor
        now[0] = 85
        b.enter("chat")
        assert not b.allows(Priority.LOW, cost=10)  # 35 - 10 < 30 reserved for intro
        assert b.allows(Priority.LOW, cost=5)

        # extra work (retries) also protects the steps as important as itself
        now[0] = 0
        b = TimeBudget(120, chain, clock=lambda: now[0])
        b.enter("greet")
        assert b.reserve(Priority.LOW, extra=True) == 90  # nav + chat + intro
        assert b.allows(Priority.LOW, cost=31) and not b.allows(Priority.LOW, cost=31, extra=True)
        assert b.affords("chat")  # 120 - 20 >= nav + intro
        now[0] = 40
        assert not b.affords("chat")  # 80 - 20 < 70: skip the whole LOW step
        assert b.affords("intro") and b.affords("unknown")  # MUST and unplanned steps always run

        # retrying a step that repeats later in the chain (SAVE_FACE per guest) keeps the cursor
        now[0] = 0
        two = [Step("save", 10, Priority.MUST), Step("nav", 40, Priority.MUST)] * 2
        b = TimeBudget(200, two, clock=lambda: now[0])
        b.enter("save")
        b.enter("save")  # retry of guest 1
        assert b.cursor == 0 and b.reserve(Priority.HIGH) == 90
        b.enter("nav")
        assert b.enter("save") == -50 and b.cursor == 2  # guest 2 still advances

        self.get_logger().info("test_time_budget OK")

    def test_hric_budget(self):
        """Dry-run the HRIC task manager with real HRI only (vision, navigation and manipulation
        mocked, start button pre-pressed) to time the dialogs without moving the robot.

        Read the FINAL TIMING REPORT and the "Out of time, skipping" warnings in the log.
        """
        # hric_task_manager.py sits next to this file once installed, one level up in the source tree
        here = os.path.dirname(os.path.abspath(__file__))
        sys.path[:0] = [here, os.path.dirname(here)]
        import hric_task_manager as hric
        from task_manager.utils.subtask_manager import SubtaskManager

        mocked = ["vision", "navigation", "manipulation"]
        hric.SubtaskManager = lambda node, task, mock_areas=None: SubtaskManager(node, task, mocked)

        node = hric.HRIC_TM()
        node.subtask_manager.hri.start_button_clicked = True
        node.time_limit = HRIC_BUDGET_TIME_LIMIT  # read when the budget starts, after the button
        try:
            while rclpy.ok() and node.running_task:
                rclpy.spin_once(node, timeout_sec=0.1)
                node.run()
        finally:
            node.destroy_node()

    def test_take_order(self):
        self.get_logger().info("Running take_order test")
        self.hri_manager.take_order(retries=3)

    def test_countdown(self):
        """Ten rounds in random order: half stay silent (proceed=True), half say "stop" (False)."""
        cases = [True, False] * 5
        random.shuffle(cases)
        passed = 0
        for i, expected in enumerate(cases, 1):
            action = "stay silent" if expected else "say stop"
            self.hri_manager.say(f"Test {i}: {action}.", wait=True)
            proceed = self.hri_manager.announce_and_count("I will bring you the cup.")
            msg = f"Test {i} ({action}): announce_and_count -> {proceed} (expected {expected})"
            if proceed == expected:
                passed += 1
                self.get_logger().info(msg)
            else:
                self.get_logger().error(msg)
        self.get_logger().info(f"Countdown test: {passed}/{len(cases)} passed")

    def test_ask_and_confirm(self):
        s, name = self.hri_manager.ask_and_confirm(
            "What is your name?",
            "name",
            "The question 'What is your name?' was asked, full_text corresponds to the response.",
        )

        self.hri_manager.say(f"Hi {name}, nice to meet you!", wait=True)

        s, interest1 = self.hri_manager.ask_and_confirm(
            "What is your main interest?",
            "LLM_interest",
            "The question 'What is your favorite main interest?' was asked, full_text corresponds to the response.",
            confirm_preference,
        )

        s, interest2 = self.hri_manager.ask_and_confirm(
            "What is your favorite second interest?",
            "LLM_interest",
            "The question 'What is your favorite main interest?' was asked, full_text corresponds to the response.",
            confirm_preference,
        )

    def test_categorize_shelves(self):
        test_cases_file = os.path.join(DATA_DIR, "categorize_objects.json")
        with open(test_cases_file, "r") as f:
            test_cases = json.load(f)

        # Load isolated test objects data to ensure stability
        test_objects_file = os.path.join(DATA_DIR, "test_objects.json")
        with open(test_objects_file, "r") as f:
            self.hri_manager.objects_data = json.load(f)

        # Prepare output directory and file
        date_str = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
        output_file = os.path.join(OUTPUT_DIR, f"categorize_objects_{date_str}.csv")

        results = []
        cases = []
        passed_tests = 0

        for i, test_case in enumerate(test_cases, 1):
            self.get_logger().info(f"Test case {i}: {test_case['name']}")

            # Convert string keys to integers for shelves
            shelves = {int(k): v for k, v in test_case["shelves"].items()}
            expected = {int(k): v for k, v in test_case["answer"].items()}

            actual_output = None
            success = False

            try:
                s, _, objects_to_add, categorized_shelves = self.hri_manager.categorize_objects(
                    test_case["table_objects"], shelves
                )

                if s == Status.EXECUTION_SUCCESS:
                    actual_output = {
                        "objects_to_add": objects_to_add,
                        "categories": categorized_shelves,
                    }

                    success = True
                    for shelve in expected:
                        if len(objects_to_add[shelve]) != len(expected[shelve]["objects_to_add"]):
                            success = False
                            break

                        # Handle category validation
                        actual_cats = categorized_shelves[shelve]
                        expected_cats = expected[shelve]["category"]

                        if set(actual_cats) != set(expected_cats):
                            success = False
                            break

                        for placed_object in objects_to_add[shelve]:
                            if placed_object not in expected[shelve]["objects_to_add"]:
                                success = False
                                break

                    if success:
                        passed_tests += 1
                        self.get_logger().info("Test passed!")
                    else:
                        self.get_logger().error("Test failed.")

                else:
                    self.get_logger().error(f"FAILED: {s}")
                    actual_output = f"ERROR: {s}"

            except Exception as e:
                self.get_logger().error(f"EXCEPTION: {str(e)}")
                actual_output = f"EXCEPTION: {str(e)}"

            results.append([i, test_case["name"], str(expected), str(actual_output), success])
            cases.append(
                {
                    "input": test_case["name"],
                    "expected": expected,
                    "got": actual_output,
                    "passed": success,
                }
            )
            self.get_logger().info("-" * 50)

        # Write results to CSV
        with open(output_file, "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["test_number", "name", "expected_output", "actual_output", "success"])
            writer.writerows(results)

        self.get_logger().info(f"Results saved to {output_file}")
        self.get_logger().info(f"{passed_tests} out of {len(test_cases)} passed")
        return cases

    def async_llm_test(self):
        test = self.hri_manager.extract_data("LLM_name", "My name is John Doe", is_async=True)

        self.get_logger().info(f"Extract data future: {test}")
        self.get_logger().info(f"Extract data future status: {test.done(), test.result()}")

        self.get_logger().info("Waiting for the future to complete...")

        rclpy.spin_until_future_complete(self, test)

        self.get_logger().info(f"Extracted data: {test.result()}")

        # Test original functionality
        test = self.hri_manager.extract_data("LLM_name", "My name is John Doe")
        self.get_logger().info(f"Extract data result: {test}")

    def test_object_location(self):
        object_name = "cheese"
        self.get_logger().info("Testing object location retrieval without context...")
        res = self.hri_manager.query_location(object_name, top_k=3)
        for i, location in enumerate(res):
            self.get_logger().info(f"{i + 1}: {location}")

        self.get_logger().info("Testing object location retrieval with context...")
        res_with_context = self.hri_manager.query_location(object_name, top_k=3, use_context=True)
        for i, location in enumerate(res_with_context):
            self.get_logger().info(f"{i + 1}: {location}")

    def test_is_coherent(self):
        test_cases_file = os.path.join(DATA_DIR, "is_coherent.json")
        with open(test_cases_file, "r") as f:
            test_cases = json.load(f)

        date_str = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
        output_file = os.path.join(OUTPUT_DIR, f"is_coherent_{date_str}.csv")

        results = []
        cases = []
        passed_tests = 0

        for i, (input_text, expected_output) in enumerate(test_cases, 1):
            self.get_logger().info(f"Test case {i}")

            try:
                actual_output = self.hri_manager.check_coherence(input_text)
                success = actual_output == expected_output
                if success:
                    passed_tests += 1
                    self.get_logger().info("Test passed!")
                else:
                    self.get_logger().error("Test failed.")
            except Exception as e:
                self.get_logger().error(f"EXCEPTION: {str(e)}")
                actual_output = f"EXCEPTION: {str(e)}"
                success = False

            results.append([i, input_text, expected_output, actual_output, success])
            cases.append(
                {
                    "input": input_text,
                    "expected": expected_output,
                    "got": actual_output,
                    "passed": success,
                }
            )
            self.get_logger().info("-" * 50)

        with open(output_file, "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["test_number", "input", "expected_output", "actual_output", "success"])
            writer.writerows(results)

        self.get_logger().info(f"Results saved to {output_file}")
        self.get_logger().info(f"{passed_tests} out of {len(test_cases)} passed")
        return cases

    def test_is_positive(self):
        test_cases_file = os.path.join(DATA_DIR, "is_positive.json")
        with open(test_cases_file, "r") as f:
            test_cases = json.load(f)

        # Prepare output directory and file
        date_str = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
        output_file = os.path.join(OUTPUT_DIR, f"is_positive_{date_str}.csv")

        results = []
        cases = []
        passed_tests = 0

        for i, (input_text, expected_output) in enumerate(test_cases, 1):
            self.get_logger().info(f"Test case {i}")

            actual_output = None
            success = False

            try:
                s, is_positive = self.hri_manager.is_positive(input_text)

                if s == Status.EXECUTION_SUCCESS:
                    actual_output = is_positive
                    success = is_positive == expected_output
                    if success:
                        passed_tests += 1
                        self.get_logger().info("Test passed!")
                    else:
                        self.get_logger().error("Test failed.")

                else:
                    self.get_logger().error(f"FAILED: {s}")
                    actual_output = f"ERROR: {s}"

            except Exception as e:
                self.get_logger().error(f"EXCEPTION: {str(e)}")
                actual_output = f"EXCEPTION: {str(e)}"

            results.append([i, input_text, expected_output, actual_output, success])
            cases.append(
                {
                    "input": input_text,
                    "expected": expected_output,
                    "got": actual_output,
                    "passed": success,
                }
            )
            self.get_logger().info("-" * 50)

        # Write results to CSV
        with open(output_file, "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["test_number", "input", "expected_output", "actual_output", "success"])
            writer.writerows(results)

        self.get_logger().info(f"Results saved to {output_file}")
        self.get_logger().info(f"{passed_tests} out of {len(test_cases)} passed")
        return cases

    def test_is_negative(self):
        test_cases_file = os.path.join(DATA_DIR, "is_negative.json")
        with open(test_cases_file, "r") as f:
            test_cases = json.load(f)

        # Prepare output directory and file
        date_str = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
        output_file = os.path.join(OUTPUT_DIR, f"is_negative_{date_str}.csv")

        results = []
        cases = []
        passed_tests = 0

        for i, (input_text, expected_output) in enumerate(test_cases, 1):
            self.get_logger().info(f"Test case {i}")

            actual_output = None
            success = False

            try:
                s, is_negative = self.hri_manager.is_negative(input_text)

                if s == Status.EXECUTION_SUCCESS:
                    actual_output = is_negative
                    success = is_negative == expected_output
                    if success:
                        passed_tests += 1
                        self.get_logger().info("Test passed!")
                    else:
                        self.get_logger().error("Test failed.")

                else:
                    self.get_logger().error(f"FAILED: {s}")
                    actual_output = f"ERROR: {s}"

            except Exception as e:
                self.get_logger().error(f"EXCEPTION: {str(e)}")
                actual_output = f"EXCEPTION: {str(e)}"

            results.append([i, input_text, expected_output, actual_output, success])
            cases.append(
                {
                    "input": input_text,
                    "expected": expected_output,
                    "got": actual_output,
                    "passed": success,
                }
            )
            self.get_logger().info("-" * 50)

        # Write results to CSV
        with open(output_file, "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["test_number", "input", "expected_output", "actual_output", "success"])
            writer.writerows(results)

        self.get_logger().info(f"Results saved to {output_file}")
        self.get_logger().info(f"{passed_tests} out of {len(test_cases)} passed")
        return cases

    def test_confirm(self):
        """Classify replies to "Did you say <target>?" (yes / no / new_word correction / none)."""
        test_cases_file = os.path.join(DATA_DIR, "confirm.json")
        with open(test_cases_file, "r") as f:
            test_cases = json.load(f)

        date_str = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
        output_file = os.path.join(OUTPUT_DIR, f"confirm_{date_str}.csv")

        results = []
        passed_tests = 0

        for i, (reply, target, expected, hotwords, *rest) in enumerate(test_cases, 1):
            query = rest[0] if rest else "drink"
            try:
                answer = self.hri_manager._interpret_confirmation(
                    reply, target, query, hotwords=hotwords
                )
                actual = {"yes": "yes", "no": "no", "": "none"}.get(answer, "new_word")
            except Exception as e:
                answer = actual = f"EXCEPTION: {e}"
            success = actual == expected
            passed_tests += success
            log = self.get_logger().info if success else self.get_logger().error
            log(f"Test case {i}: '{reply}' (target={target}) -> {answer}, expected {expected}")
            results.append([i, reply, target, expected, answer, success])

        with open(output_file, "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["test_number", "reply", "target", "expected", "actual", "success"])
            writer.writerows(results)

        self.get_logger().info(f"Results saved to {output_file}")
        self.get_logger().info(f"{passed_tests} out of {len(test_cases)} passed")

    def test_data_extractor(self):
        test_cases_file = os.path.join(DATA_DIR, "data_extractor.json")
        with open(test_cases_file, "r") as f:
            test_cases = json.load(f)

        if TEST_NLP:
            # Benchmark only requests that always use the LLM. Name and location
            # take the spaCy-first path and therefore do not measure LLM accuracy.
            test_cases = [case for case in test_cases if case[1].startswith("LLM_")]

        # Prepare output directory and file
        date_str = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
        output_file = os.path.join(OUTPUT_DIR, f"data_extractor_{date_str}.csv")

        results = []
        cases = []
        passed_tests = 0

        for i, (input_text, query, context, expected_output) in enumerate(test_cases, 1):
            self.get_logger().info(f"Test case {i}")

            actual_output = None
            success = False

            try:
                s, extracted_data = self.hri_manager.extract_data(query, input_text, context)

                if s == Status.EXECUTION_SUCCESS:
                    actual_output = extracted_data
                    success = extracted_data == expected_output
                    if success:
                        passed_tests += 1
                        self.get_logger().info("Test passed!")
                    else:
                        self.get_logger().error("Test failed.")

                else:
                    self.get_logger().error(f"FAILED: {s}")
                    actual_output = f"ERROR: {s}"

            except Exception as e:
                self.get_logger().error(f"EXCEPTION: {str(e)}")
                actual_output = f"EXCEPTION: {str(e)}"

            results.append([i, input_text, query, context, expected_output, actual_output, success])
            cases.append(
                {
                    "input": [input_text, query, context],
                    "expected": expected_output,
                    "got": actual_output,
                    "passed": success,
                }
            )
            self.get_logger().info("-" * 50)

        # Write results to CSV
        with open(output_file, "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(
                [
                    "test_number",
                    "input",
                    "query",
                    "context",
                    "expected_output",
                    "actual_output",
                    "success",
                ]
            )
            writer.writerows(results)

        self.get_logger().info(f"Results saved to {output_file}")
        self.get_logger().info(f"{passed_tests} out of {len(test_cases)} passed")
        return cases

    def test_command_interpreter(self):
        test_cases_file = os.path.join(DATA_DIR, "command_interpreter.json")
        with open(test_cases_file, "r") as f:
            test_cases = json.load(f)

        # Prepare output directory and file
        date_str = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
        output_file = os.path.join(OUTPUT_DIR, f"command_interpreter_{date_str}.csv")

        results = []
        passed_tests = 0

        for i, test_case in enumerate(test_cases, 1):
            input_text = test_case["string_cmd"]
            expected_output = test_case["structured_cmd"]

            self.get_logger().info(f"Test case {i}")

            actual_output = None
            success = False

            try:
                s, command_list = self.hri_manager.command_interpreter(input_text)

                if s == Status.EXECUTION_SUCCESS:
                    actual_output = command_list
                    success = True

                    # Parse expected_output string into list of command objects
                    expected_commands = eval(expected_output)

                    # Check if lists have the same length
                    if len(command_list) != len(expected_commands):
                        success = False
                        self.get_logger().error(
                            f"Command list length mismatch: {len(command_list)} vs {len(expected_commands)}"
                        )
                    else:
                        # Compare each command in the list
                        for cmd_idx, (actual_cmd, expected_cmd) in enumerate(
                            zip(command_list, expected_commands)
                        ):
                            # Direct comparison first
                            if actual_cmd == expected_cmd:
                                self.get_logger().info(f"Command {cmd_idx + 1}: Exact match")
                                continue

                            # Use the embeddings service instead of the removed local pg object.
                            s, closest = self.hri_manager.find_closest(
                                [str(expected_cmd)], str(actual_cmd), top_k=1
                            )
                            if s != Status.EXECUTION_SUCCESS or not closest.similarities:
                                success = False
                                self.get_logger().error(
                                    f"Command {cmd_idx + 1} similarity lookup failed: {s}"
                                )
                                break

                            similarity = closest.similarities[0]
                            self.get_logger().info(
                                f"Command {cmd_idx + 1}: Cosine similarity = {similarity:.4f}"
                            )

                            if similarity < COMMAND_INTERPRETER_SUCCESS_THRESHOLD:
                                success = False
                                self.get_logger().error(
                                    f"Command {cmd_idx + 1} failed: {actual_cmd} vs {expected_cmd}"
                                )
                                break

                    if success:
                        passed_tests += 1
                        self.get_logger().info("Test passed!")
                    else:
                        self.get_logger().error("Test failed.")

                else:
                    self.get_logger().error(f"FAILED: {s}")
                    actual_output = f"ERROR: {s}"

            except Exception as e:
                self.get_logger().error(f"EXCEPTION: {str(e)}")
                actual_output = f"EXCEPTION: {str(e)}"

            results.append([i, input_text, expected_output, actual_output, success])
            self.get_logger().info("-" * 50)

        # Write results to CSV
        with open(output_file, "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(
                [
                    "test_number",
                    "input",
                    "expected_output",
                    "actual_output",
                    "success",
                ]
            )
            writer.writerows(results)

        self.get_logger().info(f"Results saved to {output_file}")
        self.get_logger().info(f"{passed_tests} out of {len(test_cases)} passed")

    def test_merger(self):
        """Unit-test task_manager.gpsr.merger against the scenarios declared in
        merger.json. Pure-Python — does not depend on any ROS service. Each case
        provides commands + coords + origin + a declarative ``expect`` block that
        evaluate_expectations checks. Mirrors the in-tree convention: per-scenario
        PASS/FAIL log + CSV output."""
        from task_manager.gpsr.merger import merge

        test_cases_file = os.path.join(DATA_DIR, "merger.json")
        with open(test_cases_file, "r") as f:
            scenarios = json.load(f)

        date_str = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
        output_file = os.path.join(OUTPUT_DIR, f"merger_{date_str}.csv")

        results = []
        passed = 0
        for sc in scenarios:
            name = sc["name"]
            self.get_logger().info(f"Merger scenario: {name}")

            commands = build_commands(sc["commands"])
            kwargs = {}
            if "coords" in sc:
                kwargs["locator"] = make_locator(sc["coords"])
            if "origin" in sc:
                kwargs["origin"] = tuple(sc["origin"]) if sc["origin"] is not None else None

            plan = None
            try:
                plan = merge(commands, **kwargs)
                ok, failures = evaluate_expectations(plan, commands, sc.get("expect", {}))
            except Exception as e:
                ok, failures = False, [f"EXCEPTION: {e}"]

            ordering = describe_plan(plan) if plan is not None else "(no plan)"
            self.get_logger().info(f"  ordering: {ordering}")
            if ok:
                passed += 1
                self.get_logger().info(f"  PASS ({len(plan.actions) if plan else 0} actions)")
            else:
                self.get_logger().error(f"  FAIL: {'; '.join(failures)}")

            results.append(
                [
                    name,
                    ok,
                    len(plan.actions) if plan else 0,
                    "; ".join(failures),
                    ordering,
                ]
            )

        os.makedirs(OUTPUT_DIR, exist_ok=True)
        with open(output_file, "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["scenario", "passed", "plan_size", "failures", "ordering"])
            writer.writerows(results)

        self.get_logger().info(f"Merger results: {passed}/{len(scenarios)} passed")
        self.get_logger().info(f"Saved to {output_file}")

    def test_fallback_resume(self):
        """Unit-test the interleaved->sequential resume safeguard. Pure-Python,
        no ROS services. Builds a per-command fallback plan, marks some actions
        as already completed by the interleaved branch, ticks a
        SequentialFallbackLeaf, and asserts it resumes (skips completed non-go_to
        actions) rather than restarting from the beginning."""
        from task_manager.gpsr.leaf_behaviours import SequentialFallbackLeaf
        from task_manager.gpsr.merger import merge

        class RecordingHandler:
            """Stub handler whose every attribute is a callable that records the
            action kind it was invoked with and reports success."""

            def __init__(self, calls):
                self._calls = calls

            def __getattr__(self, name):
                def _call(action):
                    self._calls.append(getattr(action, "action", name))
                    return Status.EXECUTION_SUCCESS, None

                return _call

        commands = build_commands(
            [
                [
                    {"action": "go_to", "location_to_go": "kitchen"},
                    {"action": "pick_object", "object_to_pick": "apple"},
                    {"action": "go_to", "location_to_go": "living_room"},
                    {"action": "place_object"},
                ]
            ]
        )
        plan = merge(commands)
        per_cmd = plan.fallback[0]

        def run_leaf(completed):
            """Tick a fallback leaf whose completed set is ``completed`` (a set
            of (source_cmd, source_idx)); return the action kinds it dispatched."""
            calls = []
            is_completed = (
                None
                if completed is None
                else (lambda pa: (pa.source_cmd, pa.source_idx) in completed)
            )
            leaf = SequentialFallbackLeaf(
                per_cmd,
                [RecordingHandler(calls)],
                is_completed=is_completed,
            )
            leaf.update()
            return calls

        # The pick (idx 1) finished in the interleaved branch; the place (idx 3)
        # did not. Resume must run only the living_room trip + place, and must
        # NOT drive to the kitchen (its only work, the pick, is already done).
        partial = run_leaf({(0, 1)})
        # Every action finished: resume should do nothing at all (no wasted trips).
        all_done = run_leaf({(0, 1), (0, 3)})
        # No completion info: the full command runs from the beginning.
        full = run_leaf(None)

        failures = []
        if partial != ["go_to", "place_object"]:
            failures.append(
                f"partial resume should skip the wasted kitchen trip + pick, got {partial}"
            )
        if all_done != []:
            failures.append(f"fully-completed command should run nothing, got {all_done}")
        if full != ["go_to", "pick_object", "go_to", "place_object"]:
            failures.append(f"default (is_completed=None) must run all actions: {full}")

        if failures:
            self.get_logger().error(f"  FAIL: {'; '.join(failures)}")
        else:
            self.get_logger().info(f"  PASS (partial={partial}, all_done={all_done}, full={full})")

    def test_merged_plan_speech(self):
        """Test the merged-plan announcement on its own, without running a batch.

        Runs the real GPSRTM._spoken_merged_plan over MERGED_PLAN_SPEECH_CASES.
        Only the LLM wrapper service is needed: nothing navigates, nothing is
        spoken out loud, and no display step is published. Ordering is
        test_merger's job; this only judges the wording.
        """
        sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
        from gpsr_task_manager import GPSRTM

        from task_manager.gpsr.merger import merge

        # Stand-in self, so the shipped method runs without a second GPSR node.
        tm = SimpleNamespace(
            subtask_manager=SimpleNamespace(hri=self.hri_manager),
            get_logger=self.get_logger,
        )
        locator = make_locator(MERGED_PLAN_SPEECH_COORDS)

        date_str = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
        output_file = os.path.join(OUTPUT_DIR, f"merged_plan_speech_{date_str}.csv")

        results = []
        passed = 0
        for case in MERGED_PLAN_SPEECH_CASES:
            name = case["name"]
            self.get_logger().info(f"Merged-plan speech scenario: {name}")

            commands = build_commands(case["commands"])
            plan = merge(commands, locator=locator, origin=(0.0, 0.0))
            actions = [pa.action for pa in plan.actions]
            raw = self.hri_manager.parse_plan_to_text(actions)

            try:
                spoken = GPSRTM._spoken_merged_plan(tm, plan)
            except Exception as e:
                spoken, failures = "", [f"EXCEPTION: {e}"]
            else:
                failures = self._merged_plan_speech_failures(spoken, raw, actions)

            self.get_logger().info(f"  raw:    {raw}")
            self.get_logger().info(f"  spoken: {spoken}")
            if failures:
                self.get_logger().error(f"  FAIL: {'; '.join(failures)}")
            else:
                passed += 1
                self.get_logger().info("  PASS")

            results.append([name, not failures, "; ".join(failures), raw, spoken])

        os.makedirs(OUTPUT_DIR, exist_ok=True)
        with open(output_file, "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["scenario", "passed", "failures", "raw", "spoken"])
            writer.writerows(results)

        self.get_logger().info(f"Merged-plan speech results: {passed}/{len(results)} passed")
        self.get_logger().info(f"Saved to {output_file}")

    def _merged_plan_speech_failures(self, spoken: str, raw: str, actions: list) -> list:
        """Name every way the rewritten announcement is still unusable."""
        if not spoken or not spoken.strip():
            return ["empty announcement"]

        failures = []
        low = spoken.lower()
        # "living_room" in the raw rendering vs "living room" in the rewrite.
        flat = low.replace("_", " ")
        if spoken.strip() == raw.strip():
            failures.append("fell back to the raw rendering (LLM unavailable or empty answer)")
        if "then say" in low:
            failures.append("still contains 'then say'")
        if "say:" in low:
            failures.append("still contains a literal 'say:' step")

        for cmd in actions:
            if getattr(cmd, "action", None) == "say_with_context":
                instruction = getattr(cmd, "user_instruction", "")
                if instruction and instruction.lower() in low:
                    failures.append(f"quotes the user instruction verbatim: '{instruction}'")

        missing = []
        for cmd in actions:
            for field in _SPEECH_TOKEN_FIELDS:
                value = getattr(cmd, field, None)
                if not isinstance(value, str) or not value or value == "start_location":
                    continue
                if value.replace("_", " ").lower() not in flat:
                    missing.append(value)
        if missing:
            failures.append(f"dropped steps mentioning: {sorted(set(missing))}")

        return failures

    def test_command_interpreter_baml(self):
        # Prepare output file
        date_str = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
        output_file = os.path.join(OUTPUT_DIR, f"command_interpreter_baml_{date_str}.txt")

        self.get_logger().info("Running baml-cli test for command interpreter")
        self.get_logger().info("This may take a minute...")
        result = subprocess.run(
            ["baml-cli", "test"],
            cwd="/workspace/src/task_manager/task_manager/utils/",
            capture_output=True,
            text=True,
        )

        # Print to terminal
        if result.stdout:
            print(result.stdout)
        if result.stderr:
            print(result.stderr)

        # Save to file
        with open(output_file, "w") as f:
            f.write("=== STDOUT ===\n")
            f.write(result.stdout or "")
            f.write("\n=== STDERR ===\n")
            f.write(result.stderr or "")
            f.write(f"\n=== RETURN CODE: {result.returncode} ===\n")

        self.get_logger().info(f"Results saved to {output_file}")

    _TASK_DISPATCH = {
        "is_coherent": "test_is_coherent",
        "is_positive": "test_is_positive",
        "is_negative": "test_is_negative",
        "extract_data": "test_data_extractor",
        "categorize_shelves": "test_categorize_shelves",
    }

    # No accuracy dataset for this task; it contributes perf only.
    _PERF_ONLY_TASKS = {"llm_wrapper"}
    _ACCURACY_SERVICE_CLIENTS = {
        "is_coherent": "is_coherent_service",
        "extract_data": "extract_data_service",
        "is_positive": "is_positive_service",
        "is_negative": "is_negative_service",
    }

    def _require_accuracy_services(self) -> None:
        missing = []
        for task_name in NLP_TASKS:
            client_name = self._ACCURACY_SERVICE_CLIENTS.get(task_name)
            if client_name and not getattr(self.hri_manager, client_name).wait_for_service(
                timeout_sec=2.0
            ):
                missing.append(task_name)
        if missing:
            tasks = ", ".join(missing)
            raise RuntimeError(
                f"HRI NLP services are unavailable for: {tasks}. "
                "Start the HRI NLP services or select only performance tasks."
            )

    def run_nlp_benchmark(self):
        if not NLP_MODEL_ALIAS:
            self.get_logger().error("TEST_NLP set but NLP_MODEL_ALIAS is empty.")
            return
        if not NLP_TASKS:
            self.get_logger().error("TEST_NLP set but NLP_TASKS is empty.")
            return

        self._require_accuracy_services()

        self.get_logger().info(
            f"TEST_NLP mode: model={NLP_MODEL_ALIAS} tasks={NLP_TASKS} "
            f"ollama={NLP_OLLAMA_URL or '(perf disabled)'}"
        )

        model_results = {}
        for task_name in NLP_TASKS:
            method_name = self._TASK_DISPATCH.get(task_name)
            if method_name is None and task_name not in self._PERF_ONLY_TASKS:
                supported = sorted(set(self._TASK_DISPATCH) | self._PERF_ONLY_TASKS)
                self.get_logger().warn(f"Unknown NLP task '{task_name}', supported: {supported}")
                continue

            cases = []
            if method_name:
                self.get_logger().info(f"Running accuracy: {task_name}")
                cases = getattr(self, method_name)() or []
            task_r = {"cases": cases}

            perf = self._run_perf_side_channel(task_name)
            if perf:
                task_r.update(perf)

            model_results[task_name] = task_r

        self._emit_benchmark_report({NLP_MODEL_ALIAS: model_results})

    def _run_perf_side_channel(self, task_name: str) -> dict:
        if not NLP_OLLAMA_URL:
            return {"errors": ["perf skipped: NLP_OLLAMA_URL unset"]}
        try:
            if BENCHMARK_DIR not in sys.path:
                sys.path.insert(0, BENCHMARK_DIR)
            from tasks import TASK_REGISTRY, run_perf
        except ImportError as e:
            self.get_logger().warn(f"Perf side-channel skipped (missing dep): {e}")
            return {"errors": [f"perf skipped (missing dep): {e}"]}

        task_cls = TASK_REGISTRY.get(task_name)
        if task_cls is None:
            self.get_logger().warn(f"No perf task class for '{task_name}', skipping perf.")
            return {"errors": [f"perf skipped: no task class for '{task_name}'"]}

        try:
            self.get_logger().info(f"   perf: {NLP_RUNS} run(s) against {NLP_OLLAMA_URL}")
            perf = run_perf(NLP_OLLAMA_URL, NLP_MODEL_ALIAS, task_cls, NLP_RUNS)
            ttft = perf.get("avg_ttft_ms")
            tps = perf.get("avg_tokens_per_s")
            self.get_logger().info(
                f"   TTFT={ttft:.0f}ms tok/s={tps:.1f}" if ttft and tps else "   (no perf data)"
            )
            return perf
        except Exception as e:
            self.get_logger().warn(f"Perf side-channel failed: {e}")
            return {"errors": [f"perf side-channel failed: {e}"]}

    def _benchmark_config(self) -> dict:
        """Stamped into every report so a result can be reproduced."""
        config = {
            "backend": NLP_BACKEND or "unknown",
            "model_alias": NLP_MODEL_ALIAS,
            "model_name": NLP_MODEL_NAME,
            "model_file": NLP_MODEL_FILE,
            "url": NLP_OLLAMA_URL,
            "runs": NLP_RUNS,
            "tasks": NLP_TASKS,
        }
        if NLP_OLLAMA_URL:
            try:
                if BENCHMARK_DIR not in sys.path:
                    sys.path.insert(0, BENCHMARK_DIR)
                from tasks import probe_backend

                config.update(probe_backend(NLP_OLLAMA_URL))
            except Exception as e:
                config["probe_error"] = str(e)
        if config.get("backend") in (None, "", "unknown") and NLP_BACKEND:
            config["backend"] = NLP_BACKEND
        return config

    def _emit_benchmark_report(self, all_results: dict) -> None:
        try:
            if BENCHMARK_DIR not in sys.path:
                sys.path.insert(0, BENCHMARK_DIR)
            import report as rpt
        except ImportError as e:
            self.get_logger().warn(f"Could not import benchmark report module: {e}")
            return

        os.makedirs(NLP_RESULTS_DIR, exist_ok=True)
        path = rpt.save_json(all_results, NLP_RESULTS_DIR, self._benchmark_config())
        self.get_logger().info(f"Benchmark JSON written to: {path}")
        try:
            for model, task_results in all_results.items():
                rpt.print_model_table(model, task_results)
        except Exception as e:
            self.get_logger().warn(f"print_model_table failed: {e}")


def main(args=None):
    rclpy.init(args=args)
    node = TestHriManager()
    try:
        rclpy.spin_once(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
