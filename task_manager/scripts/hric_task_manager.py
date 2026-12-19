#!/usr/bin/env python3

"""
Task Manager for Human Robot Interaction Challenge task of Robocup @Home 2026
"""

import time
from datetime import datetime

import rclpy
from frida_constants.navigation_constants import FOLLOW_RECOVERY_MAX_S
from frida_constants.vision_constants import (
    FACE_RECOGNITION_IMAGE,
    IMAGE_TOPIC_HRIC,
    TRACKER_IMAGE_TOPIC,
)
from rclpy.node import Node
from task_manager.utils.logger import Logger
from task_manager.utils.status import Status
from task_manager.utils.subtask_manager import SubtaskManager, Task
from task_manager.utils.time_budget import Priority, Step, TimeBudget

ATTEMPT_LIMIT = 5
FIRST_GUEST_IDX = 0
SECOND_GUEST_IDX = 1
HOT_DRINKS = "fanta, water, lipton, coca-cola, soda, lemonade, pepsi, orange juice, milk, sidral mundet, iced tea, coke, red bull, soju"

# Person-following (runs between the introduction and leaving the bag): the robot
# follows the guest until they say one of these stop keywords. FOLLOW_LISTEN_TIMEOUT
# is the length of each speech-listening window; FOLLOW_MAX_DURATION is a safety cap
# so a missed "stop" can never trap the robot in follow mode forever.
FOLLOW_STOP_KEYWORDS = ["stop", "stop following", "halt", "you can stop"]
FOLLOW_LISTEN_TIMEOUT = 5.0
FOLLOW_MAX_DURATION = 180.0
# Re-lock only if nav gives up or loss outlasts the smoother's full recovery.
FOLLOW_RELOCK_AFTER_S = FOLLOW_RECOVERY_MAX_S + 5.0
FOLLOW_RELOCK_TRIES = 2
DOOR_WAIT_TIMEOUT = 15.0

# Default task time limit in seconds, from the start button; override with the ROS param time_limit.
TASK_TIME_LIMIT = 420.0


class Guest:
    """Class to manage the guest information"""

    def __init__(self, name: str = None, drink: str = None):
        """Initialize the class"""
        self.name = name
        self.drink = drink
        self.description = ""

    def __str__(self):
        """Return the string representation of the class"""
        return f"Name: {self.name}, Drink: {self.drink}"

    def intro(self) -> str:
        """Introduction text; an unknown drink is left out, saying it would be wrong info (-40)"""
        if self.drink == "Unknown":
            return f"{self.name}."
        return f"{self.name}, their favorite drink is {self.drink}."


class HRIC_TM(Node):
    """Human Robot Interaction Challenge Task Manager"""

    class TaskStates:
        WAIT_FOR_BUTTON = "WAIT_FOR_BUTTON"
        WAIT_FOR_DOOR = "WAIT_FOR_DOOR"
        START = "START"
        WAIT_FOR_GUEST = "WAIT_FOR_GUEST"
        GREETING = "GREETING"
        SAVE_FACE = "SAVE_FACE"
        SHOW_VIDEO_TAKE_BAG = "SHOW_VIDEO_TAKE_BAG"
        TAKE_BAG = "TAKE_BAG"
        NAVIGATE_TO_LIVING_ROOM = "NAVIGATE_TO_LIVING_ROOM"
        FIND_SEAT = "FIND_SEAT"
        INTRODUCTION = "INTRODUCTION"
        FOLLOW_PERSON = "FOLLOW_PERSON"
        LEAVE_BAG = "LEAVE_BAG"
        END = "END"
        DEBUG = "DEBUG"

    def __init__(self):
        """Initialize the node"""
        super().__init__("hric_task_manager")
        self.subtask_manager = SubtaskManager(self, task=Task.HRIC, mock_areas=[])

        # past
        # self.seat_angles = [0, -45, -45, -45, 180, 45, 45, 45, -180]
        self.seat_angles = [0, -45, -90, -135, 45, 90, 135, 180]
        self.guests = [Guest() for _ in range(2)]
        self.current_guest_idx = 0
        self.current_attempts = 0
        self.running_task = True
        self.message = ""

        # State timing variables
        self.state_start_time = None
        self.state_times = {}
        self.total_start_time = datetime.now()
        self.previous_state = None

        self.carrying_bag = False
        self.should_follow_person = False

        # Expected chain of states after the start button. Estimates (s) = mean + 1 sd of 12
        # dry runs with calibrated delays (docs/task_manager/hric_timing.md); re-measure on the
        # real robot. Priority = what to protect when time runs out (MUST never skipped,
        # LOW first to go; retries/waits inside a step also keep time for same-priority steps).
        # Arrangement picked with hri/benchmarks/sim_guest/hric_mc.py over 577 candidates.
        # No wait area: the robot waits for the 2nd doorbell at the seats (same room), saving ~18 s.
        s = HRIC_TM.TaskStates
        guest = [
            Step(s.WAIT_FOR_DOOR, 15, Priority.MUST),
            Step(s.START, 38, Priority.MUST),
            Step(s.WAIT_FOR_GUEST, 8, Priority.MUST),
            Step(s.GREETING, 37, Priority.HIGH),
            Step(s.SAVE_FACE, 10, Priority.HIGH),
        ]
        self.chain = [
            *guest,
            Step(s.NAVIGATE_TO_LIVING_ROOM, 34, Priority.MUST),
            Step(s.FIND_SEAT, 15, Priority.HIGH),
            *guest,
            Step(s.SHOW_VIDEO_TAKE_BAG, 4, Priority.LOW),
            Step(s.TAKE_BAG, 34, Priority.HIGH),
            Step(s.NAVIGATE_TO_LIVING_ROOM, 39, Priority.MUST),
            Step(s.FIND_SEAT, 15, Priority.HIGH),
            Step(s.INTRODUCTION, 33, Priority.MUST),
            # LOW: as HIGH, every HIGH retry/wait before them would keep 100 s for the bag drop.
            # Nothing scores after them, so they run whenever they fit (estimate = mean + 1 sd).
            Step(s.FOLLOW_PERSON, 55, Priority.LOW),
            Step(s.LEAVE_BAG, 49, Priority.LOW),
            Step(s.END, 5, Priority.MUST),
        ]
        # Whole steps dropped when the budget can't afford them, and where to go instead.
        # The bag drop only scores at the host's destination, so no FOLLOW means no LEAVE_BAG.
        # LEAVE_BAG itself is never skipped: nothing scores after it, trying is free.
        self.skip_to = {
            s.SHOW_VIDEO_TAKE_BAG: s.TAKE_BAG,
            s.TAKE_BAG: s.NAVIGATE_TO_LIVING_ROOM,
            s.FOLLOW_PERSON: s.END,
        }
        self.time_limit = self.declare_parameter("time_limit", TASK_TIME_LIMIT).value
        self.budget = None  # created when the start button is pressed

        self.current_state = HRIC_TM.TaskStates.WAIT_FOR_BUTTON
        self.subtask_manager.manipulation.move_to_position("nav_pose")
        # Face recognition starts off, activated only when needed
        self.subtask_manager.vision.deactivate_face_recognition()
        self.subtask_manager.vision.camera_upside_down(False)
        Logger.info(self, "HRICTaskManager has started.")

    def get_current_guest(self) -> Guest:
        return self.guests[self.current_guest_idx]

    # TODO: Check current_attempts and determine if we should move to next state
    def _track_state_change(self, new_state: str):
        """Track state changes and time spent in each state"""
        if self.previous_state != new_state:
            # Retries re-enter the same state; only a new state starts the attempts over
            self.current_attempts = 0
            step_name = new_state.lower()
            if new_state == HRIC_TM.TaskStates.LEAVE_BAG:
                step_name = "take_bag_deliver"
            if new_state != HRIC_TM.TaskStates.DEBUG:
                self.subtask_manager.hri.publish_display_step(step_name)

        current_time = datetime.now()

        # If we have a previous state, calculate time spent
        if self.previous_state and self.state_start_time:
            time_spent = (current_time - self.state_start_time).total_seconds()
            self.state_times[self.previous_state] = (
                self.state_times.get(self.previous_state, 0) + time_spent
            )

            Logger.info(self, f"State '{self.previous_state}' took {time_spent:.2f} seconds")

        # Update for new state
        self.previous_state = new_state
        self.state_start_time = current_time
        if self.budget:
            drift = self.budget.enter(new_state)
            Logger.info(
                self,
                f"Budget: {self.budget.remaining():.0f}s left, "
                f"{'behind' if drift > 0 else 'ahead of'} plan by {abs(drift):.0f}s",
            )

        # Log cumulative times
        if self.state_times:
            total_time = sum(self.state_times.values())
            Logger.info(self, f"Total time elapsed: {total_time:.2f} seconds")
            Logger.info(self, f"State breakdown: {self.state_times}")

        Logger.state(self, self.current_state)

    def _move_arm_cleared(self, named_position: str) -> int:
        """Clear the octomap before tucking the arm and retry once on failure:
        voxels of the guest or the held bag next to the gripper block the plan."""
        result = Status.EXECUTION_ERROR
        for _ in range(2):
            self.subtask_manager.manipulation.clear_octomap()
            result = self.subtask_manager.manipulation.move_to_position(named_position)
            if result == Status.EXECUTION_SUCCESS:
                break
        return result

    def _relock_person(self) -> bool:
        """The follow lost the guest for good: pause base + arm follow, bring the
        camera back to the front, ask them to come back and re-lock the tracker.
        Mirrors gpsr_tasks._recover_lost_person. True when following resumed."""
        self.subtask_manager.nav.follow_person(False)
        self.subtask_manager.manipulation.follow_person(False)
        self._move_arm_cleared("front_stare_carry_bag" if self.carrying_bag else "front_low_stare")
        self.subtask_manager.hri.say(
            "I lost you. Please come back and stand in front of me.",
            wait=True,
            short="I lost you again, please come back.",
        )
        for attempt in range(ATTEMPT_LIMIT):
            if self.subtask_manager.vision.track_person(True) == Status.EXECUTION_SUCCESS:
                self.subtask_manager.hri.say("I found you again, let's continue.", wait=False)
                self.subtask_manager.nav.follow_person(True)
                self.subtask_manager.manipulation.follow_person(True)
                return True
            if attempt < ATTEMPT_LIMIT - 1:
                self.subtask_manager.hri.say(
                    "I cannot see you yet. Please stand right in front of me.",
                    short="I still can't see you.",
                )
        return False

    def navigate_to(self, location: str, sublocation: str = "", say: bool = True):
        """Navigate to the location"""
        self.subtask_manager.vision.deactivate_face_recognition()
        self.subtask_manager.manipulation.follow_face(False)
        self.subtask_manager.manipulation.clear_collision_objects()
        self._move_arm_cleared("nav_pose")
        if self.carrying_bag:
            self._move_arm_cleared("nav_carry_bag_pose")
        if say:
            Logger.info(self, f"Moving to {location}")
            self.subtask_manager.hri.say(
                f"I'll guide you to the {location}. Please follow me.",
                wait=False,
                priority=Priority.LOW,
            )
        self.subtask_manager.nav.move_to_location(location, sublocation)

    def _can_spend(self, cost: float = 1.0, priority: Priority = Priority.HIGH) -> bool:
        """Extra work inside a step (waits, searches): go on only while the budget affords it."""
        return not self.budget or self.budget.allows(priority, cost, extra=True)

    def timeout(self, timeout: int = 2):
        time.sleep(timeout)

    def set_description(self, status, description: str):
        if status == Status.EXECUTION_SUCCESS and description:
            future = self.subtask_manager.hri.answer_with_context(
                question=(
                    "Convert these physical attributes into a single fluent English sentence "
                    "suitable for describing a person in spoken speech. Start with 'They are'. "
                    "Do not use semicolons or list formatting."
                ),
                context=description,
                is_async=True,
            )

            def callback(f):
                _, natural = f.result()
                natural_answer = natural if natural else description
                self.guests[FIRST_GUEST_IDX].description = natural_answer
                Logger.info(
                    self, f"Description for {self.guests[FIRST_GUEST_IDX].name}: {natural_answer}"
                )

            future.add_done_callback(callback)
        else:
            self.guests[FIRST_GUEST_IDX].description = description

    def run(self):
        """Finite State Machine"""

        skip_to = self.skip_to.get(self.current_state)
        if skip_to and self.budget and not self.budget.affords(self.current_state):
            Logger.warn(self, f"Out of time, skipping step {self.current_state}")
            self.current_state = skip_to
            return

        if self.current_state == HRIC_TM.TaskStates.WAIT_FOR_BUTTON:
            self._track_state_change(HRIC_TM.TaskStates.WAIT_FOR_BUTTON)
            Logger.state(self, "Waiting for start button...")
            self.subtask_manager.hri.say(
                "Press the start button to begin.",
                wait=False,
            )

            while not self.subtask_manager.hri.start_button_clicked:
                rclpy.spin_once(self, timeout_sec=0.1)

            Logger.success(self, "Start button pressed, now waiting for a door event")
            self.budget = self.subtask_manager.hri.budget = TimeBudget(self.time_limit, self.chain)
            self.current_state = HRIC_TM.TaskStates.WAIT_FOR_DOOR

        elif self.current_state == HRIC_TM.TaskStates.WAIT_FOR_DOOR:
            self._track_state_change(HRIC_TM.TaskStates.WAIT_FOR_DOOR)
            Logger.state(self, "Waiting for the doorbell at the door...")
            # Clear any door event heard before the button was pressed.
            self.subtask_manager.hri.door_event_detected = False
            self.subtask_manager.hri.last_door_event = ""
            self.subtask_manager.hri.say(
                "Waiting for someone at the door.",
                wait=True,
            )
            time.sleep(2)
            # Arm the doorbell detector only now, at the start position: this is
            # the only moment the doorbell rings, so party speech and the robot's
            # own audio outside this window cannot cause a false event.
            self.subtask_manager.hri.arm_door_detection(True)
            # Clear again: arming reset the detector, ignore anything from before.
            self.subtask_manager.hri.door_event_detected = False
            self.subtask_manager.hri.last_door_event = ""
            # Safety timeout: if no doorbell is heard, continue anyway
            deadline = time.time() + DOOR_WAIT_TIMEOUT
            while (
                not self.subtask_manager.hri.door_event_detected
                and time.time() < deadline
                and self._can_spend()
            ):
                rclpy.spin_once(self, timeout_sec=0.1)
            self.subtask_manager.hri.arm_door_detection(False)

            if self.subtask_manager.hri.door_event_detected:
                trigger = self.subtask_manager.hri.last_door_event or "door event"
                Logger.success(
                    self, f"Heard a {trigger} at the door, HRI Challenge task will begin now"
                )
                self.subtask_manager.hri.say(
                    "I heard someone at the door. Referee, please open it.",
                    wait=True,
                )
            else:
                Logger.warn(
                    self,
                    f"No door event after {DOOR_WAIT_TIMEOUT:.0f} seconds, continuing with the task",
                )
                self.subtask_manager.hri.say(
                    "I did not hear the doorbell. Referee, please open the door.",
                    wait=True,
                )
            time.sleep(3)
            self.current_state = HRIC_TM.TaskStates.START

        elif self.current_state == HRIC_TM.TaskStates.START:
            self._track_state_change(HRIC_TM.TaskStates.START)
            self.subtask_manager.manipulation.open_gripper()
            self.subtask_manager.hri.say(
                "I'm going to the entrance to greet the guest.", wait=False
            )
            self.navigate_to("entrance", say=False)
            self.current_state = HRIC_TM.TaskStates.WAIT_FOR_GUEST

        elif self.current_state == HRIC_TM.TaskStates.WAIT_FOR_GUEST:
            self._track_state_change(HRIC_TM.TaskStates.WAIT_FOR_GUEST)
            self.subtask_manager.vision.deactivate_face_recognition()
            self.subtask_manager.manipulation.move_to_position("front_stare")
            self.timeout(1)
            self.subtask_manager.hri.publish_display_topic(IMAGE_TOPIC_HRIC)
            result = self.subtask_manager.vision.detect_person(timeout=10)

            if result == Status.EXECUTION_SUCCESS:
                self.current_state = HRIC_TM.TaskStates.GREETING
            else:
                self.subtask_manager.hri.say("I am waiting for a guest.")

        elif self.current_state == HRIC_TM.TaskStates.GREETING:
            self._track_state_change(HRIC_TM.TaskStates.GREETING)
            self.subtask_manager.vision.activate_face_recognition()
            self.subtask_manager.vision.follow_by_name("area")
            self.subtask_manager.manipulation.follow_face(True)
            self.timeout(1)
            self.subtask_manager.hri.publish_display_topic(FACE_RECOGNITION_IMAGE)
            self.subtask_manager.hri.say("Hi, I'm Frida, your receptionist. Please answer loudly.")
            current_guest = self.get_current_guest()
            status, name = self.subtask_manager.hri.ask_and_confirm(
                question="What is your name?",
                query="name",
                context="The question 'What is your name?' was asked, full_text corresponds to the response.",
                initial_prompt="The question 'What is your name?' was asked",
                retries=5,
                hotwords=self.subtask_manager.hri.names_hotwords,
                priority=Priority.HIGH,
            )

            if status == Status.EXECUTION_SUCCESS:
                current_guest.name = name
            else:
                current_guest.name = f"Guest {self.current_guest_idx + 1}"

            status, drink = self.subtask_manager.hri.ask_and_confirm(
                question="What is your favorite drink?",
                query="LLM_drink",
                context="The question 'What is your favorite drink?' was asked, full_text corresponds to the response.",
                initial_prompt="The question 'What is your favorite drink?' was asked",
                retries=5,
                hotwords=HOT_DRINKS,
                priority=Priority.HIGH,
            )

            if status == Status.EXECUTION_SUCCESS:
                current_guest.drink = drink
            else:
                current_guest.drink = "Unknown"

            Logger.info(
                self,
                f"Guest name: {current_guest.name}, Guest drink: {current_guest.drink}",
            )
            self.subtask_manager.hri.say(f"Nice to meet you, {current_guest.name}.")
            self.current_state = HRIC_TM.TaskStates.SAVE_FACE

        elif self.current_state == HRIC_TM.TaskStates.SAVE_FACE:
            self._track_state_change(HRIC_TM.TaskStates.SAVE_FACE)
            self.subtask_manager.hri.say(
                "Please stand still and look at me so I can remember your face."
                if self.current_attempts == 0
                else "Please come closer and look at my camera.",
                short="Look at my camera, please.",
            )
            result = self.subtask_manager.vision.save_face_name(self.get_current_guest().name)

            if result == Status.EXECUTION_SUCCESS or self.current_attempts >= ATTEMPT_LIMIT:
                self.subtask_manager.hri.say("I have saved your face.")
                self.subtask_manager.manipulation.follow_face(False)
                if self.current_guest_idx == FIRST_GUEST_IDX:
                    self.subtask_manager.vision.describe_person(self.set_description)
                    self.current_state = HRIC_TM.TaskStates.NAVIGATE_TO_LIVING_ROOM
                else:
                    self.current_state = HRIC_TM.TaskStates.SHOW_VIDEO_TAKE_BAG
            else:
                self.current_attempts += 1
                Logger.error(self, "Error saving face")

        elif self.current_state == HRIC_TM.TaskStates.SHOW_VIDEO_TAKE_BAG:
            self._track_state_change(HRIC_TM.TaskStates.SHOW_VIDEO_TAKE_BAG)
            self.subtask_manager.hri.publish_display_topic("take_bag.mp4")
            self.subtask_manager.hri.say(
                "I'll take your bag for the host. My display shows how to hand it to me.",
                wait=True,
            )
            # No wait for the video: it keeps playing while TAKE_BAG talks and moves the arm
            self.current_state = HRIC_TM.TaskStates.TAKE_BAG

        elif self.current_state == HRIC_TM.TaskStates.TAKE_BAG:
            self._track_state_change(HRIC_TM.TaskStates.TAKE_BAG)
            self.subtask_manager.vision.deactivate_face_recognition()

            self.subtask_manager.hri.say("Please hold out the bag so I can see it.", wait=False)
            self.subtask_manager.manipulation.move_to_position("hand_bag_pose")
            self.subtask_manager.hri.say(
                "I'll reach for your hand. Keep it still, I won't close my gripper yet."
            )
            # Show the hand detection (annotated by hric_commands) on the display, after the
            # bag video had the time to play
            self.subtask_manager.hri.publish_display_topic(IMAGE_TOPIC_HRIC)

            hand_reached = False
            for attempt in range(ATTEMPT_LIMIT):
                status, hand_point = self.subtask_manager.vision.detect_hand()

                if status != Status.EXECUTION_SUCCESS:
                    Logger.warn(self, f"Hand detection attempt {attempt + 1} failed")
                    if attempt < ATTEMPT_LIMIT - 1:
                        self.subtask_manager.hri.say(
                            "I could not detect your hand. Please extend it.",
                            short="Please extend your hand.",
                        )
                    continue

                go_result = self.subtask_manager.manipulation.go_to_hand(
                    point=hand_point,
                    hand_offset=0.2,
                )

                if go_result == Status.EXECUTION_SUCCESS:
                    self.subtask_manager.hri.say("Please hand me the bag.", wait=False)
                    hand_reached = True
                    break
                else:
                    Logger.warn(self, f"go_to_hand attempt {attempt + 1} failed")
                    if attempt < ATTEMPT_LIMIT - 1:
                        self.subtask_manager.hri.say(
                            "I can't reach your hand. Please come closer.", short="Closer, please."
                        )

            if not hand_reached:
                self.subtask_manager.hri.say(
                    "Place the bag in my gripper.",
                    wait=False,
                )
                self._move_arm_cleared("nav_pose")

            # TODO: Detect if the bag was placed in the gripper instead of timeout.
            self.timeout(5)
            self.subtask_manager.hri.say("Careful with your hand, closing my gripper in 3")
            self.timeout(0.5)
            self.subtask_manager.hri.say("2")
            self.timeout(0.5)
            self.subtask_manager.hri.say("1")
            self.timeout(0.5)
            self.subtask_manager.manipulation.close_gripper()
            self.carrying_bag = True
            self.subtask_manager.hri.publish_display_capture(
                f"Bag taken from {self.get_current_guest().name}"
            )
            self.timeout(3)
            self.current_state = HRIC_TM.TaskStates.NAVIGATE_TO_LIVING_ROOM

        elif self.current_state == HRIC_TM.TaskStates.NAVIGATE_TO_LIVING_ROOM:
            self._track_state_change(HRIC_TM.TaskStates.NAVIGATE_TO_LIVING_ROOM)
            if self.current_guest_idx == SECOND_GUEST_IDX:
                # Said here and not after the bag, so the description still scores if TAKE_BAG is skipped
                guest_1 = self.guests[FIRST_GUEST_IDX]
                self.subtask_manager.hri.say(
                    f"Please follow me to the living room. By the way, another guest named {guest_1.name} is already in the living room. {guest_1.description}.",
                    wait=False,
                )
            self.navigate_to("living_room", "sofa", say=self.current_guest_idx == FIRST_GUEST_IDX)
            self.current_state = HRIC_TM.TaskStates.FIND_SEAT

        elif self.current_state == HRIC_TM.TaskStates.FIND_SEAT:
            self._track_state_change(HRIC_TM.TaskStates.FIND_SEAT)
            self.subtask_manager.hri.say(
                "Let me find a free seat for you.", wait=False, priority=Priority.LOW
            )
            self.subtask_manager.vision.deactivate_face_recognition()
            self.timeout(1)
            self.subtask_manager.hri.publish_display_topic(IMAGE_TOPIC_HRIC)
            self.subtask_manager.manipulation.move_joint_positions(
                named_position="front_stare_carry_bag" if self.carrying_bag else "front_low_stare",
                velocity=0.5,
                degrees=True,
            )
            if self.carrying_bag:
                self.subtask_manager.vision.camera_upside_down(True)
            angle = 0

            for seat_angle in self.seat_angles:
                self._logger.info(f"Looking for seat at angle {seat_angle} degrees")
                self.subtask_manager.manipulation.pan_to(seat_angle)
                self.timeout(1)
                status, angle = self.subtask_manager.vision.find_seat()
                if status == Status.EXECUTION_SUCCESS:
                    break

            self.subtask_manager.manipulation.pan_to(angle)
            self.subtask_manager.hri.say("Please take a seat where my arm points at.", wait=False)
            self.subtask_manager.manipulation.point(15)
            if self.current_guest_idx == FIRST_GUEST_IDX:
                self.current_guest_idx = SECOND_GUEST_IDX
                self.current_state = HRIC_TM.TaskStates.WAIT_FOR_DOOR
            else:
                self.current_state = HRIC_TM.TaskStates.INTRODUCTION

        elif self.current_state == HRIC_TM.TaskStates.INTRODUCTION:
            self._track_state_change(HRIC_TM.TaskStates.INTRODUCTION)
            self.subtask_manager.vision.activate_face_recognition()
            guest_1 = self.guests[FIRST_GUEST_IDX]
            guest_2 = self.guests[SECOND_GUEST_IDX]
            self.timeout(1)
            self.subtask_manager.hri.publish_display_topic(FACE_RECOGNITION_IMAGE)

            # First: look at guest 2 (just seated) and introduce guest 1
            self.subtask_manager.vision.follow_by_name(guest_2.name)
            self.subtask_manager.manipulation.follow_face(True)
            self.subtask_manager.hri.say(
                f"{guest_2.name}, let me introduce you to {guest_1.intro()}",
                wait=True,
            )
            self.subtask_manager.hri.publish_display_capture(
                f"Introduced {guest_1.name} to {guest_2.name}",
                FACE_RECOGNITION_IMAGE,
                {"guest": guest_1.name, "drink": guest_1.drink},
            )
            self.subtask_manager.manipulation.follow_face(False)

            # Second: look at guest 1 and introduce guest 2
            self.subtask_manager.hri.say(f"{guest_1.name} please look at me so I can identify you.")
            self.subtask_manager.manipulation.move_to_position(
                "front_stare_carry_bag" if self.carrying_bag else "front_stare"
            )
            guest_1_found = False
            for offset in self.seat_angles:
                if guest_1_found or not self._can_spend():
                    break

                self.subtask_manager.manipulation.pan_to(offset)
                for _ in range(ATTEMPT_LIMIT):
                    if not self._can_spend():
                        break
                    if self.subtask_manager.vision.isPerson(guest_1.name):
                        guest_1_found = True
                        self.subtask_manager.hri.publish_display_capture(
                            f"Identified {guest_1.name} for introduction", FACE_RECOGNITION_IMAGE
                        )
                        break

                    self.timeout(1)

            # Lock onto guest 1 and introduce guest 2
            self.subtask_manager.vision.follow_by_name(guest_1.name)
            self.subtask_manager.manipulation.follow_face(True)
            self.timeout(2)
            self.subtask_manager.hri.say(
                f"{guest_1.name}, let me introduce you to {guest_2.intro()}",
                wait=True,
            )
            self.subtask_manager.manipulation.follow_face(False)

            # Following the host only leads to the bag drop: without the bag there is nothing left
            self.current_state = (
                HRIC_TM.TaskStates.FOLLOW_PERSON if self.carrying_bag else HRIC_TM.TaskStates.END
            )

        elif self.current_state == HRIC_TM.TaskStates.FOLLOW_PERSON:
            self._track_state_change(HRIC_TM.TaskStates.FOLLOW_PERSON)
            self.subtask_manager.vision.deactivate_face_recognition()

            if not self.should_follow_person:
                status, destination = self.subtask_manager.hri.ask_and_confirm(
                    question="Where would you like me to go?",
                    query="location",
                    context="The question 'Where would you like me to go?' was asked, extract the location from the response.",
                    initial_prompt="The question 'Where would you like me to go?' was asked",
                    retries=3,
                    always_confirm=True,
                    priority=Priority.LOW,
                )
                if status == Status.EXECUTION_SUCCESS and destination:
                    self.subtask_manager.hri.say(
                        f"Okay, I will navigate to the {destination}.", wait=False
                    )
                    self.navigate_to(destination, say=False)
                else:
                    self.subtask_manager.hri.say(
                        "I could not understand the destination. I will stay here.", wait=False
                    )

                self.current_state = HRIC_TM.TaskStates.LEAVE_BAG
                return

            # Show the tracker's annotated feed (tracked person bbox) while following
            self.subtask_manager.hri.publish_display_topic(TRACKER_IMAGE_TOPIC)
            self._move_arm_cleared(
                "front_stare_carry_bag" if self.carrying_bag else "front_low_stare"
            )
            # Ask the guest to stand in view, then START the tracker. Use
            # track_person(True/False) — the start/stop command the canonical
            # test_follow_person.py uses — NOT get_track_person(), which is only a
            # status query and never starts tracking. The tracker publishes the
            # person's 3D point on RESULTS_TOPIC; person_goal_smoother turns it into
            # the moving Nav2 goal that nav.follow_person chases.
            self.subtask_manager.hri.say(
                "Host, please stand in front of me so I can follow you.", wait=True
            )
            self.timeout(5)
            tracking = False
            for attempt in range(ATTEMPT_LIMIT):
                if self.subtask_manager.vision.track_person(True) == Status.EXECUTION_SUCCESS:
                    tracking = True
                    break
                if attempt < ATTEMPT_LIMIT - 1:
                    self.subtask_manager.hri.say(
                        "I cannot see you yet. Please stand right in front of me.",
                        short="I still can't see you.",
                    )

            if not tracking:
                # No locked target -> there is no goal to follow; skip rather than
                # chase the smoother's dummy pose.
                self.subtask_manager.hri.say("I can't see you, I'll skip following.")
                self.subtask_manager.vision.track_person(False)
                self.current_state = HRIC_TM.TaskStates.LEAVE_BAG
                return

            self.subtask_manager.hri.say(
                "Following you now. Say stop when you want me to stop.",
                wait=True,
            )

            # Base + arm follow. Even though the bag-carry pose inverts the wrist
            # camera (camera_upside_down(True) in FIND_SEAT), the tracker now flips the
            # frame for upright detection and publishes an upright-correct centroid, so
            # arm-follow (joint1 pan to keep the person centered) steers the right way.
            # Running the arm-follow keeps the person in frame as the base maneuvers,
            # which reduces losses.
            self.subtask_manager.nav.follow_person(True)
            self.subtask_manager.manipulation.follow_person(True)

            # Keep following until the guest says a stop keyword. The duration cap is
            # a safety net so a missed "stop" never traps the robot in follow mode.
            # Re-lock the tracker only when nav gives up.
            follow_start = time.time()
            relocks = 0
            while self.running_task:
                status, _ = self.subtask_manager.hri.interpret_keyword(
                    FOLLOW_STOP_KEYWORDS, timeout=FOLLOW_LISTEN_TIMEOUT, play_chime=False
                )
                if status == Status.EXECUTION_SUCCESS:
                    break
                if time.time() - follow_start > FOLLOW_MAX_DURATION:
                    Logger.warn(self, "Follow person timed out without a stop keyword")
                    break
                follow_status = self.subtask_manager.nav.follow_status()
                lost_for = self.subtask_manager.nav.follow_lost_for()
                if follow_status == "gave_up" or lost_for > FOLLOW_RELOCK_AFTER_S:
                    Logger.warn(self, f"Follow lost the guest ({follow_status}, {lost_for:.0f}s)")
                    relocks += 1
                    if relocks > FOLLOW_RELOCK_TRIES or not self._relock_person():
                        self.subtask_manager.hri.say(
                            "I could not find you again, so I will stop following.", wait=True
                        )
                        break

            # Stop arm-follow, nav-follow AND the tracker before leaving the bag.
            self.subtask_manager.nav.follow_person(False)
            self.subtask_manager.manipulation.follow_person(False)
            self.subtask_manager.vision.track_person(False)
            self._move_arm_cleared("nav_carry_bag_pose" if self.carrying_bag else "nav_pose")
            self.subtask_manager.hri.say("Okay, I will stop following you.", wait=False)

            self.current_state = HRIC_TM.TaskStates.LEAVE_BAG

        elif self.current_state == HRIC_TM.TaskStates.LEAVE_BAG:
            self._track_state_change(HRIC_TM.TaskStates.LEAVE_BAG)
            self.subtask_manager.vision.deactivate_face_recognition()
            self.subtask_manager.hri.say("I will now place your bag on the floor.")
            self.subtask_manager.manipulation.place_on_floor(
                named_position="scan_floor_carry_bag_pose"
            )
            self.subtask_manager.hri.publish_display_capture("Bag placed on the floor")
            self.carrying_bag = False
            self.subtask_manager.manipulation.move_to_position("nav_pose")
            self.current_state = HRIC_TM.TaskStates.END

        elif self.current_state == HRIC_TM.TaskStates.END:
            Logger.state(self, "Ending task")
            self._track_state_change(HRIC_TM.TaskStates.END)
            self.subtask_manager.vision.deactivate_face_recognition()

            # Generate final timing report
            total_task_time = (datetime.now() - self.total_start_time).total_seconds()
            Logger.info(self, "=== FINAL TIMING REPORT ===")
            Logger.info(self, f"Total task time: {total_task_time:.2f} seconds")

            # Sort states by time spent (descending)
            sorted_states = sorted(self.state_times.items(), key=lambda x: x[1], reverse=True)

            for state, time_spent in sorted_states:
                percentage = (time_spent / total_task_time) * 100
                Logger.info(self, f"{state}: {time_spent:.2f}s ({percentage:.1f}%)")

            Logger.info(self, "=== END TIMING REPORT ===")

            self.subtask_manager.hri.say("I have finished my task, I will rest now.")
            self.subtask_manager.manipulation.follow_face(False)
            self.running_task = False

        elif self.current_state == HRIC_TM.TaskStates.DEBUG:
            Logger.state(self, "Debugging task")
            self._track_state_change(HRIC_TM.TaskStates.DEBUG)
            self.subtask_manager.hri.say("Debugging task.")
            self.current_state = HRIC_TM.TaskStates.END


def main(args=None):
    rclpy.init(args=args)
    node = HRIC_TM()

    try:
        while rclpy.ok() and node.running_task:
            rclpy.spin_once(node, timeout_sec=0.1)
            node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
