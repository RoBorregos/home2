#!/usr/bin/env python3

"""
Human Robot Interaction Challenge as a behaviour tree driven by task_manager/config/tasks/hric.json.
Debug: -p start_at:=guest_1|guest_2|introduction|bag -p state_file:=<snapshot.json>
-p mock_areas:=navigation,vision -p step:=true -p spec_file:=<hric.json> -p time_limit:=420.0
"""

import json
import time
from dataclasses import asdict, dataclass, field
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from frida_constants.vision_constants import FACE_RECOGNITION_IMAGE, IMAGE_TOPIC_HRIC
from rclpy.node import Node

from task_manager.utils.bt import Action, RunLog, TreeRunner, optional, sequence
from task_manager.utils.logger import Logger
from task_manager.utils.status import Status
from task_manager.utils.subtask_manager import SubtaskManager
from task_manager.utils.task import Task
from task_manager.utils.time_budget import Priority, Step, TimeBudget

OK = Status.EXECUTION_SUCCESS
ATTEMPT_LIMIT = 5
DOOR_WAIT_TIMEOUT = 15.0
HOT_DRINKS = "fanta, water, lipton, coca-cola, soda, lemonade, pepsi, orange juice, milk, sidral mundet, iced tea, coke, red bull, soju"


@dataclass
class Guest:
    name: str
    drink: str = "Unknown"
    description: str = ""


@dataclass
class HRICState:
    """What the task remembers; dumped after every leaf and loadable with state_file."""

    guests: list = field(default_factory=lambda: [Guest("Guest 1"), Guest("Guest 2")])
    carrying_bag: bool = False

    @classmethod
    def from_dict(cls, d: dict) -> "HRICState":
        return cls(**{**d, "guests": [Guest(**g) for g in d["guests"]]})


def load_spec(path: str = "") -> dict:
    """Task rules from the spec JSON (defaults to the installed one)."""
    if not path:
        share = Path(get_package_share_directory("task_manager"))
        path = share / "config" / "tasks" / "hric.json"
    return json.loads(Path(path).read_text())


class HRIC:
    """Task tree; every step is optional so a failure never stops the challenge."""

    PHASES = ("start", "guest_1", "guest_2", "introduction", "bag")

    def __init__(self, sm, spec: dict, state: HRICState, node, clock=time.time):
        self.sm = sm
        self.spec = spec
        self.state = state
        self.node = node
        self.clock = clock
        self.time_limit = spec["time_limit_s"]
        self.chain: list[Step] = []
        self.budget: TimeBudget | None = None

    # ── Time budget ──

    def start_budget(self):
        self.budget = self.sm.hri.budget = TimeBudget(self.time_limit, self.chain, self.clock)

    def enter_step(self, name: str):
        """Show the step on the display and move the budget to it."""
        self.sm.hri.publish_display_step(name)
        if self.budget:
            drift = self.budget.enter(name)
            Logger.info(
                self.node,
                f"Budget: {self.budget.remaining():.0f}s left, "
                f"{'behind' if drift > 0 else 'ahead of'} plan by {abs(drift):.0f}s",
            )

    def can_spend(self) -> bool:
        """Extra work inside a step (waits, searches) goes on only while the budget affords it."""
        return not self.budget or self.budget.allows(Priority.HIGH, 1.0, extra=True)

    def skip(self, name: str) -> bool:
        """Whether the running step no longer fits in the time left."""
        rule = self.spec["steps"][name]
        if not self.budget or self.budget.allows(Priority[rule["priority"]], rule["estimate"]):
            return False
        Logger.warn(self.node, f"Out of time, skipping step {name}")
        return True

    # ── Helpers ──

    def view_pose(self, empty_pose: str) -> str:
        return "front_stare_carry_bag" if self.state.carrying_bag else empty_pose

    def navigate_to(self, location: str, sublocation: str = "", say: bool = False) -> Status:
        self.sm.vision.deactivate_face_recognition()
        self.sm.manipulation.follow_face(False)
        self.sm.manipulation.clear_collision_objects()
        self.sm.composite.move_arm_cleared("nav_pose")
        if self.state.carrying_bag:
            self.sm.composite.move_arm_cleared("nav_carry_bag_pose")
        if say:
            self.sm.hri.say(
                f"I'll guide you to the {location}. Please follow me.",
                wait=False,
                priority=Priority.LOW,
            )
        return self.sm.nav.move_to_location(location, sublocation)

    def ask(self, question: str, query: str, hotwords: str):
        return self.sm.hri.ask_and_confirm(
            question=question,
            query=query,
            context=f"The question '{question}' was asked, full_text corresponds to the response.",
            initial_prompt=f"The question '{question}' was asked",
            retries=5,
            hotwords=hotwords,
            priority=Priority.HIGH,
        )

    def set_description(self, status, description: str):
        """Async result of describe_person: rewrite it as one spoken sentence."""
        guest = self.state.guests[0]
        guest.description = description
        if status != OK or not description:
            return
        future = self.sm.hri.answer_with_context(
            question=(
                "Convert these physical attributes into a single fluent English sentence "
                "suitable for describing a person in spoken speech. Start with 'They are'. "
                "Do not use semicolons or list formatting."
            ),
            context=description,
            is_async=True,
        )

        def callback(f):
            guest.description = f.result()[1] or description
            Logger.info(self.node, f"Description for {guest.name}: {guest.description}")

        future.add_done_callback(callback)

    # ── Leaves ──

    def wait_for_button(self) -> Status:
        self.sm.hri.say("Press the start button to begin.", wait=False)
        while not (self.sm.hri.start_button_clicked or self.sm.hri.mock_data):
            rclpy.spin_once(self.node, timeout_sec=0.1)
        self.start_budget()
        return OK

    def wait_for_door(self) -> Status:
        hri = self.sm.hri
        hri.say("Waiting for someone at the door.", wait=True)
        self.sm.composite.wait(2)
        # Armed only here so party speech or the robot's own audio never fire a false event
        hri.arm_door_detection(True)
        hri.door_event_detected = False
        hri.last_door_event = ""
        deadline = self.clock() + DOOR_WAIT_TIMEOUT
        while not hri.door_event_detected and self.clock() < deadline and self.can_spend():
            rclpy.spin_once(self.node, timeout_sec=0.1)
        hri.arm_door_detection(False)

        heard = hri.door_event_detected
        if heard:
            hri.say("I heard someone at the door. Referee, please open it.", wait=True)
        else:
            hri.say("I did not hear the doorbell. Referee, please open the door.", wait=True)
        self.sm.composite.wait(3)
        return OK if heard else Status.TIMEOUT

    def go_to_entrance(self) -> Status:
        self.sm.manipulation.open_gripper()
        self.sm.hri.say("I'm going to the entrance to greet the guest.", wait=False)
        return self.navigate_to(*self.spec["entrance"])

    def wait_for_guest(self) -> Status:
        self.sm.vision.deactivate_face_recognition()
        while True:
            self.sm.manipulation.move_to_position("front_stare")
            self.sm.composite.wait(1)
            self.sm.hri.publish_display_topic(IMAGE_TOPIC_HRIC)
            if self.sm.vision.detect_person(timeout=10) == OK:
                return OK
            self.sm.hri.say("I am waiting for a guest.")

    def greet(self, guest: Guest) -> Status:
        self.sm.vision.activate_face_recognition()
        self.sm.vision.follow_by_name("area")
        self.sm.manipulation.follow_face(True)
        self.sm.composite.wait(1)
        self.sm.hri.publish_display_topic(FACE_RECOGNITION_IMAGE)
        self.sm.hri.say("Hi, I'm Frida, your receptionist. Please answer loudly.")
        name_status, name = self.ask("What is your name?", "name", self.sm.hri.names_hotwords)
        if name_status == OK:
            guest.name = name
        drink_status, drink = self.ask("What is your favorite drink?", "LLM_drink", HOT_DRINKS)
        if drink_status == OK:
            guest.drink = drink
        Logger.info(self.node, f"Guest name: {guest.name}, Guest drink: {guest.drink}")
        self.sm.hri.say(f"Nice to meet you, {guest.name}.")
        return drink_status if name_status == OK else name_status

    def save_face(self, guest: Guest, describe: bool) -> Status:
        text = "Please stand still and look at me so I can remember your face."
        for _ in range(ATTEMPT_LIMIT):
            self.sm.hri.say(text)
            status = self.sm.vision.save_face_name(guest.name)
            if status == OK:
                break
            text = "Please come closer and look at my camera."
        self.sm.hri.say("I have saved your face.")
        self.sm.manipulation.follow_face(False)
        if describe:
            self.sm.vision.describe_person(self.set_description)
        return status

    def show_video(self) -> Status:
        if self.skip("show_video_take_bag"):
            return OK
        self.sm.hri.publish_display_topic("take_bag.mp4")
        self.sm.hri.say(
            "I'll take your bag for the host. My display shows how to hand it to me.", wait=True
        )
        self.sm.composite.wait(6)
        return OK

    def take_bag(self, guest: Guest) -> Status:
        self.sm.vision.deactivate_face_recognition()
        status = self.sm.composite.receive_from_hand("bag", attempts=ATTEMPT_LIMIT)
        self.state.carrying_bag = True
        self.sm.hri.publish_display_capture(f"Bag taken from {guest.name}")
        self.sm.composite.wait(3)
        first = self.state.guests[0]
        self.sm.hri.say(
            f"Please follow me to the living room, where {first.name} is waiting. {first.description}.",
            wait=False,
        )
        return status

    def find_seat(self) -> Status:
        self.sm.hri.say("Let me find a free seat for you.", wait=False, priority=Priority.LOW)
        self.sm.vision.deactivate_face_recognition()
        self.sm.composite.wait(1)
        self.sm.hri.publish_display_topic(IMAGE_TOPIC_HRIC)
        self.sm.manipulation.move_to_position(self.view_pose("front_low_stare"), velocity=0.5)
        if self.state.carrying_bag:
            self.sm.vision.camera_upside_down(True)
        for seat_angle in self.spec["seat_angles"]:
            self.sm.manipulation.pan_to(seat_angle)
            self.sm.composite.wait(1)
            status, angle = self.sm.vision.find_seat()
            if status == OK:
                break
        self.sm.manipulation.pan_to(angle)
        self.sm.hri.say("Please take a seat where my arm points at.", wait=False)
        self.sm.manipulation.point(15)
        return status

    def introduce(self) -> Status:
        first, second = self.state.guests
        self.sm.vision.activate_face_recognition()
        self.sm.composite.wait(1)
        self.sm.hri.publish_display_topic(FACE_RECOGNITION_IMAGE)

        # The second guest just sat down in front
        self.introduce_to(second, first)
        self.sm.hri.publish_display_capture(
            f"Introduced {first.name} to {second.name}",
            FACE_RECOGNITION_IMAGE,
            {"guest": first.name, "drink": first.drink},
        )
        self.sm.manipulation.follow_face(False)

        self.sm.hri.say(f"{first.name} please look at me so I can identify you.")
        self.sm.manipulation.move_to_position(self.view_pose("front_stare"))
        found = self.look_for(first.name)
        self.introduce_to(first, second, settle=2)
        self.sm.manipulation.follow_face(False)
        return OK if found else Status.TARGET_NOT_FOUND

    def introduce_to(self, listener: Guest, other: Guest, settle: float = 0):
        self.sm.vision.follow_by_name(listener.name)
        self.sm.manipulation.follow_face(True)
        self.sm.composite.wait(settle)
        self.sm.hri.say(
            f"{listener.name}, this is {other.name}, their favorite drink is {other.drink}.",
            wait=True,
        )

    def look_for(self, name: str) -> bool:
        """Pan over the seats until the face shows up."""
        for angle in self.spec["seat_angles"]:
            if not self.can_spend():
                return False
            self.sm.manipulation.pan_to(angle)
            for _ in range(ATTEMPT_LIMIT):
                if not self.can_spend():
                    return False
                if self.sm.vision.isPerson(name):
                    self.sm.hri.publish_display_capture(
                        f"Identified {name} for introduction", FACE_RECOGNITION_IMAGE
                    )
                    return True
                self.sm.composite.wait(1)
        return False

    def follow_host(self) -> Status:
        if self.skip("follow_person"):
            return OK
        self.sm.vision.deactivate_face_recognition()
        if self.spec["follow_host"]:
            end_pose = "nav_carry_bag_pose" if self.state.carrying_bag else "nav_pose"
            return self.sm.composite.follow_until_stopped(
                self.view_pose("front_low_stare"), end_pose
            )

        question = "Where would you like me to go?"
        status, destination = self.sm.hri.ask_and_confirm(
            question=question,
            query="location",
            context=f"The question '{question}' was asked, extract the location from the response.",
            initial_prompt=f"The question '{question}' was asked",
            retries=3,
            always_confirm=True,
            priority=Priority.LOW,
        )
        if status != OK or not destination:
            self.sm.hri.say("I could not understand the destination. I will stay here.", wait=False)
            return Status.TARGET_NOT_FOUND
        self.sm.hri.say(f"Okay, I will navigate to the {destination}.", wait=False)
        return self.navigate_to(destination)

    def leave_bag(self) -> Status:
        self.sm.vision.deactivate_face_recognition()
        self.sm.hri.say("I will now place your bag on the floor.")
        status = self.sm.manipulation.place_on_floor(named_position="scan_floor_carry_bag_pose")
        self.sm.hri.publish_display_capture("Bag placed on the floor")
        self.state.carrying_bag = False
        self.sm.manipulation.move_to_position("nav_pose")
        return status

    def end(self) -> Status:
        self.sm.vision.deactivate_face_recognition()
        self.sm.hri.say("I have finished my task, I will rest now.")
        return self.sm.manipulation.follow_face(False)

    # ── Tree ──

    def receive_guest(self, idx: int) -> list:
        guest, first = self.state.guests[idx], idx == 0
        return [
            Action("wait_for_door", self.wait_for_door),
            Action("start", self.go_to_entrance),
            Action("wait_for_guest", self.wait_for_guest),
            Action("greeting", lambda: self.greet(guest)),
            Action("save_face", lambda: self.save_face(guest, describe=first)),
        ]

    def seat_guest(self, say: bool) -> list:
        seats = self.spec["seats"]
        return [
            Action("navigate_to_living_room", lambda: self.navigate_to(*seats, say=say)),
            Action("find_seat", self.find_seat),
        ]

    def build_tree(self, start_at: str = "start"):
        """Tree from a phase on; its leaves in order are also the time budget's plan."""
        phases = {
            "start": [Action("wait_for_button", self.wait_for_button)],
            "guest_1": [
                *self.receive_guest(0),
                *self.seat_guest(say=True),
                Action("navigate_to_wait_area", lambda: self.navigate_to(*self.spec["wait_area"])),
            ],
            "guest_2": [
                *self.receive_guest(1),
                Action("show_video_take_bag", self.show_video),
                Action("take_bag", lambda: self.take_bag(self.state.guests[1])),
                *self.seat_guest(say=False),
            ],
            "introduction": [Action("introduction", self.introduce)],
            "bag": [
                Action("follow_person", self.follow_host),
                Action("take_bag_deliver", self.leave_bag),
                Action("end", self.end),
            ],
        }
        if start_at not in phases:
            raise ValueError(f"start_at must be one of {self.PHASES}")
        names = self.PHASES[self.PHASES.index(start_at) :]
        steps = self.spec["steps"]
        self.chain = [
            Step(leaf.name, rule["estimate"], Priority[rule["priority"]])
            for name in names
            for leaf in phases[name]
            if (rule := steps.get(leaf.name))
        ]
        return sequence("hric", *(sequence(name, *map(optional, phases[name])) for name in names))


class HRIC_TM(Node):
    """ROS entry: params, subtask manager and the tree runner."""

    def __init__(self):
        super().__init__("hric_task_manager")
        mock = self.declare_parameter("mock_areas", "").value
        self.start_at = self.declare_parameter("start_at", "start").value
        state_file = self.declare_parameter("state_file", "").value
        spec = load_spec(self.declare_parameter("spec_file", "").value)
        self.step = self.declare_parameter("step", False).value
        self.log_dir = self.declare_parameter("log_dir", "~/.ros/hric_runs").value

        mock_areas = [a.strip() for a in mock.split(",") if a.strip()]
        self.sm = SubtaskManager(self, task=Task.HRIC, mock_areas=mock_areas)
        state = HRICState()
        if state_file:
            state = HRICState.from_dict(json.loads(Path(state_file).read_text()))
        # Node clock so the time budget follows /clock under use_sim_time
        self.hric = HRIC(
            self.sm, spec, state, self, clock=lambda: self.get_clock().now().nanoseconds / 1e9
        )
        self.hric.time_limit = self.declare_parameter("time_limit", spec["time_limit_s"]).value

        self.sm.manipulation.move_to_position("nav_pose")
        # Face recognition starts off, activated only when needed
        self.sm.vision.deactivate_face_recognition()
        self.sm.vision.camera_upside_down(False)
        Logger.info(self, "HRICTaskManager has started.")

    def run(self):
        hric = self.hric
        tree = hric.build_tree(self.start_at)
        if self.start_at != "start":
            hric.start_budget()
        log = RunLog(
            self.log_dir,
            snapshot=lambda: asdict(hric.state),
            on_leaf=hric.enter_step,
            step=self.step,
        )
        # No time stop: the budget drops optional work and MUST steps always run
        runner = TreeRunner(tree, log, should_stop=lambda: not rclpy.ok())
        runner.run(spin=lambda: rclpy.spin_once(self, timeout_sec=0.0))
        Logger.info(self, f"=== FINAL TIMING REPORT === log in {log.dir}")
        for name, seconds in log.report():
            Logger.info(self, f"{name}: {seconds:.1f}s")


def main(args=None):
    rclpy.init(args=args)
    node = HRIC_TM()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
