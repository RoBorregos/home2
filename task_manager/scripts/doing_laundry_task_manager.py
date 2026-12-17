#!/usr/bin/env python3

"""
Doing Laundry as a behaviour tree driven by task_manager/config/tasks/laundry.json.
Debug: -p start_at:=basket|basket_clothes|washer_clothes -p state_file:=<snapshot.json>
-p mock_areas:=navigation,vision -p step:=true -p spec_file:=<laundry.json>
"""

import json
import time
from dataclasses import asdict, dataclass, field
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node

from frida_constants.manipulation_constants import CLOTHES_BASKET_EXIT_HEIGHT
from task_manager.utils.bt import Action, ForEach, RunLog, TreeRunner, optional, retry, sequence
from task_manager.utils.colored_logger import CLog
from task_manager.utils.status import Status
from task_manager.utils.subtask_manager import SubtaskManager
from task_manager.utils.task import Task

OK = Status.EXECUTION_SUCCESS


@dataclass
class Load:
    source: str  # basket | washer
    status: str = "pending"  # pending | picked | placed | skipped


@dataclass
class LaundryState:
    """What the task remembers; dumped after every leaf and loadable with state_file."""

    started_at: float | None = None
    location: str | None = None
    holding: str | None = None  # basket | clothes
    basket_point: list | None = None  # map [x, y]
    loads: list = field(default_factory=list)

    @classmethod
    def from_dict(cls, d: dict) -> "LaundryState":
        d = dict(d)
        d["loads"] = [Load(**load) for load in d.get("loads", [])]
        return cls(**d)


def load_spec(path: str = "") -> dict:
    """Task rules from the spec JSON (defaults to the installed one)."""
    if not path:
        share = Path(get_package_share_directory("task_manager"))
        path = share / "config" / "tasks" / "laundry.json"
    return json.loads(Path(path).read_text())


class DoingLaundry:
    """Task tree; leaf names match the laundry display steps."""

    PHASES = ("start", "basket", "basket_clothes", "washer_clothes")

    def __init__(self, sm, spec: dict, state: LaundryState, node, clock=time.time):
        self.sm = sm
        self.spec = spec
        self.state = state
        self.node = node
        self.clock = clock
        if not state.loads:
            state.loads = [Load("basket") for _ in range(spec["basket_loads"])]
            state.loads += [Load("washer") for _ in range(spec["washer_loads"])]

    def elapsed(self) -> float:
        return 0.0 if self.state.started_at is None else self.clock() - self.state.started_at

    def say(self, text: str) -> Status:
        self.sm.hri.say(text, wait=False)
        return OK

    def placed(self, source: str) -> int:
        return sum(x.source == source and x.status == "placed" for x in self.state.loads)

    def retried(self, name: str, fn):
        return retry(Action(name, fn), self.spec["attempts"])

    # ── Leaves ──

    def wait_start(self) -> Status:
        self.sm.manipulation.move_to_position("nav_pose")
        self.say("Waiting for the start button.")
        while not (self.sm.hri.start_button_clicked or self.sm.hri.mock_data):
            rclpy.spin_once(self.node, timeout_sec=0.1)
        self.say("Waiting for the door to open.")
        while self.sm.nav.check_door()[0] != OK:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        self.state.started_at = self.clock()
        return OK

    def go(self, place: str, dock: bool = False) -> Status:
        if self.state.location == place:
            return OK
        status = self.sm.composite.navigate_and_dock(
            place, dock=dock, room=self.spec["room"], carrying=self.state.holding is not None
        )
        self.state.location = place if status == OK else None
        return status

    def scan_basket(self) -> Status:
        self.say("Looking for the laundry basket.")
        status, dets = self.sm.vision.detect_objects(label="laundry_basket", timeout=5)
        if status != OK or not dets:
            return Status.TARGET_NOT_FOUND
        # Projected now: a camera-frame point goes stale once the arm moves
        point = self.sm.nav.to_map_point(min(dets, key=lambda d: d.distance).point3d)
        if point is None:
            return Status.EXECUTION_ERROR
        self.state.basket_point = [point.point.x, point.point.y]
        return OK

    def approach_basket(self) -> Status:
        """Stop parallel to the detected basket, with it on the robot's right."""
        self.say("Approaching the laundry basket.")
        self.sm.manipulation.move_to_position("nav_pose")
        self.state.location = None
        status, _ = self.sm.nav.approach_point(
            self.state.basket_point,
            standoff=self.spec["basket_standoff_m"],
            align="right",
            final_distance=self.spec["basket_side_distance_m"],
        )
        return status

    def pick_basket(self) -> Status:
        self.say("Picking up the laundry basket.")
        status = self.sm.manipulation.pick_object("laundry_basket")
        if status == OK:
            self.state.holding = "basket"
            self.sm.hri.publish_display_capture("Picked laundry basket")
        return status

    def unload_basket(self) -> Status:
        status = self.sm.manipulation.open_gripper()
        if status != OK:
            return status
        self.state.holding = None
        self.say("Basket delivered to the table.")
        self.sm.hri.publish_display_capture("Basket delivered to table")
        lifted = self.sm.manipulation.move_arm_vertical(CLOTHES_BASKET_EXIT_HEIGHT, descend=False)
        if lifted != OK:
            CLog.manip(self.node, "PLACE", "Could not lift the arm off the basket.", level="warn")
        self.sm.manipulation.move_to_position("look_side_low_stare")
        self.sm.composite.wait(2.0)
        return OK

    def free_gripper(self) -> Status:
        """Put down whatever is held; the next pick opens the gripper and would drop it."""
        if not self.state.holding:
            return OK
        has_basket = self.state.holding == "basket"
        status = self.go(self.spec["table"], dock=has_basket)
        if status != OK:
            return status
        return self.unload_basket() if has_basket else self.place_clothes()

    def pick_clothes(self, load: Load) -> Status:
        source = "basket" if load.source == "basket" else "washing machine"
        self.say(f"Picking clothes from the {source}.")
        status = self.sm.manipulation.pick_object("clothes")
        if status == OK:
            load.status = "picked"
            self.state.holding = "clothes"
            self.sm.hri.publish_display_capture(
                f"Picked clothes from {source}", data={"round": self.placed(load.source) + 1}
            )
        return status

    def place_clothes(self, load: Load | None = None) -> Status:
        self.say("Placing clothes on the table.")
        self.sm.manipulation.move_to_position("nav_carry_bag_pose")
        status = self.sm.manipulation.place(from_current=True)
        if status == OK:
            self.state.holding = None
            if load:
                load.status = "placed"
            self.sm.hri.publish_display_capture("Placed clothes on table")
        return status

    def close_washer(self) -> Status:
        # TODO(manipulation): push the door shut; this only keeps the gripper closed
        return self.sm.manipulation.close_gripper()

    # ── Loops ──

    def next_load(self, source: str):
        pending = (x for x in self.state.loads if x.source == source and x.status == "pending")
        return next(pending, None)

    @staticmethod
    def done(load: Load, ok: bool):
        if load.status != "placed":
            load.status = "skipped"

    def basket_load(self, load: Load):
        table = self.spec["table"]
        return sequence(
            "basket_load",
            Action("ensure_gripper_empty", self.free_gripper),
            self.retried("navigate_to_laundry_table", lambda: self.go(table)),
            self.retried("pick_clothes_basket", lambda: self.pick_clothes(load)),
            Action("place_clothes_table", lambda: self.place_clothes(load)),
        )

    def washer_load(self, load: Load):
        table, washer = self.spec["table"], self.spec["washer"]
        steps = [
            Action("ensure_gripper_empty", self.free_gripper),
            self.retried("navigate_to_laundry_machine", lambda: self.go(washer)),
            self.retried("pick_clothes_wm", lambda: self.pick_clothes(load)),
        ]
        last = [x for x in self.state.loads if x.source == "washer"][-1]
        if load is last:
            steps.append(optional(Action("close_laundry_machine", self.close_washer)))
        steps += [
            self.retried("navigate_to_table_with_clothes", lambda: self.go(table)),
            Action("place_clothes_table", lambda: self.place_clothes(load)),
        ]
        return sequence("washer_load", *steps)

    def deliver_basket(self):
        table, washer = self.spec["table"], self.spec["washer"]
        reach = sequence(
            "reach_basket",
            Action("start", lambda: self.go(washer)),
            self.retried("scan_for_basket", self.scan_basket),
            Action("navigate_to_basket", self.approach_basket),
        )
        return sequence(
            "deliver_basket",
            retry(reach, self.spec["attempts"]),
            self.retried("pick_laundry_basket", self.pick_basket),
            self.retried("navigate_to_laundry_table", lambda: self.go(table, dock=True)),
            Action("unload_laundry", self.unload_basket),
        )

    def loads_from(self, source: str, build):
        return ForEach(f"{source}_clothes", lambda: self.next_load(source), build, self.done)

    def build_tree(self, start_at: str = "start"):
        if start_at not in self.PHASES:
            raise ValueError(f"start_at must be one of {self.PHASES}")
        phases = self.PHASES[self.PHASES.index(start_at) :]
        children = []
        if "start" in phases:
            children.append(Action("wait_for_button", self.wait_start))
        # Clothes come out of the basket only once it is on the table; the washer runs regardless
        basket = [self.deliver_basket()] if "basket" in phases else []
        if "basket_clothes" in phases:
            basket.append(self.loads_from("basket", self.basket_load))
            children.append(optional(sequence("basket_phase", *basket)))
        children.append(self.loads_from("washer", self.washer_load))
        return sequence("doing_laundry", *children)


class DoingLaundryTM(Node):
    """ROS entry: params, subtask manager and the tree runner."""

    def __init__(self):
        super().__init__("doing_laundry_task_manager")
        mock = self.declare_parameter("mock_areas", "").value
        self.start_at = self.declare_parameter("start_at", "start").value
        state_file = self.declare_parameter("state_file", "").value
        spec_file = self.declare_parameter("spec_file", "").value
        self.step = self.declare_parameter("step", False).value
        self.log_dir = self.declare_parameter("log_dir", "~/.ros/laundry_runs").value

        mock_areas = [a.strip() for a in mock.split(",") if a.strip()]
        self.sm = SubtaskManager(self, task=Task.DOING_LAUNDRY, mock_areas=mock_areas)
        spec = load_spec(spec_file)
        state = LaundryState()
        if state_file:
            state = LaundryState.from_dict(json.loads(Path(state_file).read_text()))
        elif self.start_at == "basket_clothes":
            # This phase starts in front of the delivered basket
            state.location = spec["table"]
        # Node clock so the timers follow /clock under use_sim_time
        self.laundry = DoingLaundry(
            self.sm,
            spec,
            state,
            self,
            clock=lambda: self.get_clock().now().nanoseconds / 1e9,
        )
        CLog.fsm(self, "STATE", f"Laundry ready (start_at={self.start_at}, mock={mock_areas}).")

    def run(self):
        laundry = self.laundry
        if self.start_at != "start":
            # A snapshot's stamp comes from another run's clock
            laundry.state.started_at = laundry.clock()
        log = RunLog(
            self.log_dir,
            snapshot=lambda: asdict(laundry.state),
            on_leaf=self.sm.hri.publish_display_step,
            step=self.step,
        )
        runner = TreeRunner(laundry.build_tree(self.start_at), log)
        runner.run(spin=lambda: rclpy.spin_once(self, timeout_sec=0.0))
        self.sm.hri.publish_display_step("end")
        self.sm.hri.say("Laundry task finished. I will rest now.")
        if laundry.state.holding is None:
            self.sm.manipulation.move_to_position("nav_pose")
        CLog.fsm(self, "TIMER", f"Total {laundry.elapsed():.1f}s — log in {log.dir}")
        for name, seconds in log.report():
            CLog.fsm(self, "TIMER", f"{name}: {seconds:.1f}s")


def main(args=None):
    rclpy.init(args=args)
    node = DoingLaundryTM()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
