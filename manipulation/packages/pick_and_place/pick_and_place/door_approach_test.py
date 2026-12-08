#!/usr/bin/env python3
"""Door approach test, no nav: with the base already where OPEN_DOOR grasps, approach the handle or run the whole OPEN_DOOR as the core does, jog the arm under the door's effort guard, and print every guard trip."""

import math
import threading
import time
from dataclasses import replace

import numpy as np
import rclpy
from rcl_interfaces.srv import GetParameters
from frida_constants.manipulation_constants import (
    DOOR_HANDLE_STARE_POSE,
    FAST_VELOCITY,
    GRIPPER_REACH,
    SHELF_SURVEY_SETTLE,
)
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter, parameter_value_to_python
from rclpy.signals import SignalHandlerOptions

from pick_and_place.pipelines import door, door_swing
from pick_and_place.pipelines.errors import PickAborted, PickHardwareError
from pick_and_place.robot.arm import RobotArm
from pick_and_place.robot.perception import Perception

# link_base directions: -y pushes the door, +x is the robot's left
MOVES = {
    "push": door.PUSH,
    "pull": door.PULL,
    "up": -door.DOWN,
    "down": door.DOWN,
    "left": np.array([1.0, 0.0, 0.0]),
    "right": np.array([-1.0, 0.0, 0.0]),
}
JOG_DISTANCE = 30.0  # mm when none is typed
CORE_NODE = "/manipulation_core"
# Read from the core before every run, so OPEN_DOOR's settings need not be passed by hand
CORE_PARAMETERS = (
    "door_width",
    "door_swing_mode",
    "door_hinge_side",
    "geometric_tip_offset",
)


class DoorApproachTest(Node):
    def __init__(self):
        super().__init__("door_approach_test")
        self.callback_group = ReentrantCallbackGroup()
        # manipulation_core's defaults, used when it does not answer
        self.declare_parameter("door_width", door_swing.DOOR_WIDTH)
        self.declare_parameter("door_swing_mode", door.SWING_MODE)
        self.declare_parameter("door_hinge_side", door_swing.AUTO_SIDE)
        self.declare_parameter("geometric_tip_offset", -GRIPPER_REACH)
        self._core_client = self.create_client(
            GetParameters,
            f"{CORE_NODE}/get_parameters",
            callback_group=self.callback_group,
        )
        self.arm = RobotArm(self)
        report_trips(self.arm)
        self.perception = Perception(self)
        self.side = None  # hinge side of the last handle seen
        self.unpress = None  # undoes the lever press

    def sync(self) -> None:
        """Take manipulation_core's door settings, keeping this node's own when it does not answer."""
        values = {}
        if self._core_client.wait_for_service(timeout_sec=1.0):
            request = GetParameters.Request(names=list(CORE_PARAMETERS))
            future = self._core_client.call_async(request)
            if self.arm.wait_for_future(future, timeout=5) and future.result():
                answer = zip(CORE_PARAMETERS, future.result().values)
                values = {n: parameter_value_to_python(v) for n, v in answer}
        self.set_parameters(
            [Parameter(n, value=v) for n, v in values.items() if v is not None]
        )
        source = CORE_NODE if values else f"defaults ({CORE_NODE} not answering)"
        settings = ", ".join(
            f"{n}={self.get_parameter(n).value}" for n in CORE_PARAMETERS
        )
        print(f"Door settings from {source}: {settings}")

    def open_door(self) -> bool:
        """The whole OPEN_DOOR with no base, as manipulation_core runs it: approach, grasp, press the lever, push, else pull, let go."""
        self.sync()
        return door.execute(
            self.arm,
            self.perception,
            None,
            float(self.get_parameter("door_width").value),
            self.get_parameter("door_swing_mode").value,
            self.get_parameter("door_hinge_side").value,
        )

    def approach(self) -> bool:
        """OPEN_DOOR up to the grasp without lining the base up: stare, detect, pre-grasp, guarded approach."""
        self.sync()
        arm, perception = self.arm, self.perception
        arm.set_context("door_approach_test")
        with arm.phase("door_handle_stare"):
            if not arm.move_to_named_position(
                DOOR_HANDLE_STARE_POSE, velocity=FAST_VELOCITY
            ):
                print(f"Could not reach {DOOR_HANDLE_STARE_POSE}")
                return False
        time.sleep(SHELF_SURVEY_SETTLE)
        with arm.phase("detect_door_handle"):
            seed = door.vision_point(perception)
            handle = perception.detect_door_handle(seed=seed)
            if handle is None and seed is not None:
                handle = perception.detect_door_handle()
        if handle is None:
            print("No door handle found")
            return False
        print(f"Door handle {door.describe(handle)}")
        side = self.get_parameter("door_hinge_side").value
        self.side = (
            door_swing.hinge_side(handle) if side == door_swing.AUTO_SIDE else side
        )
        mode = self.get_parameter("door_swing_mode").value
        spot = door_swing.grasp_spot(mode, self.side)
        dx, dy, yaw = door_swing.alignment(handle, spot)
        off = door_swing.alignment_needed(handle, spot)
        print(
            f"Hinge {self.side}, {mode}: OPEN_DOOR would move the base {dx * 1000:.0f} mm ahead, {dy * 1000:.0f} mm left, {math.degrees(yaw):.1f} deg {'(not done here, no nav)' if off else '(within tolerance)'}"
        )
        with arm.phase("choose_grasp"):
            choice = door.choose_grasp(arm, door.grasp_poses(arm, handle))
        if choice is None:
            print("No door grasp candidate passed the checks")
            return False
        label, joints = choice
        arm.open_gripper(settle_s=0.0)
        if not arm.move_joints(joints, velocity=door.GRASP_VELOCITY):
            print(f"Door pre-grasp ({label}): the joint move failed")
            return False
        result = arm.force_guarded_descent(door.APPROACH_GUARD, door.APPROACH)
        return result.descended_m > 0.0

    def jog(self, name: str, distance: float) -> None:
        """Drive ``distance`` m along MOVES[name] under the push/pull guard (OPEN_GUARD)."""
        guard = replace(door.OPEN_GUARD, max_descent=distance)
        self.arm.force_guarded_descent(guard, MOVES[name])


def report_trips(arm) -> None:
    """Make every guarded move of ``arm``, the door pipeline's own included, print whether it tripped."""
    guarded = arm.force_guarded_descent

    def force_guarded_descent(guard, direction=(0.0, 0.0, -1.0)):
        result = guarded(guard, direction)
        report(result, guard, direction)
        return result

    arm.force_guarded_descent = force_guarded_descent


def report(result, guard, direction) -> None:
    """Print whether a guarded move tripped the effort guard."""
    name = next(
        (n for n, v in MOVES.items() if np.allclose(v, direction)),
        np.round(direction, 2).tolist(),
    )
    moved = f"{result.descended_m * 1000:.0f}"
    if guard.max_descent is not None:
        moved += f" of {guard.max_descent * 1000:.0f}"
    if result.contact:
        print(
            f">>> EFFORT GUARD TRIPPED: {name} stopped after {moved} mm (joint and N in the [ForceGuard] CONTACT log above)"
        )
    else:
        print(f"No trip: {name} moved {moved} mm")


def menu() -> None:
    g = door.OPEN_GUARD
    print("\nDoor approach test (no nav): the base must already face the door")
    print("-1. Approach the handle as OPEN_DOOR (stare, detect, pre-grasp, guarded)")
    print("-2. Close gripper (OPEN_DOOR closes it right after the approach)")
    print("-3. Open gripper")
    print("-4. Press the lever (as OPEN_DOOR)")
    print("-5. Let the lever back up")
    print("-6. Door handle stare pose")
    print(
        "-7. Whole OPEN_DOOR, no base: approach, grasp, press, push, else pull, let go"
    )
    print(
        f"<{'|'.join(MOVES)}> [mm]: guarded jog, default {JOG_DISTANCE:.0f}, at most {door.OPEN_DISTANCE * 1000:.0f}"
    )
    print(
        f"   guard: {g.descent_speed:.0f} mm/s, trips on a {g.jump_trip} N jump or {g.hard_ceiling} N rise, ignores joints {[j + 1 for j in g.ignore_joints]}, blind the first {g.contact_settle:.1f} s"
    )
    print(
        f"q. Quit (Ctrl-C stops a move; -1/-7 read the door settings from {CORE_NODE})"
    )


def run(node: DoorApproachTest, choice: str) -> None:
    arm = node.arm
    words = choice.split()
    if choice == "-1":
        node.unpress = None
        print("Approach done" if node.approach() else "Approach stopped; see the log")
    elif choice == "-2":
        arm.close_gripper()
    elif choice == "-3":
        arm.open_gripper()
    elif choice == "-4":
        node.unpress = door.press_lever(arm, node.side or door_swing.HINGE_SIDE)
        print("Lever pressed" if node.unpress else "Lever press failed")
    elif choice == "-5":
        if node.unpress is not None and node.unpress():
            node.unpress = None
            print("Lever back up")
        else:
            print("No lever press to undo, or it failed")
    elif choice == "-6":
        if not arm.move_to_named_position(
            DOOR_HANDLE_STARE_POSE, velocity=FAST_VELOCITY
        ):
            print(f"Could not reach {DOOR_HANDLE_STARE_POSE}")
    elif choice == "-7":
        node.unpress = None
        print(
            "Door opened (no swing without the base)"
            if node.open_door()
            else "Open door stopped; see the log"
        )
    elif words and words[0] in MOVES:
        try:
            mm = float(words[1]) if len(words) > 1 else JOG_DISTANCE
        except ValueError:
            print("Distance in mm, e.g. 'push 40'")
            return
        node.jog(words[0], min(abs(mm), door.OPEN_DISTANCE * 1000) / 1000.0)
    else:
        print("Invalid choice")


def main(args=None):
    # No rclpy SIGINT handler: Ctrl-C mid-move unwinds into the velocity mode's restore of mode 1
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = DoorApproachTest()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    try:
        while rclpy.ok():
            menu()
            choice = input("\nEnter your choice: ").strip().lower()
            if choice == "q":
                break
            try:
                run(node, choice)
            except KeyboardInterrupt:
                print("Stopped")
            except (PickAborted, PickHardwareError) as error:
                print(f"Stopped: {error}")
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
