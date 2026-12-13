#!/usr/bin/env python3
"""Sim door task manager: drive to the door, open it with OPEN_DOOR, drive through it.

Uses the real NavigationTasks and the manipulation action, and scores from ground truth:
the door hinge angle (peak and final), how near the base came to the leaf, the hardest unintended robot contact
(door_sim's physics) and the robot's Gazebo pose on the far side of the wall.
With nav false (run.sh --door, no nav2) it only opens the door from where the robot stands.
"""

import math
import time

import rclpy
from frida_constants.manipulation_constants import MOVE_JOINTS_ACTION_SERVER
from frida_constants.xarm_configurations import NAV_POSE
from frida_interfaces.action import ManipulationAction, MoveJoints
from frida_interfaces.msg import ManipulationTask
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32
from sim_nav_task_manager import gazebo_pose
from task_manager.subtask_managers.nav_tasks import NavigationTasks
from task_manager.utils.status import Status
from task_manager.utils.task import Task

MANIPULATION_ACTION_SERVER = "/manipulation/manipulation_action_server"
# The door wall is the world plane x = 0; the robot starts at x > 0
THROUGH_X = -0.5
# Wall-clock limit as a multiple of a sim-time timeout, for a sim that stops publishing /clock
WALL_BACKSTOP = 10.0
OPEN_ANGLE = 80.0  # deg the door must reach to count as open


class SimDoorTM(Node):
    def __init__(self):
        super().__init__("sim_door_task_manager")
        self.before = self.declare_parameter("before", "door/pre_door").value.split("/")
        self.after = self.declare_parameter("after", "door/beyond_door").value.split(
            "/"
        )
        self.nav = self.declare_parameter("nav", True).value
        if self.nav:
            self.navigation = NavigationTasks(self, task=Task.DEBUG)
        self.manipulation = ActionClient(
            self, ManipulationAction, MANIPULATION_ACTION_SERVER
        )
        self.move_joints = ActionClient(self, MoveJoints, MOVE_JOINTS_ACTION_SERVER)
        # N of unintended contact (an arm link, the camera or the base on the door, frame or wall) that fails the run
        self.max_hit = self.declare_parameter("max_hit", 30.0).value
        self.hinge = self.final = self.hit = 0.0
        self.create_subscription(
            JointState, "/sim/door/joint_states", self._on_door, 10
        )
        self.create_subscription(
            Float32,
            "/sim/door/hit",
            lambda msg: setattr(self, "hit", max(self.hit, msg.data)),
            10,
        )
        self.clearance = math.inf
        self.create_subscription(
            Float32,
            "/sim/door/base_clearance",
            lambda msg: setattr(self, "clearance", min(self.clearance, msg.data)),
            10,
        )

    def _on_door(self, msg: JointState):
        self.final = msg.position[0]
        self.hinge = max(self.hinge, self.final)

    def wait_future(self, future, timeout: float):
        """Waits ``timeout`` s of sim time (a busy machine runs it slower than real time), with a wall backstop if the sim dies."""
        end = self.get_clock().now() + Duration(seconds=timeout)
        wall_end = time.time() + WALL_BACKSTOP * timeout
        while (
            not future.done()
            and self.get_clock().now() < end
            and time.time() < wall_end
        ):
            rclpy.spin_once(self, timeout_sec=0.1)
        return future.result() if future.done() else None

    def open_door(self) -> bool:
        if not self.manipulation.wait_for_server(timeout_sec=10.0):
            self.get_logger().error("Manipulation action server not available")
            return False
        goal = ManipulationAction.Goal()
        goal.task_type = ManipulationTask.OPEN_DOOR
        handle = self.wait_future(self.manipulation.send_goal_async(goal), 10.0)
        if handle is None or not handle.accepted:
            self.get_logger().error("OPEN_DOOR goal rejected")
            return False
        result = self.wait_future(handle.get_result_async(), 300.0)
        return bool(result is not None and result.result.success)

    def tuck_arm(self) -> bool:
        """Arm to the nav pose before driving through."""
        if not self.move_joints.wait_for_server(timeout_sec=10.0):
            return False
        goal = MoveJoints.Goal()
        goal.joint_names = list(NAV_POSE["joints"])
        goal.joint_positions = [math.radians(v) for v in NAV_POSE["joints"].values()]
        goal.velocity = 0.3
        handle = self.wait_future(self.move_joints.send_goal_async(goal), 10.0)
        if handle is None or not handle.accepted:
            return False
        result = self.wait_future(handle.get_result_async(), 60.0)
        return bool(result is not None and result.result.success)

    def drive(self, location: str, sublocation: str) -> bool:
        status, error = self.navigation.move_to_location(location, sublocation)
        ok = status == Status.EXECUTION_SUCCESS
        self.get_logger().info(
            f"{location}/{sublocation}: {'reached' if ok else f'failed: {error}'}"
        )
        return ok

    def run(self):
        steps = [
            ("drive to the door", lambda: self.drive(*self.before)),
            ("open the door", self.open_door),
            ("tuck the arm", self.tuck_arm),
            ("drive through", lambda: self.drive(*self.after)),
        ]
        if not self.nav:
            steps = steps[1:2]
        # Timed on sim time (use_sim_time), which starts with the first /clock
        while self.get_clock().now().nanoseconds == 0:
            rclpy.spin_once(self, timeout_sec=0.1)
        took = {}
        for name, step in steps:
            start = self.get_clock().now()
            ok = step()
            took[name] = (self.get_clock().now() - start).nanoseconds / 1e9
            self.get_logger().info(
                f"{name}: {'ok' if ok else 'FAILED'} in {took[name]:.0f}s (sim time)"
            )
            if not ok:
                break
        rclpy.spin_once(self, timeout_sec=0.5)
        pose = gazebo_pose()
        through = not self.nav or (pose is not None and pose[0] < THROUGH_X)
        angle = math.degrees(self.hinge)
        opened = angle >= OPEN_ANGLE
        clear = self.clearance > 0.0
        gentle = self.hit < self.max_hit
        self.get_logger().info("===== SIM DOOR REPORT =====")
        self.get_logger().info(
            f"  door opened to {angle:.0f} deg: {'ok' if opened else 'no'}"
        )
        self.get_logger().info(
            f"  base kept {self.clearance * 1000:.0f} mm off the leaf: {'ok' if clear else 'no'}"
        )
        self.get_logger().info(
            f"  hardest unintended contact {self.hit:.0f} N: {'ok' if gentle else 'no'}"
        )
        if self.nav:
            self.get_logger().info(
                f"  robot through the door: {'ok' if through else 'no'} (pose {pose})"
            )
        # One line for run.sh --door-suite
        self.get_logger().info(
            f"  RESULT {'success' if ok and opened and clear and gentle and through else 'failure'}"
            f" angle {angle:.0f} final {math.degrees(self.final):.0f} open_door {took.get('open the door', 0.0):.0f}s"
            f" clearance {self.clearance * 1000:.0f}mm hit {self.hit:.0f}N"
        )


def main(args=None):
    rclpy.init(args=args)
    node = SimDoorTM()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
