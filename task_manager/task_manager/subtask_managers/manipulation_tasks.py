#!/usr/bin/env python3

"""
Node to manage the manipulation tasks of the robot.
It provides a high-level interface to control the robot's arm
and gripper, as well as to perform manipulation tasks such as
picking and placing objects, following faces, pouring liquids,
moving to specific positions, and interacting with planes and shelves.
This node abstracts away the low-level details of the robot's
control and provides a simple interface for the task manager to use.
"""

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from task_manager.utils.logger import Logger

# from geometry_msgs.msg import PoseStamped
from frida_interfaces.action import MoveJoints
from frida_interfaces.srv import (
    GetJoints,
    FollowFace,
    GetOptimalPositionForPlane,
    GetOptimalPoseForPlane,
    RemoveCollisionObject,
    FixedDistanceMove,
)
from frida_constants.xarm_configurations import ARM_WEDGE, XARM_CONFIGURATIONS
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus
from typing import List, Union
from task_manager.utils.decorators import mockable, service_check
from task_manager.utils.status import Status
from frida_interfaces.action import ManipulationAction, GoToHand, TakeFromHand
from frida_interfaces.msg import ManipulationTask
from geometry_msgs.msg import PointStamped, PoseStamped

# from utils.decorators import service_check
from std_srvs.srv import Empty, SetBool

from frida_constants.manipulation_constants import (
    MANIPULATION_ACTION_SERVER,
    GO_TO_HAND_ACTION_SERVER,
    TAKE_FROM_HAND_ACTION_SERVER,
    FIXED_DISTANCE_MOVE_SERVICE,
    GRIPPER_SET_STATE_SERVICE,
    FOLLOW_FACE_ARM_SERVICE,
    FOLLOW_PERSON_ARM_SERVICE,
)
import time as t

from enum import Enum

XARM_ENABLE_SERVICE = "/xarm/motion_enable"
XARM_SETMODE_SERVICE = "/xarm/set_mode"
XARM_SETSTATE_SERVICE = "/xarm/set_state"
XARM_MOVEVELOCITY_SERVICE = "/xarm/vc_set_joint_velocity"

TIMEOUT = 5.0
# Time a cancelled manipulation goal gets to stop
CANCEL_WAIT = 15.0
SHELF_PICK_TIMEOUT = 150.0
SHELF_SCAN_TIMEOUT = 60.0

RAD_TO_DEG = 180 / 3.14159265359
DEG_TO_RAD = 3.14159265359 / 180

# Joint that pans the camera and its front reference (joint1 would roll it on the wedge)
PAN_JOINT, PAN_FORWARD_DEG = ("joint4", 0.0) if ARM_WEDGE else ("joint1", -90.0)


class ManipulationTasks:
    """Class to manage the vision tasks"""

    # STATE = {
    #     "TERMINAL_ERROR": -1,
    #     "EXECUTION_ERROR": 0,
    #     "EXECUTION_SUCCESS": 1,
    #     "TARGET_NOT_FOUND": 2,
    # }

    SUBTASKS = {
        "RECEPTIONIST": [],
        "RESTAURANT": [],
        "SERVE_BREAKFAST": [],
        "STORING_GROCERIES": [],
        "STICKLER_RULES": [],
        "DEMO": [],
    }

    def __init__(self, task_manager, task, mock_data=False) -> None:
        """Initialize the class"""

        if not isinstance(task_manager, Node):
            raise ValueError("task_manager must be a Node")

        self.node = task_manager
        self.mock_data = mock_data
        self.task = task
        # simulation = 1
        self.node.declare_parameter("cancel_after_secs", 5.0)

        self._move_joints_action_client = ActionClient(
            self.node, MoveJoints, "/manipulation/move_joints_action_server"
        )

        self.gripper_client = self.node.create_client(SetBool, GRIPPER_SET_STATE_SERVICE)

        self._get_joints_client = self.node.create_client(GetJoints, "/manipulation/get_joints")
        self._fixed_distance_move_client = self.node.create_client(
            FixedDistanceMove, FIXED_DISTANCE_MOVE_SERVICE
        )
        self.follow_face_client = self.node.create_client(FollowFace, FOLLOW_FACE_ARM_SERVICE)
        self.follow_person_client = self.node.create_client(FollowFace, FOLLOW_PERSON_ARM_SERVICE)
        self._remove_collision_object_client = self.node.create_client(
            RemoveCollisionObject, "/manipulation/remove_collision_object"
        )
        self._clear_octomap_client = self.node.create_client(Empty, "/clear_octomap")
        self._manipulation_action_client = ActionClient(
            self.node, ManipulationAction, MANIPULATION_ACTION_SERVER
        )
        self._fix_position_to_plane_client = self.node.create_client(
            GetOptimalPositionForPlane,
            "/manipulation/get_optimal_position_for_plane",
        )
        self._get_optimal_pose_for_plane_client = self.node.create_client(
            GetOptimalPoseForPlane,
            "/manipulation/get_optimal_pose_for_plane",
        )
        self._go_to_hand_action_client = ActionClient(self.node, GoToHand, GO_TO_HAND_ACTION_SERVER)
        self._take_from_hand_action_client = ActionClient(
            self.node, TakeFromHand, TAKE_FROM_HAND_ACTION_SERVER
        )
        # Level of the last shelf pick (1 = lowest), from the action result.
        self.last_shelf_level = 0

    def open_gripper(self):
        """Opens the gripper"""
        return self._set_gripper_state("open")

    def close_gripper(self):
        """Closes the gripper"""
        return self._set_gripper_state("close")

    @mockable(return_value=Status.EXECUTION_SUCCESS, delay=1)
    @service_check("follow_person_client", Status.EXECUTION_ERROR, TIMEOUT)
    def follow_person(self, follow: bool = True) -> int:
        """Enable/disable arm tracking of a person via manipulation_core.

        When True, the xArm joint1 (joint4 on the wedge) rotates to keep the tracked person
        centered in the camera image (PI + base-velocity feedforward).
        """
        Logger.info(self.node, f"Follow person (arm): {follow}")
        request = FollowFace.Request()
        request.follow_face = follow

        try:
            future = self.follow_person_client.call_async(request)
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=20.0)
            result = future.result()
            if result is None:
                raise Exception("Timeout Exceed")
            if not result.success:
                raise Exception("Service call failed")

        except Exception as e:
            Logger.error(self.node, f"Error following person: {e}")
            return Status.EXECUTION_ERROR

        Logger.success(self.node, f"Follow person request successful: {follow}")
        return Status.EXECUTION_SUCCESS

    @mockable(return_value=Status.EXECUTION_SUCCESS)
    @service_check("gripper_client", Status.EXECUTION_ERROR, TIMEOUT)
    def _set_gripper_state(self, state: str):
        """
        Controls the gripper state.
        State: 'open' or 'close'
        """
        try:
            req = SetBool.Request()
            req.data = state == "open"

            future = self.gripper_client.call_async(req)
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=TIMEOUT)

            if future.result() is not None:
                Logger.info(self.node, f"Gripper {state} successfully")
                return Status.EXECUTION_SUCCESS

            Logger.error(self.node, "Failure in gripper service")
            return Status.EXECUTION_ERROR

        except Exception as e:
            Logger.error(self.node, f"Error gripper: {str(e)}")
            return Status.TERMINAL_ERROR

    @mockable(return_value=Status.EXECUTION_SUCCESS, delay=2)
    def move_joint_positions(
        self,
        joint_positions: Union[List[float], dict] = None,
        named_position: str = None,
        velocity: float = 0.1,
        degrees=False,  # set to true if joint_positions are in degrees
    ):
        """Set position of joints.
        If joint_positions is a dict, keys are treated as joint_names
        and values as joint positions.
        Named position has priority over joint_positions.
        """
        if named_position:
            joint_positions = self.get_named_target(named_position)
            degrees = joint_positions.get("degrees", False)
            joint_positions = joint_positions["joints"]

        # Determine format of joint_positions and apply degree conversion if needed.
        if isinstance(joint_positions, dict):
            joint_names = list(joint_positions.keys())
            joint_vals = list(joint_positions.values())
            if degrees:
                joint_vals = [x * DEG_TO_RAD for x in joint_vals]
        elif isinstance(joint_positions, list):
            joint_names = []
            joint_vals = joint_positions.copy()
            if degrees:
                joint_vals = [x * DEG_TO_RAD for x in joint_vals]
        else:
            Logger.error(self.node, "joint_positions must be a list or a dict")
            return Status.EXECUTION_ERROR

        future = self._send_joint_goal(
            joint_names=joint_names, joint_positions=joint_vals, velocity=velocity
        )

        # _send_joint_goal returns -1 (int) if service_check fails
        if future is None or isinstance(future, int):
            Logger.error(self.node, "Failed to send joint goal")
            return Status.EXECUTION_ERROR

        # Wait for goal to be accepted.
        if not self._wait_for_future(future):
            return Status.EXECUTION_ERROR
        return Status.EXECUTION_SUCCESS

    def get_named_target(self, target_name: str):
        """Get named target"""
        return XARM_CONFIGURATIONS[target_name]

    # mock must be a dict (fresh copy, callers mutate it); values in degrees like front_stare
    @mockable(return_value=lambda self: dict(XARM_CONFIGURATIONS["front_stare"]["joints"]))
    @service_check("_get_joints_client", Status.EXECUTION_ERROR, TIMEOUT)
    def get_joint_positions(
        self,
        degrees=False,  # set to true to return in degrees
    ) -> dict:
        """Get the current joint positions"""
        # self._get_joints_client.wait_for_service(timeout_sec=TIMEOUT)
        future = self._get_joints_client.call_async(GetJoints.Request())
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=TIMEOUT)
        result = future.result()
        if degrees:
            result.joint_positions = [x * RAD_TO_DEG for x in result.joint_positions]
        print("Joint positions from service: ", result.joint_positions)
        return dict(zip(result.joint_names, result.joint_positions))

    @mockable(return_value=Status.EXECUTION_SUCCESS)
    @service_check("_fixed_distance_move_client", Status.EXECUTION_ERROR, TIMEOUT)
    def move_arm_vertical(self, distance: float, descend: bool = False):
        """Move the TCP a fixed distance in Z (xArm mode 5 closed-loop).
        descend=False raises the arm (+Z); descend=True lowers it (-Z)."""
        request = FixedDistanceMove.Request()
        request.distance = float(distance)
        request.descend = descend
        future = self._fixed_distance_move_client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=60.0)
        result = future.result()
        if result is None or not result.success:
            Logger.error(self.node, "move_arm_vertical failed")
            return Status.EXECUTION_ERROR
        return Status.EXECUTION_SUCCESS

    # let the server pick the default values
    @service_check("_move_joints_action_client", -1, TIMEOUT)
    def _send_joint_goal(
        self,
        joint_names=[],
        joint_positions=[],
        velocity=0.0,
        acceleration=0.0,
        planner_id="",
    ):
        goal_msg = MoveJoints.Goal()
        goal_msg.joint_names = joint_names
        goal_msg.joint_positions = joint_positions
        goal_msg.velocity = velocity
        goal_msg.acceleration = acceleration
        goal_msg.planner_id = planner_id

        self._move_joints_action_client.wait_for_server()

        self.node.get_logger().info("Sending joint goal...")
        return self._move_joints_action_client.send_goal_async(goal_msg)

    def _wait_for_future(self, future) -> bool:
        # Wait for goal to be accepted
        rclpy.spin_until_future_complete(self.node, future)
        goal_handle = future.result()

        if not goal_handle.accepted:
            Logger.error(self.node, "Joint goal was rejected")
            return False

        # A move that never finishes leaves the future empty: report a failure, do not raise.
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self.node, result_future, timeout_sec=60.0)
        if not result_future.done() or result_future.result() is None:
            Logger.error(self.node, "Joint goal did not finish within 60s")
            goal_handle.cancel_goal_async()
            return False

        result = result_future.result().result
        if not result.success:
            return False
        return True

    @mockable(return_value=Status.EXECUTION_SUCCESS)
    @service_check(client="follow_face_client", return_value=Status.TERMINAL_ERROR, timeout=TIMEOUT)
    def follow_face(self, follow) -> int:
        """Activate or deactivate face following on the arm."""

        if follow:
            Logger.info(self.node, "Following face")
        else:
            Logger.info(self.node, "Stopping following face")
        request = FollowFace.Request()
        request.follow_face = follow

        try:
            future = self.follow_face_client.call_async(request)
            # Mode switching in manipulation_core takes time, use longer timeout
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=TIMEOUT)
            result = future.result()

            if result is None:
                raise Exception("Service call timed out")

            if not result.success:
                raise Exception("Service call failed")

        except Exception as e:
            Logger.error(self.node, f"Error following face: {e}")
            return Status.EXECUTION_ERROR

        Logger.success(self.node, "Following face request successful")
        return Status.EXECUTION_SUCCESS

    def _wait_result(self, goal_handle, timeout: float):
        """Action result, or None after cancelling a goal that outlives timeout (node clock)."""
        result_future = goal_handle.get_result_async()
        deadline = self.node.get_clock().now() + Duration(seconds=timeout)
        while not result_future.done() and self.node.get_clock().now() < deadline:
            rclpy.spin_until_future_complete(self.node, result_future, timeout_sec=0.1)
        if result_future.done():
            return result_future.result().result
        Logger.error(self.node, f"Action timed out after {timeout}s")
        goal_handle.cancel_goal_async()
        # The server rejects new goals until the cancelled one has stopped
        rclpy.spin_until_future_complete(self.node, result_future, timeout_sec=CANCEL_WAIT)
        # The goal can finish before the cancel lands
        if result_future.done() and result_future.result().status == GoalStatus.STATUS_SUCCEEDED:
            return result_future.result().result
        return None

    @mockable(return_value=Status.EXECUTION_SUCCESS)
    @service_check(
        client="_manipulation_action_client", return_value=Status.EXECUTION_ERROR, timeout=TIMEOUT
    )
    def pick_object(
        self,
        object_name: str,
        in_configuration: bool = False,
        scan_environment: bool = False,
        from_shelf: bool = False,
        shelf_level: int = 0,
    ):
        """Pick an object by name
        object_name: name of the object to pick
        in_configuration: True if the object is in the configuration
        scan_environment: True to keep the octomap
        from_shelf: pick from the shelf of the last scan_shelf(); manipulation finds the
            level, faces it and backs out. last_shelf_level is then the level picked from.
        shelf_level: with from_shelf, the level to look on first (1 = lowest), 0 = find it"""

        goal_msg = ManipulationAction.Goal()
        goal_msg.task_type = ManipulationTask.PICK
        goal_msg.pick_params.object_name = object_name
        goal_msg.pick_params.in_configuration = in_configuration
        goal_msg.pick_params.from_shelf = from_shelf
        goal_msg.pick_params.shelf_level = shelf_level
        goal_msg.scan_environment = scan_environment
        self.last_shelf_level = 0

        future = self._manipulation_action_client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=TIMEOUT)

        if future.result() is None or not future.result().accepted:
            Logger.error(self.node, "Failed to send pick request")
            return Status.EXECUTION_ERROR

        Logger.info(self.node, f"Pick request for {object_name} sent")
        # A successful shelf pick took ~65 s in the sim; 60 s cancelled it holding the object.
        pick_timeout = SHELF_PICK_TIMEOUT if from_shelf else 60.0
        result = self._wait_result(future.result(), pick_timeout)
        if result is None:
            return Status.EXECUTION_ERROR
        Logger.info(self.node, f"Pick result: {result}")
        self.last_shelf_level = result.shelf_level
        if result.success:
            Logger.success(self.node, f"Pick request for {object_name} successful")
        else:
            Logger.error(self.node, f"Pick request for {object_name} failed")
            return Status.EXECUTION_ERROR

        return Status.EXECUTION_SUCCESS

    @mockable(return_value=Status.EXECUTION_SUCCESS)
    def place(
        self,
        close_to: str = "",
        special_request: str = "",
        from_current: bool = False,
        is_trash: bool = False,
    ):
        goal_msg = ManipulationAction.Goal()
        goal_msg.task_type = ManipulationTask.PLACE
        if close_to:
            goal_msg.place_params.close_to = close_to
        if special_request:
            goal_msg.place_params.special_request = special_request
        # Skip the server's initial "table_stare" pose
        goal_msg.place_params.skip_initial_pose = from_current
        # Trash bin: dedicated detect-and-drop flow
        goal_msg.place_params.is_trash = is_trash
        future = self._manipulation_action_client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=TIMEOUT)
        if future.result() is None or not future.result().accepted:
            Logger.error(self.node, "Failed to send place request")
            return Status.EXECUTION_ERROR
        Logger.info(self.node, "Place request sent")
        # wait for result
        result = self._wait_result(future.result(), 60.0)
        if result is None:
            return Status.EXECUTION_ERROR
        Logger.info(self.node, f"Place result: {result}")
        if result.success:
            Logger.success(self.node, "Place request successful")
        else:
            Logger.error(self.node, "Place request failed")
            return Status.EXECUTION_ERROR
        return Status.EXECUTION_SUCCESS

    class Direction(Enum):
        LEFT = "left"
        RIGHT = "right"

    def _attempt_place_on_side(self, direction: Direction) -> int:
        """
        Attempts to place an object on the floor at the specified side.
        Returns Status.EXECUTION_SUCCESS if successful, Status.EXECUTION_ERROR otherwise.

        Args:
            direction: Direction.LEFT or Direction.RIGHT

        Returns:
            Status code indicating success or failure
        """
        side_name = direction.value
        named_position = f"place_floor_{side_name}"

        Logger.info(
            self.node, f"{side_name.capitalize()} side clear. Attempting {named_position}..."
        )

        result = self.move_joint_positions(named_position=named_position, velocity=0.3)

        if result == Status.EXECUTION_SUCCESS:
            Logger.success(self.node, f"Object placed on {side_name.upper()}")

            open_gripper_result = self.open_gripper()
            if open_gripper_result == Status.EXECUTION_SUCCESS:
                Logger.success(self.node, "Gripper opened successfully")
            else:
                Logger.error(self.node, "Failed to open gripper")

            self.move_joint_positions(named_position="pick_stare_at_table", velocity=0.3)
            return Status.EXECUTION_SUCCESS

        Logger.warn(self.node, f"Movement to {side_name} failed")
        return Status.EXECUTION_ERROR

    def _check_side_blocked(self, direction: Direction) -> bool:
        """
        Physically moves the arm 5 degrees to check for obstacles.
        Returns True if blocked, False if clear.
        """
        try:
            current_joints = self.get_joint_positions(degrees=True)
            test_joints = current_joints.copy()

            lower_offset = -10.0
            test_joints["joint5"] += lower_offset
            result_tilt = self.move_joint_positions(
                joint_positions=test_joints, velocity=0.2, degrees=True
            )

            if result_tilt != Status.EXECUTION_SUCCESS:
                Logger.warn(self.node, "Path is BLOCKED at tilt")
                return True

            offset = 170.0
            if direction == self.Direction.LEFT:
                test_joints["joint1"] += offset
            elif direction == self.Direction.RIGHT:
                test_joints["joint1"] -= offset

            Logger.info(self.node, f"Scanning {direction.value}...")
            result_pan = self.move_joint_positions(
                joint_positions=test_joints, velocity=0.2, degrees=True
            )

            if result_pan == Status.EXECUTION_SUCCESS:
                Logger.info(self.node, f"Path to {direction.value} is CLEAR")
                return False
            else:
                Logger.warn(self.node, f"Path to {direction.value} is BLOCKED")
                return True

        except Exception as e:
            Logger.warning(self.node, f"Error scanning {direction.value}: {e}")
            return True

    def _place_on_floor_tilted(self, named_position: str) -> int:
        """Floor place of the tilted arm: down beside the base and back through a waypoint,
        left side first. A waypoint that cannot be reached means that side is blocked."""
        ok = Status.EXECUTION_SUCCESS
        for side in self.Direction:
            place = f"place_floor_{side.value}"
            if self.move_joint_positions(named_position=named_position, velocity=0.2) != ok:
                Logger.error(self.node, "Failed to reach start position")
                return Status.EXECUTION_ERROR
            if self.move_joint_positions(named_position=f"{place}_waypoint", velocity=0.2) != ok:
                Logger.warn(self.node, f"Path to {side.value} is BLOCKED")
                continue
            placed = self.move_joint_positions(named_position=place, velocity=0.3) == ok
            if placed and self.open_gripper() != ok:
                Logger.error(self.node, "Failed to open gripper")
            self.move_joint_positions(named_position=f"{place}_waypoint", velocity=0.3)
            if placed:
                self.move_joint_positions(named_position="pick_stare_at_table", velocity=0.3)
                return ok
        Logger.error(self.node, "CRITICAL: Could not place on either side")
        return Status.EXECUTION_ERROR

    @mockable(return_value=Status.EXECUTION_SUCCESS)
    def place_on_floor(self, named_position: str = "pick_stare_at_table") -> int:
        if ARM_WEDGE:
            return self._place_on_floor_tilted(named_position)
        try:
            Logger.info(self.node, f"Moving to {named_position}...")
            result = self.move_joint_positions(named_position=named_position, velocity=0.2)

            if result != Status.EXECUTION_SUCCESS:
                Logger.error(self.node, "Failed to reach start position")
                return Status.EXECUTION_ERROR

            has_collision_left = self._check_side_blocked(self.Direction.LEFT)

            self.move_joint_positions(named_position=named_position, velocity=0.3)

            if not has_collision_left:
                for i in range(3):
                    Logger.info(self.node, f"Attempt {i + 1} to place on left side...")
                    result = self._attempt_place_on_side(self.Direction.LEFT)
                    if result == Status.EXECUTION_SUCCESS:
                        return Status.EXECUTION_SUCCESS
                    if i < 2:
                        Logger.warn(self.node, "Retrying left side...")
                        t.sleep(1)
                Logger.warn(self.node, "Movement to left failed, trying right side...")

            has_collision_right = self._check_side_blocked(self.Direction.RIGHT)

            self.move_joint_positions(named_position=named_position, velocity=0.3)

            if not has_collision_right:
                for i in range(3):
                    Logger.info(self.node, f"Attempt {i + 1} to place on right side...")
                    result = self._attempt_place_on_side(self.Direction.RIGHT)
                    if result == Status.EXECUTION_SUCCESS:
                        return Status.EXECUTION_SUCCESS
                    if i < 2:
                        Logger.warn(self.node, "Retrying right side...")
                        t.sleep(1)
                Logger.error(self.node, "Movement to right also failed")

            Logger.error(self.node, "CRITICAL: Both sides are blocked or planning failed")
            return Status.EXECUTION_ERROR

        except Exception as e:
            Logger.error(self.node, f"Error in place_on_floor: {e}")
            return Status.EXECUTION_ERROR

    @mockable(return_value=Status.EXECUTION_SUCCESS)
    def place_on_shelf(self, plane_height: float = None, tolerance: float = None, level: int = 0):
        """Place on a shelf: ``level`` of the last scan_shelf() (1 = lowest), which
        manipulation faces itself; or, without a level, the plane at ``plane_height``."""
        goal_msg = ManipulationAction.Goal()
        goal_msg.task_type = ManipulationTask.PLACE
        goal_msg.place_params.is_shelf = True
        goal_msg.place_params.shelf_level = level
        goal_msg.scan_environment = True
        if plane_height is not None and tolerance is not None:
            goal_msg.place_params.table_height = plane_height
            goal_msg.place_params.table_height_tolerance = tolerance
        future = self._manipulation_action_client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=TIMEOUT)
        if future.result() is None or not future.result().accepted:
            Logger.error(self.node, "Failed to send place request")
            return Status.EXECUTION_ERROR
        Logger.info(self.node, "Place in shelf request sent")
        # Facing the level and the place rungs (each 2 cm higher) can take over 60 s.
        # Giving up earlier left the object on the shelf while the task manager
        # thought the place failed and retried.
        SHELF_PLACE_TIMEOUT = 180.0
        result = self._wait_result(future.result(), SHELF_PLACE_TIMEOUT)
        if result is None:
            return Status.EXECUTION_ERROR
        Logger.info(self.node, f"Place in shelf result: {result}")
        if result.success:
            Logger.success(self.node, "Place request successful")
        else:
            Logger.error(self.node, "Place request failed")
            return Status.EXECUTION_ERROR
        return Status.EXECUTION_SUCCESS

    @mockable(return_value=Status.EXECUTION_SUCCESS)
    def pour(
        self, pour_object_name: str, pour_container_name: str, object_already_grasped: bool = False
    ):
        goal_msg = ManipulationAction.Goal()
        goal_msg.task_type = ManipulationTask.POUR
        goal_msg.pour_params.object_name = pour_object_name
        goal_msg.pour_params.bowl_name = pour_container_name
        goal_msg.pour_params.object_already_grasped = object_already_grasped
        future = self._manipulation_action_client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=TIMEOUT)
        if future.result() is None or not future.result().accepted:
            Logger.error(self.node, "Failed to send pour request")
            return Status.EXECUTION_ERROR
        Logger.info(self.node, "Pour request sent")
        # wait for result
        result = self._wait_result(future.result(), 60.0)
        if result is None:
            return Status.EXECUTION_ERROR
        Logger.info(self.node, f"Pour result: {result}")
        if result.success:
            Logger.success(self.node, "Pour request successful")
        else:
            Logger.error(self.node, "Pour request failed")
            return Status.EXECUTION_ERROR
        return Status.EXECUTION_SUCCESS

    @mockable(return_value=Status.EXECUTION_SUCCESS)
    def clear_collision_objects(self, include_attached: bool = True) -> int:
        """Remove all collision objects from the planning scene.
        Useful before movements that MoveIt would reject due to stale
        collision objects left in the scene by perception."""
        try:
            if not self._remove_collision_object_client.wait_for_service(timeout_sec=2.0):
                Logger.warn(self.node, "remove_collision_object service not available")
                return Status.EXECUTION_ERROR
            request = RemoveCollisionObject.Request()
            request.id = "all"
            request.include_attached = include_attached
            future = self._remove_collision_object_client.call_async(request)
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=TIMEOUT)
            result = future.result()
            if result is None or not result.success:
                Logger.warn(self.node, "Failed to clear collision objects")
                return Status.EXECUTION_ERROR
            Logger.info(self.node, "Planning scene collision objects cleared")
            return Status.EXECUTION_SUCCESS
        except Exception as e:
            Logger.error(self.node, f"Error clearing collision objects: {e}")
            return Status.EXECUTION_ERROR

    @mockable(return_value=Status.EXECUTION_SUCCESS)
    def clear_octomap(self) -> int:
        """Clear the MoveIt octomap. Voxels of a guest or a held bag left next to
        the gripper otherwise make planning the next arm motion fail."""
        try:
            if not self._clear_octomap_client.wait_for_service(timeout_sec=2.0):
                Logger.warn(self.node, "clear_octomap service not available")
                return Status.EXECUTION_ERROR
            future = self._clear_octomap_client.call_async(Empty.Request())
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=TIMEOUT)
            if future.result() is None:
                Logger.warn(self.node, "clear_octomap call timed out")
                return Status.EXECUTION_ERROR
            Logger.info(self.node, "Octomap cleared")
            return Status.EXECUTION_SUCCESS
        except Exception as e:
            Logger.error(self.node, f"Error clearing octomap: {e}")
            return Status.EXECUTION_ERROR

    def pan_to(self, degrees: float):
        joint_positions = self.get_joint_positions(degrees=True)
        if not isinstance(joint_positions, dict):
            Logger.error(self.node, f"Failed to get joint positions in pan_to: {joint_positions}")
            return Status.EXECUTION_ERROR
        joint_positions[PAN_JOINT] = PAN_FORWARD_DEG - degrees
        self.move_joint_positions(joint_positions=joint_positions, velocity=0.75, degrees=True)

    def pan_sweep_start(self, to_degrees: float, velocity: float = 0.3):
        """Like pan_to() but non-blocking: returns the goal handle right away so
        the caller can poll and cancel early. None if the goal wasn't accepted."""
        joint_positions = self.get_joint_positions(degrees=True)
        if not isinstance(joint_positions, dict):
            Logger.error(
                self.node, f"Failed to get joint positions in pan_sweep_start: {joint_positions}"
            )
            return None
        joint_positions[PAN_JOINT] = PAN_FORWARD_DEG - to_degrees
        joint_names = list(joint_positions.keys())
        joint_vals = [v * DEG_TO_RAD for v in joint_positions.values()]

        future = self._send_joint_goal(
            joint_names=joint_names, joint_positions=joint_vals, velocity=velocity
        )
        if future is None or isinstance(future, int):
            Logger.error(self.node, "Failed to send pan sweep goal")
            return None

        rclpy.spin_until_future_complete(self.node, future)
        goal_handle = future.result()
        if not goal_handle.accepted:
            Logger.error(self.node, "Pan sweep goal was rejected")
            return None
        return goal_handle

    def pan_sweep_poll(self, result_future) -> bool:
        """Spins briefly; returns True once the sweep's result future is done."""
        rclpy.spin_until_future_complete(self.node, result_future, timeout_sec=0.05)
        return result_future.done()

    def pan_sweep_cancel(self, goal_handle):
        """Stop an in-flight pan_sweep_start() motion immediately, wherever
        the arm currently is."""
        future = goal_handle.cancel_goal_async()
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=TIMEOUT)

    def point(self, degrees: float):
        joint_positions = self.get_joint_positions(degrees=True)
        joint_positions["joint2"] = joint_positions["joint2"] + degrees
        self.move_joint_positions(joint_positions=joint_positions, velocity=0.75, degrees=True)

        joint_positions["joint2"] = joint_positions["joint2"] - degrees
        self.move_joint_positions(joint_positions=joint_positions, velocity=0.75, degrees=True)

    def check_lower(self, degrees: float):
        joint_positions = self.get_joint_positions(degrees=True)
        joint_positions["joint5"] = joint_positions["joint5"] + degrees
        self.move_joint_positions(joint_positions=joint_positions, velocity=0.75, degrees=True)

    def check_upper(self, degrees: float):
        joint_positions = self.get_joint_positions(degrees=True)
        joint_positions["joint5"] = joint_positions["joint5"] - degrees
        self.move_joint_positions(joint_positions=joint_positions, velocity=0.75, degrees=True)

    def move_to_position(self, named_position: str, velocity: float = 0.75):
        return self.move_joint_positions(
            named_position=named_position, velocity=velocity, degrees=True
        )

    @mockable(return_value=Status.EXECUTION_SUCCESS)
    @service_check(
        client="_go_to_hand_action_client", return_value=Status.EXECUTION_ERROR, timeout=TIMEOUT
    )
    def go_to_hand(self, point: PointStamped, hand_offset: float = 0.1) -> int:
        """Move the arm to a position suitable for handing over an object.

        Args:
            point: 3D point in space to approach (PointStamped)
            hand_offset: radial distance from the point to position the EEF (meters)

        Returns:
            Status code indicating success or failure
        """
        goal_msg = GoToHand.Goal()
        goal_msg.point = point
        goal_msg.hand_offset = hand_offset

        self._go_to_hand_action_client.wait_for_server()
        future = self._go_to_hand_action_client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=TIMEOUT)

        if future.result() is None or not future.result().accepted:
            Logger.error(self.node, "GoToHand goal was rejected")
            return Status.EXECUTION_ERROR

        Logger.info(self.node, "GoToHand goal accepted, waiting for result...")
        result_future = future.result().get_result_async()

        rclpy.spin_until_future_complete(self.node, result_future)

        result = result_future.result().result
        if result.success:
            Logger.success(self.node, "GoToHand completed successfully")
            return Status.EXECUTION_SUCCESS

        Logger.error(self.node, "GoToHand failed to reach target pose")
        return Status.EXECUTION_ERROR

    @mockable(return_value=Status.EXECUTION_SUCCESS)
    @service_check(
        client="_take_from_hand_action_client",
        return_value=Status.EXECUTION_ERROR,
        timeout=TIMEOUT,
    )
    def take_from_hand(
        self,
        point: PointStamped,
        grasp_below_hand: float = 0.0,
        timeout: float = 60.0,
    ) -> Status:
        """Grip the handle of a bag the person holds out, below their wrist.

        The arm stays at the grip: ask the person whether they let go before
        moving it away.

        Args:
            point: the wrist of the hand holding the handle (PointStamped)
            grasp_below_hand: metres below the wrist to grip; <= 0 uses the default
            timeout: seconds to wait for the result before cancelling the goal

        Returns:
            Status: EXECUTION_SUCCESS if the gripper closed on the handle
        """
        goal_msg = TakeFromHand.Goal()
        goal_msg.hand_point = point
        goal_msg.grasp_below_hand = float(grasp_below_hand)

        future = self._take_from_hand_action_client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=TIMEOUT)
        if future.result() is None or not future.result().accepted:
            Logger.error(self.node, "TakeFromHand goal was rejected")
            return Status.EXECUTION_ERROR

        Logger.info(self.node, "TakeFromHand goal accepted, waiting for result...")
        result_future = future.result().get_result_async()
        rclpy.spin_until_future_complete(self.node, result_future, timeout_sec=timeout)
        if not result_future.done():
            Logger.error(self.node, f"TakeFromHand timed out after {timeout:.0f}s")
            future.result().cancel_goal_async()
            return Status.EXECUTION_ERROR

        result = result_future.result().result
        if not result.success:
            Logger.error(self.node, f"TakeFromHand failed: {result.message}")
            return Status.EXECUTION_ERROR
        Logger.success(self.node, "TakeFromHand: handle gripped")
        return Status.EXECUTION_SUCCESS

    @mockable(return_value=Status.EXECUTION_SUCCESS)
    @service_check(
        client="_fix_position_to_plane_client", return_value=Status.TERMINAL_ERROR, timeout=TIMEOUT
    )
    def get_optimal_position_for_plane(
        self,
        est_heigth: float,
        tolerance: float = 0.2,
        table_or_shelf: bool = True,
        approach_plane=True,
    ):
        """Fix the robot to a plane
        table_or_shelf: True for table, False for shelf
        """
        req = GetOptimalPositionForPlane.Request()
        req.plane_est_min_height = est_heigth - tolerance
        req.plane_est_max_height = est_heigth + tolerance
        req.table_or_shelf = table_or_shelf
        req.approach_plane = approach_plane

        future = self._fix_position_to_plane_client.call_async(req)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=20.0)
        result = future.result()
        if result is None:
            Logger.error(self.node, "Failed to get optimal position for plane")
            return Status.EXECUTION_ERROR
        result: GetOptimalPositionForPlane.Response
        if result.is_valid:
            Logger.success(self.node, f"Optimal position for plane: {result.pt1}")
            return Status.EXECUTION_SUCCESS
        Logger.error(self.node, "Invalid position for plane")
        return Status.EXECUTION_ERROR

    @mockable(
        return_value=lambda self: (
            Status.EXECUTION_SUCCESS,
            [(0.39, []), (0.68, ["cereal_box"]), (1.05, [])],
        )
    )
    @service_check(
        client="_manipulation_action_client",
        return_value=(Status.SERVICE_CHECK, []),
        timeout=TIMEOUT,
    )
    def scan_shelf(self) -> tuple[int, list[tuple[float, list[str]]]]:
        """Manipulation surveys the shelf in front: (status, [(board height, objects seen
        on it)], lowest first). Picks and places on that shelf use its level numbers."""
        goal_msg = ManipulationAction.Goal()
        goal_msg.task_type = ManipulationTask.SCAN_SHELF
        future = self._manipulation_action_client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=TIMEOUT)
        if future.result() is None or not future.result().accepted:
            Logger.error(self.node, "Failed to send the shelf scan")
            return Status.EXECUTION_ERROR, []
        result = self._wait_result(future.result(), SHELF_SCAN_TIMEOUT)
        if result is None or not result.success:
            Logger.error(self.node, "Shelf scan failed")
            return Status.EXECUTION_ERROR, []
        levels = [(float(lv.height), list(lv.objects)) for lv in result.shelf_levels]
        Logger.success(self.node, f"Shelf levels: {[(round(h, 3), o) for h, o in levels]}")
        return Status.EXECUTION_SUCCESS, levels

    @mockable(return_value=lambda self: PoseStamped())
    def get_optimal_pose_for_plane(
        self,
        est_heigth: float,
        tolerance: float = 0.2,
        projected_distance: float = 0.5,
    ) -> PoseStamped:
        """send to aproach table"""

        req = GetOptimalPoseForPlane.Request()
        req.plane_est_min_height = est_heigth - tolerance
        req.plane_est_max_height = est_heigth + tolerance
        req.projected_distance = projected_distance

        future = self._get_optimal_pose_for_plane_client.call_async(req)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=20.0)
        result = future.result()
        if result is None:
            Logger.error(self.node, "Failed to get optimal pose for plane")
            return None
        result: GetOptimalPoseForPlane.Response
        if not result.success:
            Logger.error(self.node, "Invalid pose for plane")
            return None

        return result.optimal_pose

    @mockable(return_value=Status.EXECUTION_SUCCESS)
    @service_check(
        client="_manipulation_action_client", return_value=Status.EXECUTION_ERROR, timeout=TIMEOUT
    )
    def place_in_point(self, point: PointStamped):
        """Place object at a specific point in space."""
        goal_msg = ManipulationAction.Goal()
        goal_msg.task_type = ManipulationTask.PLACE
        goal_msg.place_params.forced_pose = PoseStamped()

        goal_msg.place_params.forced_pose.header.frame_id = point.header.frame_id
        goal_msg.place_params.forced_pose.pose.position.x = point.point.x
        goal_msg.place_params.forced_pose.pose.position.y = point.point.y
        goal_msg.place_params.forced_pose.pose.position.z = point.point.z

        future = self._manipulation_action_client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=TIMEOUT)
        if future.result() is None or not future.result().accepted:
            Logger.error(self.node, "Failed to send place_in_point request")
            return Status.EXECUTION_ERROR

        result = self._wait_result(future.result(), 60.0)
        if result is None:
            return Status.EXECUTION_ERROR
        if result.success:
            Logger.success(self.node, "Place in point successful")
            return Status.EXECUTION_SUCCESS
        Logger.error(self.node, "Place in point failed")
        return Status.EXECUTION_ERROR


if __name__ == "__main__":
    rclpy.init()
    node = Node("manipulation_tasks")
    Manipulation_tasks = ManipulationTasks(node, task="DEMO")

    try:
        rclpy.spin(node)
    except Exception as e:
        print(f"Error: {e}")
