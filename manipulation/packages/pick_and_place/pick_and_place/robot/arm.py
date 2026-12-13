"""RobotArm: everything the robot can do, in one place.

The pipelines (`pipelines/pick.py`, `place.py`, `pour.py`) talk only to this
class and never touch a ROS client, which is what keeps them readable and what
lets them be unit-tested against a fake arm with no ROS graph.
"""

import time
from collections import deque
from contextlib import contextmanager
from typing import Optional

import numpy as np
import rclpy
from frida_constants.manipulation_constants import (
    ADD_COLLISION_OBJECT_SERVICE,
    ATTACH_COLLISION_OBJECT_SERVICE,
    EEF_CONTACT_LINKS,
    EEF_LINK_NAME,
    ESTOP_TOPIC,
    GET_COLLISION_OBJECTS_SERVICE,
    GET_JOINT_SERVICE,
    GRASP_LINK_FRAME,
    GRIPPER_SET_STATE_SERVICE,
    JOINT_VELOCITY_MODE,
    MANIPULATION_ENSURE_ARM_READY_SERVICE,
    MOVEIT_MODE,
    MOVE_JOINTS_ACTION_SERVER,
    MOVE_TO_POSE_ACTION_SERVER,
    PICK_ACCELERATION,
    PICK_OBJECT_NAMESPACE,
    PICK_PLANNER,
    PICK_VELOCITY,
    REMOVE_COLLISION_OBJECT_SERVICE,
    SAFETY_HEIGHT,
    SCAN_ANGLE_HORIZONTAL,
    SCAN_ANGLE_VERTICAL,
    SHELF_COLLISION_NAMESPACE,
    XARM_MOVEVELOCITY_SERVICE,
    XARM_ROBOT_STATES_TOPIC,
)
from frida_interfaces.action import MoveJoints, MoveToPose
from frida_interfaces.msg import CollisionObject
from frida_interfaces.srv import (
    AddCollisionObjects,
    AttachCollisionObject,
    GetCollisionObjects,
    GetJoints,
    RemoveCollisionObject,
)
from frida_motion_planning.utils.ros_utils import wait_for_future
from frida_motion_planning.utils.tf_utils import (
    look_at,
    transform_point,
    transform_pose,
)
from frida_motion_planning.utils.service_utils import (
    close_gripper,
    get_joint_positions,
    move_joint_positions,
    open_gripper,
)
from frida_pymoveit2.robots.xarm6 import joint_names as xarm6_joint_names
from geometry_msgs.msg import PointStamped, PoseStamped
from moveit_msgs.srv import GetPositionIK, GetStateValidity
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from std_srvs.srv import Empty, SetBool, Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from xarm_msgs.msg import RobotMsg
from xarm_msgs.srv import MoveVelocity, SetInt16

from pick_and_place.pipelines.errors import PickAborted, PickHardwareError
from pick_and_place.pipelines.profiles import ForceGuardProfile
from pick_and_place.utils.grasp_utils import move_to_pregrasp_nearest_ik
from pick_and_place.utils.self_collision_utils import (
    compute_ik,
    drive_joint_rate,
    endpoint_self_collides,
)

# xArm mode-machine timing. These describe the controller, not any particular
# pick behavior, so they are not part of the per-strategy profiles.
MODE_SWITCH_SETTLE_TIME = 0.2  # s - wait after mode 5 reports ready
MODE_SWITCH_TIMEOUT = 1.0  # s - limit waiting for a mode change to be reported
MODE_PENDING_STATE = 5  # robot_states value until set_state(0) takes effect
MODE1_MIN_WAIT = 1.0  # s - covers the gripper close and the controller restart
MODE1_RECOVERY_TIME = 3.0  # s - limit waiting for the arm to report mode 1 ready
MODE1_READY_STATES = (0, 2)  # robot_states values for an idle arm
MODE1_RETRY_ATTEMPTS = 3  # retries for restoring mode 1
DESCENT_TIMEOUT_FACTOR = 2.5  # closed-loop descent timeout vs. expected duration
SERVICE_TIMEOUT = 5.0
TGPIO_RESET_TIMEOUT = 0.5  # s; the robot answers in 3 ms (median), 11 ms (max of 30)
SET_MODE_RETRIES = 2


class ContactResult:
    """Outcome of a force-guarded descent.

    ``descended_m`` is meaningful whether or not contact was detected; the
    flat strategy uses it to retract from the true contact point rather than
    a nominal target.
    """

    __slots__ = ("contact", "descended_m")

    def __init__(self, contact: bool, descended_m: float):
        self.contact = contact
        self.descended_m = descended_m

    def __repr__(self):
        return (
            f"ContactResult(contact={self.contact}, descended_m={self.descended_m:.4f})"
        )


class AttachResult:
    """Outcome of attaching the picked object to the gripper in the scene."""

    __slots__ = ("attached", "lowest_object", "highest_object")

    def __init__(self, attached: bool, lowest_object=None, highest_object=None):
        self.attached = attached
        self.lowest_object = lowest_object
        self.highest_object = highest_object


class RobotArm:
    """The robot, as the pipelines see it."""

    _sim_clock = False  # set in __init__ from the core's sim_time_only

    def __init__(self, node):
        self._node = node
        self._log = node.get_logger()
        # RL episodes (sim launched with sim_time_only) time every wait on sim time; the robot keeps the wall clock
        self._sim_clock = (
            node.has_parameter("sim_time_only")
            and node.get_parameter("sim_time_only").value
            and node.get_parameter("use_sim_time").value
        )
        group = node.callback_group

        # --- state fed by subscriptions ------------------------------------
        self._latest_joint_state: Optional[JointState] = None
        self._latest_robot_state: Optional[RobotMsg] = None
        self._estop = False
        self._scene_snapshot = []
        # True while a velocity command is in flight (face follow sends one at a time)
        self.joint_velocity_busy = False

        # --- observability context ------------------------------------------
        self._goal_handle = None
        self._feedback_factory = None
        self._context = ""

        # --- motion ----------------------------------------------------------
        self._move_to_pose_client = ActionClient(
            node, MoveToPose, MOVE_TO_POSE_ACTION_SERVER, callback_group=group
        )
        self._move_joints_client = ActionClient(
            node, MoveJoints, MOVE_JOINTS_ACTION_SERVER, callback_group=group
        )
        self._get_joints_client = node.create_client(
            GetJoints, GET_JOINT_SERVICE, callback_group=group
        )

        # --- gripper -----------------------------------------------------------
        self._gripper_client = node.create_client(
            SetBool, GRIPPER_SET_STATE_SERVICE, callback_group=group
        )

        # --- planning scene -------------------------------------------------------
        self._attach_client = node.create_client(
            AttachCollisionObject, ATTACH_COLLISION_OBJECT_SERVICE, callback_group=group
        )
        self._get_objects_client = node.create_client(
            GetCollisionObjects, GET_COLLISION_OBJECTS_SERVICE, callback_group=group
        )
        self._remove_object_client = node.create_client(
            RemoveCollisionObject, REMOVE_COLLISION_OBJECT_SERVICE, callback_group=group
        )
        self._add_objects_client = node.create_client(
            AddCollisionObjects, ADD_COLLISION_OBJECT_SERVICE, callback_group=group
        )
        self._clear_octomap_client = node.create_client(
            Empty, "/clear_octomap", callback_group=group
        )

        # --- MoveIt validation -------------------------------------------------------
        self._compute_ik_client = node.create_client(
            GetPositionIK, "/compute_ik", callback_group=group
        )
        self._state_validity_client = node.create_client(
            GetStateValidity, "/check_state_validity", callback_group=group
        )

        # --- xArm low level ------------------------------------------------------------
        self._cartesian_velocity_client = node.create_client(
            MoveVelocity, "/xarm/vc_set_cartesian_velocity", callback_group=group
        )
        self._set_mode_client = node.create_client(
            SetInt16, "/xarm/set_mode", callback_group=group
        )
        self._set_state_client = node.create_client(
            SetInt16, "/xarm/set_state", callback_group=group
        )
        self._joint_velocity_client = node.create_client(
            MoveVelocity, XARM_MOVEVELOCITY_SERVICE, callback_group=group
        )
        self._reset_controller_client = node.create_client(
            Trigger, MANIPULATION_ENSURE_ARM_READY_SERVICE, callback_group=group
        )
        self._tgpio_reset_client = node.create_client(
            SetInt16, "/xarm/config_tgpio_reset_when_stop", callback_group=group
        )
        self._tgpio_reset_disabled_logged = False

        # --- subscriptions ---------------------------------------------------------------
        node.create_subscription(
            JointState, "/joint_states", self._on_joint_state, 10, callback_group=group
        )
        node.create_subscription(
            RobotMsg,
            XARM_ROBOT_STATES_TOPIC,
            self._on_robot_state,
            10,
            callback_group=group,
        )
        node.create_subscription(
            Bool, ESTOP_TOPIC, self._on_estop, 10, callback_group=group
        )

        # One TF listener for the whole node.
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self.tf_buffer = Buffer(cache_time=Duration(seconds=2.0))
        self._acceleration = PICK_ACCELERATION  # MoveIt scaling for the moves below
        self.tf_listener = TransformListener(
            self.tf_buffer, node, qos=qos, spin_thread=True
        )

        # Debug views for RViz.
        self._place_pose_pub = node.create_publisher(
            PoseStamped, "/manipulator/place_ee_link_pose", 10
        )
        self._debug_point_pub = node.create_publisher(
            PointStamped, "/manipulation/debug_point", 10
        )

    def now(self):
        """Current time as a message stamp."""
        return self._node.get_clock().now().to_msg()

    def publish_place_pose(self, pose) -> None:
        """Publish the chosen place pose for RViz."""
        self._place_pose_pub.publish(pose)

    def publish_debug_point(self, point) -> None:
        """Publish a point of interest for RViz."""
        self._debug_point_pub.publish(point)

    # ==================================================================
    # Subscriptions
    # ==================================================================

    def _on_joint_state(self, msg):
        self._latest_joint_state = msg

    def _on_robot_state(self, msg):
        self._latest_robot_state = msg

    def _on_estop(self, msg):
        self._estop = msg.data

    # ==================================================================
    # State
    # ==================================================================

    @property
    def logger(self):
        return self._log

    @property
    def estop_active(self) -> bool:
        return self._estop

    @property
    def joint_state(self) -> Optional[JointState]:
        return self._latest_joint_state

    def link_pose(self, link: str, frame: str = "link_base") -> Optional[PoseStamped]:
        """Where ``link`` is now, in ``frame``; None without TF."""
        try:
            transform = self.tf_buffer.lookup_transform(
                frame, link, rclpy.time.Time()
            ).transform
        except TransformException as error:
            self._log.warn(f"No TF {frame} -> {link}: {error}")
            return None
        pose = PoseStamped()
        pose.header.frame_id = frame
        pose.header.stamp = self.now()
        pose.pose.position.x = transform.translation.x
        pose.pose.position.y = transform.translation.y
        pose.pose.position.z = transform.translation.z
        pose.pose.orientation = transform.rotation
        return pose

    def to_frame(self, msg, frame: str):
        """``msg`` (a PointStamped or PoseStamped) in ``frame``; None without TF."""
        if msg.header.frame_id == frame:
            return msg
        convert = transform_pose if isinstance(msg, PoseStamped) else transform_point
        ok, moved = convert(msg, frame, self.tf_buffer)
        return moved if ok else None

    @staticmethod
    def look_at(source, target) -> PoseStamped:
        """The pose at ``source`` whose x axis points at ``target``."""
        return look_at(source, target)

    def tcp_xyz(self) -> Optional[np.ndarray]:
        """Current tool-centre-point XYZ in metres, or None if unknown."""
        if self._latest_robot_state is None:
            return None
        return np.array(self._latest_robot_state.pose[:3]) / 1000.0

    def tip_offset(self, param_name: str) -> float:
        """Read a tip-offset ROS parameter by name."""
        return float(self._node.get_parameter(param_name).value)

    def check_abort(self) -> None:
        """Raise PickAborted if the e-stop is active or the goal was cancelled."""
        if self._estop:
            raise PickAborted("e-stop active")
        if self._goal_handle is not None and self._goal_handle.is_cancel_requested:
            raise PickAborted("goal cancelled")

    def seconds(self) -> float:
        """time.time(), or sim seconds when the sim runs sim_time_only (RL episodes)."""
        if self._sim_clock:
            return self._node.get_clock().now().nanoseconds / 1e9
        return time.time()

    def _sim_wait(self, done, seconds: float) -> bool:
        """Polls done() for up to `seconds` sim seconds, with a 10x wall backstop for a stalled clock."""
        end, wall_end = (
            self.seconds() + seconds,
            time.monotonic() + 10.0 * seconds + 1.0,
        )
        while not done():
            if self.seconds() >= end or time.monotonic() >= wall_end:
                return False
            time.sleep(0.002)
        return True

    def sleep(self, seconds: float) -> None:
        """time.sleep(), or sim seconds when the sim runs sim_time_only."""
        if self._sim_clock:
            self._sim_wait(lambda: False, seconds)
        else:
            time.sleep(seconds)

    def wait_for_future(self, future, timeout=60):
        """Wait for a future, yielding to the executor. False on timeout."""
        if self._sim_clock and future is not None:
            result = future if self._sim_wait(future.done, timeout) else False
        else:
            result = wait_for_future(future, timeout=timeout)
        if result is False:
            self._log.error(f"Future did not complete within {timeout}s")
            return False
        return result

    # ==================================================================
    # Observability
    # ==================================================================

    def bind_goal(self, goal_handle, feedback_factory=None):
        """Attach the in-flight goal, enabling cancellation and feedback."""
        self._goal_handle = goal_handle
        self._feedback_factory = feedback_factory
        self._context = ""

    def release_goal(self):
        self._goal_handle = None
        self._feedback_factory = None
        self._context = ""

    def set_context(self, context: str) -> None:
        """Label the phases that follow, so logs and feedback name the attempt."""
        self._context = context

    @contextmanager
    def phase(self, name: str):
        """Scope one phase of a task, for logging and action feedback."""
        label = f"[{self._context}] {name}" if self._context else f"[{name}]"
        self._publish_feedback(f"{self._context}/{name}" if self._context else name)
        self._log.info(f"{label}: start")
        started = self.seconds()
        try:
            yield
        finally:
            self._log.info(f"{label}: done in {self.seconds() - started:.2f}s")

    def _publish_feedback(self, state: str):
        if self._goal_handle is None or self._feedback_factory is None:
            return
        try:
            feedback = self._feedback_factory()
            feedback.execution_state = state
            self._goal_handle.publish_feedback(feedback)
        except Exception as exc:  # feedback must never break a task
            self._log.debug(f"Could not publish feedback: {exc}")

    # ==================================================================
    # Motion
    # ==================================================================

    def wait_until_ready(self):
        """Block until the motion planner is up. Called once at startup."""
        self._move_to_pose_client.wait_for_server()

    def move_to_pose(
        self,
        pose,
        velocity: Optional[float] = None,
        acceleration: Optional[float] = None,
        tolerance_position: float = 0.005,
        tolerance_orientation: float = 0.02,
        planner_id: str = PICK_PLANNER,
        target_link: str = GRASP_LINK_FRAME,
        planning_time: Optional[float] = None,
        planning_attempts: Optional[int] = None,
        constraint=None,
    ) -> bool:
        """Plan and execute straight to ``pose``. False if planning failed."""
        request = MoveToPose.Goal()
        request.pose = pose
        request.velocity = float(PICK_VELOCITY if velocity is None else velocity)
        request.acceleration = float(
            self._acceleration if acceleration is None else acceleration
        )
        request.planner_id = planner_id
        request.target_link = target_link
        request.tolerance_position = tolerance_position
        request.tolerance_orientation = tolerance_orientation
        if planning_time is not None:
            request.planning_time = float(planning_time)
        if planning_attempts is not None:
            request.planning_attempts = int(planning_attempts)
        if constraint is not None:
            request.apply_constraint = True
            request.constraint = constraint

        future = self._move_to_pose_client.send_goal_async(request)
        if not self.wait_for_future(future) or future.result() is None:
            raise PickHardwareError("motion_planning_server did not accept the goal")
        goal_handle = future.result()
        # get_result() blocks for the whole motion; the wait above only covers
        # goal acceptance, which is fast.
        return bool(goal_handle.get_result().result.success)

    def move_to_pregrasp(
        self, pose, velocity: float = PICK_VELOCITY, allow_pose_goal: bool = True
    ) -> bool:
        """Move to a pre-grasp via the nearest IK solution.

        A free pose goal lets the planner wind joint 1 almost 360 degrees around
        the back; seeding IK with the current state keeps the motion short.
        """
        return move_to_pregrasp_nearest_ik(
            self._compute_ik_client,
            self._move_joints_client,
            pose,
            latest_joint_state=self._latest_joint_state,
            velocity=velocity,
            fallback_move_to_pose=self._move_to_pose_pair if allow_pose_goal else None,
            logger=self._log,
            acceleration=self._acceleration,
        )

    def _move_to_pose_pair(self, pose, velocity=PICK_VELOCITY):
        """Adapter for move_to_pregrasp_nearest_ik, which wants (_, result)."""

        class _Wrapped:
            def __init__(self, success):
                self.result = type("R", (), {"success": success})()

        return None, _Wrapped(self.move_to_pose(pose, velocity=velocity))

    def move_to_named_position(self, name: str, velocity: float = 0.75) -> bool:
        """Move to a named joint configuration (``table_stare`` and friends)."""
        return bool(
            move_joint_positions(
                move_joints_action_client=self._move_joints_client,
                named_position=name,
                velocity=velocity,
                acceleration=self._acceleration,
            )
        )

    @contextmanager
    def acceleration_scaling(self, acceleration: float):
        """Use ``acceleration`` for every planned move inside the block."""
        previous, self._acceleration = self._acceleration, float(acceleration)
        try:
            yield
        finally:
            self._acceleration = previous

    def move_joints(self, joint_positions, velocity: float = 0.2) -> bool:
        return bool(
            move_joint_positions(
                move_joints_action_client=self._move_joints_client,
                joint_positions=joint_positions,
                velocity=velocity,
            )
        )

    def get_joints(self, degrees: bool = True):
        return get_joint_positions(self._get_joints_client, degrees=degrees)

    def scan_environment(self):
        """Sweep the wrist to fill in the octomap around the workspace."""
        joints = self.get_joints(degrees=True)
        self._log.info(f"Scanning environment from: {joints}")
        joints["joints"]["joint1"] += SCAN_ANGLE_HORIZONTAL
        joints["joints"]["joint5"] -= SCAN_ANGLE_VERTICAL
        self.move_joints(joints)
        joints["joints"]["joint1"] -= SCAN_ANGLE_HORIZONTAL * 2
        self.move_joints(joints)
        joints["joints"]["joint1"] += SCAN_ANGLE_HORIZONTAL
        joints["joints"]["joint5"] += SCAN_ANGLE_VERTICAL
        self.move_joints(joints)

    def endpoint_self_collides(self, pose) -> bool:
        """True if the robot would collide with itself at ``pose``.

        World objects are ignored on purpose: the basket or pile being picked
        from would otherwise veto every candidate.
        """
        return endpoint_self_collides(
            self._compute_ik_client,
            self._state_validity_client,
            pose,
            latest_joint_state=self._latest_joint_state,
            logger=self._log,
        )

    def drive_joint_rate(
        self, pose, direction, distance: float, seed=None
    ) -> Optional[float]:
        """Largest rad/m any joint needs on the drive from ``pose``; None without IK."""
        return drive_joint_rate(
            self._compute_ik_client,
            pose,
            direction,
            distance,
            self._latest_joint_state if seed is None else seed,
        )

    def nearest_ik(self, pose, attempts: int = 8):
        """Nearest collision-aware IK of ``pose``: (joints, change in deg, JointState), or None."""
        if self._latest_joint_state is None:
            return None
        names = xarm6_joint_names()
        now = dict(
            zip(self._latest_joint_state.name, self._latest_joint_state.position)
        )
        best = None
        for _ in range(attempts):
            response = compute_ik(
                self._compute_ik_client,
                pose,
                avoid_collisions=True,
                seed_joint_state=self._latest_joint_state,
            )
            if (
                response is None
                or response.error_code.val != response.error_code.SUCCESS
            ):
                continue
            solution = response.solution.joint_state
            found = dict(zip(solution.name, solution.position))
            change = np.degrees([found[n] - now[n] for n in names])
            if best is None or np.abs(change).max() < np.abs(best[1]).max():
                joints = {
                    "joints": {n: float(found[n]) for n in names},
                    "degrees": False,
                }
                best = (joints, change, solution)
        return best

    # ==================================================================
    # Gripper
    # ==================================================================

    def open_gripper(self, settle_s: float = 0.5) -> None:
        self._gripper_client.wait_for_service(timeout_sec=2.0)
        open_gripper(self._gripper_client)
        self.sleep(settle_s)

    def close_gripper(self, settle_s: float = 1.5) -> None:
        self._gripper_client.wait_for_service(timeout_sec=2.0)
        close_gripper(self._gripper_client)
        self.sleep(settle_s)

    # ==================================================================
    # Planning scene
    # ==================================================================

    def clear_octomap(self, settle_s: float = 0.0) -> None:
        """Clear the octomap so stale voxels do not block the next plan."""
        if self._clear_octomap_client.wait_for_service(timeout_sec=1.0):
            future = self._clear_octomap_client.call_async(Empty.Request())
            self.wait_for_future(future, timeout=2.0)
        self.sleep(settle_s)

    def get_collision_objects(self):
        request = GetCollisionObjects.Request()
        future = self._get_objects_client.call_async(request)
        if not self.wait_for_future(future, timeout=10) or future.result() is None:
            self._log.error("get_collision_objects failed; assuming empty scene")
            return []
        return future.result().collision_objects

    def snapshot_scene(self):
        """Remember the perceived objects so a later attach can pick one."""
        self._scene_snapshot = self.get_collision_objects()
        return self._scene_snapshot

    def remove_collision_object(self, object_id: str) -> bool:
        request = RemoveCollisionObject.Request()
        request.id = object_id
        if not self._remove_object_client.wait_for_service(timeout_sec=5.0):
            self._log.error("remove_collision_object service not available")
            return False
        future = self._remove_object_client.call_async(request)
        if not self.wait_for_future(future, timeout=10) or future.result() is None:
            self._log.error(f"remove_collision_object({object_id}) failed")
            return False
        return future.result().success

    def remove_all_collision_objects(self, attached: bool = False) -> bool:
        request = RemoveCollisionObject.Request()
        request.id = "all"
        request.include_attached = attached
        if not self._remove_object_client.wait_for_service(timeout_sec=5.0):
            self._log.error("remove_collision_object service not available")
            return False
        future = self._remove_object_client.call_async(request)
        if not self.wait_for_future(future, timeout=10) or future.result() is None:
            return False
        return future.result().success

    def attach_pick_object(self) -> AttachResult:
        """Attach the lowest perceived pick object to the gripper.

        Only ONE box is attached and the rest dropped: attaching the whole
        cluster cloud (~15 boxes ahead of the gripper) over-constrained the
        return motion and made front_stare/table_stare fail.
        """
        pick_objs = [o for o in self._scene_snapshot if PICK_OBJECT_NAMESPACE in o.id]
        if not pick_objs:
            return AttachResult(attached=True)

        lowest = min(pick_objs, key=lambda o: o.pose.pose.position.z)
        highest = max(pick_objs, key=lambda o: o.pose.pose.position.z)
        for obj in pick_objs:
            if obj.id == lowest.id:
                request = AttachCollisionObject.Request()
                request.id = obj.id
                request.attached_link = EEF_LINK_NAME
                request.touch_links = EEF_CONTACT_LINKS
                request.detach = False
                self._attach_client.wait_for_service()
                self.wait_for_future(
                    self._attach_client.call_async(request), timeout=10
                )
            else:
                self.remove_collision_object(obj.id)
        return AttachResult(attached=True, lowest_object=lowest, highest_object=highest)

    def detach_pick_objects(self) -> bool:
        """Release everything attached to the gripper, after a place."""
        for obj in self.get_collision_objects():
            if PICK_OBJECT_NAMESPACE not in obj.id:
                continue
            request = AttachCollisionObject.Request()
            request.id = obj.id
            request.attached_link = EEF_LINK_NAME
            request.touch_links = EEF_CONTACT_LINKS
            request.detach = True
            if not self._attach_client.wait_for_service(timeout_sec=5.0):
                self._log.error("attach_collision_object service not available")
                continue
            self.wait_for_future(self._attach_client.call_async(request), timeout=10)
        return True

    def add_collision_object(self, obj: CollisionObject) -> None:
        request = AddCollisionObjects.Request()
        request.collision_objects.append(obj)
        if not self._add_objects_client.wait_for_service(timeout_sec=3.0):
            self._log.warn(f"add_collision_objects unavailable; '{obj.id}' not added")
            return
        self.wait_for_future(self._add_objects_client.call_async(request), timeout=3.0)

    def set_shelf_boxes(self, boxes) -> bool:
        """Put a shelf scan's boxes in the scene (ids are stable, so this replaces them)."""
        request = AddCollisionObjects.Request()
        request.collision_objects = list(boxes)
        if not self._add_objects_client.wait_for_service(timeout_sec=3.0):
            self._log.warn("add_collision_objects unavailable; shelf not in the scene")
            return False
        future = self._add_objects_client.call_async(request)
        if not self.wait_for_future(future, timeout=5.0):
            self._log.warn("add_collision_objects did not answer")
            return False
        self._log.info(f"Shelf boxes in the scene: {len(request.collision_objects)}")
        return True

    def remove_shelf_scene(self) -> None:
        """Drop the shelf boxes (they are in base_link and must not leave with the robot)."""
        for obj in self.get_collision_objects():
            if obj.id.startswith(SHELF_COLLISION_NAMESPACE):
                self.remove_collision_object(obj.id)

    def object_pick_height(self, obj, grasp_pose) -> float:
        """Height of the grasp above the bottom of ``obj``, for placing later."""
        if obj.pose.header.frame_id != grasp_pose.header.frame_id:
            self._log.error("Object and pose frames differ, cannot calculate height")
            return 0.0
        radius = obj.dimensions.x
        height = (
            grasp_pose.pose.position.z
            - (obj.pose.pose.position.z - radius)
            + SAFETY_HEIGHT
        )
        self._log.info(f"Object pick height: {height}")
        return height

    def object_height(self, lowest, highest) -> float:
        """Overall height of the picked object, for placing later."""
        if lowest.pose.header.frame_id != highest.pose.header.frame_id:
            self._log.error("Object frames differ, cannot calculate height")
            return 0.0
        radius = lowest.dimensions.x
        height = (highest.pose.pose.position.z + radius) - (
            lowest.pose.pose.position.z - radius
        )
        self._log.info(f"Object height: {height}")
        return height

    # ==================================================================
    # xArm cartesian-velocity descents
    # ==================================================================

    @contextmanager
    def cartesian_velocity_mode(self, label: str, on_mode1=None):
        """Hold the arm in mode 5 for the duration of the block.

        Whatever happens inside -- an exception, an e-stop, an early return --
        the exit path zeroes the velocity and restores mode 1. Leaving the arm
        in mode 5 takes the trajectory controller offline, so every subsequent
        MoveIt goal would fail.
        """
        # Mode switches and xArm stops reset the tool IO, opening the gripper, unless this is off.
        self.disable_tgpio_reset()

        if not self._set_xarm_mode(0):
            raise PickHardwareError(f"[{label}] could not enter mode 0")

        if not self._set_xarm_mode(5):
            self._restore_mode1()
            raise PickHardwareError(f"[{label}] could not enter mode 5")

        self._log.info(f"[{label}] waiting {MODE_SWITCH_SETTLE_TIME}s for mode 5")
        self.sleep(MODE_SWITCH_SETTLE_TIME)
        try:
            yield
        finally:
            self._stop_cartesian_velocity()
            self._restore_mode1(on_mode1)

    def _send_cartesian_velocity(
        self,
        speed_mm_s: float,
        label: str,
        direction=(0.0, 0.0, 1.0),
        angular=(0.0, 0.0, 0.0),
        duration: float = 0.0,
    ) -> None:
        if not self._cartesian_velocity_client.wait_for_service(timeout_sec=2.0):
            raise PickHardwareError(f"[{label}] vc_set_cartesian_velocity unavailable")

        request = MoveVelocity.Request()
        # angular: rad/s about the base axes, at the TCP.
        request.speeds = [*(speed_mm_s * np.asarray(direction)), *map(float, angular)]
        request.is_tool_coord = False
        request.duration = float(duration)

        future = self._cartesian_velocity_client.call_async(request)
        if not self.wait_for_future(future, timeout=5) or future.result() is None:
            raise PickHardwareError(f"[{label}] velocity command failed")

    def send_cartesian_velocity(
        self, linear, angular=(0.0, 0.0, 0.0), duration: float = 0.3
    ) -> None:
        """Stream a TCP twist (m/s, rad/s, link_base axes) inside cartesian_velocity_mode; it stops after ``duration`` s unless renewed."""
        self._send_cartesian_velocity(
            1000.0, "stream", np.asarray(linear, dtype=float), angular, duration
        )

    def force_guarded_descent(
        self, guard: ForceGuardProfile, direction=(0.0, 0.0, -1.0)
    ) -> ContactResult:
        """Drive along ``direction`` (default down) until joint effort reports contact.

        Contact is detected from a sudden effort *jump* against a trailing
        reference rather than an absolute threshold: effort drifts several N
        from rest during a clean descent, so an absolute test false-trips.
        """
        label = "ForceGuard"
        self._log.info(f"[{label}] starting force-guarded descent")

        # Cheap fail-fast only; the real baseline comes from post_switch below.
        baseline = self._sample_effort_baseline(label, required=1, samples=2)
        if baseline is None:
            return ContactResult(contact=False, descended_m=0.0)

        # max_descent: measure on the TCP (read before the mode switch), else on the clock
        direction = np.asarray(direction, dtype=float)
        start = self.tcp_xyz() if guard.max_descent is not None else None
        if guard.max_descent is not None and start is None:
            self._log.warn(
                f"[{label}] no robot_states: measuring the drive on the clock"
            )

        with self.cartesian_velocity_mode(label):
            # Re-sample after the mode switch: the transition itself offsets the
            # readings, and the pre-switch baseline would bias every comparison.
            post_switch = self._sample_effort_baseline(label)
            if post_switch is not None:
                baseline = post_switch

            start_speed = guard.fast_descent_speed or guard.descent_speed
            self._send_cartesian_velocity(start_speed, label, direction)
            self._log.info(
                f"[{label}] descending at {start_speed:.1f} mm/s "
                f"(jump_trip={guard.jump_trip}N, ceiling={guard.hard_ceiling}N)"
            )
            contact, descended = self._monitor_for_contact(
                guard, baseline, label, start, direction
            )

        return ContactResult(contact=contact, descended_m=descended)

    def _sample_effort_baseline(self, label: str, required: int = 5, samples: int = 10):
        """Median joint effort over a short window, or None if unavailable."""
        if self._latest_joint_state is None:
            self._log.error(f"[{label}] no joint_states received")
            return None

        readings = []
        for _ in range(samples):
            if self._latest_joint_state is not None:
                readings.append(list(self._latest_joint_state.effort))
            self.sleep(0.02)

        if len(readings) < required:
            self._log.error(f"[{label}] not enough baseline readings")
            return None

        baseline = np.median(readings, axis=0)
        self._log.info(f"[{label}] effort baseline: {[f'{e:.2f}' for e in baseline]}")
        return baseline

    def _descended(self, clocked: float, start, direction):
        """Metres driven: on the TCP when there is a start reading, else on the clock."""
        tcp = self.tcp_xyz() if start is not None else None
        if tcp is not None:
            return float(np.dot(tcp - start, direction))
        return clocked

    def _monitor_for_contact(
        self,
        guard: ForceGuardProfile,
        baseline,
        label: str,
        start=None,
        direction=(0.0, 0.0, -1.0),
    ):
        """Watch joint effort at 50 Hz. Returns (contact, metres descended).

        Ramps from ``fast_descent_speed`` down to ``descent_speed`` near ``fast_until``.
        """
        history = deque()  # (timestamp, effort) inside the jump window
        consecutive = 0
        last_log = 0.0
        start_time = self.seconds()
        last_time = start_time

        fast_until = guard.fast_until or guard.min_contact_descent
        ramp_start = max(0.0, fast_until - guard.ramp_distance)
        fast_speed = guard.fast_descent_speed or guard.descent_speed

        def target_speed(d):
            if d < ramp_start:
                return fast_speed
            if d < fast_until:
                frac = (d - ramp_start) / (fast_until - ramp_start)
                return fast_speed + (guard.descent_speed - fast_speed) * frac
            return guard.descent_speed

        speed = target_speed(0.0)
        clocked = 0.0
        descended = 0.0
        entered_ramp = speed != fast_speed

        while (self.seconds() - start_time) < guard.timeout:
            self.sleep(0.02)
            now = self.seconds()
            elapsed = now - start_time
            clocked += (now - last_time) * speed / 1000.0
            last_time = now
            descended = self._descended(clocked, start, direction)

            new_speed = target_speed(descended)
            if new_speed != speed:
                speed = new_speed
                self._send_cartesian_velocity(speed, label, direction)
                if not entered_ramp:
                    entered_ramp = True
                    self._log.info(
                        f"[{label}] near the table (~{descended * 1000:.0f}mm), "
                        f"slowing toward {guard.descent_speed:.1f} mm/s"
                    )

            # The mode-5 loop bypasses MoveIt, so nothing else would stop the arm
            # on an e-stop; the context manager restores mode 1 on the way out.
            if self._estop:
                self._log.warn(f"[{label}] e-stop during descent")
                raise PickAborted("e-stop during force-guarded descent")

            if start is not None and descended >= guard.max_descent:
                self._log.info(
                    f"[{label}] no contact by max_descent "
                    f"(~{descended * 1000:.1f}mm after {elapsed:.2f}s)"
                )
                return False, descended

            if self._latest_joint_state is None:
                continue

            current = np.array(self._latest_joint_state.effort)

            # Skip the motion-onset transient before detecting anything.
            if elapsed < guard.contact_settle:
                continue

            history.append((now, current))
            while len(history) > 1 and now - history[0][0] > guard.jump_window:
                history.popleft()

            abs_delta = np.abs(current - baseline)
            jump = np.abs(current - history[0][1])
            for joint in guard.ignore_joints:
                if joint < len(abs_delta):
                    abs_delta[joint] = 0.0
                    jump[joint] = 0.0

            if elapsed - last_log > 1.5:
                self._log.info(
                    f"[{label}] t={elapsed:.1f}s ~{descended * 1000:.0f}mm "
                    f"max_abs={float(np.max(abs_delta)):.2f}N "
                    f"max_jump={float(np.max(jump)):.2f}N"
                )
                last_log = elapsed

            # Real surface contact is deep; ignore trips before the minimum.
            if descended < guard.min_contact_descent:
                continue

            consecutive = consecutive + 1 if (jump > guard.jump_trip).any() else 0
            hard_stop = float(np.max(abs_delta)) > guard.hard_ceiling
            if consecutive >= guard.jump_sustain or hard_stop:
                by_jump = consecutive >= guard.jump_sustain
                metric = jump if by_jump else abs_delta
                joint = int(np.argmax(metric))
                self._log.info(
                    f"[{label}] CONTACT ({'jump' if by_jump else 'ceiling'})! "
                    f"joint {joint + 1} {float(metric[joint]):.2f}N after "
                    f"{elapsed:.2f}s (~{descended * 1000:.1f}mm descended)"
                )
                return True, descended

        elapsed = self.seconds() - start_time
        self._log.warn(
            f"[{label}] timeout after {elapsed:.1f}s "
            f"(~{descended * 1000:.1f}mm descended)"
        )
        return False, descended

    def fixed_distance_descent(
        self, distance_m: float, speed_mm_s: float, descend: bool = True
    ) -> bool:
        """Move a fixed Z distance, a vertical cartesian_approach."""
        return self.cartesian_approach(
            (0.0, 0.0, -1.0 if descend else 1.0), distance_m, speed_mm_s
        )

    def cartesian_approach(
        self,
        direction,
        distance_m: float,
        speed_mm_s: float,
        close_on_reach: bool = False,
        angular=(0.0, 0.0, 0.0),
    ) -> bool:
        """Drive distance_m along a unit direction, closed on the TCP position (``angular`` rad/s)."""
        label = "CartesianApproach"
        direction = np.asarray(direction)
        self._log.info(
            f"[{label}] moving {distance_m * 1000:.0f}mm along "
            f"{direction.round(2).tolist()} at {speed_mm_s:.1f} mm/s"
        )

        # Read the start position before any mode switch, so a stale TCP reading
        # cannot be mistaken for progress.
        wait_start = self.seconds()
        while self.tcp_xyz() is None:
            if self.seconds() - wait_start > 2.0:
                self._log.error(
                    f"[{label}] no robot_states after 2s, cannot verify the move"
                )
                return False
            self.sleep(0.05)

        start_xyz = self.tcp_xyz()
        self._log.info(
            f"[{label}] start={(start_xyz * 1000).round(1).tolist()}mm "
            f"target={((start_xyz + direction * distance_m) * 1000).round(1).tolist()}mm"
        )

        reached = False
        gripper_closed = False

        def close_now():
            nonlocal gripper_closed
            if reached and close_on_reach:
                self._log.info(f"[{label}] closing gripper")
                self.close_gripper(settle_s=0.0)
                gripper_closed = True

        with self.cartesian_velocity_mode(label, on_mode1=close_now):
            self._send_cartesian_velocity(speed_mm_s, label, direction, angular)

            timeout = (distance_m * 1000.0 / speed_mm_s) * DESCENT_TIMEOUT_FACTOR
            loop_start = self.seconds()

            while True:
                self.sleep(0.02)  # 50 Hz
                elapsed = self.seconds() - loop_start

                if elapsed > timeout:
                    self._log.warn(
                        f"[{label}] timeout after {elapsed:.1f}s (limit={timeout:.1f}s)"
                    )
                    break

                if self._estop:
                    self._log.warn(f"[{label}] e-stop during approach")
                    raise PickAborted("e-stop during cartesian approach")

                current_xyz = self.tcp_xyz()
                if current_xyz is None:
                    continue

                moved = float(np.dot(current_xyz - start_xyz, direction))
                if moved >= distance_m:
                    self._log.info(
                        f"[{label}] reached: moved={moved * 1000:.1f}mm "
                        f"(target={distance_m * 1000:.0f}mm)"
                    )
                    reached = True
                    break

        if reached and close_on_reach and not gripper_closed:
            self._log.error(f"[{label}] mode 1 not restored, gripper not closed")
            return False
        return reached

    # ==================================================================
    # xArm joint-velocity mode (face / person following)
    # ==================================================================

    def enter_joint_velocity_mode(self) -> bool:
        return self._set_mode_and_state(JOINT_VELOCITY_MODE)

    def leave_joint_velocity_mode(self) -> bool:
        return self._set_mode_and_state(MOVEIT_MODE, reset_controller=True)

    def disable_tgpio_reset(self):
        # Disable TGPIO reset on state changes so the gripper stays closed
        # across mode switches. Must be called AFTER the driver is up.
        if self._tgpio_reset_client.wait_for_service(timeout_sec=SERVICE_TIMEOUT):
            req = SetInt16.Request()
            req.data = 0
            future = self._tgpio_reset_client.call_async(req)
            answered = self.wait_for_future(future, timeout=TGPIO_RESET_TIMEOUT)
            if not answered or future.result() is None:
                self._log.warn("config_tgpio_reset_when_stop(0) got no answer")
                return
            if not self._tgpio_reset_disabled_logged:
                self._log.info(
                    "TGPIO reset on stop disabled (gripper preserved across mode switches)"
                )
                self._tgpio_reset_disabled_logged = True
        else:
            self._log.warn(
                "config_tgpio_reset_when_stop service not available -- gripper may open during mode switches",
            )

    def _set_mode_and_state(self, mode: int, reset_controller: bool = False) -> bool:
        """Set xArm mode and state.

        Gripper state is preserved automatically thanks to the
        config_tgpio_reset_when_stop(0) call made by disable_tgpio_reset.
        """
        mode_request = SetInt16.Request()
        mode_request.data = mode
        state_request = SetInt16.Request()
        state_request.data = 0

        for attempt in range(SET_MODE_RETRIES):
            try:
                self._log.info(f"Setting mode to {mode} (attempt {attempt + 1})")
                future_mode = self._set_mode_client.call_async(mode_request)
                future_mode = wait_for_future(future_mode)
                if not future_mode:
                    self._log.error("Failed to set mode")
                    continue
                self._log.info("Mode set")

                self._log.info("Setting state to 0 (active)")
                future_state = self._set_state_client.call_async(state_request)
                future_state = wait_for_future(future_state)
                if not future_state:
                    self._log.error("Failed to set state")
                    continue
                self._log.info("State set")

                if reset_controller:
                    self._log.info("Resetting trajectory controller")
                    future_ctrl = self._reset_controller_client.call_async(
                        Trigger.Request()
                    )
                    future_ctrl = wait_for_future(future_ctrl)
                    if not future_ctrl:
                        self._log.error("Failed to reset controller")
                        continue
                    self._log.info("Controller reset successfully")

                return True
            except Exception as e:
                self._log.error(f"Error setting arm mode: {e}")

        self._log.error(f"Failed to set mode {mode} after {SET_MODE_RETRIES} attempts")
        return False

    def send_joint_velocity(self, speeds):
        """Send one joint velocity command; the done callback reports it."""
        request = MoveVelocity.Request()
        request.is_sync = True
        request.speeds = speeds
        future = self._joint_velocity_client.call_async(request)
        future.add_done_callback(self._on_joint_velocity_done)

    def _on_joint_velocity_done(self, future):
        try:
            result = future.result()
            if result is None:
                self._log.error("Velocity service returned None")
            elif result.ret != 0:
                self._log.warn(
                    f"Velocity service ret={result.ret}", throttle_duration_sec=2.0
                )
        except Exception as e:
            self._log.error(f"Velocity command failed: {e}")
        finally:
            self.joint_velocity_busy = False

    def _set_xarm_mode(self, mode: int) -> bool:
        try:
            if not self._set_mode_client.wait_for_service(timeout_sec=2.0):
                self._log.error("[xArm] set_mode service unavailable")
                return False

            request = SetInt16.Request()
            request.data = mode
            future = self._set_mode_client.call_async(request)
            if not self.wait_for_future(future, timeout=5) or future.result() is None:
                self._log.error(f"[xArm] set_mode({mode}) failed")
                return False

            self._wait_mode_report(lambda r: r.mode == mode, f"mode {mode}")

            if not self._set_state_client.wait_for_service(timeout_sec=2.0):
                self._log.error("[xArm] set_state service unavailable")
                return False

            request = SetInt16.Request()
            request.data = 0
            future = self._set_state_client.call_async(request)
            if not self.wait_for_future(future, timeout=5) or future.result() is None:
                self._log.error("[xArm] set_state(0) failed")
                return False

            self._wait_mode_report(
                lambda r: r.mode == mode and r.state != MODE_PENDING_STATE,
                f"mode {mode} ready",
            )
            self._log.info(f"[xArm] mode {mode}, state 0 OK")
            return True

        except Exception as exc:
            self._log.error(f"[xArm] _set_xarm_mode({mode}) error: {exc}")
            return False

    def _wait_mode_report(self, reported, label: str):
        start = self.seconds()
        while self.seconds() - start < MODE_SWITCH_TIMEOUT:
            robot = self._latest_robot_state
            if robot is not None and reported(robot):
                return
            self.sleep(0.02)
        self._log.warn(f"[xArm] {label} not reported after {MODE_SWITCH_TIMEOUT}s")

    def _stop_cartesian_velocity(self):
        try:
            request = MoveVelocity.Request()
            request.speeds = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
            request.is_tool_coord = False
            request.duration = 0.0
            if self._cartesian_velocity_client.wait_for_service(timeout_sec=1.0):
                self.wait_for_future(
                    self._cartesian_velocity_client.call_async(request), timeout=5
                )
            self._log.info("[xArm] velocity zeroed")
        except Exception as exc:
            self._log.error(f"[xArm] stop error: {exc}")

    def _restore_mode1(self, on_mode1=None):
        self._log.info("[xArm] restoring mode 1...")

        for attempt in range(MODE1_RETRY_ATTEMPTS):
            if not self._set_xarm_mode(0):
                self._log.warn(f"[xArm] mode 0 failed (attempt {attempt + 1})")
                self.sleep(1.0)
                continue

            if not self._set_xarm_mode(1):
                self._log.warn(f"[xArm] mode 1 failed (attempt {attempt + 1})")
                self.sleep(1.0)
                continue

            if on_mode1 is not None:
                on_mode1()
            self._wait_mode1_ready()
            self._log.info(f"[xArm] mode 1 restored (attempt {attempt + 1})")
            return

        self._log.error("[xArm] CRITICAL: could not restore mode 1!")

    def _wait_mode1_ready(self):
        start = self.seconds()
        self.sleep(MODE1_MIN_WAIT)
        while self.seconds() - start < MODE1_RECOVERY_TIME:
            robot = self._latest_robot_state
            if robot is not None and robot.mode == 1:
                if robot.state in MODE1_READY_STATES:
                    self._log.info(
                        f"[xArm] mode 1 ready after {self.seconds() - start:.2f}s"
                    )
                    return
            self.sleep(0.05)
        self._log.warn(f"[xArm] mode 1 not ready after {MODE1_RECOVERY_TIME}s")
