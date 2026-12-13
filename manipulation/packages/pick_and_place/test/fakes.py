"""A recording stand-in for RobotArm and Perception, so the pipelines can be
tested without a robot or a ROS graph."""

import copy
import math
from contextlib import contextmanager
from pathlib import Path
from types import SimpleNamespace
from typing import Any, Dict, List, Optional

import numpy as np
from frida_interfaces.msg import CollisionObject
from geometry_msgs.msg import PointStamped, PoseStamped
from scipy.spatial.transform import Rotation

from pick_and_place.pipelines import door_swing
from pick_and_place.pipelines.errors import PickAborted
from pick_and_place.pipelines.profiles import load_profiles
from pick_and_place.pipelines.shelf import ShelfScan
from pick_and_place.robot.arm import AttachResult, ContactResult
from pick_and_place.robot.base import Base


class FakeLogger:
    def __init__(self):
        self.info_messages: List[str] = []
        self.warn_messages: List[str] = []
        self.error_messages: List[str] = []

    def info(self, message, **kwargs):
        self.info_messages.append(str(message))

    def warn(self, message, **kwargs):
        self.warn_messages.append(str(message))

    def warning(self, message, **kwargs):
        self.warn_messages.append(str(message))

    def error(self, message, *args, **kwargs):
        self.error_messages.append(str(message))

    def debug(self, message):
        pass


class FakeObject:
    """Stand-in for a perceived collision object."""

    def __init__(self, height: float = 0.1):
        self.height = height


class FakeTFBuffer:
    """Returns a fixed base_link -> gripper transform."""

    def __init__(self, x=0.5, y=0.0, z=0.4, raises=False):
        self._xyz = (x, y, z)
        self._raises = raises

    def lookup_transform(self, target_frame, source_frame, when):
        if self._raises:
            raise RuntimeError("no transform available")
        from geometry_msgs.msg import TransformStamped

        transform = TransformStamped()
        transform.transform.translation.x = self._xyz[0]
        transform.transform.translation.y = self._xyz[1]
        transform.transform.translation.z = self._xyz[2]
        transform.transform.rotation.w = 1.0
        return transform


class FakeArm:
    """Records every call a pipeline makes, and lets tests script the replies.

    ``calls`` is the ordered list of method names, which is what most tests
    assert on: a pick strategy is defined by the sequence of things it does to
    the robot.

    Duck-types :class:`RobotArm` rather than inheriting an ABC; the suite fails
    if the two drift apart.
    """

    def __init__(
        self,
        tip_offsets: Optional[Dict[str, float]] = None,
        move_to_pose_results: Optional[List[bool]] = None,
        pregrasp_results: Optional[List[bool]] = None,
        descent_results: Optional[List[bool]] = None,
        contact_results: Optional[List[ContactResult]] = None,
        self_collides: Optional[List[bool]] = None,
        drive_rates: Optional[List[Optional[float]]] = None,
        ik_changes: Optional[List[Optional[List[float]]]] = None,
        attach_result: Optional[AttachResult] = None,
        named_position_results: Optional[List[bool]] = None,
        abort_after: Optional[int] = None,
        estop: bool = False,
        shelf_boxes_ok: bool = True,
        link_pose: Optional[PoseStamped] = None,
        tf_fails: bool = False,
    ):
        self._tf_fails = tf_fails
        self._estop = estop
        # Whether the planning scene takes the shelf boxes.
        self._shelf_boxes_ok = shelf_boxes_ok
        self.calls: List[str] = []
        self.phases: List[str] = []
        self.contexts: List[str] = []
        self.named_positions: List[str] = []
        self.poses: Dict[str, List[PoseStamped]] = {
            "move_to_pose": [],
            "move_to_pregrasp": [],
            "endpoint_self_collides": [],
        }
        self.descents: List[tuple] = []
        self.approaches: List[tuple] = []
        self.move_kwargs: List[dict] = []
        self.close_settles: List[float] = []
        self.guards: List[Any] = []
        self.guard_directions: List[Any] = []
        self.published_place_poses: List[PoseStamped] = []
        self.published_points: List[PointStamped] = []
        self.cartesian_velocities = []
        self.joint_velocities: List[list] = []
        self._link_pose = link_pose
        self.accelerations: List[float] = []
        self.joint_velocity_busy = False
        self._logger = FakeLogger()

        self.tf_buffer = FakeTFBuffer()
        self._tip_offsets = tip_offsets or {
            "ee_link_offset": -0.09,
            "rim_tip_offset": -0.18,
            "bowl_tip_offset": -0.12,
            "geometric_tip_offset": -0.17,
        }
        self._move_to_pose_results = list(move_to_pose_results or [])
        self._pregrasp_results = list(pregrasp_results or [])
        self._descent_results = list(descent_results or [])
        self._contact_results = list(contact_results or [])
        self._self_collides = list(self_collides or [])
        self._drive_rates = list(drive_rates or [])
        # Per nearest_ik call: the joint changes in degrees, None = unreachable.
        self._ik_changes = list(ik_changes or [])
        self._named_position_results = list(named_position_results or [])
        self._attach_result = attach_result or AttachResult(
            attached=True, lowest_object=FakeObject(), highest_object=FakeObject()
        )
        self._abort_after = abort_after
        self._abort_checks = 0

    @staticmethod
    def _next(queue: List[Any], default: Any) -> Any:
        return queue.pop(0) if queue else default

    # --- motion ------------------------------------------------------------

    def move_to_pose(self, pose, **kwargs):
        self.calls.append("move_to_pose")
        self.poses["move_to_pose"].append(pose)
        self.move_kwargs.append(kwargs)
        return self._next(self._move_to_pose_results, True)

    def move_to_pregrasp(self, pose, velocity=None, allow_pose_goal=True):
        self.calls.append("move_to_pregrasp")
        self.poses["move_to_pregrasp"].append(pose)
        return self._next(self._pregrasp_results, True)

    def move_to_named_position(self, name, velocity=None):
        self.calls.append("move_to_named_position")
        self.named_positions.append(name)
        return self._next(self._named_position_results, True)

    def move_joints(self, joint_positions, velocity=None):
        self.calls.append("move_joints")
        return True

    @contextmanager
    def acceleration_scaling(self, acceleration):
        self.accelerations.append(acceleration)
        yield

    def to_frame(self, msg, frame):
        """An identity transform: the fixtures already sit in the frame asked for."""
        self.calls.append(f"to_frame:{frame}")
        if self._tf_fails and msg.header.frame_id != frame:
            return None
        moved = copy.deepcopy(msg)
        moved.header.frame_id = frame
        return moved

    @staticmethod
    def look_at(source, target):
        from frida_motion_planning.utils.tf_utils import look_at

        return look_at(source, target)

    def link_pose(self, link, frame="link_base"):
        self.calls.append(f"link_pose:{link}")
        return self._link_pose

    def get_joints(self, degrees=True):
        self.calls.append("get_joints")
        return {"joints": {f"joint{i}": 0.0 for i in range(1, 7)}}

    def scan_environment(self):
        self.calls.append("scan_environment")

    def fixed_distance_descent(self, distance_m, speed_mm_s, descend=True):
        self.calls.append("fixed_distance_descent")
        self.descents.append((distance_m, speed_mm_s))
        return self._next(self._descent_results, True)

    def cartesian_approach(
        self,
        direction,
        distance_m,
        speed_mm_s,
        close_on_reach=False,
        angular=(0.0, 0.0, 0.0),
    ):
        self.calls.append("cartesian_approach")
        self.approaches.append((direction, distance_m, speed_mm_s))
        reached = self._next(self._descent_results, True)
        if reached and close_on_reach:
            self.close_gripper(settle_s=0.0)
        return reached

    def force_guarded_descent(self, guard, direction=(0.0, 0.0, -1.0)):
        self.calls.append("force_guarded_descent")
        self.guards.append(guard)
        self.guard_directions.append(direction)
        return self._next(
            self._contact_results, ContactResult(contact=True, descended_m=0.12)
        )

    def wait_until_ready(self):
        self.calls.append("wait_until_ready")

    @contextmanager
    def cartesian_velocity_mode(self, label, on_mode1=None):
        self.calls.append("cartesian_velocity_mode")
        yield

    def disable_tgpio_reset(self):
        self.calls.append("disable_tgpio_reset")

    def enter_joint_velocity_mode(self):
        self.calls.append("enter_joint_velocity_mode")
        return True

    def leave_joint_velocity_mode(self):
        self.calls.append("leave_joint_velocity_mode")
        return True

    def send_cartesian_velocity(self, linear, angular=(0.0, 0.0, 0.0), duration=0.3):
        self.calls.append("send_cartesian_velocity")
        self.cartesian_velocities.append((list(linear), list(angular)))

    def send_joint_velocity(self, speeds):
        self.calls.append("send_joint_velocity")
        self.joint_velocities.append(speeds)
        self.joint_velocity_busy = False

    def endpoint_self_collides(self, pose):
        self.calls.append("endpoint_self_collides")
        self.poses["endpoint_self_collides"].append(pose)
        return self._next(self._self_collides, False)

    def drive_joint_rate(self, pose, direction, distance, seed=None):
        self.calls.append("drive_joint_rate")
        return self._next(self._drive_rates, 0.0)

    def nearest_ik(self, pose, attempts=8):
        self.calls.append("nearest_ik")
        change = self._next(self._ik_changes, [0.0] * 6)
        if change is None:
            return None
        return {"joints": {}, "degrees": False}, np.array(change), None

    # --- gripper and scene --------------------------------------------------

    def open_gripper(self, settle_s=0.5):
        self.calls.append("open_gripper")

    def close_gripper(self, settle_s=1.5):
        self.calls.append("close_gripper")
        self.close_settles.append(settle_s)

    def clear_octomap(self, settle_s=0.0):
        self.calls.append("clear_octomap")

    def get_collision_objects(self):
        self.calls.append("get_collision_objects")
        return []

    def snapshot_scene(self):
        self.calls.append("snapshot_scene")
        return []

    def remove_collision_object(self, object_id):
        self.calls.append("remove_collision_object")
        return True

    def remove_all_collision_objects(self, attached=False):
        self.calls.append("remove_all_collision_objects")
        return True

    def attach_pick_object(self):
        self.calls.append("attach_pick_object")
        return self._attach_result

    def detach_pick_objects(self):
        self.calls.append("detach_pick_objects")
        return True

    def add_collision_object(self, obj):
        self.calls.append("add_collision_object")

    def set_shelf_boxes(self, boxes):
        self.calls.append("set_shelf_boxes")
        return self._shelf_boxes_ok

    def remove_shelf_scene(self):
        self.calls.append("remove_shelf_scene")

    def object_pick_height(self, obj, grasp_pose):
        self.calls.append("object_pick_height")
        return 0.05

    def object_height(self, lowest, highest):
        self.calls.append("object_height")
        return 0.12

    # --- state and observability --------------------------------------------

    def tcp_xyz(self):
        return (0.5, 0.0, 0.5)

    def now(self):
        # A real Time: message fields reject None on assignment.
        from builtin_interfaces.msg import Time

        return Time()

    def seconds(self):
        return 0.0

    def sleep(self, seconds):
        pass

    @property
    def estop_active(self):
        return self._estop

    @property
    def joint_state(self):
        return None

    def check_abort(self):
        self._abort_checks += 1
        if self._abort_after is not None and self._abort_checks > self._abort_after:
            raise PickAborted("e-stop active")

    def tip_offset(self, param_name):
        return self._tip_offsets[param_name]

    def wait_for_future(self, future, timeout=60):
        return future

    def bind_goal(self, goal_handle, feedback_factory=None):
        self.calls.append("bind_goal")

    def release_goal(self):
        self.calls.append("release_goal")

    def set_context(self, context):
        self.contexts.append(context)

    @contextmanager
    def phase(self, name):
        self.phases.append(name)
        yield

    def publish_place_pose(self, pose):
        self.published_place_poses.append(pose)

    def publish_debug_point(self, point):
        self.published_points.append(point)

    @property
    def logger(self):
        return self._logger


class ServiceStub:
    """A service client whose availability and reply are scripted."""

    def __init__(self, reply=None, available=True):
        self.reply = reply
        self.available = available
        self.requests: List[Any] = []

    def wait_for_service(self, timeout_sec=None):
        return self.available

    def call_async(self, request):
        self.requests.append(request)
        return _DoneFuture(self.reply)


class _DoneFuture:
    def __init__(self, value):
        self._value = value

    def done(self):
        return True

    def result(self):
        return self._value


class FakeBase:
    """Integrates each body-frame velocity for ``dt`` seconds into an odom pose."""

    def __init__(self, x=0.0, y=0.0, yaw=0.0, dt=0.05):
        self.state = np.array([x, y, yaw], dtype=float)
        self.dt = dt
        self.sent = []
        self.stops = 0
        self.moves = []

    def pose(self):
        return self.state.copy()

    def send(self, vx, vy, wz):
        self.sent.append((vx, vy, wz))
        yaw = self.state[2]
        self.state += self.dt * np.array(
            [
                vx * np.cos(yaw) - vy * np.sin(yaw),
                vx * np.sin(yaw) + vy * np.cos(yaw),
                wz,
            ]
        )

    def stop(self):
        self.stops += 1

    def move_to(self, target, tolerance=0.01, heading_tolerance=0.02, timeout=20.0):
        self.moves.append(np.array(target, dtype=float))
        self.state = np.array(target, dtype=float)
        return True


class FakePerception:
    """Scripted perception replies."""

    def __init__(
        self,
        located_point: Optional[PointStamped] = None,
        cluster=None,
        grasps: Optional[List[tuple]] = None,
        generated_grasps: Optional[Any] = None,
        heatmap_point: Optional[PointStamped] = None,
        surface_cloud: Optional[Any] = None,
        shelf_result: Optional[Any] = None,
        detections: Optional[List[Any]] = None,
        door_handle: Optional[Any] = None,
        door_angles: Optional[List[Optional[float]]] = None,
        gallery_point: Optional[PointStamped] = None,
    ):
        self.calls: List[str] = []
        self._door_handle = door_handle  # the DetectDoorHandle answer, None = not found
        # Per detect_door_angle call: the degrees seen, None = no leaf
        self._door_angles = list(door_angles or [])
        self._gallery_point = gallery_point  # None = not seen
        self.door_seeds: List[Any] = []
        self._shelf_result = shelf_result  # the DetectShelf answer to detect=True
        self._detections = list(detections or [])
        self.shelf_requests: List[tuple] = []
        self._logger = FakeLogger()
        self._located_point = located_point
        self._cluster = cluster
        self._grasps = list(grasps or [])
        self._generated_grasps = generated_grasps
        self.generate_timeouts: List[float] = []
        self.detect_timeouts: List[float] = []
        self.cluster_timeouts: List[float] = []
        self.cluster_bands: List[Any] = []

        self.heatmap_place_client = ServiceStub(
            reply=type("R", (), {"place_point": heatmap_point})()
            if heatmap_point is not None
            else None
        )
        self.place_perception_client = ServiceStub(
            reply=type("R", (), {"cluster_result": surface_cloud})()
            if surface_cloud is not None
            else None
        )

    @property
    def logger(self):
        return self._logger

    def locate_object(self, object_name, timeout=2.0):
        self.calls.append("locate_object")
        self.detect_timeouts.append(timeout)
        return self._located_point

    @staticmethod
    def point_in_range(point, min_distance, max_distance):
        return True

    def cluster_at(self, point, add_collision_objects=True, timeout=60.0, band=None):
        self.calls.append("cluster_at")
        self.cluster_timeouts.append(timeout)
        self.cluster_bands.append(band)
        return self._cluster

    def detect_shelf(self, reset=False, capture=False, detect=False, timeout=30.0):
        self.calls.append("detect_shelf")
        self.shelf_requests.append((reset, capture, detect))
        if detect:
            return self._shelf_result
        return SimpleNamespace(success=True, levels=[])

    def gallery_point(self, label, wait=3.0):
        self.calls.append("gallery_point")
        return self._gallery_point

    def detect_door_angle(self, hinge, closed, width, timeout=15.0):
        self.calls.append("detect_door_angle")
        angle = self._door_angles.pop(0) if self._door_angles else None
        return None if angle is None else SimpleNamespace(angle=angle)

    def detect_door_handle(self, frames=0, seed=None, timeout=15.0):
        self.calls.append("detect_door_handle")
        self.door_seeds.append(seed)
        return self._door_handle

    def detections(self, timeout=2.0):
        self.calls.append("detections")
        return list(self._detections)

    def detect_grasps(self, cluster, cfg_path):
        self.calls.append("detect_grasps")
        return self._grasps.pop(0) if self._grasps else ([], [])

    def generate_grasps(self, object_name, timeout=8.0):
        self.calls.append("generate_grasps")
        self.generate_timeouts.append(timeout)
        return self._generated_grasps


class FakeGenerateGraspsResponse:
    """Stand-in for the grasp generator's reply."""

    def __init__(
        self, pose, samples_collected: int = 5, grasps=None, object_type: str = ""
    ):
        self.pose = pose
        self.grasps = grasps or [pose]
        self.scores = [1.0] * len(self.grasps)
        self.object = CollisionObject(type=object_type)
        self.samples_collected = samples_collected
        self.success = True
        self.message = ""


def make_pose(x=0.5, y=0.0, z=0.3) -> PoseStamped:
    """A pose whose orientation is identity, so the approach axis is world +Z.

    That keeps the offset arithmetic in the tests readable: applying a tip
    offset of -0.09 moves the pose to z - 0.09.
    """
    pose = PoseStamped()
    pose.header.frame_id = "base_link"
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.position.z = z
    pose.pose.orientation.w = 1.0
    return pose


def make_point(x=0.5, y=0.0, z=0.3, frame="base_link") -> PointStamped:
    point = PointStamped()
    point.header.frame_id = frame
    point.point.x = x
    point.point.y = y
    point.point.z = z
    return point


def make_cluster(z_low=0.30, z_high=0.40, frame="base_link"):
    """A real PointCloud2, so the pipeline's height maths runs for real."""
    from sensor_msgs_py import point_cloud2
    from std_msgs.msg import Header

    header = Header()
    header.frame_id = frame
    points = [
        (0.5, 0.0, z_low),
        (0.5, 0.01, z_high),
        (0.51, 0.0, (z_low + z_high) / 2),
    ]
    return point_cloud2.create_cloud_xyz32(header, points)


def make_board(height, thickness=0.02, front=0.5, back=0.85, y=(-0.4, 0.4), objects=()):
    """A ShelfLevel as the scan returns it, in base_link."""
    return SimpleNamespace(
        height=height,
        thickness=thickness,
        front_x=front,
        back_x=back,
        y_min=y[0],
        y_max=y[1],
        clearance=0.3,
        objects=list(objects),
    )


# The shelf profile's numbers, as the core hands them to the scan.
SHELF_TUNING = load_profiles(
    Path(__file__).resolve().parents[1] / "config" / "pick_profiles.yaml"
)["shelf"].shelf


def make_shelf(
    levels=((0.39, 0.02), (0.68, 0.02)), extent=(-10, 10, -10, 10), base=None
):
    """A ShelfScan with boards at ``levels`` [(height, thickness)]; a wide extent by default."""
    front, back, y_min, y_max = extent
    return ShelfScan(
        levels=[make_board(h, t, front, back, (y_min, y_max)) for h, t in levels],
        boxes=[CollisionObject(id="frida_shelf_board_0")],
        front_x=front,
        back_x=back,
        y_min=y_min,
        y_max=y_max,
        tuning=SHELF_TUNING,
        base=base,
    )


class DoorWorld:
    """Kinematic pull door, drifting base and arm for whole door swings: door_sim.py's rules without physics.

    The wall is the plane x = 0 with the robot on +x; the leaf (``width``) hinges on the robot's ``side`` and opens
    toward +x. Odometry drifts as odom_drift.py (``drift`` = scale, yaw per m, yaw per rad); the depth check runs the
    real leaf_angle on a synthetic cloud. Not modelled: IK past a reach sphere, the arm's path on joint moves, physics.
    """

    THICKNESS = 0.04  # m, the leaf
    HANDLE_INSET = 0.119  # m from the latch edge to the bar's middle (office_door)
    HANDLE_STANDOFF = 0.07  # m, the bar's front off the door face
    HANDLE_HEIGHT = 1.0
    LIMIT = 100.0  # deg the leaf opens at most
    STIFFNESS = 1500.0  # N/m of grip error, as door_sim.py
    LOSE_DISTANCE = 0.05  # m of grip error that loses the lever, as door_sim.py
    EFFORT_ARM = 0.5  # m, joint torque per N at the fingertips
    PADDLE_RADIUS = 0.015  # m, the closed fingers
    REACH = 0.75  # m from link_base the grasp frame reaches
    TIP = 0.17  # m from the grasp frame to the fingertips (geometric_tip_offset)
    MOUNT = (
        0.041,
        -0.004,
        0.52,
    )  # link_base in base_link, turned +90 deg (robot.xacro)
    CAMERA = (0.25, 0.0, 1.2)  # m in base_link at the stare pose, looking ahead
    FOV = 55.0  # deg either side
    NAMED = {"nav_pose": (0.0, 0.2, 0.3), "door_handle_stare": (0.0, -0.3, 0.4)}
    MOVE_TIME = 3.0  # s per joint move
    STEP = 0.05  # s, the base integration step

    def __init__(self, width, side, drift=(0.0, 0.0, 0.0), seed=0):
        self.width, self.side = width, side
        self.sign = 1.0 if side == "right" else -1.0
        self.hinge = np.array([0.0, self.sign * width / 2])
        self.closed = np.array([0.0, -self.sign])
        self.scale, self.yaw_per_m, self.yaw_per_rad = drift
        self.rng = np.random.default_rng(seed)
        self.angle = 0.0  # deg, the true leaf
        self.t = 0.0
        self.command = np.zeros(3)
        x, y = self.handle_point(0.0)
        # Lined up by door_swing.align, facing the door
        self.pose = np.array(
            [x + door_swing.HANDLE_AHEAD, y + door_swing.HANDLE_SIDE, math.pi]
        )
        self.odom = self.pose.copy()
        self.tip = None  # fingertips in link_base
        self.gripping = False
        self.effort = 0.0
        self.clearance = math.inf  # m, the base footprint to the leaf, lowest so far
        self.hits = []  # the fingers driven into the leaf
        self.events = []
        self.timings = {}  # s per pipeline phase
        self.phase = self.closest = (
            ""  # the phase now, and when the base came nearest the leaf
        )
        self.arm, self.base = WorldArm(self), WorldBase(self)
        self.perception = WorldPerception(self)

    def direction(self, angle: float) -> np.ndarray:
        """Unit vector along the leaf from the hinge, ``angle`` deg open."""
        a = math.radians(self.sign * angle)
        c, s = math.cos(a), math.sin(a)
        x, y = self.closed
        return np.array([c * x - s * y, s * x + c * y])

    def normal(self, angle: float) -> np.ndarray:
        """The leaf's front face normal (toward the robot when shut)."""
        return self.direction(angle + 90.0)

    def handle_point(self, angle: float) -> np.ndarray:
        """The bar's front middle (x, y), ``angle`` deg open."""
        along = (self.width - self.HANDLE_INSET) * self.direction(angle)
        return self.hinge + along + self.HANDLE_STANDOFF * self.normal(angle)

    def leaf_coords(self, point, angle=None) -> tuple:
        """(along, across) of ``point`` (x, y): across is 0 on the front face, -THICKNESS on the back."""
        angle = self.angle if angle is None else angle
        rel = np.asarray(point[:2]) - self.hinge
        return float(rel @ self.direction(angle)), float(rel @ self.normal(angle))

    @staticmethod
    def _planar(x, y, yaw, z=0.0) -> np.ndarray:
        m = np.eye(4)
        m[:2, :2] = [[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]]
        m[:3, 3] = x, y, z
        return m

    def frame(self, name: str, true: bool = False) -> np.ndarray:
        """4x4 of ``name`` in odom as the robot believes it, or in the world with ``true``."""
        if name == "odom":
            return np.eye(4)
        base = self._planar(*(self.pose if true else self.odom))
        if name == "link_base":
            return base @ self._planar(*self.MOUNT[:2], math.pi / 2, self.MOUNT[2])
        return base

    def fingertip(self) -> np.ndarray:
        return (self.frame("link_base", True) @ [*self.tip, 1.0])[:3]

    def handle_answer(self):
        """The DetectDoorHandle answer from the lined-up base, the leaf shut, with a little noise."""
        to_base = np.linalg.inv(self.frame("base_link", True))
        x, y, z = (to_base @ [*self.handle_point(0.0), self.HANDLE_HEIGHT, 1.0])[:3]
        yaw = math.atan2(*self.normal(0.0)[::-1]) - self.pose[2]
        yaw += math.radians(self.rng.normal(scale=1.0))
        noise = self.rng.normal(scale=0.005, size=3)
        return SimpleNamespace(
            center=make_point(*(np.array([x, y, z]) + noise)),
            door_normal=SimpleNamespace(x=math.cos(yaw), y=math.sin(yaw), z=0.0),
            length=0.13,
            standoff=self.HANDLE_STANDOFF,
        )

    def pull(self, distance: float):
        """The straight pull before the swing: fingertips from the bar ``distance`` back (link_base +y), gripping."""
        bar = [*self.handle_point(0.0), self.HANDLE_HEIGHT, 1.0]
        self.tip = (np.linalg.inv(self.frame("link_base", True)) @ bar)[:3]
        self.gripping = True
        self.tip = self.tip + [0.0, distance, 0.0]
        self.follow()

    def step(self, dt: float):
        """Drive the base ``dt`` s at the command; odometry drifts and the leaf follows the fingertips."""
        vx, vy, wz = self.command
        for pose, scale in ((self.pose, 1.0), (self.odom, 1.0 + self.scale)):
            c, s = math.cos(pose[2]), math.sin(pose[2])
            pose[:2] += scale * dt * np.array([c * vx - s * vy, s * vx + c * vy])
        turn = dt * wz
        self.pose[2] += turn
        self.odom[2] += (
            turn
            + self.yaw_per_m * dt * math.hypot(vx, vy)
            + self.yaw_per_rad * abs(turn)
        )
        self.t += dt
        self.follow()
        gap = self.base_clearance()
        if gap < self.clearance:
            self.clearance, self.closest = gap, self.phase

    def follow(self):
        """The leaf turns with a gripped lever, or is pushed by the closed fingers; sets the arm effort."""
        self.effort = 0.0
        if self.tip is None:
            return
        tip = self.fingertip()[:2]
        if self.gripping:
            # door_sim.py: the leaf keeps the bar nearest the grip, the rest is a spring on the fingertips
            start, rel = self.handle_point(0.0) - self.hinge, tip - self.hinge
            turn = math.atan2(np.cross(start, rel), start @ rel)
            self.angle = float(np.clip(self.sign * math.degrees(turn), 0.0, self.LIMIT))
            error = float(np.linalg.norm(tip - self.handle_point(self.angle)))
            self.effort = self.STIFFNESS * error * self.EFFORT_ARM
            if error > self.LOSE_DISTANCE:
                self.gripping, self.effort = False, 0.0
                self.events.append(f"grip lost at {self.angle:.0f} deg")
            return
        along, across = self.leaf_coords(tip)
        r, t = self.PADDLE_RADIUS, self.THICKNESS
        if not (0.0 <= along <= self.width and -t - r < across < r):
            return
        # From behind it pushes the leaf open until the back face touches; from in front, shut
        behind = across < -t / 2
        target = -t - r if behind else r
        lo, hi = (self.angle, self.LIMIT) if behind else (0.0, self.angle)
        # across = |rel| cos(bearing - normal bearing): the angles that put the tip on the face
        rel = tip - self.hinge
        off = math.atan2(rel[1], rel[0]) - math.atan2(*self.normal(0.0)[::-1])
        spread = math.acos(np.clip(target / np.linalg.norm(rel), -1.0, 1.0))
        options = [
            self.angle
            + math.remainder(
                math.degrees(self.sign * (off - k * spread)) - self.angle, 360.0
            )
            for k in (1.0, -1.0)
        ]
        fits = [a for a in options if lo - 1e-9 <= a <= hi + 1e-9]
        if fits:
            self.angle = min(fits, key=lambda a: abs(a - self.angle))
            return
        # Against the stop: the overlap loads the arm
        self.angle = hi if behind else lo
        overlap = abs(self.leaf_coords(tip)[1] - target)
        self.effort = self.STIFFNESS * overlap * self.EFFORT_ARM

    def depth(self) -> float:
        """m the fingertips are into the leaf (inflated by the paddle radius); <= 0 is clear of it."""
        along, across = self.leaf_coords(self.fingertip())
        r, t = self.PADDLE_RADIUS, self.THICKNESS
        return min(along + r, self.width + r - along, across + t + r, r - across)

    def drive(self, direction, distance: float, speed: float, guard=None):
        """Move the fingertips ``distance`` along ``direction`` (link_base) at ``speed`` mm/s, 2 mm at a time.

        Unguarded, going deeper into the leaf is a hit and stops; with ``guard``, contact past its min_contact_descent stops.
        Returns (m moved, contact).
        """
        unit = np.asarray(direction, dtype=float)
        unit /= np.linalg.norm(unit)
        moved = 0.0
        while moved < distance - 1e-9:
            d = min(0.002, distance - moved)
            before = self.depth()
            self.tip = self.tip + unit * d
            moved += d
            self.t += d / (speed / 1000.0)
            deeper = self.depth() > max(before, 0.0) + 1e-6
            if guard is None and not self.gripping and deeper:
                self.hits.append(f"fingers into the leaf at {self.angle:.0f} deg")
                return moved, True
            if guard is not None and self.depth() >= 0.0:
                if moved >= guard.min_contact_descent:
                    return moved, True
            self.follow()
        return moved, False

    def base_clearance(self) -> float:
        """m from the base footprint (true pose) to the leaf; <= 0 is touching."""
        mid = -self.THICKNESS / 2 * self.normal(self.angle)
        points = (
            self.hinge
            + mid
            + np.outer(np.linspace(0, self.width, 21), self.direction(self.angle))
        )
        c, s = math.cos(self.pose[2]), math.sin(self.pose[2])
        rel = points - self.pose[:2]
        local = rel @ np.array([[c, -s], [s, c]])
        low, high = door_swing.FOOTPRINT.min(axis=0), door_swing.FOOTPRINT.max(axis=0)
        outside = np.maximum(np.maximum(low - local, local - high), 0.0)
        return float(np.linalg.norm(outside, axis=1).min()) - self.THICKNESS / 2

    def cloud(self) -> np.ndarray:
        """Depth points (base_link) the stare camera sees: the wall beside the doorway and the leaf's near face."""
        jamb = self.width / 2 + 0.06
        ys = np.concatenate([np.arange(-3.0, -jamb, 0.03), np.arange(jamb, 3.0, 0.03)])
        wall = np.column_stack([np.zeros_like(ys), ys])
        world = self.frame("base_link", True)
        camera = (world @ [*self.CAMERA, 1.0])[:2]
        edge = self.hinge + self.width * self.direction(self.angle)
        # The wall hidden behind the leaf
        wall = wall[~_crosses(camera, wall, self.hinge, edge)]
        normal = self.normal(self.angle)
        face = 0.0 if (camera - self.hinge) @ normal > 0 else -self.THICKNESS
        along = np.arange(0.02, self.width, 0.02)
        leaf = self.hinge + face * normal + np.outer(along, self.direction(self.angle))
        flat = np.vstack([wall, leaf])
        heights = np.arange(0.2, 2.0, 0.05)
        points = np.column_stack(
            [np.repeat(flat, len(heights), axis=0), np.tile(heights, len(flat))]
        )
        local = (
            np.linalg.inv(world) @ np.column_stack([points, np.ones(len(points))]).T
        ).T[:, :3]
        ray = local[:, :2] - self.CAMERA[:2]
        bearing = np.degrees(np.arctan2(ray[:, 1], ray[:, 0]))
        seen = (np.abs(bearing) < self.FOV) & (np.linalg.norm(ray, axis=1) < 4.0)
        return local[seen] + self.rng.normal(scale=0.003, size=(int(seen.sum()), 3))

    def clock(self):
        """Stands in for the ``time`` module: sleeping steps the world."""
        world = self

        class Clock:
            @staticmethod
            def time():
                return world.t

            @staticmethod
            def sleep(seconds):
                steps = max(1, math.ceil(seconds / world.STEP - 1e-9))
                for _ in range(steps):
                    world.step(seconds / steps)

        return Clock


def _crosses(a, b, c, d) -> np.ndarray:
    """Whether segments a-b (b: N points) cross segment c-d, all (x, y)."""

    def turn(p, q, r):
        return (q[..., 0] - p[..., 0]) * (r[..., 1] - p[..., 1]) - (
            q[..., 1] - p[..., 1]
        ) * (r[..., 0] - p[..., 0])

    a = np.broadcast_to(a, b.shape)
    return (turn(a, b, c) * turn(a, b, d) < 0) & (turn(c, d, a) * turn(c, d, b) < 0)


class WorldArm(FakeArm):
    """FakeArm whose fingertips live in a DoorWorld: kinematic moves, frames from the drifting odometry."""

    def __init__(self, world):
        super().__init__()
        self.world = world

    def to_frame(self, msg, frame):
        w = self.world
        m = np.linalg.inv(w.frame(frame)) @ w.frame(msg.header.frame_id)
        out = copy.deepcopy(msg)
        out.header.frame_id = frame
        if isinstance(msg, PointStamped):
            p = msg.point
            out.point.x, out.point.y, out.point.z = map(
                float, (m @ [p.x, p.y, p.z, 1.0])[:3]
            )
            return out
        p, o = msg.pose.position, msg.pose.orientation
        q = out.pose.position
        q.x, q.y, q.z = map(float, (m @ [p.x, p.y, p.z, 1.0])[:3])
        turned = Rotation.from_matrix(m[:3, :3]) * Rotation.from_quat(
            [o.x, o.y, o.z, o.w]
        )
        o = out.pose.orientation
        o.x, o.y, o.z, o.w = map(float, turned.as_quat())
        return out

    @property
    def joint_state(self):
        return SimpleNamespace(effort=[0.0, self.world.effort, 0.0, 0.0, 0.0, 0.0])

    @contextmanager
    def phase(self, name):
        start, self.world.phase = self.world.t, name
        yield
        self.world.timings[name] = (
            self.world.timings.get(name, 0.0) + self.world.t - start
        )

    def move_to_named_position(self, name, velocity=None):
        self.named_positions.append(name)
        self.world.tip = np.array(self.world.NAMED[name], dtype=float)
        self.world.t += self.world.MOVE_TIME
        return True

    def open_gripper(self, settle_s=0.5):
        self.calls.append("open_gripper")
        self.world.gripping = False

    def nearest_ik(self, pose, attempts=8):
        p = pose.pose.position
        if np.linalg.norm([p.x, p.y, p.z]) > self.world.REACH:
            return None
        return pose, np.zeros(6), None

    def drive_joint_rate(self, pose, direction, distance, seed=None):
        return 1.0

    def move_joints(self, joint_positions, velocity=None):
        """``joint_positions`` is the grasp-frame pose nearest_ik was given."""
        w = self.world
        p, o = joint_positions.pose.position, joint_positions.pose.orientation
        axis = Rotation.from_quat([o.x, o.y, o.z, o.w]).apply([0.0, 0.0, w.TIP])
        w.tip = np.array([p.x, p.y, p.z]) + axis
        w.t += w.MOVE_TIME
        # The arm cannot end behind the leaf without going through it
        along, across = w.leaf_coords(w.fingertip())
        if w.depth() > 0.0 or (
            across < -w.THICKNESS and along <= w.width + w.PADDLE_RADIUS
        ):
            w.hits.append(f"joint move ends behind the leaf, {along:.2f} m along it")
        return True

    def cartesian_approach(
        self,
        direction,
        distance_m,
        speed_mm_s,
        close_on_reach=False,
        angular=(0.0, 0.0, 0.0),
    ):
        self.approaches.append((direction, distance_m, speed_mm_s))
        _, hit = self.world.drive(direction, distance_m, speed_mm_s)
        return not hit

    def force_guarded_descent(self, guard, direction=(0.0, 0.0, -1.0)):
        self.guard_directions.append(direction)
        moved, contact = self.world.drive(
            direction, guard.max_descent, guard.descent_speed, guard
        )
        return ContactResult(contact=contact, descended_m=moved)


class WorldBase(Base):
    """The real Base.move_to controller on a DoorWorld's drifting odometry."""

    def __init__(self, world):
        self.world = world
        self._log = FakeLogger()
        self.moves = []

    def pose(self):
        return self.world.odom.copy()

    def send(self, vx, vy, wz):
        self.world.command = np.array([vx, vy, wz], dtype=float)

    def stop(self):
        self.world.command = np.zeros(3)

    def move_to(self, target, **kwargs):
        self.moves.append(np.array(target, dtype=float))
        return super().move_to(target, **kwargs)


class WorldPerception(FakePerception):
    """detect_door_angle runs the real leaf_angle on the DoorWorld's synthetic depth."""

    def __init__(self, world):
        super().__init__()
        self.world = world

    def detect_door_angle(self, hinge, closed, width, timeout=15.0):
        from perception_3d.approach_door import leaf_angle

        self.calls.append("detect_door_angle")
        to_base = np.linalg.inv(self.world.frame("base_link"))
        h = (to_base @ [hinge.point.x, hinge.point.y, 0.0, 1.0])[:3]
        c = to_base[:3, :3] @ [closed[0], closed[1], 0.0]
        found = leaf_angle(self.world.cloud(), h, c, width)
        self.world.events.append(
            f"seen {found[0] if found else None} at {self.world.angle:.1f}"
        )
        return (
            None if found is None else SimpleNamespace(angle=found[0], points=found[1])
        )
