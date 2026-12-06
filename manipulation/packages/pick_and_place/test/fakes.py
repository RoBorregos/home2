"""A recording stand-in for RobotArm and Perception, so the pipelines can be
tested without a robot or a ROS graph."""

import copy
from contextlib import contextmanager
from pathlib import Path
from types import SimpleNamespace
from typing import Any, Dict, List, Optional

import numpy as np
from frida_interfaces.msg import CollisionObject
from geometry_msgs.msg import PointStamped, PoseStamped

from pick_and_place.pipelines.errors import PickAborted
from pick_and_place.pipelines.profiles import load_profiles
from pick_and_place.pipelines.shelf import ShelfScan
from pick_and_place.robot.arm import AttachResult, ContactResult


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
