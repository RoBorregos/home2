#!/usr/bin/env python3
"""Docks the omnibase at a table, counter or shelf. How it works: navigation/README.md,
"Docking to a table / shelf"."""

import json
import math
import os
import time
import threading
import collections

import numpy as np

import rclpy
import rclpy.parameter
from rclpy.node import Node
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time as RclpyTime
from rclpy.duration import Duration

from rcl_interfaces.msg import SetParametersResult, Parameter as ParameterMsg, ParameterValue, ParameterType
from rcl_interfaces.srv import SetParameters, GetParameters
from rclpy.action import ActionClient
from std_srvs.srv import Trigger
from std_msgs.msg import Bool, ColorRGBA
from geometry_msgs.msg import TwistStamped, Point, PoseStamped, PointStamped
from sensor_msgs.msg import LaserScan, PointCloud2
from nav_msgs.msg import MapMetaData, Odometry, OccupancyGrid, Path
from map_msgs.msg import OccupancyGridUpdate
from nav2_msgs.action import FollowPath, ComputePathToPose
from action_msgs.msg import GoalStatus
from visualization_msgs.msg import Marker, MarkerArray

import tf2_ros

from frida_constants.task_clock import TaskClock
import yaml
from ament_index_python.packages import get_package_share_directory
from tf2_geometry_msgs import do_transform_point

from nav_main import approach_planner as ap
from nav_main.handover import can_stop, faces_goal, same_face

try:
    from sensor_msgs_py import point_cloud2 as pc2
    _HAVE_PC2 = True
except Exception:
    _HAVE_PC2 = False

# The reach check asks MoveIt for IK; the navigation container may not ship
# moveit_msgs, in which case docking simply runs without it.
try:
    from moveit_msgs.srv import GetPositionIK
    _HAVE_MOVEIT = True
except Exception:
    _HAVE_MOVEIT = False

from frida_interfaces.srv import DockTable
from frida_constants.navigation_constants import (
    DOCK_SERVICE,
    UNDOCK_SERVICE,
    DOCK_PREVIEW_SERVICE,
    DOCKER_DOCK_TABLE_SERVICE,
    LOCAL_COSTMAP_PARAMS,
    DOCKED_TOPIC,
    SCAN_TOPIC,
    POINT_CLOUD_TOPIC,
    DOCK_BUDGET,
    WAKE_NAV2_SERVICE,
    RELEASE_BASE_SERVICE,
    RELEASE_BASE_TIMEOUT,
    STOP_WATCH_SERVICE,
    TIMEOUT_NAV2_LIFECYCLE,
)

# Range (m) of the points used to look for a surface from another pose.
WIDE_RANGE = 3.0

# Old DockTable `offset` callers: the base used to stop `offset + 0.19` m (the old
# docker's min_safe) from the face; converted to the robot-front gap they produced.
LEGACY_DOCK_MIN_SAFE = 0.19

# Cell and side (m) of the grid built from the sensors while nav2 is paused.
SENSOR_GRID_RES = 0.025
SENSOR_GRID_SIZE = 4.0


def quat_to_rot(x, y, z, w):
    """Quaternion -> 3x3 rotation matrix."""
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-9:
        return np.eye(3)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def reduce_angle_mod_pi(a):
    """Map an (undirected) line/normal angle to (-pi/2, pi/2]."""
    a = math.atan2(math.sin(a), math.cos(a))  # to (-pi, pi]
    if a > math.pi / 2:
        a -= math.pi
    elif a <= -math.pi / 2:
        a += math.pi
    return a


def ransac_line(pts, iters, thresh, min_inliers):
    """RANSAC 2D line fit. pts: Nx2. Returns dict (normal, direction, centroid,
    inlier mask, count) or None."""
    n = len(pts)
    if n < max(2, min_inliers):
        return None
    best_mask = None
    best_count = 0
    for _ in range(iters):
        i, j = np.random.randint(0, n), np.random.randint(0, n)
        if i == j:
            continue
        p1, p2 = pts[i], pts[j]
        d = p2 - p1
        norm = math.hypot(d[0], d[1])
        if norm < 1e-6:
            continue
        nx, ny = -d[1] / norm, d[0] / norm          # line normal
        c = -(nx * p1[0] + ny * p1[1])
        dist = np.abs(pts[:, 0] * nx + pts[:, 1] * ny + c)
        mask = dist < thresh
        cnt = int(mask.sum())
        if cnt > best_count:
            best_count, best_mask = cnt, mask
    if best_mask is None or best_count < min_inliers:
        return None
    # Total-least-squares refit on the inliers (PCA).
    inl = pts[best_mask]
    centroid = inl.mean(axis=0)
    _, _, vv = np.linalg.svd(inl - centroid)
    direction = vv[0] / (np.linalg.norm(vv[0]) + 1e-12)
    normal = np.array([-direction[1], direction[0]])
    return {"normal": normal, "direction": direction, "centroid": centroid,
            "mask": best_mask, "count": best_count}


def circle_from_3(p1, p2, p3):
    """Exact circle through 3 points. Returns (cx, cy, r) or None if collinear."""
    ax, ay = p1
    bx, by = p2
    cx, cy = p3
    d = 2.0 * (ax * (by - cy) + bx * (cy - ay) + cx * (ay - by))
    if abs(d) < 1e-9:
        return None
    a2, b2, c2 = ax * ax + ay * ay, bx * bx + by * by, cx * cx + cy * cy
    ux = (a2 * (by - cy) + b2 * (cy - ay) + c2 * (ay - by)) / d
    uy = (a2 * (cx - bx) + b2 * (ax - cx) + c2 * (bx - ax)) / d
    return ux, uy, math.hypot(ax - ux, ay - uy)


def fit_circle_lsq(pts):
    """Algebraic (Kåsa) least-squares circle refit. pts: Nx2. Returns (cx, cy, r)
    or None."""
    x, y = pts[:, 0], pts[:, 1]
    A = np.column_stack([2.0 * x, 2.0 * y, np.ones(len(pts))])
    b = x * x + y * y
    try:
        sol, *_ = np.linalg.lstsq(A, b, rcond=None)
    except np.linalg.LinAlgError:
        return None
    cx, cy, c0 = sol
    r2 = c0 + cx * cx + cy * cy
    if r2 <= 0:
        return None
    return float(cx), float(cy), math.sqrt(r2)


def ransac_circle(pts, iters, thresh, min_inliers, rmin, rmax):
    """RANSAC 2D circle fit from random 3-point samples (radius gated to
    [rmin, rmax]). pts: Nx2. Returns dict (center, radius, mask, count) or None."""
    n = len(pts)
    if n < max(3, min_inliers):
        return None
    best_mask = None
    best_count = 0
    best_center = None
    best_radius = 0.0
    for _ in range(iters):
        i, j, k = np.random.randint(0, n, size=3)
        if i == j or j == k or i == k:
            continue
        c = circle_from_3(pts[i], pts[j], pts[k])
        if c is None:
            continue
        cx, cy, r = c
        if r < rmin or r > rmax:
            continue
        dist = np.abs(np.hypot(pts[:, 0] - cx, pts[:, 1] - cy) - r)
        mask = dist < thresh
        cnt = int(mask.sum())
        if cnt > best_count:
            best_count, best_mask = cnt, mask
            best_center, best_radius = np.array([cx, cy]), r
    if best_mask is None or best_count < min_inliers:
        return None
    # Least-squares refit on the inliers for a stable centre/radius.
    refit = fit_circle_lsq(pts[best_mask])
    if refit is not None and rmin <= refit[2] <= rmax:
        best_center = np.array([refit[0], refit[1]])
        best_radius = refit[2]
    return {"center": best_center, "radius": float(best_radius),
            "mask": best_mask, "count": best_count}


class TableDocker(Node):
    def __init__(self):
        super().__init__("table_docker")
        self.clock = TaskClock(self)

        # --- Topics / frames ---
        self.cmd_vel_topic = self.declare_parameter("cmd_vel_topic", "/cmd_vel").value
        self.scan_topic = self.declare_parameter("scan_topic", SCAN_TOPIC).value
        self.cloud_topic = self.declare_parameter("cloud_topic", POINT_CLOUD_TOPIC).value
        self.odom_topic = self.declare_parameter("odom_topic", "/odometry/filtered").value
        self.base_frame = self.declare_parameter("base_frame", "base_link").value
        self.odom_frame = self.declare_parameter("odom_frame", "odom").value

        # --- Detection ---
        # 'scan' | 'cloud' | 'both'. Cloud catches the table EDGE/shelf face above
        # the lidar plane; scan is the reliable safety distance + a fallback face.
        self.detect_source = self.declare_parameter("detect_source", "both").value
        self.frontal_fov = math.radians(self.declare_parameter("frontal_fov_deg", 70.0).value)
        self.max_detect_range = self.declare_parameter("max_detect_range", 1.5).value
        self.det_min_height = self.declare_parameter("det_min_height", 0.20).value
        self.det_max_height = self.declare_parameter("det_max_height", 1.20).value
        self.ransac_iters = int(self.declare_parameter("ransac_iters", 300).value)
        self.ransac_thresh = self.declare_parameter("ransac_thresh", 0.03).value
        self.ransac_min_inliers = int(self.declare_parameter("ransac_min_inliers", 12).value)
        # How many recent cloud/scan frames to accumulate for ONE stable fit.
        self.num_samples = int(self.declare_parameter("num_samples", 3).value)
        self.collect_timeout = self.declare_parameter("collect_timeout", 3.0).value
        self.fit_attempts = int(self.declare_parameter("fit_attempts", 5).value)
        # Fit the FRONT EDGE only: keep the nearest point per angular bin (the
        # contour facing the robot) before RANSAC, so the line locks onto the table
        # edge instead of cutting through the middle of the table-top points.
        self.use_front_contour = self.declare_parameter("use_front_contour", True).value
        self.contour_bin_deg = self.declare_parameter("contour_bin_deg", 1.0).value

        # --- Surface shape: 'auto' | 'line' | 'circle'; the profile's `shape` wins ---
        self.table_shape = self.declare_parameter("table_shape", "auto").value
        # Round table is ~0.40 m radius; gate the RANSAC circle to [0.20, 0.90] m so
        # noise/legs/walls can't masquerade as a plausible table.
        self.circle_min_radius = self.declare_parameter("circle_min_radius", 0.20).value
        self.circle_max_radius = self.declare_parameter("circle_max_radius", 0.90).value

        # --- Geometry: fallback footprint; keep in sync with nav2_omni*.yaml ---
        self.footprint = self._parse_footprint(self.declare_parameter(
            "footprint", "[[0.325, 0.25], [0.325, -0.25], [-0.325, -0.25], [-0.325, 0.25]]").value)

        # --- Per-call request: DockTable sets it; as parameters, only for the Trigger dock ---
        self.surface_type = self.declare_parameter("surface_type", "").value
        self.target_gap = self.declare_parameter("target_gap", -1.0).value
        self.target_point = list(self.declare_parameter(
            "target_point", rclpy.Parameter.Type.DOUBLE_ARRAY).value or [])
        self.target_frame = self.declare_parameter("target_frame", "map").value
        # Verify candidates with the arm's IK against the 3D target_point.
        self.check_reach = self.declare_parameter("check_reach", False).value
        # Outcome of the last dock (JSON), for benchmarks/debugging (the typed
        # DockTable returns it in its response).
        self.last_result = self.declare_parameter("last_result", "{}").value
        self._last_result = {}
        # Append every dock outcome as one JSON line to this file ("" = off), to
        # tune the reach bands from real runs.
        self.result_log = self.declare_parameter("result_log", "").value
        self.profiles_file = self.declare_parameter("profiles_file", "").value
        self._load_profiles()

        # --- Planned approach (base placement + MPPI) ---
        self.costmap_topic = self.declare_parameter("costmap_topic", "/local_costmap/costmap").value
        self.use_planned_motion = self.declare_parameter("use_planned_motion", True).value
        # Pre-dock pose: this far (m) in front of the planned pose; MPPI drives
        # there, the straight-in controller closes the rest.
        self.predock_distance = self.declare_parameter("predock_distance", 0.20).value
        # Skip MPPI when already this close to the pre-dock pose.
        self.predock_skip = self.declare_parameter("predock_skip", 0.06).value
        self.motion_timeout = self.declare_parameter("motion_timeout", 15.0).value
        # Cap for the whole dock, below nav_central's DOCK_CLIENT_TIMEOUT.
        self.dock_timeout = self.declare_parameter("dock_timeout", DOCK_BUDGET).value
        # Seconds of dock_timeout kept back for the final straight-in.
        self.servo_reserve = self.declare_parameter("servo_reserve", 8.0).value
        # Score added to poses with less than 3 cm of room beyond the padding (~5 cm sideways).
        self.tight_penalty = self.declare_parameter("tight_penalty", 0.15).value
        # Without a target object, how far (m) along the surface from the staging pose
        # the base may go: further away it is another piece of furniture.
        self.max_shift_no_target = self.declare_parameter("max_shift_no_target", 0.30).value
        # Fast path: servo straight in when the dock pose is close and the sweep is free.
        self.use_fast_path = self.declare_parameter("use_fast_path", True).value
        self.fast_path_max_dist = self.declare_parameter("fast_path_max_dist", 1.2).value
        self.fast_path_max_yaw = self.declare_parameter("fast_path_max_yaw", 0.5).value
        # Relaxed tolerances (rad, m) to accept a dock inside the reach band when time runs out.
        self.degraded_yaw_tol = self.declare_parameter("degraded_yaw_tol", 0.10).value
        self.degraded_lateral_tol = self.declare_parameter("degraded_lateral_tol", 0.08).value
        self.goal_checker = self.declare_parameter("goal_checker", "general_goal_checker").value
        # MPPI only has to reach the pre-dock neighbourhood; the straight-in
        # controller corrects the rest against the re-detected face.
        self.precise_xy_tol = self.declare_parameter("precise_xy_tol", 0.10).value
        self.precise_yaw_tol = self.declare_parameter("precise_yaw_tol", 0.15).value
        # Another leg runs if re-planning at the pre-dock moved the pose more than replan_shift.
        self.max_motion_legs = int(self.declare_parameter("max_motion_legs", 2).value)
        self.replan_shift = self.declare_parameter("replan_shift", 0.15).value
        # Once docked, re-detect up close and correct if the plan moves > refine_shift.
        self.refine_passes = int(self.declare_parameter("refine_passes", 1).value)
        self.refine_shift = self.declare_parameter("refine_shift", 0.03).value
        # Close-range re-detection only looks at the strip the arm will work on.
        self.refine_fov_deg = self.declare_parameter("refine_fov_deg", 50.0).value
        # A close-range face fit at least this long (m) keeps its own orientation;
        # shorter ones borrow the orientation of the longer, farther fit.
        self.fuse_min_span = self.declare_parameter("fuse_min_span", 0.40).value
        # Cells within this distance of the docked face belong to the surface itself.
        self.face_ignore_margin = self.declare_parameter("face_ignore_margin", 0.06).value
        # ...and this much (m) past each end of the face: a bin beside the table still counts.
        self.face_ignore_extend = self.declare_parameter("face_ignore_extend", 0.40).value
        # Paths around obstacles are followed by the docker: MPPI would cut the corners.
        self.follow_detours = self.declare_parameter("follow_detours", True).value
        self.path_speed = self.declare_parameter("path_speed", 0.20).value
        # Dock without stopping: distance to Nav2's goal where the docker starts looking
        self.handover_range = self.declare_parameter("handover_range", 1.5).value
        self.straight_speed = self.declare_parameter("straight_speed", 0.30).value  # free straight line
        self.path_lookahead = self.declare_parameter("path_lookahead", 0.10).value
        # The docker's own controller can settle tighter on the pre-dock than MPPI.
        self.path_xy_tol = self.declare_parameter("path_xy_tol", 0.025).value
        self.path_yaw_tol = self.declare_parameter("path_yaw_tol", 0.05).value
        # Soft cost ring (m) around remembered obstacles for paths and scoring.
        self.memory_inflation = self.declare_parameter("memory_inflation", 0.10).value
        # Obstacle memory also keeps the live lidar hits within this range (m) seen
        # during a dock, not only the cells that made it into nav2's costmap.
        self.remember_scan = self.declare_parameter("remember_scan", True).value
        self.scan_memory_range = self.declare_parameter("scan_memory_range", 2.0).value
        # ...but only farther than this (m) from the docked surface's face.
        self.scan_memory_face_margin = self.declare_parameter("scan_memory_face_margin", 0.12).value
        # Debug: write each plan's grid/face/candidates to this .npz path ("" = off).
        self.debug_dump = self.declare_parameter("debug_dump", "").value

        # Older lidar or odometry than this (s): hold still, whatever the last scan said.
        self.max_data_age = self.declare_parameter("max_data_age", 0.5).value
        # --- Safety: live lidar points must stay this far outside the footprint ---
        self.safety_clearance = self.declare_parameter("safety_clearance", 0.01).value
        # Live lidar points deeper than this (m) inside the footprint = contact:
        # the straight-in stops and the dock fails instead of reporting docked.
        self.contact_tolerance = self.declare_parameter("contact_tolerance", 0.005).value
        self.yaw_tol = self.declare_parameter("yaw_tol", 0.03).value
        self.y_tol = self.declare_parameter("y_tol", 0.03).value
        self.dist_tol = self.declare_parameter("dist_tol", 0.015).value
        # Closer to the surface than planned by more than this (m): back off.
        self.too_close_tol = self.declare_parameter("too_close_tol", 0.005).value

        # --- Control gains / limits ---
        self.k_yaw = self.declare_parameter("k_yaw", 1.4).value
        self.k_y = self.declare_parameter("k_y", 1.0).value
        self.k_x = self.declare_parameter("k_x", 0.9).value
        self.max_wz = self.declare_parameter("max_wz", 0.8).value
        self.max_vx = self.declare_parameter("max_vx", 0.22).value   # forward = collision dir, keep moderate
        self.max_vy = self.declare_parameter("max_vy", 0.30).value
        # Minimum forward speed while approaching (avoids the proportional crawl in
        # the last few cm). Gated by the safety stop, so it stays safe.
        self.min_vx = self.declare_parameter("min_vx", 0.04).value
        # Same crawl problem on the yaw/strafe axes: commands go RAW to the base
        # (no MPPI behind them to push through stiction), and on the 3-WHEEL limp
        # base small commands stall against the dead corner's drag — the loop then
        # sits just outside yaw_tol/y_tol until approach_timeout. Floors apply only
        # while OUTSIDE tolerance, so they can't cause oscillation inside it.
        self.min_wz = self.declare_parameter("min_wz", 0.06).value
        self.min_vy = self.declare_parameter("min_vy", 0.04).value
        self.control_rate = self.declare_parameter("control_rate", 15.0).value
        self.approach_timeout = self.declare_parameter("approach_timeout", 12.0).value
        self.settle_cycles = int(self.declare_parameter("settle_cycles", 3).value)
        self.max_tf_fail = int(self.declare_parameter("max_tf_fail", 30).value)

        # --- Retreat (undock) ---
        self.retreat_distance = self.declare_parameter("retreat_distance", 0.5).value
        self.retreat_speed = self.declare_parameter("retreat_speed", 0.12).value
        self.retreat_timeout = self.declare_parameter("retreat_timeout", 20.0).value
        # A failed dock closer than this (m) still backs off on the next undock.
        self.failed_retreat_gap = self.declare_parameter("failed_retreat_gap", 0.30).value
        # No free dock pose at the start: keep re-planning this long (s) before
        # failing, in case a person is standing in the way. 0 = fail at once.
        self.blocked_wait = self.declare_parameter("blocked_wait", 8.0).value
        # While waiting, an obstacle counts only if seen again within this window
        # (s). Longer than nav2's voxel decay (2 s) so flickering marks persist.
        self.memory_window = self.declare_parameter("memory_window", 4.0).value

        # --- Visualization (RViz) ---
        self.polygon_depth = self.declare_parameter("polygon_depth", 0.40).value
        self.marker_lifetime = self.declare_parameter("marker_lifetime", 5.0).value

        # --- State (guarded by lock) ---
        self._lock = threading.Lock()
        self._scan = None
        self._odom = None
        self._cloud_buf = collections.deque(maxlen=max(self.num_samples, 1))
        self._scan_buf = collections.deque(maxlen=max(self.num_samples, 1))
        self._face = None       # locked face in odom frame
        self._plan = None       # planned dock (odom frame)
        self._target_odom = None
        self._target_z = None   # target height above base_link (m), for the reach check
        self._blocked = None    # what blocks the ideal dock pose (see _diagnose_block)
        self._nav2_awake = False  # this dock already had nav2 resumed
        self._dock_deadline = math.inf  # node-clock s; set for the duration of a dock
        self._timings = {}  # node-clock s per dock phase, reported in last_result
        self._path_used = ""  # how the base reached the dock: fast | straight | local A* | planner
        self._degraded = False  # docked inside the reach band without converging
        self._active_profile = None
        self._costmap = None
        # Obstacle cells seen during this request -> last time seen. nav2 forgets thin
        # ones (chair legs) as soon as a ray passes beside them.
        self._memory = {}
        self._memory_res = 0.05  # m, the costmap's cell size
        self._scan_memory = {}  # lidar hits, kept apart (see _fresh_grid)
        # Plans only use memory seen at/after this time (None = whole request).
        self._memory_since = None
        self._remember = False
        self.docked = False
        self._near_surface = False  # failed dock left the robot close to the surface
        self._contact = False  # the straight-in stopped touching something

        sensor_cb = ReentrantCallbackGroup()
        srv_cb = MutuallyExclusiveCallbackGroup()
        client_cb = ReentrantCallbackGroup()

        self.create_subscription(LaserScan, self.scan_topic, self._scan_cb, qos_profile_sensor_data, callback_group=sensor_cb)
        self.create_subscription(PointCloud2, self.cloud_topic, self._cloud_cb, 1, callback_group=sensor_cb)
        self.create_subscription(Odometry, self.odom_topic, self._odom_cb, 10, callback_group=sensor_cb)
        costmap_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, self.costmap_topic, self._costmap_cb, costmap_qos,
                                 callback_group=sensor_cb)
        # nav2 only re-sends the full grid when the window moves; while the robot
        # stands still the marks arrive as patches on <topic>_updates.
        self.create_subscription(OccupancyGridUpdate, self.costmap_topic + "_updates",
                                 self._costmap_update_cb, 10, callback_group=sensor_cb)

        # MPPI (controller_server) + planner for the planned approach.
        self.follow_client = ActionClient(self, FollowPath, "/follow_path", callback_group=client_cb)
        self.plan_client = ActionClient(self, ComputePathToPose, "/compute_path_to_pose",
                                        callback_group=client_cb)
        self.ctrl_param_client = self.create_client(SetParameters, "/controller_server/set_parameters",
                                                    callback_group=client_cb)
        self.ctrl_get_client = self.create_client(GetParameters, "/controller_server/get_parameters",
                                                  callback_group=client_cb)
        self.costmap_param_client = self.create_client(
            GetParameters, f"{LOCAL_COSTMAP_PARAMS}/get_parameters", callback_group=client_cb)
        self.wake_client = self.create_client(Trigger, WAKE_NAV2_SERVICE, callback_group=client_cb)
        self.release_client = self.create_client(Trigger, RELEASE_BASE_SERVICE, callback_group=client_cb)
        self._watch_stop = self._handed_over = False
        self._aim_odom = None  # where to dock without a target; None: ahead of the robot
        self.create_service(Trigger, STOP_WATCH_SERVICE, self._stop_watch_cb, callback_group=client_cb)
        self.ik_client = None
        if self.reach_cfg["enabled"] and _HAVE_MOVEIT:
            self.ik_client = self.create_client(GetPositionIK, self.reach_cfg["service"],
                                                callback_group=client_cb)
        elif self.reach_cfg["enabled"]:
            self.log("warn", "moveit_msgs not available: docking without the reach check")
        self.path_pub = self.create_publisher(Path, "/approach_planner/path", 1)
        self.cand_pub = self.create_publisher(MarkerArray, "/approach_planner/candidates", 1)

        self.cmd_pub = self.create_publisher(TwistStamped, self.cmd_vel_topic, 10)
        docked_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                reliability=ReliabilityPolicy.RELIABLE)
        self.docked_pub = self.create_publisher(Bool, DOCKED_TOPIC, docked_qos)
        self._publish_docked()
        # RViz: add a MarkerArray display on /table_docker/markers.
        self.marker_pub = self.create_publisher(MarkerArray, "/table_docker/markers", 10)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.create_timer(0.5, self._publish_footprint)

        self.create_service(Trigger, DOCK_SERVICE, self._dock_cb, callback_group=srv_cb)
        # Same callback group as the Trigger: docks run one at a time.
        self.create_service(DockTable, DOCKER_DOCK_TABLE_SERVICE, self._dock_table_cb,
                            callback_group=srv_cb)
        self.create_service(Trigger, UNDOCK_SERVICE, self._undock_cb, callback_group=srv_cb)
        self.create_service(Trigger, DOCK_PREVIEW_SERVICE, self._preview_cb, callback_group=srv_cb)

        # Apply runtime parameter changes live (the Trigger dock/preview read the per-call
        # request before approaching; also makes `ros2 param set` effective).
        self.add_on_set_parameters_callback(self._on_set_params)

        self.log("info", f"table_docker ready. dock={DOCK_SERVICE} preview={DOCK_PREVIEW_SERVICE} "
                         f"samples={self.num_samples} front={self.front:.3f}m "
                         f"surfaces={sorted(self.profiles)} source={self.detect_source} "
                         f"planned_motion={self.use_planned_motion}")

    def _on_set_params(self, params):
        """Sync runtime param changes into the cached attributes used by the loop."""
        for p in params:
            if p.name == "frontal_fov_deg":
                self.frontal_fov = math.radians(float(p.value))
            elif p.name == "footprint":
                self._set_footprint(p.value)
            elif p.name == "target_point":
                self.target_point = list(p.value or [])
            elif p.name == "profiles_file":
                self.profiles_file = p.value
                self._load_profiles()
            elif hasattr(self, p.name):
                setattr(self, p.name, p.value)
        return SetParametersResult(successful=True)

    # ------------------------------------------------------- planning config
    def _set_footprint(self, text):
        """Use a new footprint polygon (text or list) everywhere it is sampled."""
        self.footprint = self._parse_footprint(text)
        self._fp_samples_padded = ap.footprint_samples(self.footprint, 0.025, self.footprint_padding)
        self._fp_samples_path = self._fp_samples_padded
        self._fp_samples_roomy = ap.footprint_samples(self.footprint, 0.025, self.footprint_padding + 0.03)
        self._fp_samples_sweep = ap.footprint_samples(self.footprint, 0.025, self.footprint_padding / 2)

    def _sync_footprint(self):
        """Footprint from nav2's local costmap; the parameter is only the fallback."""
        if not self.costmap_param_client.wait_for_service(timeout_sec=0.5):
            return
        fut = self.costmap_param_client.call_async(GetParameters.Request(names=["footprint"]))
        if not self._wait(fut, 1.0) or fut.result() is None or not fut.result().values:
            return
        text = fut.result().values[0].string_value
        try:
            fp = np.asarray(yaml.safe_load(text) if text else [], dtype=float)
        except (yaml.YAMLError, ValueError):
            return
        if fp.ndim != 2 or fp.shape[0] < 3 or fp.shape[1] != 2:
            return  # nav2 using robot_radius, or an unparsable value: keep ours
        if not np.allclose(fp, self.footprint, atol=1e-3):
            self.log("info", f"Footprint from {LOCAL_COSTMAP_PARAMS}: {fp.tolist()}")
            self._set_footprint(fp.tolist())

    def _parse_footprint(self, text):
        fp = np.asarray(yaml.safe_load(text) if isinstance(text, str) else text, dtype=float)
        self.front, _, self.half_width = ap.footprint_extent(fp)
        self._fp_samples = ap.footprint_samples(fp, 0.025)
        return fp

    def _load_profiles(self):
        path = self.profiles_file or f"{get_package_share_directory('nav_main')}/config/approach_profiles.yaml"
        with open(path) as f:
            data = yaml.safe_load(f) or {}
        self.profiles = ap.load_profiles(data.get("surfaces"))
        self.weights = ap.load_weights(data.get("weights"), "dock")
        self.footprint_padding = float(data.get("footprint_padding", 0.0))
        self._fp_samples_padded = ap.footprint_samples(self.footprint, 0.025, self.footprint_padding)
        self._fp_samples_path = self._fp_samples_padded
        self._fp_samples_roomy = ap.footprint_samples(self.footprint, 0.025, self.footprint_padding + 0.03)
        # Smaller margin at each step (plan, straight-in, guard) so tracking error fits.
        self._fp_samples_sweep = ap.footprint_samples(self.footprint, 0.025, self.footprint_padding / 2)
        if "default" not in self.profiles:
            self.profiles["default"] = ap.ReachProfile(0.025, 0.02, 0.045, "auto")
        rc = data.get("reach_check") or {}
        self.reach_cfg = {
            "enabled": bool(rc.get("enabled", False)),
            "service": str(rc.get("service", "/compute_ik")),
            "group": str(rc.get("group", "xarm6")),
            "ik_link": str(rc.get("ik_link", "gripper_grasp_frame")),
            "timeout": float(rc.get("timeout", 0.1)),
            "max_candidates": int(rc.get("max_candidates", 6)),
            "grasps": {name: (np.asarray(g["quat"], dtype=float), float(g.get("pregrasp", 0.0)))
                       for name, g in (rc.get("grasps") or {}).items()},
        }

    def _profile(self):
        """Reach band for this call: surface_type's profile (+ target_gap override)."""
        prof = self.profiles.get(self.surface_type or "default")
        if prof is None:
            self.log("warn", f"unknown surface_type '{self.surface_type}', using 'default'")
            prof = self.profiles["default"]
        prof = ap.ReachProfile(prof.gap, prof.gap_min, prof.gap_max, prof.shape, prof.grasp)
        if self.target_gap is not None and self.target_gap >= 0.0:
            # Explicit gap (e.g. a legacy offset): a band centred on it.
            prof.gap = float(self.target_gap)
            prof.gap_min = max(0.02, prof.gap - 0.02)
            prof.gap_max = prof.gap + 0.02
        return prof

    def _reset_request(self):
        """Per-call fields must not leak into the next dock."""
        self._target_odom = None
        self._target_z = None
        self.surface_type = ""
        self.target_gap = -1.0
        self.target_point = []
        self.target_frame = "map"
        self.check_reach = False

    def _costmap_cb(self, msg):
        """Full local costmap: keep it as an array + its geometry."""
        info = msg.info
        with self._lock:
            self._costmap = {
                "data": np.asarray(msg.data, dtype=np.int16).reshape(info.height, info.width),
                "info": info, "frame": msg.header.frame_id.lstrip("/"),
                "stamp": RclpyTime.from_msg(msg.header.stamp),
            }
            self._remember_lethal(self._costmap)

    def _remember_lethal(self, cm):
        """Add the costmap's lethal cells to the request's obstacle memory (lock held)."""
        if not self._remember:
            return
        info = cm["info"]
        rows, cols = np.nonzero(cm["data"] >= 100)
        res = self._memory_res = info.resolution
        kx = np.floor((info.origin.position.x + (cols + 0.5) * res) / res).astype(int)
        ky = np.floor((info.origin.position.y + (rows + 0.5) * res) / res).astype(int)
        self._memory.update(dict.fromkeys(zip(kx.tolist(), ky.tolist()), self._now()))

    def _costmap_update_cb(self, msg):
        """Patch the stored costmap with an OccupancyGridUpdate."""
        with self._lock:
            cm = self._costmap
            if cm is None:
                return
            h, w = cm["data"].shape
            if msg.x + msg.width > w or msg.y + msg.height > h:
                return
            cm["data"][msg.y:msg.y + msg.height, msg.x:msg.x + msg.width] = np.asarray(
                msg.data, dtype=np.int16).reshape(msg.height, msg.width)
            cm["stamp"] = RclpyTime.from_msg(msg.header.stamp)
            self._remember_lethal(cm)

    def _wait_costmap(self, after, timeout=3.0):
        """Block until the costmap has been updated after `after` (rclpy Time), e.g.
        right after nav2 resumed and reset its layers. Returns True if it was."""
        end = self._now() + timeout
        while rclpy.ok() and self._now() < end:
            with self._lock:
                cm = self._costmap
            if cm is not None and cm["stamp"] > after:
                return True
            self.clock.sleep(0.05)
        return False

    # ------------------------------------------------------------------ utils
    def log(self, level, msg):
        # Each severity on its own line — rclpy caches severity per call site.
        text = f"TableDocker: {msg}"
        if level == "warn":
            self.get_logger().warn(text)
        elif level == "error":
            self.get_logger().error(text)
        else:
            self.get_logger().info(text)

    def _scan_cb(self, msg):
        with self._lock:
            self._scan = msg
            self._scan_buf.append(msg)
            remember = self._remember and self.remember_scan
        if remember:
            self._remember_scan_hits(msg)

    def _remember_scan_hits(self, scan):
        """Remember the scan's hits: nav2 loses obstacles thinner than a cell."""
        world = self._scan_in_odom(scan)
        if world is None:
            return
        with self._lock:
            if self._remember:
                keys = np.floor(world / SENSOR_GRID_RES).astype(int)
                self._scan_memory.update(dict.fromkeys(map(tuple, keys.tolist()), self._now()))

    def _scan_in_odom(self, scan):
        """The scan's hits within scan_memory_range as Nx2 odom points, or None."""
        r = np.asarray(scan.ranges, dtype=float)
        a = scan.angle_min + np.arange(len(r)) * scan.angle_increment
        ok = np.isfinite(r) & (r > max(scan.range_min, 1e-3)) & (r < self.scan_memory_range)
        if not ok.any():
            return None
        # Use the pose at the scan's stamp, or its points smear while the base turns.
        to_base = self._lookup_Rt(self.base_frame, scan.header.frame_id or self.base_frame)
        to_odom = self._base_in_odom_at(scan.header.stamp)
        if to_base is None or to_odom is None:
            return None
        pts = np.stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok]), np.zeros(ok.sum())], axis=1)
        base = pts @ to_base[0].T + to_base[1]
        # Hits touching the footprint are the robot itself or noise.
        base = base[ap.footprint_clearance(base[:, :2], self.footprint) > 0.02]
        if len(base) == 0:
            return None
        return (base @ to_odom[0].T + to_odom[1])[:, :2]

    def _base_in_odom_at(self, stamp):
        """(R, t) of base_link in odom when a sensor message was taken, or None."""
        try:
            tf = self.tf_buffer.lookup_transform(self.odom_frame, self.base_frame, RclpyTime.from_msg(stamp),
                                                 timeout=Duration(seconds=0.1))
        except Exception:
            return None
        q, tr = tf.transform.rotation, tf.transform.translation
        return quat_to_rot(q.x, q.y, q.z, q.w), np.array([tr.x, tr.y, tr.z])

    def _cloud_cb(self, msg):
        with self._lock:
            self._cloud_buf.append(msg)

    def _odom_cb(self, msg):
        with self._lock:
            self._odom = msg

    def _now(self):
        """Node clock in seconds: sim time in simulation, wall time on the robot.
        Motion deadlines use it so a slow simulation does not time them out."""
        return self.get_clock().now().nanoseconds * 1e-9

    def _deadline(self, timeout):
        """now + timeout, capped by the running dock's overall deadline."""
        return min(self._now() + timeout, self._dock_deadline)

    def _out_of_time(self):
        return self._now() > self._dock_deadline

    def _motion_deadline(self, timeout):
        """Like _deadline() but leaves servo_reserve for the straight-in."""
        return min(self._now() + timeout, self._dock_deadline - self.servo_reserve)

    def _no_motion_time(self):
        return self._now() > self._dock_deadline - self.servo_reserve

    def _cap(self, timeout, reserve=0.0):
        """`timeout` shrunk to the time left in the dock minus `reserve` (>= 0.05 s)."""
        return max(0.05, min(timeout, self._dock_deadline - reserve - self._now()))

    def _time(self, phase, t0):
        """Add the node-clock time since `t0` to `phase` in the dock timings."""
        self._timings[phase] = self._timings.get(phase, 0.0) + self._now() - t0

    def _publish_docked(self):
        self.docked_pub.publish(Bool(data=self.docked))

    def _publish_cmd(self, vx=0.0, vy=0.0, wz=0.0):
        # Nav2 1.4.0 uses TwistStamped on cmd_vel (odrive_dashboard subscribes stamped).
        t = TwistStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = "base_link"
        t.twist.linear.x = float(vx)
        t.twist.linear.y = float(vy)
        t.twist.angular.z = float(wz)
        self.cmd_pub.publish(t)

    def _stop(self):
        self._publish_cmd(0.0, 0.0, 0.0)

    @staticmethod
    def _clamp(v, lim):
        return max(-lim, min(lim, v))

    def _lookup_Rt(self, target, source):
        try:
            tf = self.tf_buffer.lookup_transform(target, source, RclpyTime())
        except Exception as e:
            self.log("warn", f"TF {target}<-{source} unavailable: {e}")
            return None
        q = tf.transform.rotation
        tr = tf.transform.translation
        return quat_to_rot(q.x, q.y, q.z, q.w), np.array([tr.x, tr.y, tr.z])

    @staticmethod
    def _xform_pt(R, t, p):
        return (R @ np.array([p[0], p[1], 0.0]) + t)[:2]

    @staticmethod
    def _xform_vec(R, v):
        return (R @ np.array([v[0], v[1], 0.0]))[:2]

    # -------------------------------------------------------------- point sets
    def _in_view(self, pts):
        """Points ahead of the origin, within FOV + range."""
        return pts[(pts[:, 0] > 0.0) & (np.hypot(pts[:, 0], pts[:, 1]) < self.max_detect_range)
                   & (np.abs(np.arctan2(pts[:, 1], pts[:, 0])) < self.frontal_fov / 2.0)]

    def _scan_points(self, scan, wide=False):
        """Scan points (base_link) as Nx2 array: within FOV + range, or all around if wide."""
        if scan is None:
            return np.empty((0, 2))
        ranges = np.asarray(scan.ranges, dtype=float)
        n = len(ranges)
        if n == 0:
            return np.empty((0, 2))
        angles = scan.angle_min + np.arange(n) * scan.angle_increment
        valid = np.isfinite(ranges) & (ranges > max(scan.range_min, 1e-3)) & (ranges < WIDE_RANGE)
        r, a = ranges[valid], angles[valid]
        pts = np.stack([r * np.cos(a), r * np.sin(a)], axis=1)
        return pts if wide else self._in_view(pts)

    def _cloud_points(self, cloud, wide=False):
        """Cloud points in base_link, filtered by height band; `wide` as in _scan_points."""
        if cloud is None or not _HAVE_PC2:
            return np.empty((0, 2))
        try:
            arr = pc2.read_points_numpy(cloud, field_names=("x", "y", "z"), skip_nans=True).astype(float)
            if arr.size == 0:
                return np.empty((0, 2))
            if len(arr) > 6000:
                arr = arr[:: len(arr) // 6000 + 1]
            if cloud.header.frame_id and cloud.header.frame_id != self.base_frame:
                Rt = self._lookup_Rt(self.base_frame, cloud.header.frame_id)
                if Rt is None:
                    return np.empty((0, 2))
                R, t = Rt
                arr = arr @ R.T + t
            m = (
                (arr[:, 2] > self.det_min_height)
                & (arr[:, 2] < self.det_max_height)
                & (np.hypot(arr[:, 0], arr[:, 1]) < WIDE_RANGE)
            )
            pts = arr[m][:, :2]
            return pts if wide else self._in_view(pts)
        except Exception as e:
            self.log("warn", f"cloud read/transform failed ({e})")
            return np.empty((0, 2))

    def _seen_from(self, pts, stamp, view):
        """base_link points taken at `stamp`, as seen from the pose `view` (odom R, t)."""
        then = self._base_in_odom_at(stamp)
        if then is None or len(pts) == 0:
            return np.empty((0, 2))
        pts = pts[ap.footprint_clearance(pts, self.footprint) > 0.02]
        odom = np.column_stack([pts, np.zeros(len(pts))]) @ then[0].T + then[1]
        return self._in_view(((odom - view[1]) @ view[0])[:, :2])

    def _accumulate_points(self, view=None):
        """Combine points from the last num_samples cloud/scan frames (base_link), or as
        seen from the pose `view` (odom R, t), which also works while moving."""
        with self._lock:
            clouds = list(self._cloud_buf)
            scans = list(self._scan_buf)
        parts = []
        if self.detect_source in ("scan", "both"):
            for s in scans:
                parts.append(self._seen_from(self._scan_points(s, True), s.header.stamp, view)
                             if view else self._scan_points(s))
        if self.detect_source in ("cloud", "both"):
            for c in clouds:
                parts.append(self._seen_from(self._cloud_points(c, True), c.header.stamp, view)
                             if view else self._cloud_points(c))
        parts = [p for p in parts if len(p)]
        if not parts:
            return np.empty((0, 2))
        pts = np.vstack(parts)
        if view:
            return pts
        # Points touching the footprint are the robot itself (arm, lidar mounts).
        return pts[ap.footprint_clearance(pts, self.footprint) > 0.02]

    def _wait_for_samples(self):
        """Block briefly until enough recent frames are buffered (robot stationary)."""
        need_cloud = self.detect_source in ("cloud", "both")
        end = self._now() + self.collect_timeout
        while rclpy.ok() and self._now() < end:
            with self._lock:
                nc, ns = len(self._cloud_buf), len(self._scan_buf)
            if need_cloud and nc >= self.num_samples:
                return
            if not need_cloud and ns >= 1:
                return
            self.clock.sleep(0.05)

    # ----------------------------------------------------------------- fit/lock
    def _front_contour(self, pts, bin_deg):
        """Keep only the NEAREST point per angular bin — the near-side contour
        facing the robot (the front edge), discarding the filled table interior so
        RANSAC doesn't cut a line through the middle of the surface points."""
        if len(pts) == 0:
            return pts
        ang = np.arctan2(pts[:, 1], pts[:, 0])
        rng = np.hypot(pts[:, 0], pts[:, 1])
        b = np.round(ang / math.radians(max(bin_deg, 0.1))).astype(np.int64)
        seen = set()
        keep = []
        for i in np.argsort(rng):            # nearest first
            bi = int(b[i])
            if bi not in seen:
                seen.add(bi)
                keep.append(i)
        return pts[np.array(keep, dtype=int)]

    def _fit_face(self, shape, view=None):
        """One stable fit from the accumulated samples. Returns base_link geometry
        dict {normal, centroid, direction, p1, p2, pts, contour, nearest, count}
        (a flat 'face' usable by the approach loop regardless of shape) or None."""
        pts = self._accumulate_points(view)
        if len(pts) < self.ransac_min_inliers:
            return None
        # Fit the front edge (contour), not the filled surface.
        fit_pts = self._front_contour(pts, self.contour_bin_deg) if self.use_front_contour else pts
        if len(fit_pts) < self.ransac_min_inliers:
            fit_pts = pts
        shape = str(shape).lower()
        if shape in ("circle", "circular", "round"):
            return self._fit_circle_face(fit_pts, pts)
        if shape == "auto":
            line = self._fit_line_face(fit_pts, pts)
            circ = self._fit_circle_face(fit_pts, pts)
            if line is None:
                return circ
            if circ is None:
                return line
            # Prefer the shape with stronger inlier support; bias toward the line so
            # a flat table isn't mistaken for a large-radius circle on a tie.
            if circ["count"] <= line["count"] * 1.15:
                return line
            # A corner also looks round: two lines that explain it as well mean it is not.
            rest = fit_pts[~line["mask"]]
            line2 = ransac_line(rest, self.ransac_iters, self.ransac_thresh, self.ransac_min_inliers)
            if line2 is not None and line["count"] + line2["count"] >= circ["count"]:
                return line
            # A circle only wins if its support is actually CURVED: an uneven flat
            # front (steps, handles) can feed RANSAC a circle with more inliers.
            sup = circ["contour"][self._circle_mask(circ)]
            if len(sup) >= 3:
                c = sup.mean(axis=0)
                _, sv, _ = np.linalg.svd(sup - c, full_matrices=False)
                if sv[-1] / math.sqrt(len(sup)) < self.ransac_thresh:
                    return line
            return circ
        return self._fit_line_face(fit_pts, pts)

    def _circle_mask(self, circ):
        d = np.abs(np.hypot(circ["contour"][:, 0] - circ["center"][0],
                            circ["contour"][:, 1] - circ["center"][1]) - circ["radius"])
        return d < self.ransac_thresh

    def _fit_line_face(self, fit_pts, pts):
        """Flat face (table edge / shelf): RANSAC line -> perpendicular approach."""
        fit = ransac_line(fit_pts, self.ransac_iters, self.ransac_thresh, self.ransac_min_inliers)
        if fit is None:
            return None
        normal, centroid, direction = fit["normal"], fit["centroid"], fit["direction"]
        if np.dot(normal, centroid) < 0:        # point the normal toward the face
            normal = -normal
        inl = fit_pts[fit["mask"]]
        t = (inl - centroid) @ direction
        p1 = centroid + direction * float(t.min())
        p2 = centroid + direction * float(t.max())
        nearest = float(np.min(np.hypot(pts[:, 0], pts[:, 1])))
        return {"normal": normal, "centroid": centroid, "direction": direction,
                "p1": p1, "p2": p2, "pts": pts, "contour": fit_pts, "nearest": nearest,
                "count": fit["count"], "mask": fit["mask"]}

    def _fit_circle_face(self, fit_pts, pts):
        """Round table: RANSAC circle -> approach along the radius. The circle is
        reduced to the TANGENT line at the point nearest the robot, so the rest of
        the pipeline (lock + perpendicular approach + centring) is identical to the
        flat-face case: driving perpendicular to that tangent and centring on the
        tangent point puts the robot on the radial line, facing the table centre."""
        fit = ransac_circle(fit_pts, self.ransac_iters, self.ransac_thresh,
                            self.ransac_min_inliers, self.circle_min_radius,
                            self.circle_max_radius)
        if fit is None:
            return None
        center, radius = fit["center"], fit["radius"]
        d = float(np.hypot(center[0], center[1]))     # robot -> circle centre
        if d < 1e-6 or d <= radius:                   # robot must be outside the table
            return None
        normal = center / d                           # toward the centre == toward the face
        centroid = center - normal * radius           # nearest point on the circle
        direction = np.array([-normal[1], normal[0]])  # tangent at that point
        half = float(min(radius, 0.30))               # short tangent segment (viz)
        p1 = centroid - direction * half
        p2 = centroid + direction * half
        nearest = float(np.min(np.hypot(pts[:, 0], pts[:, 1])))
        return {"normal": normal, "centroid": centroid, "direction": direction,
                "p1": p1, "p2": p2, "pts": pts, "contour": fit_pts, "nearest": nearest,
                "count": fit["count"], "center": center, "radius": radius}

    def _lock_face(self, fit, view=None):
        """Store the fitted face in the odom frame so it stays world-fixed while
        the robot drives (no per-cycle re-fit -> no orientation jitter)."""
        Rt = view or self._lookup_Rt(self.odom_frame, self.base_frame)
        if Rt is None:
            return False
        R, t = Rt
        face = {
            "normal": self._xform_vec(R, fit["normal"]),
            "centroid": self._xform_pt(R, t, fit["centroid"]),
            "p1": self._xform_pt(R, t, fit["p1"]),
            "p2": self._xform_pt(R, t, fit["p2"]),
        }
        if "center" in fit:
            face["center"] = self._xform_pt(R, t, fit["center"])
            face["radius"] = fit["radius"]
        with self._lock:
            self._face = face
            self._plan = None
        return True

    def _face_in_base(self):
        """Transform the locked (odom) face into the CURRENT base_link frame."""
        with self._lock:
            face = self._face
        if face is None:
            return None
        Rt = self._lookup_Rt(self.base_frame, self.odom_frame)
        if Rt is None:
            return None
        R, t = Rt
        n = self._xform_vec(R, face["normal"])
        n = n / (np.linalg.norm(n) + 1e-12)
        c = self._xform_pt(R, t, face["centroid"])
        if np.dot(n, c) < 0:
            n = -n
        return {"normal": n, "centroid": c,
                "p1": self._xform_pt(R, t, face["p1"]),
                "p2": self._xform_pt(R, t, face["p2"])}

    def _live_nearest(self):
        """Closest frontal point from the latest scan (safety override)."""
        with self._lock:
            scan = self._scan
        sp = self._scan_points(scan)
        return float(np.min(np.hypot(sp[:, 0], sp[:, 1]))) if len(sp) else None

    def _data_fresh(self):
        """Whether the lidar and the odometry are recent enough to move on them."""
        with self._lock:
            scan = self._scan
        stamps = [scan.header.stamp] if scan is not None else []
        try:
            stamps.append(self.tf_buffer.lookup_transform(
                self.odom_frame, self.base_frame, RclpyTime()).header.stamp)
        except Exception:
            pass  # the callers handle a missing TF
        now = self.get_clock().now()
        return all((now - RclpyTime.from_msg(t)).nanoseconds * 1e-9 <= self.max_data_age for t in stamps)

    def _scan_since(self, when):
        """Whether the last scan was taken after `when` (True without a lidar)."""
        with self._lock:
            scan = self._scan
        return scan is None or RclpyTime.from_msg(scan.header.stamp) >= when

    def _hold_if_stale(self, dt):
        """Stop for one control step when the data is old. Returns True if it did."""
        if self._data_fresh():
            return False
        self._stop()
        self.get_logger().warn("TableDocker: Lidar or odometry is late; holding still",
                               throttle_duration_sec=2.0)
        self.clock.sleep(dt)
        return True

    def _live_clearance(self, radius=1.2, with_point=False):
        """Distance (m) from the footprint to the live lidar (3rd nearest ray, against noise).
        With with_point, also that point (base_link) or None."""
        with self._lock:
            scan = self._scan
        none = (None, None) if with_point else None
        if scan is None:
            return none
        r = np.asarray(scan.ranges, dtype=float)
        a = scan.angle_min + np.arange(len(r)) * scan.angle_increment
        ok = np.isfinite(r) & (r > max(scan.range_min, 1e-3)) & (r < radius)
        if not ok.any():
            return none
        pts = np.stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], axis=1)
        d = ap.footprint_clearance(pts, self.footprint)
        k = min(2, len(d) - 1)
        i = int(np.argpartition(d, k)[k])
        return (float(d[i]), pts[i]) if with_point else float(d[i])

    def _live_front_clearance(self):
        """Gap (m) from the robot's front to the nearest live lidar point straight ahead."""
        with self._lock:
            scan = self._scan
        if scan is None:
            return None
        r = np.asarray(scan.ranges, dtype=float)
        a = scan.angle_min + np.arange(len(r)) * scan.angle_increment
        ok = np.isfinite(r) & (r > max(scan.range_min, 1e-3)) & (r < self.front + 0.5)
        x, y = r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])
        ahead = (x > self.front - 0.02) & (np.abs(y) <= self.half_width)
        if ahead.sum() < 3:
            return None
        return float(np.partition(x[ahead], 2)[2] - self.front)

    # ---------------------------------------------------------------- planning
    def _robot_pose(self, frame):
        Rt = self._lookup_Rt(frame, self.base_frame)
        if Rt is None:
            return None
        R, t = Rt
        return float(t[0]), float(t[1]), math.atan2(R[1, 0], R[0, 0])

    def _target_in(self, frame, with_z=False):
        """The per-call target_point ([x, y] or [x, y, z]) in `frame`, or None.
        With `with_z`, returns [x, y, z] (None when the caller gave no z)."""
        if len(self.target_point) < 2 or (with_z and len(self.target_point) < 3):
            return None
        ps = PointStamped()
        ps.header.frame_id = self.target_frame or "map"
        ps.point.x, ps.point.y = float(self.target_point[0]), float(self.target_point[1])
        if len(self.target_point) >= 3:
            ps.point.z = float(self.target_point[2])
        p = ps.point
        if ps.header.frame_id != frame:
            try:
                tf = self.tf_buffer.lookup_transform(frame, ps.header.frame_id, RclpyTime(),
                                                     timeout=Duration(seconds=0.5))
            except Exception as e:
                self.log("warn", f"target TF {ps.header.frame_id}->{frame} failed ({e}); ignoring target")
                return None
            p = do_transform_point(ps, tf).point
        return np.array([p.x, p.y, p.z]) if with_z else np.array([p.x, p.y])

    def _fix_target(self):
        """Pin the target in odom, so one given in base_link does not move with the robot."""
        self._target_odom = self._target_in(self.odom_frame)
        in_base = self._target_in(self.base_frame, with_z=True)
        self._target_z = None if in_base is None else float(in_base[2])

    def _sensor_costmap(self, max_age=2.0):
        """Costmap stand-in from the latest scans and clouds, or None without a recent
        scan. Lets a dock with a free way in run while nav2 stays paused."""
        now = self.get_clock().now()
        robot = self._robot_pose(self.odom_frame)
        with self._lock:
            scans, clouds = list(self._scan_buf), list(self._cloud_buf)
        parts = [self._scan_in_odom(s) for s in scans
                 if (now - RclpyTime.from_msg(s.header.stamp)).nanoseconds * 1e-9 <= max_age]
        parts = [p for p in parts if p is not None]
        if robot is None or not parts:
            return None
        if self.detect_source in ("cloud", "both"):
            for cloud in clouds:
                p, to_odom = self._cloud_points(cloud), self._base_in_odom_at(cloud.header.stamp)
                if to_odom is None or not len(p):
                    continue
                p = p[ap.footprint_clearance(p, self.footprint) > 0.02]
                p = np.column_stack([p, np.zeros(len(p))]) @ to_odom[0].T + to_odom[1]
                parts.append(p[:, :2])
                # The camera loses sight of these once the base turns: remember them.
                keys = np.floor(p[:, :2] / SENSOR_GRID_RES).astype(int)
                with self._lock:
                    if self._remember:
                        self._scan_memory.update(dict.fromkeys(map(tuple, keys.tolist()), self._now()))
        pts = np.vstack(parts)
        res, n = SENSOR_GRID_RES, int(SENSOR_GRID_SIZE / SENSOR_GRID_RES)
        info = MapMetaData(resolution=res, width=n, height=n)
        info.origin.position.x = (math.floor(robot[0] / res) - n // 2) * res
        info.origin.position.y = (math.floor(robot[1] / res) - n // 2) * res
        cols = np.floor((pts[:, 0] - info.origin.position.x) / res).astype(int)
        rows = np.floor((pts[:, 1] - info.origin.position.y) / res).astype(int)
        ok = (cols >= 0) & (cols < n) & (rows >= 0) & (rows < n)
        data = np.zeros((n, n), dtype=np.int16)
        data[rows[ok], cols[ok]] = 100
        return {"data": data, "info": info, "frame": self.odom_frame, "stamp": now}

    def _costmap_fresh(self, max_age):
        with self._lock:
            cm = self._costmap
        return cm is not None and (self.get_clock().now() - cm["stamp"]).nanoseconds * 1e-9 <= max_age

    def _wake_nav2(self):
        """Have nav_central resume nav2 (no-op if it runs) and wait until its costmap
        has seen fresh scans, so thin obstacles such as chair legs are in it. Once per dock."""
        if self._nav2_awake:
            return
        self._nav2_awake = True
        t0 = self._now()
        start = self.get_clock().now()
        if self.wake_client.service_is_ready():
            if not self._wait(self.wake_client.call_async(Trigger.Request()), self._cap(TIMEOUT_NAV2_LIFECYCLE)):
                self.log("warn", "nav_central did not resume nav2 in time")
            start = self.get_clock().now()
        if not self._wait_costmap(start + Duration(seconds=0.3)):
            self.log("warn", "No fresh local costmap; planning on the sensors alone")
        self._time("wake_nav2", t0)

    def _fresh_grid(self, max_age=3.0, wait=0.0):
        """Obstacles as an ap.Grid in the odom frame: the local costmap, or the sensors
        alone while nav2 is paused. None if neither is recent after `wait` s (only at rest)."""
        if self._costmap_fresh(max_age):
            with self._lock:
                cm = self._costmap
        else:
            cm = self._sensor_costmap()
            end = self._now() + wait
            while cm is None and self._now() < end:
                self.clock.sleep(0.05)
                cm = self._sensor_costmap()
        if cm is None:
            self.log("warn", "No recent costmap or scan; planning without a collision check")
            return None
        with self._lock:
            data = cm["data"].copy()
        if cm["frame"] != self.odom_frame:
            self.log("warn", f"costmap frame '{cm['frame']}' != {self.odom_frame}; no collision check")
            return None
        info = cm["info"]
        with self._lock:
            since = self._memory_since
            if since is None:
                memory = list(self._memory)
                scan_memory = list(self._scan_memory)
            else:
                memory = [k for k, t in self._memory.items() if t >= since]
                scan_memory = [k for k, t in self._scan_memory.items() if t >= since]
        # Remembered points in odom: costmap cells and (finer) lidar hits.
        memory = (np.asarray(memory, dtype=float).reshape(-1, 2) + 0.5) * self._memory_res
        if scan_memory:
            # Hits on the surface's own front scatter a few cm: drop them, keep what stands off it.
            hits = (np.asarray(scan_memory) + 0.5) * SENSOR_GRID_RES
            near_face = self._face_ignore(self.scan_memory_face_margin)
            if near_face is not None:
                hits = hits[~near_face(hits)]
            memory = np.vstack([memory, hits])
        if len(memory):
            res = info.resolution
            cols = np.floor((memory[:, 0] - info.origin.position.x) / res).astype(int)
            rows = np.floor((memory[:, 1] - info.origin.position.y) / res).astype(int)
            inside = (cols >= 0) & (cols < info.width) & (rows >= 0) & (rows < info.height)
            rows, cols = rows[inside], cols[inside]
            # Soft ring around remembered cells, like nav2's inflation (which they
            # never got): paths and scores keep away from them, validity is unchanged.
            ring = max(1, int(round(self.memory_inflation / res)))
            for dr in range(-ring, ring + 1):
                for dc in range(-ring, ring + 1):
                    if dr == 0 and dc == 0:
                        continue
                    rr = np.clip(rows + dr, 0, info.height - 1)
                    cc = np.clip(cols + dc, 0, info.width - 1)
                    data[rr, cc] = np.where((data[rr, cc] >= 0) & (data[rr, cc] < 60), 60, data[rr, cc])
            data[rows, cols] = 100
        return ap.Grid(ap.occupancy_to_cost(data.ravel()), info.width, info.height, info.resolution,
                       info.origin.position.x, info.origin.position.y)

    def _plan_dock(self, profile, reach=True, direct=False):
        """Best base pose on the locked face (odom) as a plan dict, or None. `direct` only
        checks the ideal one: straight in front of the target at the preferred gap."""
        with self._lock:
            face = self._face
        robot = self._robot_pose(self.odom_frame)
        if face is None or robot is None:
            return None
        target = self._target_odom
        grid = self._fresh_grid(wait=0.5)
        if "center" in face:
            center, radius = face["center"], face["radius"]
            ref_xy = robot if self._aim_odom is None else self._aim_odom
            ref = math.atan2(ref_xy[1] - center[1], ref_xy[0] - center[0])
            cands = ap.circle_face_candidates(center, radius, self.front, profile, ref, target,
                                              angle_step_deg=5.0, max_angle_deg=120.0,
                                              gap_step=0.02)
            ignore = ap.disc_ignore(center, radius, self.face_ignore_margin)
        else:
            n = face["normal"]
            # No object given: straight ahead of where nav2 left the robot.
            aim = target if target is not None else np.array(
                robot[:2] if self._aim_odom is None else self._aim_odom)
            # 2 cm gap steps: the bands are +-2 cm around the old stand-offs.
            cands = ap.line_face_candidates(face["p1"], face["p2"], n, self.front, self.half_width,
                                            profile, aim, lateral_step=0.025, gap_step=0.02)
            ignore = self._face_ignore()
        if target is None:
            cands = [c for c in cands if c.lateral <= self.max_shift_no_target]
        if direct:
            cands = [c for c in (ap.ideal_candidate(cands, profile),) if c is not None]
            if grid is None:
                return None
        # Padded footprint: keep a margin from everything but the surface itself. Only
        # when nothing fits (a cabinet niche), half of that margin.
        for samples in (self._fp_samples_padded, self._fp_samples_sweep)[:1 if direct else 2]:
            for c in cands:
                c.valid, c.reason = True, ""
            valid, all_c = ap.rank(cands, profile, self.weights, grid, samples, robot[:2], ignore)
            if grid is not None:
                # The approach corridor matters too: the pre-dock pose in front of each
                # candidate must be free as well.
                for c in valid:
                    px = c.x - math.cos(c.yaw) * self.predock_distance
                    py = c.y - math.sin(c.yaw) * self.predock_distance
                    if ap.footprint_cost(grid, px, py, c.yaw, samples, ignore) >= ap.LETHAL:
                        c.valid, c.reason = False, "pre-dock blocked"
                valid = [c for c in valid if c.valid]
            if valid:
                break
        if grid is not None:
            # A few cm to the side are worth not brushing past a chair.
            for c in valid:
                if ap.footprint_cost(grid, c.x, c.y, c.yaw, self._fp_samples_roomy, ignore) >= ap.LETHAL:
                    c.score += self.tight_penalty
            valid.sort(key=lambda c: (round(c.score, 6), c.x, c.y))
        if direct and not valid:
            return None
        blocked = self._diagnose_block(all_c, profile, grid, ignore)
        reach_state = None
        if reach and valid:
            valid, reach_state = self._reach_order(valid, profile)
        self._publish_candidates(all_c, valid[0] if valid else None)
        if self.debug_dump:
            self._dump_n = getattr(self, "_dump_n", 0) + 1
            np.savez(f"{self.debug_dump}_{self._dump_n:03d}.npz", cells=grid.cells if grid else np.zeros((0, 0)),
                     geo=np.array([grid.resolution, grid.origin_x, grid.origin_y]) if grid else np.zeros(3),
                     face=np.array([face.get("center", face["centroid"]).tolist() + [face.get("radius", 0.0)]
                                    + list(face["normal"]) + list(face["p1"]) + list(face["p2"])]),
                     cands=np.array([[c.x, c.y, c.yaw, c.gap, c.cost, c.valid, c.score] for c in all_c]),
                     robot=np.array(robot), footprint=self.footprint)
        with self._lock:
            self._blocked = blocked
        if not valid:
            return None
        best = valid[0]
        nvec = np.array([math.cos(best.yaw), math.sin(best.yaw)])
        pose = np.array([best.x, best.y])
        pre = pose - nvec * self.predock_distance
        plan = {"pose": (best.x, best.y, best.yaw), "pre": (float(pre[0]), float(pre[1]), best.yaw),
                "q": pose + nvec * (self.front + best.gap), "normal": nvec, "gap": best.gap,
                "cost": best.cost, "lateral": best.lateral, "target": target,
                "n_valid": len(valid), "n_total": len(all_c), "checked": grid is not None,
                "reach": reach_state, "direct": direct}
        with self._lock:
            self._plan = plan
        self._publish_plan_markers(plan)
        return plan

    def _diagnose_block(self, cands, profile, grid, ignore):
        """What blocks the pose straight in front of the target: {"point" (odom), "side"} or None."""
        if grid is None:
            return None
        ideal = ap.ideal_candidate(cands, profile)
        if ideal is None or ideal.valid:
            return None
        hits = ap.footprint_hits(grid, ideal.x, ideal.y, ideal.yaw, self._fp_samples_padded, ignore)
        if len(hits) == 0:
            px = ideal.x - math.cos(ideal.yaw) * self.predock_distance
            py = ideal.y - math.sin(ideal.yaw) * self.predock_distance
            hits = ap.footprint_hits(grid, px, py, ideal.yaw, self._fp_samples_padded, ignore)
        if len(hits) == 0:
            return None
        return {"point": hits.mean(axis=0), "side": ap.side_of(hits, ideal.x, ideal.y, ideal.yaw)}

    # ------------------------------------------------------------- reach check
    def _reach_order(self, valid, profile):
        """Put the first candidate the arm can reach from at the front. Returns
        (candidates, "ok" | "unreachable" | "unchecked"); keeps the order if none passes."""
        if not self.check_reach:
            return valid, "unchecked"
        if self.ik_client is None or self._target_odom is None or self._target_z is None:
            self.log("warn", "Reach check skipped: needs moveit_msgs and a 3D target")
            return valid, "unchecked"
        grasp = self.reach_cfg["grasps"].get(profile.grasp)
        if grasp is None:
            self.log("warn", f"Reach check skipped: no '{profile.grasp}' grasp in reach_check.grasps")
            return valid, "unchecked"
        if not self.ik_client.service_is_ready():
            self.log("warn", f"Reach check skipped: {self.reach_cfg['service']} not available")
            return valid, "unchecked"
        for i, c in enumerate(valid[:self.reach_cfg["max_candidates"]]):
            ok = self._reachable_from(c, grasp)
            if ok is None:
                return valid, "unchecked"
            if ok:
                if i:
                    self.log("info", f"Reach check: candidate {i} is the first the arm reaches from")
                return [c] + valid[:i] + valid[i + 1:], "ok"
            c.reason = "arm cannot reach the target"
        self.log("warn", "Reach check: no checked candidate reaches the target; keeping the ranking")
        return valid, "unreachable"

    def _reachable_from(self, cand, grasp):
        """Whether the arm has IK for the grasp and the pre-grasp with the base at
        `cand`. None if the IK service failed."""
        quat, pregrasp = grasp
        bx, by = ap.to_base_frame(self._target_odom, cand.x, cand.y, cand.yaw)
        grasp_pos = np.array([bx, by, self._target_z])
        # Pre-grasp: backed off along the gripper's own Z, as manipulation does.
        approach = quat_to_rot(*quat)[:, 2]
        for pos in (grasp_pos, grasp_pos - approach * pregrasp):
            ok = self._ik(pos, quat)
            if not ok:
                return ok
        return True

    def _ik(self, pos, quat):
        """MoveIt IK for the grasp link at `pos`/`quat` in base_link (kinematics
        only). True/False, or None if the service did not answer."""
        cfg = self.reach_cfg
        req = GetPositionIK.Request()
        r = req.ik_request
        r.group_name = cfg["group"]
        r.ik_link_name = cfg["ik_link"]
        r.avoid_collisions = False
        r.pose_stamped.header.frame_id = self.base_frame
        r.pose_stamped.pose.position.x, r.pose_stamped.pose.position.y, r.pose_stamped.pose.position.z = (
            float(v) for v in pos)
        o = r.pose_stamped.pose.orientation
        o.x, o.y, o.z, o.w = (float(v) for v in quat)
        r.timeout.sec = int(cfg["timeout"])
        r.timeout.nanosec = int((cfg["timeout"] % 1.0) * 1e9)
        future = self.ik_client.call_async(req)
        if not self._wait(future, self._cap(cfg["timeout"] + 0.3)) or future.result() is None:
            self.log("warn", "Reach check: no answer from the IK service")
            return None
        return future.result().error_code.val == 1  # MoveItErrorCodes.SUCCESS

    def _same_surface(self, old, max_offset=0.10, max_deeper=0.35):
        """Whether the new face is the one we dock at: not something in front of it (a chair),
        nor farther unless the lidar shows free space up to it (a cabinet niche)."""
        with self._lock:
            new = self._face
        if old is None or new is None:
            return True
        if ("center" in old) != ("center" in new):
            return False
        if "center" in old:
            return float(np.linalg.norm(new["center"] - old["center"])) <= max_offset
        n = old["normal"] / (np.linalg.norm(old["normal"]) + 1e-12)
        offset = float((new["centroid"] - old["centroid"]) @ n)  # > 0: farther
        if -max_offset <= offset <= max_offset:
            return True
        if offset < 0 or offset > max_deeper:
            return False
        fb = self._face_in_base()
        live = self._live_front_clearance()
        if fb is None or live is None:
            return False
        return live >= float(fb["normal"] @ fb["centroid"]) - self.front - 0.05

    def _fuse_face_orientation(self, old):
        """Keep the orientation of the longer fit: up close only a short piece is visible."""
        with self._lock:
            new = self._face
        if old is None or new is None or "center" in new or "center" in old:
            return
        len_old = old.get("span", float(np.linalg.norm(old["p2"] - old["p1"])))
        len_new = float(np.linalg.norm(new["p2"] - new["p1"]))
        if len_new >= len_old or len_new >= self.fuse_min_span:
            # Up close a long enough stretch is the better orientation: the far fit
            # can be skewed by what stands next to the surface (a bin, a board).
            return
        n = old["normal"] / (np.linalg.norm(old["normal"]) + 1e-12)
        if n @ new["normal"] < 0:
            n = -n
        d = np.array([-n[1], n[0]])
        c = new["centroid"]
        t1, t2 = float((new["p1"] - c) @ d), float((new["p2"] - c) @ d)
        fused = dict(new, normal=n, p1=c + d * t1, p2=c + d * t2, span=len_old)
        ang = math.degrees(math.acos(max(-1.0, min(1.0, float(n @ (new["normal"] / (np.linalg.norm(new["normal"]) + 1e-12)))))))
        if ang > 0.5:
            self.log("info", f"Kept the orientation of the longer face fit ({len_old:.2f}m vs "
                             f"{len_new:.2f}m, {ang:.1f}deg apart)")
        with self._lock:
            self._face = fused

    def _replan(self, profile, plan, narrow=False):
        """Re-detect and plan again, keeping the old plan if that fails. `narrow` looks only
        straight ahead. Returns (plan, shift in m)."""
        with self._lock:
            old_face = self._face
        fov = self.frontal_fov
        if narrow:
            self.frontal_fov = math.radians(self.refine_fov_deg)
        try:
            fit = self._detect_and_lock(profile.shape)
        finally:
            self.frontal_fov = fov
        if fit is not None and not self._same_surface(old_face):
            # Data association: from closer up something else (a chair in front of
            # the table) can become the nearest "face". Not the same surface -> ignore.
            self.log("warn", "Re-detection found a different surface; keeping the locked face")
            fit = None
        if fit is not None:
            self._fuse_face_orientation(old_face)
        new = self._plan_dock(profile, reach=not narrow) if fit is not None else None
        if new is not None and self._blind_jump(new, plan):
            self.log("warn", "Re-plan without sensor data moved the dock pose; ignoring it")
            new = None
        if new is not None and new["reach"] is None:
            # Close-range refinements move a few cm: the reach verdict still holds.
            new["reach"] = plan.get("reach")
        if new is None:
            with self._lock:
                self._face, self._plan = old_face, plan
            self.log("warn", "Re-plan at pre-dock failed; keeping the first plan")
            return plan, 0.0
        shift = math.hypot(new["pose"][0] - plan["pose"][0], new["pose"][1] - plan["pose"][1])
        self.log("info", f"Re-planned at pre-dock: moved {shift:.2f}m, gap={new['gap']:.2f}m "
                         f"lateral_err={new['lateral']:.2f}m")
        return new, shift

    @staticmethod
    def _blind_jump(new, plan, max_shift=0.10):
        """Whether `new` was not checked for obstacles and leaves the pose that was."""
        shift = math.hypot(new["pose"][0] - plan["pose"][0], new["pose"][1] - plan["pose"][1])
        return plan["checked"] and not new["checked"] and shift > max_shift

    def _plan_in_base(self):
        """Planned face point + approach normal in the CURRENT base_link frame."""
        with self._lock:
            plan = self._plan
        if plan is None:
            return None
        Rt = self._lookup_Rt(self.base_frame, self.odom_frame)
        if Rt is None:
            return None
        R, t = Rt
        n = self._xform_vec(R, plan["normal"])
        return {"normal": n / (np.linalg.norm(n) + 1e-12), "q": self._xform_pt(R, t, plan["q"])}

    # ------------------------------------------------------- planned motion
    def _wait(self, future, timeout):
        end = time.time() + timeout
        while rclpy.ok() and not future.done() and time.time() < end:
            time.sleep(0.02)
        return future.done()

    def _goal_checker_params(self, xy=None, yaw=None):
        """Read (no args) or set the controller's goal checker tolerances."""
        names = [f"{self.goal_checker}.xy_goal_tolerance", f"{self.goal_checker}.yaw_goal_tolerance"]
        if xy is None:
            if not self.ctrl_get_client.wait_for_service(timeout_sec=1.0):
                return None
            fut = self.ctrl_get_client.call_async(GetParameters.Request(names=names))
            if not self._wait(fut, 2.0) or fut.result() is None or len(fut.result().values) != 2:
                return None
            return tuple(v.double_value for v in fut.result().values)
        if not self.ctrl_param_client.wait_for_service(timeout_sec=1.0):
            return False
        req = SetParameters.Request()
        for name, val in zip(names, (xy, yaw)):
            req.parameters.append(ParameterMsg(name=name, value=ParameterValue(
                type=ParameterType.PARAMETER_DOUBLE, double_value=float(val))))
        fut = self.ctrl_param_client.call_async(req)
        return self._wait(fut, 2.0) and fut.result() is not None and all(
            r.successful for r in fut.result().results)

    def _pose_msg(self, frame, x, y, yaw):
        p = PoseStamped()
        p.header.frame_id = frame
        p.header.stamp = self.get_clock().now().to_msg()
        p.pose.position.x, p.pose.position.y = float(x), float(y)
        p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
        return p

    def _face_solid(self):
        """The surface itself: the lidar may only see its legs, but the base must not go under it."""
        return self._face_ignore(-self.footprint_padding, extend=0.0)

    def _face_ignore(self, margin=None, extend=None):
        margin = self.face_ignore_margin if margin is None else margin
        extend = self.face_ignore_extend if extend is None else extend
        with self._lock:
            face = self._face
        if face is None:
            return None
        if "center" in face:
            return ap.disc_ignore(face["center"], face["radius"], margin)
        return ap.halfplane_ignore(face["centroid"], face["normal"], margin,
                                   face["p1"], face["p2"], extend)

    def _path_free(self, path, grid, ignore):
        """Every pose of a nav_msgs/Path (any frame) keeps the footprint off lethal
        cells of `grid` (odom), the remembered obstacles included."""
        frame = (path.header.frame_id or self.odom_frame).lstrip("/")
        Rt = None if frame == self.odom_frame else self._lookup_Rt(self.odom_frame, frame)
        solid = self._face_solid()
        for p in path.poses[::2]:
            q = p.pose.orientation
            xy, yaw = (p.pose.position.x, p.pose.position.y), math.atan2(
                2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            if Rt is not None:
                xy = self._xform_pt(Rt[0], Rt[1], xy)
                yaw += math.atan2(Rt[0][1, 0], Rt[0][0, 0])
            if ap.footprint_cost(grid, xy[0], xy[1], yaw, self._fp_samples_sweep, ignore,
                                 solid=solid) >= ap.LETHAL:
                return False
        return True

    def _straight_path_free(self, start, goal, grid, ignore, samples=None):
        """Whether the footprint swept along start->goal (yaw interpolated) stays
        clear of lethal cells. `samples` defaults to the straight-in sweep margin."""
        samples = self._fp_samples_sweep if samples is None else samples
        if grid is None:
            return False
        dist = math.hypot(goal[0] - start[0], goal[1] - start[1])
        dyaw = (goal[2] - start[2] + math.pi) % (2 * math.pi) - math.pi
        steps = max(2, int(max(dist / 0.05, abs(dyaw) / 0.1)) + 1)
        solid = self._face_solid()
        for s in np.linspace(0.0, 1.0, steps):
            x = start[0] + s * (goal[0] - start[0])
            y = start[1] + s * (goal[1] - start[1])
            if ap.footprint_cost(grid, x, y, start[2] + s * dyaw, samples, ignore, solid=solid) >= ap.LETHAL:
                return False
        return True

    def _approach_path(self, plan):
        """Path (odom) from the robot to the pre-dock pose: the straight line when the
        swept footprint is collision-free, otherwise nav2's planner (global costmap)."""
        start = self._robot_pose(self.odom_frame)
        goal = plan["pre"]
        ignore = self._face_ignore()
        if self._straight_path_free(start, goal, self._fresh_grid(wait=0.5), ignore, self._fp_samples_path):
            path = Path()
            path.header.frame_id = self.odom_frame
            path.header.stamp = self.get_clock().now().to_msg()
            dist = math.hypot(goal[0] - start[0], goal[1] - start[1])
            dyaw = (goal[2] - start[2] + math.pi) % (2 * math.pi) - math.pi
            for s in np.linspace(0.0, 1.0, max(2, int(dist / 0.05) + 1)):
                path.poses.append(self._pose_msg(self.odom_frame,
                                                 start[0] + s * (goal[0] - start[0]),
                                                 start[1] + s * (goal[1] - start[1]),
                                                 start[2] + s * dyaw))
            return path, "straight"
        # Blocked: plan around it on the local grid, which includes the obstacles
        # remembered during this request (nav2's own planner may have lost them).
        grid = self._fresh_grid()
        if grid is not None:
            pts = ap.footprint_astar(grid, start[:2], goal[:2], goal[2], self._fp_samples_path, ignore,
                                     step=max(grid.resolution, 0.05), solid=self._face_solid())
            if pts is None:
                g_cost = ap.footprint_cost(grid, goal[0], goal[1], goal[2], self._fp_samples_path, ignore)
                s_cost = ap.footprint_cost(grid, start[0], start[1], goal[2], self._fp_samples_path, ignore)
                self.log("warn", f"Local A* found no path (pre-dock cost {g_cost}, start cost {s_cost})")
            if pts is not None:
                yaws = self._astar_yaws(pts, start[2], goal[2], grid, ignore)
                if yaws is None:
                    self.log("warn", "Local A* path has no collision-free heading schedule "
                                     "(the base would clip something while turning)")
                else:
                    path = Path()
                    path.header.frame_id = self.odom_frame
                    path.header.stamp = self.get_clock().now().to_msg()
                    for (x, y), yaw in zip(pts, yaws):
                        path.poses.append(self._pose_msg(self.odom_frame, x, y, yaw))
                    return path, "local A*"
        # Still nothing: let the global planner route around (goal given in odom;
        # the planner transforms it into the map frame).
        self._wake_nav2()
        if not self.plan_client.wait_for_server(timeout_sec=self._cap(1.0, self.servo_reserve)):
            return None, "planner unavailable"
        g = ComputePathToPose.Goal()
        g.goal = self._pose_msg(self.odom_frame, *goal)
        g.planner_id = "GridBased"
        send = self.plan_client.send_goal_async(g)
        if not self._wait(send, self._cap(2.0, self.servo_reserve)) or not send.result().accepted:
            return None, "planner rejected"
        res = send.result().get_result_async()
        if not self._wait(res, self._cap(4.0, self.servo_reserve)) or not res.result().result.path.poses:
            return None, "no path"
        path = res.result().result.path
        grid = self._fresh_grid()
        # NavFn leaves intermediate yaws at 0: hold the start heading, then the goal's.
        for i, p in enumerate(path.poses):
            yaw = goal[2] if i >= len(path.poses) - 3 else start[2]
            p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
        path.poses[-1] = self._pose_msg(path.header.frame_id or "map", *self._to_frame(goal, path.header.frame_id))
        # nav2's costmaps lose thin obstacles (chair legs) between rays: check the
        # path against what this request has seen.
        if grid is not None and not self._path_free(path, grid, ignore):
            return None, "planner path crosses a remembered obstacle"
        return path, "planner"

    def _astar_yaws(self, pts, start_yaw, goal_yaw, grid, ignore, fracs=(0.3, 0.6, 1.0)):
        """Heading per A* waypoint, turning over the first `frac` of the path. The corners sweep
        while turning, so each pose is checked; None if every option collides."""
        dyaw = (goal_yaw - start_yaw + math.pi) % (2 * math.pi) - math.pi
        n = len(pts)
        if abs(dyaw) < 0.05 or n < 2:
            return [goal_yaw] * n
        # Starting already inside the padding (next to a chair): the first few cm
        # can only get better, like the A* itself allows a lethal start.
        x0, y0 = pts[0]
        solid = self._face_solid()
        start_blocked = ap.footprint_cost(grid, x0, y0, start_yaw, self._fp_samples_path,
                                          ignore, solid=solid) >= ap.LETHAL
        for frac in fracs:
            turn = max(1, int(n * frac))
            yaws = [start_yaw + dyaw * min(1.0, i / turn) for i in range(n)]
            ok = True
            for i in range(1, n):
                if start_blocked and math.hypot(pts[i][0] - x0, pts[i][1] - y0) < 0.10:
                    continue
                # Sub-steps of <= 0.1 rad between waypoints so a fast turn is covered.
                k = max(1, int(math.ceil(abs(yaws[i] - yaws[i - 1]) / 0.1)))
                for s in np.linspace(1.0 / k, 1.0, k):
                    x = pts[i - 1][0] + s * (pts[i][0] - pts[i - 1][0])
                    y = pts[i - 1][1] + s * (pts[i][1] - pts[i - 1][1])
                    yaw = yaws[i - 1] + s * (yaws[i] - yaws[i - 1])
                    if ap.footprint_cost(grid, x, y, yaw, self._fp_samples_path, ignore,
                                         solid=solid) >= ap.LETHAL:
                        ok = False
                        break
                if not ok:
                    break
            if ok:
                return yaws
        return None

    def _to_frame(self, pose_odom, frame):
        frame = (frame or "map").lstrip("/")
        if frame == self.odom_frame:
            return pose_odom
        Rt = self._lookup_Rt(frame, self.odom_frame)
        if Rt is None:
            return pose_odom
        R, t = Rt
        p = self._xform_pt(R, t, pose_odom[:2])
        return float(p[0]), float(p[1]), pose_odom[2] + math.atan2(R[1, 0], R[0, 0])

    def _drive_to_predock(self, plan, xy_tol=None, yaw_tol=None):
        """MPPI to the pre-dock pose. Returns (ok, message)."""
        xy_tol = self.precise_xy_tol if xy_tol is None else xy_tol
        yaw_tol = self.precise_yaw_tol if yaw_tol is None else yaw_tol
        start = self._robot_pose(self.odom_frame)
        pre = plan["pre"]
        dyaw = abs((pre[2] - start[2] + math.pi) % (2 * math.pi) - math.pi)
        if math.hypot(pre[0] - start[0], pre[1] - start[1]) < min(self.predock_skip, xy_tol) \
                and dyaw < min(0.1, yaw_tol):
            return True, "already at pre-dock"
        path, how = self._approach_path(plan)
        if path is None:
            return False, how
        self._path_used = how
        self.path_pub.publish(path)
        if not self._nav2_awake or (how != "straight" and self.follow_detours):
            # Around obstacles MPPI would cut the corners: follow the path here.
            if how == "straight":
                tol = (0.08, 0.15) if plan["direct"] else (0.05, 0.08)  # the servo ends it
                ok, msg = self._follow_path(path, min(xy_tol, tol[0]), min(yaw_tol, tol[1]), self.straight_speed)
            else:
                ok, msg = self._follow_path(path, min(xy_tol, self.path_xy_tol),
                                            min(yaw_tol, self.path_yaw_tol), self.path_speed)
            return ok, f"{msg} ({how} path, docker controller)"
        if not self.follow_client.wait_for_server(timeout_sec=2.0):
            return False, "controller_server not available"
        saved = self._goal_checker_params()
        if saved is None or not self._goal_checker_params(xy_tol, yaw_tol):
            return False, "could not tighten the goal checker"
        try:
            goal = FollowPath.Goal()
            goal.path = path
            goal.controller_id = "FollowPath"
            send = self.follow_client.send_goal_async(goal)
            if not self._wait(send, 5.0) or not send.result().accepted:
                return False, "FollowPath rejected (nav2 paused?)"
            handle = send.result()
            res = handle.get_result_async()
            end = self._motion_deadline(self.motion_timeout)
            ignore = self._face_ignore()
            guard = self._fp_samples
            tick = 0
            while rclpy.ok() and not res.done():
                clr = self._live_clearance()
                if self._now() > end or (clr is not None and clr <= self.safety_clearance):
                    handle.cancel_goal_async()
                    self._stop()
                    return False, ("timeout" if self._now() > end else f"safety stop (clearance {clr:.3f} m)")
                tick += 1
                if tick % 4 == 0:
                    # Remembered obstacles the lidar can no longer see (blind zone).
                    grid, pose = self._fresh_grid(), self._robot_pose(self.odom_frame)
                    if grid is not None and pose is not None and ap.footprint_cost(
                            grid, pose[0], pose[1], pose[2], guard, ignore) >= ap.LETHAL:
                        handle.cancel_goal_async()
                        self._stop()
                        return False, self._memory_hit_msg(grid, pose, ignore)
                self.clock.sleep(0.05)
            status = res.result().status
            return status == GoalStatus.STATUS_SUCCEEDED, f"MPPI via {how} path (status {status})"
        finally:
            self._goal_checker_params(*saved)

    def _follow_path(self, path, xy_tol, yaw_tol, max_speed):
        """Follow `path` with the docker's own controller, stopping on live or remembered
        obstacles. Returns (ok, message)."""
        frame = (path.header.frame_id or self.odom_frame).lstrip("/")
        Rt = None if frame == self.odom_frame else self._lookup_Rt(self.odom_frame, frame)
        if frame != self.odom_frame and Rt is None:
            return False, f"no TF {self.odom_frame}<-{frame}"
        pts, yaws = [], []
        for p in path.poses:
            q = p.pose.orientation
            xy = (p.pose.position.x, p.pose.position.y)
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            if Rt is not None:
                xy = self._xform_pt(Rt[0], Rt[1], xy)
                yaw += math.atan2(Rt[0][1, 0], Rt[0][0, 0])
            pts.append(xy)
            yaws.append(yaw)
        pts = np.asarray(pts, dtype=float)
        n = len(pts)
        dt = 1.0 / self.control_rate
        deadline = self._motion_deadline(self.motion_timeout)
        ignore = self._face_ignore()
        idx = tick = tf_fail = 0
        while rclpy.ok():
            if self._now() > deadline:
                self._stop()
                return False, "timeout"
            if self._hold_if_stale(dt):
                continue
            pose = self._robot_pose(self.odom_frame)
            if pose is None:
                tf_fail += 1
                self._stop()
                if tf_fail > self.max_tf_fail:
                    return False, "lost TF"
                self.clock.sleep(dt)
                continue
            tf_fail = 0
            # Progress along the path, then a lookahead point ahead of it.
            idx += int(np.argmin(np.hypot(pts[idx:, 0] - pose[0], pts[idx:, 1] - pose[1])))
            la = idx
            while la < n - 1 and math.hypot(pts[la, 0] - pose[0], pts[la, 1] - pose[1]) < self.path_lookahead:
                la += 1
            dx, dy = ap.to_base_frame(pts[la], *pose)
            to_goal = math.hypot(pts[-1, 0] - pose[0], pts[-1, 1] - pose[1])
            e_yaw = (yaws[la] - pose[2] + math.pi) % (2 * math.pi) - math.pi
            e_goal_yaw = (yaws[-1] - pose[2] + math.pi) % (2 * math.pi) - math.pi
            if to_goal <= xy_tol and abs(e_goal_yaw) <= yaw_tol:
                self._stop()
                return True, f"reached the pre-dock (err {to_goal:.3f} m)"
            dist = math.hypot(dx, dy)
            speed = min(max_speed, 1.5 * dist) if la == n - 1 else max_speed
            vx, vy = (dx / dist * speed, dy / dist * speed) if dist > 1e-3 else (0.0, 0.0)
            wz = self._clamp(self.k_yaw * e_yaw, self.max_wz)
            live = self._live_clearance()
            if live is not None and live <= self.safety_clearance:
                self._stop()
                return False, f"safety stop (clearance {live:.3f} m)"
            tick += 1
            if tick % 4 == 0:
                grid = self._fresh_grid()
                if grid is not None and ap.footprint_cost(
                        grid, pose[0], pose[1], pose[2], self._fp_samples, ignore) >= ap.LETHAL:
                    self._stop()
                    return False, self._memory_hit_msg(grid, pose, ignore)
                # Something seen since the path was made: stop with room left to go around it.
                if grid is not None and self._blocked_ahead(grid, pts, yaws, idx, ignore):
                    self._stop()
                    return False, "new obstacle on the path"
            self._publish_cmd(vx, vy, wz)
            self.clock.sleep(dt)
        self._stop()
        return False, "aborted (shutdown)"

    def _blocked_ahead(self, grid, pts, yaws, idx, ignore, distance=0.40):
        """Whether the footprint hits something on the next `distance` m of the path."""
        for i in range(idx + 1, len(pts)):
            if math.hypot(*(pts[i] - pts[idx])) > distance:
                return False
            if ap.footprint_cost(grid, pts[i][0], pts[i][1], yaws[i], self._fp_samples, ignore) >= ap.LETHAL:
                return True
        return False

    def _memory_hit_msg(self, grid, pose, ignore):
        """'remembered obstacle at the footprint' plus where it is (base_link)."""
        hits = ap.footprint_hits(grid, pose[0], pose[1], pose[2], self._fp_samples, ignore)
        if len(hits) == 0:
            return "remembered obstacle at the footprint"
        b = np.array([ap.to_base_frame(h, *pose) for h in hits])
        return (f"remembered obstacle at the footprint ({len(b)} samples, base_link "
                f"x=[{b[:, 0].min():.2f}, {b[:, 0].max():.2f}] y=[{b[:, 1].min():.2f}, {b[:, 1].max():.2f}])")

    def _publish_candidates(self, cands, best):
        arr = MarkerArray()
        clr = Marker()
        clr.header.frame_id = self.odom_frame
        clr.ns = "candidates"
        clr.action = Marker.DELETEALL
        arr.markers.append(clr)
        now = self.get_clock().now().to_msg()
        valid = [c for c in cands if c.valid]
        lo = min((c.score for c in valid), default=0.0)
        hi = max((c.score for c in valid), default=1.0)
        pts = Marker()
        pts.header.frame_id = self.odom_frame
        pts.header.stamp = now
        pts.ns = "candidates"
        pts.id = 1
        pts.type = Marker.SPHERE_LIST
        pts.pose.orientation.w = 1.0
        pts.scale.x = pts.scale.y = pts.scale.z = 0.035
        for c in cands:
            pts.points.append(Point(x=c.x, y=c.y, z=0.05))
            if c.valid:
                s = (c.score - lo) / (hi - lo + 1e-9)
                pts.colors.append(ColorRGBA(r=float(s), g=float(1.0 - s), b=0.1, a=0.9))
            else:
                pts.colors.append(ColorRGBA(r=0.25, g=0.25, b=0.25, a=0.6))
        arr.markers.append(pts)
        self.cand_pub.publish(arr)

    def _publish_plan_markers(self, plan):
        arr = MarkerArray()
        now = self.get_clock().now().to_msg()

        def mk(mid, mtype):
            m = Marker()
            m.header.frame_id = self.odom_frame
            m.header.stamp = now
            m.ns = "plan"
            m.id = mid
            m.type = mtype
            m.pose.orientation.w = 1.0
            return m

        # Planned footprint (green outline) at the chosen dock pose.
        x, y, yaw = plan["pose"]
        fp = mk(10, Marker.LINE_STRIP)
        fp.scale.x = 0.025
        fp.color.g, fp.color.a = 1.0, 1.0
        c, s = math.cos(yaw), math.sin(yaw)
        for px, py in list(self.footprint) + [self.footprint[0]]:
            fp.points.append(Point(x=x + c * px - s * py, y=y + s * px + c * py, z=0.02))
        arr.markers.append(fp)
        for mid, (px, py, pyaw), rgb in ((11, plan["pose"], (0.0, 1.0, 0.0)),
                                         (12, plan["pre"], (1.0, 0.0, 1.0))):
            a = mk(mid, Marker.ARROW)
            a.scale.x, a.scale.y, a.scale.z = 0.02, 0.05, 0.07
            a.color.r, a.color.g, a.color.b, a.color.a = (*rgb, 1.0)
            a.points = [Point(x=px, y=py, z=0.05),
                        Point(x=px + 0.3 * math.cos(pyaw), y=py + 0.3 * math.sin(pyaw), z=0.05)]
            arr.markers.append(a)
        if plan["target"] is not None:
            t = mk(13, Marker.CYLINDER)
            t.pose.position.x, t.pose.position.y, t.pose.position.z = (
                float(plan["target"][0]), float(plan["target"][1]), 0.1)
            t.scale.x = t.scale.y = 0.08
            t.scale.z = 0.2
            t.color.r, t.color.g, t.color.b, t.color.a = 1.0, 0.6, 0.0, 1.0
            arr.markers.append(t)
        txt = mk(14, Marker.TEXT_VIEW_FACING)
        txt.pose.position.x, txt.pose.position.y, txt.pose.position.z = x, y, 0.4
        txt.scale.z = 0.09
        txt.color.r = txt.color.g = txt.color.b = txt.color.a = 1.0
        txt.text = (f"gap={plan['gap']:.2f}m  {plan['n_valid']}/{plan['n_total']} free"
                    + ("" if plan["checked"] else " (no costmap)"))
        arr.markers.append(txt)
        self.cand_pub.publish(arr)

    def _publish_footprint(self):
        """Robot footprint locked to base_link (nav2's is stale while it is paused)."""
        m = Marker()
        m.header.frame_id = self.base_frame
        m.ns = "robot_footprint"
        m.type = Marker.LINE_STRIP
        m.frame_locked = True
        m.pose.orientation.w = 1.0
        m.scale.x = 0.02
        m.color.r, m.color.g, m.color.a = 1.0, 1.0, 1.0
        for px, py in list(self.footprint) + [self.footprint[0]]:
            m.points.append(Point(x=float(px), y=float(py), z=0.03))
        self.marker_pub.publish(MarkerArray(markers=[m]))

    # ----------------------------------------------------------- visualization
    def _publish_markers(self, face, scan_nearest, pts=None, contour=None):
        arr = MarkerArray()
        now = self.get_clock().now().to_msg()
        if face is None:
            clr = Marker()
            clr.header.frame_id = self.base_frame
            clr.header.stamp = now
            clr.ns = "table_docker"
            clr.action = Marker.DELETEALL
            arr.markers.append(clr)
            self.marker_pub.publish(arr)
            return

        life = Duration(seconds=self.marker_lifetime).to_msg()
        n, c = face["normal"], face["centroid"]
        p1, p2 = face["p1"], face["p2"]

        def base(mid, mtype):
            m = Marker()
            m.header.frame_id = self.base_frame
            m.header.stamp = now
            m.ns = "table_docker"
            m.id = mid
            m.type = mtype
            m.action = Marker.ADD
            m.lifetime = life
            m.pose.orientation.w = 1.0
            return m

        # Fitted line (green).
        line = base(0, Marker.LINE_STRIP)
        line.scale.x = 0.03
        line.color.g = 1.0
        line.color.b = 0.2
        line.color.a = 1.0
        line.points = [Point(x=float(p1[0]), y=float(p1[1]), z=0.0),
                       Point(x=float(p2[0]), y=float(p2[1]), z=0.0)]
        arr.markers.append(line)

        # Polygon (cyan) — the fitted face extruded into the surface by polygon_depth.
        poly = base(1, Marker.LINE_STRIP)
        poly.scale.x = 0.02
        poly.color.g = 0.8
        poly.color.b = 1.0
        poly.color.a = 1.0
        q1 = p1 + n * self.polygon_depth
        q2 = p2 + n * self.polygon_depth
        poly.points = [Point(x=float(p1[0]), y=float(p1[1]), z=0.0),
                       Point(x=float(p2[0]), y=float(p2[1]), z=0.0),
                       Point(x=float(q2[0]), y=float(q2[1]), z=0.0),
                       Point(x=float(q1[0]), y=float(q1[1]), z=0.0),
                       Point(x=float(p1[0]), y=float(p1[1]), z=0.0)]
        arr.markers.append(poly)

        # Approach normal (blue) — from the face back toward the robot.
        arrow = base(2, Marker.ARROW)
        arrow.scale.x = 0.02
        arrow.scale.y = 0.05
        arrow.scale.z = 0.07
        arrow.color.b = 1.0
        arrow.color.g = 0.4
        arrow.color.a = 1.0
        arrow.points = [Point(x=float(c[0]), y=float(c[1]), z=0.0),
                        Point(x=float(c[0] - n[0] * 0.3), y=float(c[1] - n[1] * 0.3), z=0.0)]
        arr.markers.append(arrow)

        # All candidate points (dim yellow) — only when provided (preview).
        if pts is not None and len(pts):
            sp = pts[:: len(pts) // 400 + 1] if len(pts) > 400 else pts
            pm = base(3, Marker.POINTS)
            pm.scale.x = pm.scale.y = 0.02
            pm.color.r = 1.0
            pm.color.g = 0.85
            pm.color.a = 0.35
            pm.points = [Point(x=float(p[0]), y=float(p[1]), z=0.0) for p in sp]
            arr.markers.append(pm)

        # Front-contour points actually fed to RANSAC (orange).
        if contour is not None and len(contour):
            cm = base(5, Marker.POINTS)
            cm.scale.x = cm.scale.y = 0.03
            cm.color.r = 1.0
            cm.color.g = 0.45
            cm.color.a = 1.0
            cm.points = [Point(x=float(p[0]), y=float(p[1]), z=0.0) for p in contour]
            arr.markers.append(cm)

        # Text readout.
        distance = abs(float(n @ c))
        arm_clear = distance - self.front
        e_yaw = reduce_angle_mod_pi(math.atan2(n[1], n[0]))
        txt = base(4, Marker.TEXT_VIEW_FACING)
        txt.scale.z = 0.12
        txt.color.r = txt.color.g = txt.color.b = 1.0
        txt.color.a = 1.0
        txt.pose.position.x = float(c[0])
        txt.pose.position.y = float(c[1])
        txt.pose.position.z = 0.35
        txt.text = f"yaw_err={math.degrees(e_yaw):.0f}deg  clr={arm_clear:.2f}m"
        arr.markers.append(txt)

        self.marker_pub.publish(arr)

    # --------------------------------------------------------- detect + lock
    def _detect_and_lock(self, shape="auto"):
        """Collect samples, fit once, lock in odom. Returns the base-frame fit or None.
        `shape` comes from the surface profile; 'auto' defers to the table_shape param."""
        self._stop()
        self._wait_for_samples()
        fit = None
        for _ in range(self.fit_attempts):
            fit = self._fit_face(self.table_shape if shape == "auto" else shape)
            if fit is not None:
                break
            self.clock.sleep(0.1)
        if fit is None:
            return None
        if not self._lock_face(fit):
            return None
        return fit

    # ----------------------------------------------------------------- preview
    def _preview_cb(self, request, response):
        self.log("info", "Preview requested — detecting + planning (no motion)")
        self._sync_footprint()
        profile = self._profile()
        self._fix_target()
        try:
            fit = self._detect_and_lock(profile.shape)
            if fit is None:
                self._publish_markers(None, None)
                response.success = False
                response.message = "Could not detect a surface in front of the robot"
                self.log("error", response.message)
                return response
            face = self._face_in_base()
            self._publish_markers(face, self._live_nearest(), pts=fit["pts"], contour=fit["contour"])
            plan = self._plan_dock(profile)
            e_yaw = reduce_angle_mod_pi(math.atan2(fit["normal"][1], fit["normal"][0]))
            distance = abs(float(fit["normal"] @ fit["centroid"]))
            shape_txt = f"circle r={fit['radius']:.3f}m " if "radius" in fit else "line "
            response.success = plan is not None
            response.message = (f"Detected ({shape_txt.strip()}): yaw_err={math.degrees(e_yaw):.1f}deg "
                                f"dist={distance:.3f}m points={len(fit['pts'])}; "
                                + (f"plan gap={plan['gap']:.2f}m lateral={plan['lateral']:.2f}m "
                                   f"({plan['n_valid']}/{plan['n_total']} free) reach={plan['reach']}"
                                   + ("" if plan["checked"] else
                                      " — NO COSTMAP OR SCAN: obstacles NOT checked, "
                                      "the real dock may find fewer free poses")
                                   if plan
                                   else "no collision-free dock pose"))
            self.log("info", response.message)
            return response
        finally:
            self._reset_request()

    # ----------------------------------------------------------------- dock
    def _dock_table_cb(self, request, response):
        """Typed dock (frida_interfaces/DockTable): set this call's request, run the
        dock, and return its diagnostics in the response."""
        self._reset_request()
        self._sync_footprint()  # the legacy offset conversion below uses self.front
        if request.surface_type:
            self.surface_type = request.surface_type
        elif request.offset > 0.0:
            # Legacy caller: keep the stop distance its offset used to give.
            self.target_gap = max(0.0, float(request.offset) + LEGACY_DOCK_MIN_SAFE - self.front)
        t = request.target
        if t.header.frame_id:
            # z too: the reach check needs the object's height.
            self.target_point = [t.point.x, t.point.y, t.point.z]
            self.target_frame = t.header.frame_id
        self.check_reach = bool(request.check_reach and self.target_point)
        goal = request.approach_goal
        trig = self._dock_cb(Trigger.Request(), Trigger.Response(),
                             goal if goal.header.frame_id else None)
        result = self._last_result
        response.success = trig.success
        response.error = "" if trig.success else trig.message
        lateral = result.get("lateral_error", 0.0)
        response.lateral_error = math.nan if lateral is None else float(lateral)
        response.reach = result.get("reach") or "unchecked"
        response.target_blocked = bool(result.get("target_blocked"))
        if result.get("blocker"):
            response.blocker.header.frame_id = result.get("blocker_frame") or "map"
            response.blocker.header.stamp = self.get_clock().now().to_msg()
            response.blocker.point.x, response.blocker.point.y = (float(v) for v in result["blocker"][:2])
            response.blocker_side = result.get("blocker_side") or ""
        return response

    # ------------------------------------------------- handover from nav2
    def _stop_watch_cb(self, request, response):
        self._watch_stop = True
        response.success = True
        return response

    def _goal_in_odom(self, goal):
        """(R, t) in odom of a map-frame PoseStamped, or None."""
        Rt = self._lookup_Rt(self.odom_frame, goal.header.frame_id)
        if Rt is None:
            return None
        R, t = Rt
        p, q = goal.pose.position, goal.pose.orientation
        return R @ quat_to_rot(q.x, q.y, q.z, q.w), R @ np.array([p.x, p.y, 0.0]) + t

    def _watch_approach(self, goal, profile):
        """Look for the surface while Nav2 drives to `goal`. Returns the plan once
        nav_central has handed the base over, or None: this node must not move it then."""
        last = None
        while rclpy.ok() and not self._watch_stop:
            self.clock.sleep(0.1)
            view, robot = self._goal_in_odom(goal), self._robot_pose(self.odom_frame)
            if view is None or robot is None \
                    or math.dist(view[1][:2], robot[:2]) > self.handover_range:
                last = None
                continue
            with self._lock:
                self._remember = True
                self._memory_since = self._now() - 2.0
            shape = self.table_shape if profile.shape == "auto" else profile.shape
            # Fit what is ahead of the goal, not of the robot, which may still see other furniture.
            fit = self._fit_face(shape, view) if self._data_fresh() else None
            if fit is None or not self._lock_face(fit, view):
                last = None
                self._not_yet("no surface seen ahead of the goal")
                continue
            with self._lock:
                face = self._face
            steady = last is not None and same_face(last, face)
            last = face
            goal_odom = (*view[1][:2], math.atan2(view[0][1, 0], view[0][0, 0]))
            if not steady or not faces_goal(face, goal_odom):
                self._not_yet("the surface is not steady yet" if not steady
                              else "the surface does not face the goal")
                continue
            self._aim_odom = goal_odom[:2]
            self._fix_target()
            plan = self._direct_plan(profile)
            if plan is None:
                self._not_yet("the way in is not free")
                continue
            if not self._fast_path_ok(plan) and not self._turning_path_free(plan):
                self._not_yet("no room to turn on the way in")
                continue
            if not self._can_stop_before(plan):
                self._not_yet("too fast to brake before the surface")
                continue
            if self._watch_stop or not self._take_base():
                return None
            if profile.shape == "auto":
                profile.shape = "circle" if "radius" in fit else "line"
            self._handed_over = True
            self.log("info", f"Took over from Nav2 {math.dist(plan['pose'][:2], robot[:2]):.2f}m "
                             "before the dock pose")
            self._publish_markers(self._face_in_base(), None)
            return plan
        return None

    def _turning_path_free(self, plan):
        """Whether _drive_to_predock can go straight there, turning on the way."""
        start = self._robot_pose(self.odom_frame)
        return start is not None and self._straight_path_free(
            start, plan["pre"], self._fresh_grid(), self._face_ignore(), self._fp_samples_path)

    def _not_yet(self, why):
        self.get_logger().info(f"TableDocker: Still on Nav2: {why}", throttle_duration_sec=0.5)

    def _can_stop_before(self, plan):
        """Whether the base can still brake before the planned dock pose."""
        with self._lock:
            odom = self._odom
        pb = self._plan_in_base()
        if odom is None or pb is None:
            return False
        v = odom.twist.twist.linear
        return can_stop(math.hypot(v.x, v.y), float(pb["normal"] @ pb["q"]) - self.front)

    def _take_base(self):
        """Ask nav_central to stop Nav2 and leave the base to this node."""
        if not self.release_client.service_is_ready():
            return False
        future = self.release_client.call_async(Trigger.Request())
        return self._wait(future, RELEASE_BASE_TIMEOUT + 1.0) and future.result().success

    def _dock_cb(self, request, response, goal=None):
        self._last_result = {}
        self._sync_footprint()
        profile = self._profile()
        self.log("info", f"Dock requested — surface={self.surface_type or 'default'} "
                         f"gap={profile.gap:.2f}m band=[{profile.gap_min:.2f}, {profile.gap_max:.2f}] "
                         f"target={self.target_point or '-'} [{self.target_frame}]")
        self._fix_target()
        with self._lock:
            self._memory = {}
            self._scan_memory = {}
            self._memory_since = None
            self._remember = goal is None
            self._plan = None
            self._blocked = None
            scans = list(self._scan_buf)
        # nav2's costmap can miss chair legs: start from what the lidar just saw.
        for scan in scans if goal is None else ():
            if (self.get_clock().now() - RclpyTime.from_msg(scan.header.stamp)).nanoseconds * 1e-9 <= 2.0:
                self._remember_scan_hits(scan)
        self._dock_deadline = self._now() + self.dock_timeout
        self._timings, self._path_used, self._degraded = {}, "", False
        self._handed_over = False
        self._nav2_awake = False
        self._active_profile = profile
        t_start = self._now()
        self._near_surface = False
        self._contact = False
        try:
            plan = None
            if goal is not None:
                self._dock_deadline, self._watch_stop = math.inf, False
                plan = self._watch_approach(goal, profile)
                if plan is None:
                    response.success = False
                    response.message = "No handover from Nav2"
                    self.log("info", response.message)
                    return response
                self._dock_deadline, t_start = self._now() + self.dock_timeout, self._now()
            start_pose = self._robot_pose(self.odom_frame)
            response = self._dock(profile, response, plan)
            if not response.success:
                # Only a dock that moved can have left the robot too close to the surface.
                end_pose = self._robot_pose(self.odom_frame)
                moved = (start_pose is None or end_pose is None or math.hypot(
                    end_pose[0] - start_pose[0], end_pose[1] - start_pose[1]) > 0.05)
                front = self._live_front_clearance() if moved else None
                self._near_surface = self._contact or (
                    front is not None and front < self.failed_retreat_gap)
                if self._near_surface:
                    self.log("warn", "Dock failed touching/next to something; the next "
                                     "undock backs off")
            self._timings["total"] = self._now() - t_start
            self._record_result(response)
            return response
        finally:
            self._dock_deadline = math.inf
            self._active_profile = None
            self._aim_odom = None
            with self._lock:
                self._remember = False
                self._memory = {}
                self._scan_memory = {}
                self._memory_since = None
            self._reset_request()

    def _dock(self, profile, response, plan=None):
        """Detect, plan and drive to the dock pose; `plan` comes from a handover."""
        if plan is None:
            plan = self._detect_and_plan(profile, response)
        if plan is None:
            return response
        return self._drive_and_servo(profile, plan, response)

    def _detect_and_plan(self, profile, response):
        """The dock plan, or None with the reason in `response`."""
        t0 = self._now()
        fit = self._detect_and_lock(profile.shape)
        if fit is not None and profile.shape == "auto":
            # Re-detections must not flip between a line and a circle.
            profile.shape = "circle" if "radius" in fit else "line"
        self._time("detect", t0)
        if fit is None:
            self._publish_markers(None, None)
            response.success = False
            response.message = "Could not detect a surface in front of the robot"
            self.log("error", response.message)
            return None

        e0 = reduce_angle_mod_pi(math.atan2(fit["normal"][1], fit["normal"][0]))
        shape_txt = f"circle r={fit['radius']:.3f}m" if "radius" in fit else "line"
        self.log("info", f"Locked face ({shape_txt}): yaw_err={math.degrees(e0):.1f}deg "
                         f"dist={abs(float(fit['normal'] @ fit['centroid'])):.3f}m")
        self._publish_markers(self._face_in_base(), None, contour=fit["contour"])

        # (a) base placement on what the sensors see. nav2 is resumed only if that finds
        # no pose (or, below, no path): waking and pausing it costs a few seconds.
        t0 = self._now()
        plan = self._direct_plan(profile)
        if plan is None:
            plan = self._plan_dock(profile)
        if plan is None:
            # Remembered hits scatter and close a tight niche: look again with new scans only.
            with self._lock:
                self._memory_since = self._now()
            self.clock.sleep(1.0)
            plan = self._plan_dock(profile)
        if plan is None or not plan["checked"]:
            self._wake_nav2()
            plan = self._plan_dock(profile)
        if plan is None and self.blocked_wait > 0.0:
            # Usually a person in the way: re-plan for a few seconds, forgetting only what was
            # not seen again in the last memory_window seconds.
            self.log("warn", f"No free dock pose; waiting up to {self.blocked_wait:.0f}s "
                             f"for the spot to clear (someone standing there?)")
            end = self._motion_deadline(self.blocked_wait)
            waited_from = self._now()
            while plan is None and self._now() < end:
                self.clock.sleep(1.0)
                if self._now() - waited_from < self.memory_window:
                    continue  # forget nothing until a full window has been seen
                with self._lock:
                    self._memory_since = self._now() - self.memory_window
                self._wait_costmap(self.get_clock().now(), 2.0)
                plan = self._plan_dock(profile)
            if plan is not None:
                self.log("info", "Dock spot cleared; continuing")
        self._time("plan", t0)
        if plan is None:
            self._stop()
            response.success = False
            response.message = "No collision-free dock pose inside the reach band"
            self.log("error", response.message)
            return None
        self.log("info", f"Planned dock: gap={plan['gap']:.2f}m lateral_err={plan['lateral']:.2f}m "
                         f"cost={plan['cost']} ({plan['n_valid']}/{plan['n_total']} candidates free"
                         + ("" if plan["checked"] else ", no costmap") + ")")
        return plan

    def _drive_and_servo(self, profile, plan, response):
        # (b) Fast path straight in, else MPPI to the pre-dock pose with re-planning on arrival
        t0 = self._now()
        if self._fast_path_ok(plan):
            self._path_used = "fast"
            self.log("info", "Fast path: dock pose close and the straight sweep is free; no MPPI")
        elif self.use_planned_motion:
            for leg in range(1, self.max_motion_legs + 1):
                if self._no_motion_time():
                    self.log("warn", f"Dock budget ({self.dock_timeout:.0f}s) left no time for motion leg {leg}")
                    break
                ok, msg = self._drive_to_predock(plan)
                if ok and plan["direct"]:
                    self.log("info", f"Turned to the surface: {msg}")
                    break
                if not ok and leg < self.max_motion_legs:
                    # Obstacles seen on the way may block the chosen pose: re-plan and try again.
                    new = self._plan_dock(profile)
                    if new is not None and self._blind_jump(new, plan):
                        new = None
                        with self._lock:
                            self._plan = plan
                    if new is not None and math.hypot(new["pose"][0] - plan["pose"][0],
                                                      new["pose"][1] - plan["pose"][1]) > 0.01:
                        self.log("warn", f"Approach motion (leg {leg}): {msg} — re-planned with "
                                         f"the obstacles seen since (lateral_err={new['lateral']:.2f}m)")
                        plan = new
                        continue
                self.log("info" if ok else "warn", f"Approach motion (leg {leg}): {msg}"
                         + ("" if ok else " — finishing with the docking controller"))
                if not ok:
                    break
                plan, shift = self._replan(profile, plan)
                if shift <= self.replan_shift:
                    break

        # (c) straight-in if the sweep is free, then (d) re-detect from up close and correct.
        safe, why = self._servo_path_safe(plan)
        if not safe and self.use_planned_motion and not self._no_motion_time():
            # MPPI stopped inside its loose tolerance where the straight sweep grazes
            # something (tight spot): one more, tighter MPPI leg before giving up.
            self.log("warn", f"Straight-in blocked ({why}); tighter MPPI leg to the pre-dock")
            ok, msg = self._drive_to_predock(plan, self.precise_xy_tol / 2, self.precise_yaw_tol / 2)
            self.log("info" if ok else "warn", f"Approach motion (tight): {msg}")
            safe, why = self._servo_path_safe(plan)
        self._time("motion", t0)
        if not safe or self._out_of_time():
            self._stop()
            ok, msg = self._good_enough(f"No safe straight-in to the planned dock pose ({why})" if not safe
                                        else f"Dock timed out ({self.dock_timeout:.0f}s) before the straight-in")
            return self._finish(response, ok, msg)
        t0 = self._now()
        ok, msg = self._servo(plan)
        self._time("servo", t0)
        t0 = self._now()
        # A direct dock at a flat face is already square; a circle seen from afar is not.
        refine = ok and not self._degraded and (
            self._short_of_face() or not (plan["direct"] and profile.shape == "line"))
        for _ in range(self.refine_passes if refine else 0):
            if self._no_motion_time():
                break
            # Flat faces: look only at the strip ahead (a round table needs its arc).
            new, shift = self._replan(profile, plan, narrow=profile.shape == "line")
            err = self._dock_errors()
            # A small shift is worth a move only when the dock ended outside the band.
            if shift <= self.refine_shift and not self._short_of_face() \
                    and (err is None or err[0] <= profile.gap_max):
                break
            if shift > self.replan_shift + 0.10:
                # A big jump is a different spot, not a correction: no blind moves.
                self.log("warn", f"Close-range re-plan moved {shift:.2f}m; keeping the docked pose")
                with self._lock:
                    self._plan = plan
                break
            plan = new
            ok, msg = self._servo(plan)
        self._time("refine", t0)
        short = self._short_of_face() if ok else None
        if short:
            ok, msg = False, f"Something is in the way, {short:.2f}m before the surface"
        return self._finish(response, ok, msg)

    def _finish(self, response, ok, msg):
        """Stop, publish the docked state and fill the Trigger response."""
        self._stop()
        if ok:
            self.docked = True
            self._publish_docked()
        response.success = ok
        response.message = msg
        self.log(("warn" if self._degraded else "info") if ok else "error", msg)
        return response

    def _record_result(self, response):
        """Store the outcome for the DockTable response, `last_result` and `result_log`."""
        with self._lock:
            plan, blocked = self._plan, self._blocked
        result = {
            "stamp": time.time(),
            "success": bool(response.success),
            "message": response.message,
            "surface": self.surface_type or "default",
            "target": None if self._target_odom is None else [round(float(v), 3) for v in self._target_odom],
            "target_z": None if self._target_z is None else round(self._target_z, 3),
            "planned_gap": None if plan is None else round(float(plan["gap"]), 3),
            "measured_gap": None,
            # Unknown, not 0, when the target given could not be located.
            "lateral_error": None if self.target_point and self._target_odom is None else 0.0,
            "reach": (plan or {}).get("reach") or "unchecked",
            "target_blocked": blocked is not None,
            "blocker": None,
            "blocker_frame": "",
            "blocker_side": "",
            "degraded": self._degraded,
            "path": self._path_used,
            "handover": self._handed_over,
            "timings": {k: round(v, 2) for k, v in self._timings.items()},
        }
        if response.success:
            gap = self._live_front_clearance()
            result["measured_gap"] = None if gap is None else round(gap, 3)
        robot = self._robot_pose(self.odom_frame)
        if self._target_odom is not None and robot is not None:
            result["lateral_error"] = round(ap.to_base_frame(self._target_odom, *robot)[1], 3)
        if blocked is not None:
            frame, point = self._odom_point_to_map(blocked["point"])
            result.update(blocker=[round(float(v), 3) for v in point], blocker_frame=frame,
                          blocker_side=blocked["side"])
            self.log("warn", f"Ideal dock pose blocked by something "
                             f"{'on both sides' if blocked['side'] == 'both' else 'on the ' + blocked['side']} "
                             f"at {result['blocker']} [{frame}]")
        self._last_result = result
        text = json.dumps(result)
        self.set_parameters([rclpy.parameter.Parameter("last_result", value=text)])
        if self.result_log:
            try:
                with open(os.path.expanduser(self.result_log), "a") as f:
                    f.write(text + "\n")
            except OSError as e:
                self.log("warn", f"Could not write {self.result_log}: {e}")

    def _odom_point_to_map(self, xy):
        """(frame, [x, y]) of an odom point in map, or in odom if TF is missing."""
        Rt = self._lookup_Rt("map", self.odom_frame)
        if Rt is None:
            return self.odom_frame, [float(xy[0]), float(xy[1])]
        R, t = Rt
        p = R @ np.array([float(xy[0]), float(xy[1]), 0.0]) + t
        return "map", [float(p[0]), float(p[1])]

    def _dock_errors(self):
        """(gap, yaw_err, lateral_err) of the base against the current plan, or None."""
        pb = self._plan_in_base()
        if pb is None:
            return None
        n, q = pb["normal"], pb["q"]
        e_yaw = reduce_angle_mod_pi(math.atan2(n[1], n[0]))
        gap = float(n @ q) - self.front
        front = self._live_front_clearance()
        if front is not None and abs(e_yaw) < 0.1:
            gap = min(gap, front)
        return gap, e_yaw, float(q[1])

    def _short_of_face(self, tol=0.03):
        """Distance to the surface when it is past the reach band (what stopped the base was
        something else), or None."""
        pb, prof = self._plan_in_base(), self._active_profile
        if pb is None or prof is None:
            return None
        to_face = float(pb["normal"] @ pb["q"]) - self.front
        return to_face if to_face > prof.gap_max + tol else None

    def _good_enough(self, why):
        """(ok, msg): accept the current pose as a degraded dock if it is inside the reach band."""
        err = self._dock_errors()
        prof = self._active_profile
        if self._contact or err is None or prof is None or self._short_of_face() \
                or not self._data_fresh() or not ap.in_reach_band(
                *err, prof, self.degraded_yaw_tol, self.degraded_lateral_tol):
            return False, why
        self._degraded = True
        return True, (f"Docked (degraded: {why}): gap={err[0]:.3f}m "
                      f"yaw_err={math.degrees(err[1]):.1f}deg lateral={err[2]:.3f}m")

    def _direct_plan(self, profile):
        """The ideal pose, when it and the straight way to it are free; else None (plan)."""
        plan = self._plan_dock(profile, direct=True) if self.use_fast_path else None
        if plan is None or plan["reach"] == "unreachable":
            return None
        safe, why = self._servo_path_safe(plan)
        self.log("info", "Direct dock: the way in is free" if safe else f"Way in not free, planning: {why}")
        if safe:
            return plan
        with self._lock:
            self._plan = None
        return None

    def _fast_path_ok(self, plan):
        """Whether the servo can go straight to the dock pose: close, small turn, free sweep."""
        if not self.use_fast_path:
            return False
        start = self._robot_pose(self.odom_frame)
        if start is None:
            return False
        goal = plan["pose"]
        dyaw = abs((goal[2] - start[2] + math.pi) % (2 * math.pi) - math.pi)
        if math.hypot(goal[0] - start[0], goal[1] - start[1]) > self.fast_path_max_dist \
                or dyaw > self.fast_path_max_yaw:
            return False
        if plan["direct"]:
            return True  # its sweep was just checked
        safe, why = self._servo_path_safe(plan)
        if not safe:
            self.log("info", f"No fast path: {why}")
        return safe

    def _servo_path_safe(self, plan, blind_limit=0.30):
        """Whether the straight sweep to the planned pose is free. Without any grid only a
        short move (blind_limit) is allowed. Returns (ok, reason)."""
        start = self._robot_pose(self.odom_frame)
        if start is None:
            return False, "no robot pose"
        goal = plan["pose"]
        dist = math.hypot(goal[0] - start[0], goal[1] - start[1])
        grid = self._fresh_grid(wait=0.5)
        if grid is None:
            return dist <= blind_limit, f"no costmap and {dist:.2f}m away"
        with self._lock:
            face = self._face
        if "center" in face:
            # A real rim is not a perfect circle: use the wider margin, the live lidar guards it.
            ignore = ap.disc_ignore(face["center"], face["radius"],
                                    max(self.face_ignore_margin, self.scan_memory_face_margin))
            # Never sweep THROUGH a round table: every intermediate pose must stay outside it.
            for s_ in np.linspace(0.0, 1.0, max(2, int(dist / 0.05) + 1)):
                x = start[0] + s_ * (goal[0] - start[0])
                y = start[1] + s_ * (goal[1] - start[1])
                if math.hypot(x - face["center"][0], y - face["center"][1]) < face["radius"] + self.front:
                    return False, "straight line crosses the round table"
        else:
            ignore = self._face_ignore()
        if self._straight_path_free(start, goal, grid, ignore):
            return True, ""
        return False, "swept footprint hits an obstacle" + self._sweep_hits_txt(start, goal, grid, ignore)

    def _sweep_hits_txt(self, start, goal, grid, ignore):
        """Where the straight sweep start->goal first hits something, as
        ' at (x, y) odom, (bx, by) base_link', for the logs."""
        dist = math.hypot(goal[0] - start[0], goal[1] - start[1])
        dyaw = (goal[2] - start[2] + math.pi) % (2 * math.pi) - math.pi
        for s_ in np.linspace(0.0, 1.0, max(2, int(max(dist / 0.05, abs(dyaw) / 0.1)) + 1)):
            x = start[0] + s_ * (goal[0] - start[0])
            y = start[1] + s_ * (goal[1] - start[1])
            hits = ap.footprint_hits(grid, x, y, start[2] + s_ * dyaw, self._fp_samples_sweep, ignore)
            if len(hits):
                c = hits.mean(axis=0)
                bx, by = ap.to_base_frame(c, *start)
                return (f" at ({c[0]:.2f}, {c[1]:.2f}) odom, ({bx:.2f}, {by:.2f}) base_link, "
                        f"{s_ * dist:.2f}m along")
        return ""

    def _servo(self, plan):
        """P-controller to the planned pose against the locked face. Returns (ok, message)."""
        gap = plan["gap"]
        dt = 1.0 / self.control_rate
        deadline = self._deadline(self.approach_timeout)
        settled = 0
        at_rest = None  # when the base was told to stop at the dock pose
        tf_fail = 0
        tick = 0

        while rclpy.ok():
            tick += 1
            if tick % 10 == 0:
                self._publish_markers(self._face_in_base(), None)
            if self._now() > deadline:
                self._stop()
                return self._good_enough("Dock timed out before converging")

            if self._hold_if_stale(dt):
                settled = 0
                continue
            pb = self._plan_in_base()
            if pb is None:
                tf_fail += 1
                self._stop()
                if tf_fail > self.max_tf_fail:
                    return False, "Lost the locked face transform (TF)"
                self.clock.sleep(dt)
                continue
            tf_fail = 0

            n, q = pb["normal"], pb["q"]
            e_yaw = reduce_angle_mod_pi(math.atan2(n[1], n[0]))   # want robot +x along normal
            y_err = float(q[1])                                    # planned point straight ahead
            clearance = to_face = float(n @ q) - self.front        # robot front -> face
            front = self._live_front_clearance()
            if front is not None and abs(e_yaw) < 0.1:
                clearance = min(clearance, front)                  # never closer than seen
            e_x = clearance - gap

            # Live lidar safety (whole footprint, independent of the locked face).
            live, near = self._live_clearance(with_point=True)
            if live is not None and live < -self.contact_tolerance:
                # Something is already INSIDE the footprint (3rd-closest ray, so not
                # one noisy return): the base is touching it. Never call that docked.
                self._stop()
                self._contact = True
                return False, (f"Contact: obstacle {-live * 100:.1f} cm inside the footprint at "
                               f"base_link ({near[0]:.2f}, {near[1]:.2f}); stopped")
            safety_stop = live is not None and live <= self.safety_clearance

            wz = self._clamp(self.k_yaw * e_yaw, self.max_wz)
            if abs(e_yaw) > self.yaw_tol and 0.0 < abs(wz) < self.min_wz:
                wz = math.copysign(self.min_wz, wz)
            vy = self._clamp(self.k_y * y_err, self.max_vy)
            if abs(y_err) > self.y_tol and 0.0 < abs(vy) < self.min_vy:
                vy = math.copysign(self.min_vy, vy)
            if e_x > 0:
                vx = self._clamp(self.k_x * e_x, self.straight_speed if plan["direct"] else self.max_vx)
                # Keep at least min_vx until within tolerance (no final-cm crawl).
                if e_x > self.dist_tol and 0.0 < vx < self.min_vx:
                    vx = self.min_vx
            elif e_x < -self.too_close_tol:
                # Too close (re-plan moved the face, or planned further back): back off.
                vx = min(max(self.k_x * e_x, -self.min_vx * 2), -self.min_vx)
            else:
                vx = 0.0
            if safety_stop:
                # Drop the velocity component heading into the nearest point.
                u = near / (np.linalg.norm(near) + 1e-9)
                into = vx * u[0] + vy * u[1]
                if into > 0.0:
                    vx -= into * u[0]
                    vy -= into * u[1]

            # A safety stop only ends the approach when the blocking point is AHEAD;
            # brushing past something at the side must not count as "arrived".
            blocked_ahead = safety_stop and near is not None and near[0] > self.front - 0.02
            close_enough = -self.too_close_tol <= e_x <= self.dist_tol or (blocked_ahead and e_x > 0)
            if abs(e_yaw) <= self.yaw_tol and abs(y_err) <= self.y_tol and close_enough:
                settled += 1
                vx = vy = wz = 0.0
                at_rest = at_rest or self.get_clock().now()
                # The base coasts after the last command: judge the pose on a scan taken at rest.
                if settled >= self.settle_cycles and self._scan_since(at_rest + Duration(seconds=0.2)):
                    self._stop()
                    if to_face - gap > self.replan_shift + 0.10:
                        # Next to something that is not the surface, such as a chair.
                        return False, f"Something is in the way, {to_face:.2f}m before the surface"
                    self._publish_markers(self._face_in_base(), None)
                    return True, (f"Docked: gap={clearance:.3f}m (planned {gap:.2f}) "
                                  f"lateral_err={plan['lateral']:.2f}m "
                                  f"live_clearance={live if live is None else round(live, 3)}m "
                                  f"yaw_err={math.degrees(e_yaw):.1f}deg")
            else:
                settled, at_rest = 0, None

            self._publish_cmd(vx, vy, wz)
            self.clock.sleep(dt)

        self._stop()
        return False, "Dock aborted (shutdown)"

    # --------------------------------------------------------------- undock
    def _undock_cb(self, request, response):
        if not self.docked and not self._near_surface:
            response.success = True
            response.message = "Not docked — nothing to undock"
            return response

        self.log("info", f"Undock requested — backing off {self.retreat_distance:.2f} m")
        with self._lock:
            start = self._odom
        dt = 1.0 / self.control_rate

        if start is None:
            self.log("warn", "No odometry; timed retreat")
            t_end = self._now() + (self.retreat_distance / max(self.retreat_speed, 1e-3))
            while rclpy.ok() and self._now() < t_end:
                self._publish_cmd(-self.retreat_speed, 0.0, 0.0)
                self.clock.sleep(dt)
        else:
            x0, y0 = start.pose.pose.position.x, start.pose.pose.position.y
            deadline = self._now() + self.retreat_timeout
            while rclpy.ok():
                with self._lock:
                    cur = self._odom
                traveled = math.hypot(cur.pose.pose.position.x - x0,
                                      cur.pose.pose.position.y - y0) if cur else 0.0
                if traveled >= self.retreat_distance or self._now() > deadline:
                    break
                self._publish_cmd(-self.retreat_speed, 0.0, 0.0)
                self.clock.sleep(dt)

        self._stop()
        with self._lock:
            self._face = None
        self.docked = False
        self._near_surface = False
        self._publish_docked()
        self._publish_markers(None, None)
        response.success = True
        response.message = f"Retreated {self.retreat_distance:.2f} m"
        self.log("info", response.message)
        return response


def main(args=None):
    rclpy.init(args=args)
    node = TableDocker()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node._stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
