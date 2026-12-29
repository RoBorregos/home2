#!/usr/bin/env python3
"""

Navigation Area SubTask Manager

"""

import json
import math
import copy
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Quaternion, PointStamped, Point
import tf2_ros
from tf2_geometry_msgs import do_transform_point  # noqa: F401 (registers PointStamped transform)
from frida_constants.navigation_constants import (
    AREAS_SERVICE,
    CHECK_DOOR_SERVICE,
    MOVE_LOCATION_SERVICE,
    FOLLOW_PERSON_NAV_SERVICE,
    FOLLOW_STATUS_TOPIC,
    FOLLOW_STATUS_FOLLOWING,
    FOLLOW_STATUS_IDLE,
    NAV_QUERY_SERVICE,
    RESUME_NAV_SERVICE,
    DOCK_TABLE_SERVICE,
    DOCK_TABLE_TIMEOUT,
    GO_TO_AND_DOCK_SERVICE,
    DOCKED_TOPIC,
    GO_TO_POSE_SERVICE,
    GET_ROBOT_POSE_SERVICE,
    APPROACH_POINT_SERVICE,
    GET_AREA_FOR_POINT_SERVICE,
    PLAN_PATROL_SERVICE,
    SUBTASK_MANAGER,
)
from frida_interfaces.srv import (
    CheckDoor,
    MapAreas,
    MoveLocation,
    NavQuery,
    DockTable,
    GoToAndDock,
    GoToPose,
    GetRobotPose,
    ApproachPoint,
    GetAreaForPoint,
    PlanPatrol,
)
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String
from std_srvs.srv import Empty, SetBool

from task_manager.utils.decorators import mockable, service_check
from task_manager.utils.colored_logger import CLog
from task_manager.utils.status import Status
from task_manager.utils.task import Task

NAV_GOAL_TIMEOUT = 90.0
# table_docker answers within DOCK_BUDGET; this adds nav_central's overhead.
DOCK_TIMEOUT = DOCK_TABLE_TIMEOUT


def _mock_pose():
    """Build a valid placeholder PoseStamped for mocked navigation."""
    pose = PoseStamped()
    pose.header.frame_id = "map"
    pose.pose.orientation.w = 1.0
    return pose


def _get_adaptive_bt_path():
    """Get the full installed path for the adaptive behavior tree."""
    try:
        from ament_index_python.packages import get_package_share_directory
        import os

        return os.path.join(
            get_package_share_directory("nav_main"), "bt", "navigate_adaptive_goal.xml"
        )
    except Exception:
        return ""


ADAPTIVE_BT = _get_adaptive_bt_path()


class NavigationTasks:
    """Class to manage the navigation tasks"""

    def __init__(self, task_manager: Node, task: Task, mock_data=False) -> None:
        self.node = task_manager
        self.mock_data = mock_data
        self.task = task
        # Diagnostics of the last dock_table call (see dock_table).
        self.last_dock_result = {}
        # Whether the base is still where it docked; any later motion clears it.
        self.docked = False

        # Action clients and services
        self.door_checking_srv = self.node.create_client(CheckDoor, CHECK_DOOR_SERVICE)
        self.retrieve_areas_srv = self.node.create_client(MapAreas, AREAS_SERVICE)
        self.move_to_location_srv = self.node.create_client(MoveLocation, MOVE_LOCATION_SERVICE)
        self.follow_person_srv = self.node.create_client(SetBool, FOLLOW_PERSON_NAV_SERVICE)
        self.nav_query_srv = self.node.create_client(NavQuery, NAV_QUERY_SERVICE)
        self.dock_table_srv = self.node.create_client(DockTable, DOCK_TABLE_SERVICE)
        self.go_to_and_dock_srv = self.node.create_client(GoToAndDock, GO_TO_AND_DOCK_SERVICE)
        self.go_to_pose_srv = self.node.create_client(GoToPose, GO_TO_POSE_SERVICE)
        self.get_robot_pose_srv = self.node.create_client(GetRobotPose, GET_ROBOT_POSE_SERVICE)
        self.approach_point_srv = self.node.create_client(ApproachPoint, APPROACH_POINT_SERVICE)
        self.resume_nav_srv = self.node.create_client(Empty, RESUME_NAV_SERVICE)
        # Semantic navigation (issue #1268): point -> area/furniture, and the
        # patrol route over the tagged sublocation poses.
        self.get_area_for_point_srv = self.node.create_client(
            GetAreaForPoint, GET_AREA_FOR_POINT_SERVICE
        )
        self.plan_patrol_srv = self.node.create_client(PlanPatrol, PLAN_PATROL_SERVICE)
        # TF buffer so move_to_point can accept a PointStamped in any frame (e.g. a
        # camera-frame customer detection) and transform it to map before navigating.
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self.node)
        # Origin pose captured the first time get_current_pose() succeeds (return_to_origin)
        self._origin_pose = None
        # Follow state from person_goal_smoother: idle|following|lost|searching|gave_up.
        self._follow_status = FOLLOW_STATUS_IDLE
        self._follow_not_following_since = None
        self.node.create_subscription(
            String,
            FOLLOW_STATUS_TOPIC,
            self._follow_status_cb,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.node.create_subscription(
            Bool,
            DOCKED_TOPIC,
            self._docked_cb,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )

        # Task Actions and Services check
        self.services = {
            Task.DEBUG: {
                "door_checking_srv": {"client": self.door_checking_srv, "type": "service"},
                "retrieve_areas_srv": {"client": self.retrieve_areas_srv, "type": "service"},
                "move_to_location_srv": {"client": self.move_to_location_srv, "type": "service"},
                "follow_person_srv": {"client": self.follow_person_srv, "type": "service"},
                "nav_query_srv": {"client": self.nav_query_srv, "type": "service"},
                "dock_table_srv": {"client": self.dock_table_srv, "type": "service"},
                "go_to_and_dock_srv": {"client": self.go_to_and_dock_srv, "type": "service"},
                "get_area_for_point_srv": {
                    "client": self.get_area_for_point_srv,
                    "type": "service",
                },
                "plan_patrol_srv": {"client": self.plan_patrol_srv, "type": "service"},
            },
            Task.FINALS: {
                "plan_patrol_srv": {"client": self.plan_patrol_srv, "type": "service"},
                "get_area_for_point_srv": {
                    "client": self.get_area_for_point_srv,
                    "type": "service",
                },
                "go_to_pose_srv": {"client": self.go_to_pose_srv, "type": "service"},
                "approach_point_srv": {"client": self.approach_point_srv, "type": "service"},
                "retrieve_areas_srv": {"client": self.retrieve_areas_srv, "type": "service"},
            },
            Task.RESTAURANT: {
                "go_to_pose_srv": {"client": self.go_to_pose_srv, "type": "service"},
                "get_robot_pose_srv": {"client": self.get_robot_pose_srv, "type": "service"},
                "approach_point_srv": {"client": self.approach_point_srv, "type": "service"},
                "dock_table_srv": {"client": self.dock_table_srv, "type": "service"},
            },
        }

        self.setup_backup_map()

        if not self.mock_data:
            self.setup_services()

    def setup_backup_map(self):
        """Load backup map info"""
        try:
            file_path = (
                "/workspace/src/navigation/packages/map_context/maps/areas/area_default_map.json"
            )
            with open(file_path, "r") as file:
                data = json.load(file)
            if data is not None:
                self.areas_backup = data
                CLog.nav(self.node, "INFO", "Areas Json BackUp Loaded")
            else:
                raise Exception("Data is empty")
        except Exception as e:
            self.areas_backup = Status.EXECUTION_ERROR
            CLog.nav(self.node, "WARN", f"Areas Json Backup Failed Error: {e}")

    def setup_services(self):
        """Initialize services and actions"""

        if self.task not in self.services:
            CLog.nav(self.node, "ERROR", "Task not available")
            return

        for key, service in self.services[self.task].items():
            if service["type"] == "service":
                if not service["client"].wait_for_service(
                    timeout_sec=SUBTASK_MANAGER.SERVICE_TIMEOUT.value
                ):
                    CLog.nav(self.node, "WARN", f"{key} service not initialized. ({self.task})")
            elif service["type"] == "action":
                if not service["client"].wait_for_server(
                    timeout_sec=SUBTASK_MANAGER.SERVICE_TIMEOUT.value
                ):
                    CLog.nav(
                        self.node, "WARN", f"{key} action server not initialized. ({self.task})"
                    )

    # ── Existing methods (pre-mapped environments) ──

    @mockable(return_value=lambda self: (Status.EXECUTION_SUCCESS, self.areas_backup), delay=1)
    @service_check(
        "retrieve_areas_srv",
        lambda self: (Status.EXECUTION_ERROR, self.areas_backup),
        timeout=SUBTASK_MANAGER.SERVICE_TIMEOUT.value,
    )
    def retrieve_areas(self):
        """Dump areas.json dynamically from areas service"""

        req = MapAreas.Request()
        future = self.retrieve_areas_srv.call_async(req)
        rclpy.spin_until_future_complete(
            self.node, future, timeout_sec=SUBTASK_MANAGER.AREAS_RETRIEVE_TIMEOUT.value
        )
        if (future.result() is None) or (future.result().areas == ""):
            CLog.nav(self.node, "ERROR", "Service return empty data")
            return (Status.EXECUTION_ERROR, self.areas_backup)

        else:
            CLog.nav(self.node, "INFO", "Map Areas dumped Succesfully")
            return (Status.EXECUTION_SUCCESS, json.loads(str(future.result().areas)))

    # ── Semantic navigation (issue #1268) ──

    @mockable(
        return_value=(
            Status.EXECUTION_SUCCESS,
            {
                "area": "kitchen",
                "sublocations": ["dinner_table"],
                "distances": [0.4],
                "in_house": True,
            },
        ),
        delay=1,
    )
    @service_check(
        "get_area_for_point_srv",
        (Status.EXECUTION_ERROR, {}),
        timeout=SUBTASK_MANAGER.SERVICE_TIMEOUT.value,
    )
    def get_area_for_point(self, point: PointStamped, max_sublocation_distance: float = 0.0):
        """Which room and piece of furniture a map point belongs to.

        `point` may be stamped in any TF frame; nav_central transforms it. Use this
        instead of running point-in-polygon locally: only the active map's
        areas_<MAP_NAME>.json is authoritative.

        Returns (Status, {"area", "sublocations", "distances", "in_house"}); `area`
        is "" when the point falls in no room, which is a valid answer because the
        polygons do not tile the map.
        """
        request = GetAreaForPoint.Request()
        request.point = point
        request.max_sublocation_distance = float(max_sublocation_distance)

        future = self.get_area_for_point_srv.call_async(request)
        rclpy.spin_until_future_complete(
            self.node, future, timeout_sec=SUBTASK_MANAGER.SERVICE_TIMEOUT.value
        )
        result = future.result()
        if result is None:
            CLog.nav(self.node, "ERROR", "get_area_for_point: no response")
            return (Status.EXECUTION_ERROR, {})
        if not result.success:
            CLog.nav(self.node, "WARN", f"get_area_for_point: {result.error}")
            return (Status.EXECUTION_ERROR, {})

        payload = {
            "area": result.area,
            "sublocations": list(result.sublocations),
            "distances": list(result.distances),
            "in_house": result.in_house,
        }
        CLog.nav(
            self.node,
            "INFO",
            f"Point is in '{payload['area'] or 'unknown'}' " f"near {payload['sublocations'][:1]}",
        )
        return (Status.EXECUTION_SUCCESS, payload)

    @mockable(return_value=(Status.EXECUTION_SUCCESS, []), delay=1)
    @service_check(
        "plan_patrol_srv",
        (Status.EXECUTION_ERROR, []),
        timeout=SUBTASK_MANAGER.SERVICE_TIMEOUT.value,
    )
    def plan_patrol(self, areas: list = [], mode: str = "full", max_viewpoints: int = 0):
        """Ordered patrol route over the tagged furniture poses of the active map.

        Nav plans, this manager drives: for each entry navigate to `pose`, ask
        manipulation for `arm_pose`, then wait `dwell_s` so vision can confirm what
        is on that surface.

        `mode`: "full" (every surface), "quick" (one per room), "revisit" (stalest
        first). Returns (Status, [{"pose", "area", "sublocation", "arm_pose",
        "dwell_s"}]) in visit order.
        """
        request = PlanPatrol.Request()
        request.areas = list(areas)
        request.mode = mode
        request.max_viewpoints = int(max_viewpoints)

        future = self.plan_patrol_srv.call_async(request)
        rclpy.spin_until_future_complete(
            self.node, future, timeout_sec=SUBTASK_MANAGER.SERVICE_TIMEOUT.value
        )
        result = future.result()
        if result is None:
            CLog.nav(self.node, "ERROR", "plan_patrol: no response")
            return (Status.EXECUTION_ERROR, [])
        if not result.success:
            CLog.nav(self.node, "WARN", f"plan_patrol: {result.error}")
            return (Status.EXECUTION_ERROR, [])

        route = [
            {
                "pose": pose,
                "area": area,
                "sublocation": sublocation,
                "arm_pose": arm_pose,
                "dwell_s": float(dwell),
            }
            for pose, area, sublocation, arm_pose, dwell in zip(
                result.viewpoints,
                result.areas_out,
                result.sublocations,
                result.arm_poses,
                result.dwell_s,
            )
        ]
        CLog.nav(
            self.node,
            "SUCCESS",
            f"Patrol '{mode or 'full'}': {len(route)} viewpoints, "
            f"{result.total_distance:.1f} m",
        )
        return (Status.EXECUTION_SUCCESS, route)

    @mockable(return_value=(Status.EXECUTION_SUCCESS, ""), delay=3)
    @service_check(
        "door_checking_srv",
        (Status.EXECUTION_ERROR, "Service not started"),
        timeout=SUBTASK_MANAGER.SERVICE_TIMEOUT.value,
    )
    def check_door(self):
        """Check if the door is open or closed"""

        request = CheckDoor.Request()
        future = self.door_checking_srv.call_async(request)
        rclpy.spin_until_future_complete(self.node, future)
        result = future.result()
        if result is not None:
            if result.status:
                CLog.nav(self.node, "SUCCESS", "Door open")
                return (Status.EXECUTION_SUCCESS, "")
            else:
                CLog.nav(self.node, "ERROR", "Error getting state with door")
                return (Status.EXECUTION_ERROR, "Error getting door state")
        else:
            CLog.nav(self.node, "ERROR", "Error with request")
            return (Status.EXECUTION_ERROR, "Request error")

    @mockable(return_value=None)
    def prepare_nav(self):
        """Wake Nav2 up ahead of the next goal, without waiting for it."""
        if self.resume_nav_srv.service_is_ready():
            self.resume_nav_srv.call_async(Empty.Request())

    @mockable(return_value=(Status.EXECUTION_SUCCESS, ""), delay=5)
    @service_check(
        "move_to_location_srv",
        (Status.EXECUTION_ERROR, "Service not started"),
        timeout=SUBTASK_MANAGER.SERVICE_TIMEOUT.value,
    )
    def move_to_location(self, location, sublocation):
        """Move to areas json location"""
        if sublocation == "":
            sublocation = "safe_place"
        CLog.nav(self.node, "MOVE", f"Requesting navigation to {location} - {sublocation}")
        request = MoveLocation.Request()
        request.location = location
        request.sublocation = sublocation
        future = self.move_to_location_srv.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=NAV_GOAL_TIMEOUT)
        result = future.result()
        if result is not None:
            if result.success:
                CLog.nav(self.node, "SUCCESS", f"Goal {location} reached")
                return (Status.EXECUTION_SUCCESS, "")
            else:
                CLog.nav(self.node, "ERROR", f"Goal failed: {result.error}")
                return (Status.EXECUTION_ERROR, result.error)
        else:
            CLog.nav(self.node, "ERROR", "Service request failed (None result)")
            return (Status.EXECUTION_ERROR, "Error with request")

    @mockable(return_value=(Status.EXECUTION_SUCCESS, ""), delay=1)
    @service_check(
        "follow_person_srv",
        (Status.EXECUTION_ERROR, "Service not started"),
        timeout=SUBTASK_MANAGER.SERVICE_TIMEOUT.value,
    )
    def follow_person(self, follow: bool = True):
        """Activate/deactivate person-following navigation.

        When True: nav_central sends NavigateToPose with the follow BT using
        the latest /goal_update pose, and person_goal_smoother switches Nav2
        to follow-mode params.
        When False: the active goal is cancelled and nav params are restored.
        """
        CLog.nav(self.node, "MOVE", f"Follow person: {follow}")
        self.docked = False  # following moves the base without an undock
        request = SetBool.Request()
        request.data = follow
        future = self.follow_person_srv.call_async(request)
        rclpy.spin_until_future_complete(self.node, future)
        result = future.result()
        if result is not None and result.success:
            CLog.nav(self.node, "SUCCESS", f"Follow person: {result.message}")
            return (Status.EXECUTION_SUCCESS, result.message)
        CLog.nav(self.node, "ERROR", "Follow person service failed")
        return (Status.EXECUTION_ERROR, "Follow person failed")

    def _docked_cb(self, msg: Bool):
        # Only dock_table sets it: a late "docked" must not undo a motion that came after.
        if not msg.data:
            self.docked = False

    def _follow_status_cb(self, msg: String):
        self._follow_status = msg.data
        if msg.data in (FOLLOW_STATUS_FOLLOWING, FOLLOW_STATUS_IDLE):
            self._follow_not_following_since = None
        elif self._follow_not_following_since is None:
            self._follow_not_following_since = time.time()

    @mockable(return_value=FOLLOW_STATUS_FOLLOWING)
    def follow_status(self) -> str:
        """Latest follow-person state from navigation (no service call; the
        caller must be spinning the node, e.g. between hri.interpret_keyword
        windows): "idle", "following", "lost" (driving to the last-known
        position), "searching" (sweeping for the person there) or "gave_up"
        (search timed out, base halted). The task manager re-locks the tracker
        on "gave_up" or a long "lost"/"searching" (see follow_lost_for)."""
        return self._follow_status

    @mockable(return_value=0.0)
    def follow_lost_for(self) -> float:
        """Seconds the follow has been continuously out of "following" (0 while
        following or idle)."""
        if self._follow_not_following_since is None:
            return 0.0
        return time.time() - self._follow_not_following_since

    @mockable(return_value=(Status.EXECUTION_SUCCESS, {"distance": 5.0}), delay=1)
    @service_check(
        "nav_query_srv",
        (Status.EXECUTION_ERROR, "Service not started"),
        timeout=SUBTASK_MANAGER.SERVICE_TIMEOUT.value,
    )
    def get_path_info(self, location_b, sublocation_b, location_a="", sublocation_a=""):
        """Query the real path distance (m) to a map area without moving the
        robot. Empty location_a starts from the robot's current pose.
        Returns (Status, {"distance": float})."""
        if sublocation_b == "":
            sublocation_b = "safe_place"
        if location_a != "" and sublocation_a == "":
            sublocation_a = "safe_place"
        origin = f"{location_a} - {sublocation_a}" if location_a else "current pose"
        CLog.nav(
            self.node,
            "INFO",
            f"Querying path from {origin} to {location_b} - {sublocation_b}",
        )
        request = NavQuery.Request()
        request.location_a = location_a
        request.sublocation_a = sublocation_a
        request.location_b = location_b
        request.sublocation_b = sublocation_b
        future = self.nav_query_srv.call_async(request)
        rclpy.spin_until_future_complete(
            self.node, future, timeout_sec=SUBTASK_MANAGER.NAV_QUERY_TIMEOUT.value
        )
        result = future.result()
        if result is None:
            CLog.nav(self.node, "ERROR", "Path query failed (None result)")
            return (Status.EXECUTION_ERROR, "Error with request")
        if not result.success:
            CLog.nav(self.node, "ERROR", f"Path query failed: {result.error}")
            return (Status.EXECUTION_ERROR, result.error)
        CLog.nav(
            self.node,
            "SUCCESS",
            f"Path to {location_b}: {result.distance_meters:.2f} m",
        )
        return (Status.EXECUTION_SUCCESS, {"distance": result.distance_meters})

    def dock_table(
        self, offset=0.0, surface_type: str = "", target=None, check_reach: bool = False
    ):
        """Dock at the surface in front, facing `target` (PointStamped) when given.
        Diagnostics land in `last_dock_result`; `offset` is only for old callers."""
        self.last_dock_result = {}
        self.docked = False
        status, error = self._dock_table(offset, surface_type, target, check_reach)
        self.docked = status == Status.EXECUTION_SUCCESS
        return status, error

    @mockable(return_value=(Status.EXECUTION_SUCCESS, ""), delay=3)
    @service_check(
        "dock_table_srv",
        (Status.EXECUTION_ERROR, "Service not started"),
        timeout=SUBTASK_MANAGER.SERVICE_TIMEOUT.value,
    )
    def _dock_table(self, offset, surface_type, target, check_reach):
        CLog.nav(
            self.node,
            "MOVE",
            f"Requesting table docking (surface={surface_type or 'legacy'}, offset={offset})",
        )
        request = DockTable.Request()
        request.surface_type = surface_type
        request.offset = float(offset)
        if target is not None:
            request.target = target
        request.check_reach = bool(check_reach and target is not None)
        future = self.dock_table_srv.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=DOCK_TIMEOUT)
        return self._dock_status(future.result())

    def go_to_and_dock(
        self, location, sublocation, surface_type="", target=None, check_reach: bool = False
    ):
        """Move to an areas json location and dock there, without stopping in between when
        the way in is free. An error means it was not reached; see `docked` for the dock."""
        self.last_dock_result = {}
        self.docked = False
        status, error, self.docked = self._go_to_and_dock(
            location, sublocation, surface_type, target, check_reach
        )
        return status, error

    @mockable(return_value=(Status.EXECUTION_SUCCESS, "", True), delay=5)
    @service_check(
        "go_to_and_dock_srv",
        (Status.EXECUTION_ERROR, "Service not started", False),
        timeout=SUBTASK_MANAGER.SERVICE_TIMEOUT.value,
    )
    def _go_to_and_dock(self, location, sublocation, surface_type, target, check_reach):
        CLog.nav(self.node, "MOVE", f"Requesting {location} - {sublocation} and dock")
        request = GoToAndDock.Request()
        request.location = location
        request.sublocation = sublocation or "safe_place"
        request.surface_type = surface_type
        if target is not None:
            request.target = target
        request.check_reach = bool(check_reach and target is not None)
        future = self.go_to_and_dock_srv.call_async(request)
        rclpy.spin_until_future_complete(
            self.node, future, timeout_sec=NAV_GOAL_TIMEOUT + DOCK_TIMEOUT
        )
        result = future.result()
        if result is None or not result.reached:
            error = result.error if result is not None else "Error with request"
            CLog.nav(self.node, "ERROR", f"Goal failed: {error}")
            return (Status.EXECUTION_ERROR, error, False)
        docked = self._dock_status(result)[0] == Status.EXECUTION_SUCCESS
        return (Status.EXECUTION_SUCCESS, "", docked)

    def _dock_status(self, result):
        """Log a dock result and keep its diagnostics in `last_dock_result`."""
        if result is not None:
            self.last_dock_result = {
                "lateral_error": result.lateral_error,
                "reach": result.reach,
                "target_blocked": result.target_blocked,
                "blocker": result.blocker if result.target_blocked else None,
                "blocker_side": result.blocker_side,
            }
            if result.target_blocked:
                CLog.nav(
                    self.node,
                    "DOCK",
                    "Spot in front of the target blocked "
                    + (
                        "on both sides"
                        if result.blocker_side == "both"
                        else f"on the {result.blocker_side}"
                    ),
                    level="warn",
                )
            if result.success:
                CLog.nav(self.node, "SUCCESS", "Docked to table")
                return (Status.EXECUTION_SUCCESS, "")
            else:
                CLog.nav(self.node, "ERROR", f"Docking failed: {result.error}")
                return (Status.EXECUTION_ERROR, result.error)
        else:
            CLog.nav(self.node, "ERROR", "Service request failed (None result)")
            return (Status.EXECUTION_ERROR, "Error with request")

    # ── New pose-based nav functions (omni: via nav_central GoToPose / GetRobotPose) ──
    # Additive — these do NOT replace the area-based functions above.

    @staticmethod
    def _yaw_to_quaternion(yaw):
        q = Quaternion()
        q.z = math.sin(yaw / 2.0)
        q.w = math.cos(yaw / 2.0)
        return q

    @staticmethod
    def _yaw_from_quaternion(q):
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    @mockable(return_value=lambda self: (Status.EXECUTION_SUCCESS, _mock_pose()), delay=1)
    @service_check(
        "get_robot_pose_srv",
        (Status.EXECUTION_ERROR, None),
        timeout=SUBTASK_MANAGER.SERVICE_TIMEOUT.value,
    )
    def get_current_pose(self):
        """Current robot pose (map frame) via nav_central GetRobotPose (TF map->base_link).
        Captures the origin pose on first success (used by return_to_origin)."""
        future = self.get_robot_pose_srv.call_async(GetRobotPose.Request())
        rclpy.spin_until_future_complete(
            self.node, future, timeout_sec=SUBTASK_MANAGER.SERVICE_TIMEOUT.value
        )
        result = future.result()
        if result is None or not result.success:
            CLog.nav(self.node, "ERROR", "get_current_pose failed")
            return (Status.EXECUTION_ERROR, None)
        if self._origin_pose is None:
            self._origin_pose = result.pose
            CLog.nav(self.node, "INFO", "Captured origin pose")
        return (Status.EXECUTION_SUCCESS, result.pose)

    @mockable(return_value=(Status.EXECUTION_SUCCESS, ""), delay=3)
    @service_check(
        "go_to_pose_srv",
        (Status.EXECUTION_ERROR, "Service not started"),
        timeout=SUBTASK_MANAGER.SERVICE_TIMEOUT.value,
    )
    def move_to_pose(self, pose, behavior_tree=""):
        """Navigate to an arbitrary map-frame PoseStamped via nav_central GoToPose."""
        CLog.nav(self.node, "MOVE", "Requesting navigation to pose")
        request = GoToPose.Request()
        request.target_pose = pose
        request.behavior_tree = behavior_tree
        future = self.go_to_pose_srv.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=NAV_GOAL_TIMEOUT)
        result = future.result()
        if result is not None and result.success:
            CLog.nav(self.node, "SUCCESS", "Pose reached")
            return (Status.EXECUTION_SUCCESS, "")
        err = result.error if result is not None else "Error with request"
        CLog.nav(self.node, "ERROR", f"Pose goal failed: {err}")
        return (Status.EXECUTION_ERROR, err)

    def _resolve_map_xy(self, point):
        """Return map-frame (x, y) from a PointStamped (transformed to map via TF),
        a geometry_msgs/Point, or an (x, y) sequence. Returns None if a stamped point
        in another frame can't be transformed to map."""
        if isinstance(point, PointStamped):
            ps = point
            frame = ps.header.frame_id
            if frame and frame != "map":
                try:
                    tf = self.tf_buffer.lookup_transform(
                        "map",
                        frame,
                        rclpy.time.Time(),
                        timeout=rclpy.duration.Duration(seconds=1.0),
                    )
                    ps = do_transform_point(ps, tf)
                except Exception as e:
                    CLog.nav(self.node, "ERROR", f"_resolve_map_xy: TF {frame}->map failed: {e}")
                    return None
            return float(ps.point.x), float(ps.point.y)
        if isinstance(point, Point):
            return float(point.x), float(point.y)
        return float(point[0]), float(point[1])

    @mockable(return_value=(Status.EXECUTION_SUCCESS, ""), delay=2)
    @service_check(
        "approach_point_srv",
        (Status.EXECUTION_ERROR, "Service not started"),
        timeout=SUBTASK_MANAGER.SERVICE_TIMEOUT.value,
    )
    def approach_point(
        self,
        point,
        standoff: float = 0.65,
        align: str = "",
        final_distance: float = 0.0,
        allow_crossing: bool = False,
    ):
        """Approach a person or free-standing object seen by vision (e.g. GPSR
        "go to the person", approaching a bag on the floor).

        `point` may be a PointStamped in ANY TF frame (base_link, a camera
        frame...) or a map-frame Point / (x, y) pair. nav_central projects it
        onto the map, picks the nearest COSTMAP-FREE pose `standoff` meters
        from the target (robot side first, facing it) and navigates there; if
        the robot is already within `standoff`, it just turns to face the
        target.

        The error is BLOCKED_BY_PEOPLE if a group is in the only way: the robot
        waits before it, and goes through only with `allow_crossing`."""
        request = ApproachPoint.Request()
        if isinstance(point, PointStamped):
            request.target = point
        else:
            xy = self._resolve_map_xy(point)
            if xy is None:
                return (Status.EXECUTION_ERROR, "invalid point")
            request.target.header.frame_id = "map"
            request.target.point.x, request.target.point.y = xy
        request.standoff = float(standoff)
        request.align = str(align)
        request.final_distance = float(final_distance)
        request.allow_crossing = allow_crossing
        CLog.nav(self.node, "MOVE", "Requesting approach to point")
        future = self.approach_point_srv.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=NAV_GOAL_TIMEOUT)
        result = future.result()
        if result is not None and result.success:
            CLog.nav(self.node, "SUCCESS", "Approach point reached")
            return (Status.EXECUTION_SUCCESS, "")
        err = result.error if result is not None else "Error with request"
        CLog.nav(self.node, "ERROR", f"approach_point failed: {err}")
        if result is not None and result.blocked_by:
            err = result.blocked_by
        return (Status.EXECUTION_ERROR, err)

    @mockable(return_value=(Status.EXECUTION_SUCCESS, ""), delay=3)
    def return_to_origin(self, inverse_orientation=False, yaw_offset_deg=None):
        """Navigate back to the pose captured at task start (first get_current_pose).

        yaw_offset_deg: final heading relative to the START orientation, in
        degrees CCW — 0 = face as started, 90 = left, -90 = right, 180 = turn
        around. When given it overrides inverse_orientation (kept for backward
        compatibility, equivalent to 180).
        """
        if self._origin_pose is None:
            CLog.nav(self.node, "ERROR", "return_to_origin: no origin captured yet")
            return (Status.EXECUTION_ERROR, "No origin pose captured")
        goal = copy.deepcopy(self._origin_pose)
        goal.header.frame_id = goal.header.frame_id or "map"
        if yaw_offset_deg is None and inverse_orientation:
            yaw_offset_deg = 180.0
        if yaw_offset_deg:
            yaw = self._yaw_from_quaternion(goal.pose.orientation) + math.radians(yaw_offset_deg)
            goal.pose.orientation = self._yaw_to_quaternion(yaw)
        return self.move_to_pose(goal)

    @mockable(return_value=(Status.EXECUTION_SUCCESS, ""), delay=3)
    def explore_zone(self, step):
        """Move forward `step` meters along the current heading (incremental search)."""
        status, cur = self.get_current_pose()
        if status != Status.EXECUTION_SUCCESS or cur is None:
            return (Status.EXECUTION_ERROR, "No current pose")
        yaw = self._yaw_from_quaternion(cur.pose.orientation)
        goal = PoseStamped()
        goal.header.frame_id = "map"
        goal.pose.position.x = cur.pose.position.x + step * math.cos(yaw)
        goal.pose.position.y = cur.pose.position.y + step * math.sin(yaw)
        goal.pose.orientation = cur.pose.orientation
        return self.move_to_pose(goal)

    # ── Point/bearing helpers (managers must not touch tf2/atan2 directly) ──

    @mockable(_mock_callback=lambda self, point_stamped: point_stamped)
    def to_map_point(self, point_stamped):
        """Transform a PointStamped to the map frame using the CURRENT TF.
        Must be called while the robot is still at the pose where the point
        was detected (detections are stamped with time 0 = latest). Returns
        None if the point is empty or the transform fails."""
        if point_stamped is None or point_stamped.header.frame_id == "":
            return None
        if point_stamped.header.frame_id == "map":
            return point_stamped
        try:
            tf = self.tf_buffer.lookup_transform(
                "map",
                point_stamped.header.frame_id,
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=1.0),
            )
            return do_transform_point(point_stamped, tf)
        except Exception as e:
            CLog.nav(
                self.node,
                "ERROR",
                f"to_map_point: TF {point_stamped.header.frame_id}->map failed: {e}",
            )
            return None

    @mockable(return_value=0.0)
    def bearing_to(self, point_stamped, frame: str = "base_link"):
        """Bearing (degrees) from `frame` to a PointStamped in any TF frame.
        +deg = target to the right, matching the arm's pan_to convention.
        Returns None if the transform fails."""
        if point_stamped is None:
            return None
        try:
            tf = self.tf_buffer.lookup_transform(
                frame, point_stamped.header.frame_id, rclpy.time.Time()
            )
            local_point = do_transform_point(point_stamped, tf)
        except Exception as e:
            CLog.nav(self.node, "ERROR", f"bearing_to: TF to {frame} failed: {e}")
            return None
        return -math.degrees(math.atan2(local_point.point.y, local_point.point.x))

    def rotate_in_place(self, degrees: float):
        """Rotate the omni base in place by `degrees` (map-frame yaw change)."""
        status, cur = self.get_current_pose()
        if status != Status.EXECUTION_SUCCESS or cur is None:
            return Status.EXECUTION_ERROR
        yaw = self._yaw_from_quaternion(cur.pose.orientation)
        cur.pose.orientation = self._yaw_to_quaternion(yaw + math.radians(degrees))
        status, _ = self.move_to_pose(cur)
        return status

    def face_point(self, point):
        """Rotate the base in place to face a map-frame point (or PointStamped
        in any TF frame). Used when a target's bearing is beyond the arm's pan
        range and a plain rotation (not a full approach) is enough."""
        xy = self._resolve_map_xy(point)
        if xy is None:
            return Status.EXECUTION_ERROR
        status, cur = self.get_current_pose()
        if status != Status.EXECUTION_SUCCESS or cur is None:
            return Status.EXECUTION_ERROR
        px, py = xy
        yaw = math.atan2(py - cur.pose.position.y, px - cur.pose.position.x)
        cur.pose.orientation = self._yaw_to_quaternion(yaw)
        status, _ = self.move_to_pose(cur)
        return status

    def is_ahead_of(self, pose, point) -> bool:
        """True if map-frame `point` (PointStamped/Point/(x, y)) lies in the
        forward half-plane of `pose`'s facing direction. Used to filter
        detections to a sector in front of a reference pose."""
        xy = self._resolve_map_xy(point)
        if xy is None:
            return True
        yaw = self._yaw_from_quaternion(pose.pose.orientation)
        dx = xy[0] - pose.pose.position.x
        dy = xy[1] - pose.pose.position.y
        return dx * math.cos(yaw) + dy * math.sin(yaw) >= 0.0


if __name__ == "__main__":
    rclpy.init()
    node = Node("Navigation_Task_Manager")
    navigationTaskManager = NavigationTasks(node)
    try:
        rclpy.spin(node)
    except Exception as e:
        print(f"Error: {e}")
