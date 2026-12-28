from enum import Enum

# Navigation Central
# -----------------------------------------------------------------
###Check door service
CHECK_DOOR_SERVICE = "/navigation/is_door_open"


class DOOR_CHECK(Enum):
    TIMEOUT_SENSOR = 5.0
    TIMEOUT_TO_OPEN = 60.0  # Increase in case of required
    # Beam index window into LaserScan.ranges[] that points at the door.
    # Calibrated for the ~501-beam lidar (angle_increment ~0.01257 rad,
    # idx 250 = 0 deg / straight ahead). Robot faces the door head-on:
    # closed panel fills idx ~203-264 (~0.48 m); window inset to avoid frame edges.
    LIDAR_RANGE_MIN = 210
    LIDAR_RANGE_MAX = 255
    CHECKING_RATE = 0.5
    # Distance threshold (m): avg window reading above this -> door open.
    # Closed door reads ~0.48 m; open reads 2-5 m+ / inf. 2.0 sits safely between.
    DOOR_DISTANCE = 2.0


###Map areas service
AREAS_SERVICE = "/navigation/areas_json"

### Point -> area/sublocation lookup (nav_central owns the polygons; vision and
### task_manager query this instead of duplicating point-in-polygon)
GET_AREA_FOR_POINT_SERVICE = "/navigation/get_area_for_point"
SUBLOCATION_MAX_DISTANCE = 1.5  # m, default radius for nearest-sublocation ranking

### Semantic navigation node (patrol routes over the tagged sublocation poses)
PLAN_PATROL_SERVICE = "/navigation/plan_patrol"
PATROL_STALENESS_TOPIC = (
    "/navigation/patrol/staleness"  # std_msgs/String, JSON, latched
)
PATROL_MARKERS_TOPIC = "/navigation/patrol/markers"  # visualization_msgs/MarkerArray
PATROL_SCAN_RADIUS = 1.0  # m from a viewpoint that counts as "scanned"
PATROL_SCAN_YAW_TOLERANCE = 35.0  # deg of heading error still counted as scanned

### Move to location service
MOVE_LOCATION_SERVICE = "/navigation/go_to_map_area"

### Dock to table/shelf service (nav_central -> table_docker): surface type + optional target
DOCK_TABLE_SERVICE = "/navigation/dock_table"
GO_TO_AND_DOCK_SERVICE = "/navigation/go_to_and_dock"
GOAL_NAV_ACTION_SERVER = "/navigate_to_pose"

### Point-based navigation services
GO_TO_POSE_SERVICE = "/navigation/go_to_pose"
GET_ROBOT_POSE_SERVICE = "/navigation/get_robot_pose"
APPROACH_POINT_SERVICE = "/navigation/approach_point"
GLOBAL_COSTMAP_TOPIC = "/global_costmap/costmap"

### Initial pose topic
INITIAL_POSE_TOPIC = "/initialpose"

### Manual resume service (nav_central exposes this so the UI can unpause nav2+rtabmap)
RESUME_NAV_SERVICE = "/navigation/resume_nav"

### Time per phase of each goal and dock (std_msgs/String, JSON; see phase_timer.py)
PHASE_TIMES_TOPIC = "/navigation/phase_times"

### Seconds without goals before nav_central pauses Nav2 (0: right after each goal)
NAV2_IDLE_PAUSE = 20.0

### Path query service (distance between two map areas without moving)
NAV_QUERY_SERVICE = "/navigation/query_path"
COMPUTE_PATH_ACTION_SERVER = "/compute_path_to_pose"
TIMEOUT_NAV_QUERY = 10.0  # seconds to wait for ComputePathToPose result

### Table/shelf docking (perpendicular approach) — see table_docker.py
DOCK_SERVICE = "/navigation/dock_to_surface"  # std_srvs/Trigger: align + approach
UNDOCK_SERVICE = (
    "/navigation/undock_from_surface"  # std_srvs/Trigger: back off so nav2 can plan
)
DOCK_PREVIEW_SERVICE = (
    "/navigation/preview_dock"  # std_srvs/Trigger: detect + show markers, no motion
)
# table_docker's typed dock (frida_interfaces/DockTable); nav_central forwards to it.
DOCKER_DOCK_TABLE_SERVICE = "/table_docker/dock_table"
# std_srvs/Trigger: table_docker asks nav_central to resume nav2, only when it needs MPPI.
WAKE_NAV2_SERVICE = "/navigation/wake_nav2"
# std_srvs/Trigger: table_docker asks nav_central for the base while Nav2 is driving.
RELEASE_BASE_SERVICE = "/navigation/release_base"
# std_srvs/Trigger: nav_central tells table_docker to stop watching for the surface.
STOP_WATCH_SERVICE = "/table_docker/stop_watch"
RELEASE_BASE_TIMEOUT = 2.0  # s for Nav2 to let go of the base
# nav2 costmaps whose `footprint` parameter is the single source of the robot outline.
LOCAL_COSTMAP_PARAMS = "/local_costmap/local_costmap"
GLOBAL_COSTMAP_PARAMS = "/global_costmap/global_costmap"
DOCKED_TOPIC = "/navigation/docked"  # std_msgs/Bool (latched): currently docked?
RETREAT_DISTANCE = 0.2  # m the base backs off on undock (table_docker retreat_distance)
RETREAT_SPEED = 0.25  # m/s of that motion
# Hard cap (s, wall clock) per dock request; table_docker always answers within it.
DOCK_BUDGET = 30.0  # table_docker dock_timeout default
# Client waits = budget + caller overhead, so clients never give up before the docker.
DOCK_CLIENT_TIMEOUT = DOCK_BUDGET + 20.0  # nav_central -> table_docker
DOCK_TABLE_TIMEOUT = DOCK_BUDGET + 45.0  # task manager / UI -> nav_central
POINT_CLOUD_TOPIC = "/point_cloud"  # filtered ZED cloud also used by nav2

### General Constants
MONITOR_RATE = 1.0
NO_TF_LIMIT = 2
NO_TOPICS_LIMIT = 2
TIMEOUT_REQUIREMENTS = 0.8
TIMEOUT_RTABMAP = 30.0
TIMEOUT_RTAB_SERVICE = 5.0
TIMEOUT_NAV2_LIFECYCLE = 10.0
RTAB_PAUSE_SERVICE = "/rtabmap/pause"
RTAB_RESUME_SERVICE = "/rtabmap/resume"
RTAB_CHECK_TOPIC = "/rtabmap/republish_node_data"
RTAB_MAPS_PATH = "/workspace/src/navigation/rtabmapdbs/"
RTAB_CONTAINER_NODE = "/rtabmap_container/_container/load_node"
NAV2_LIFECYCLE_SERVICE = "/lifecycle_manager_navigation/manage_nodes"
# ------------------------------------------------------------------


# Navigation Subtask Manager
# ------------------------------------------------------------------
class SUBTASK_MANAGER(Enum):
    SERVICE_TIMEOUT = 2.0
    AREAS_RETRIEVE_TIMEOUT = 2.0
    # Path query may resume nav2 (up to TIMEOUT_NAV2_LIFECYCLE), plan
    # (up to TIMEOUT_NAV_QUERY) and re-pause, so give it ample room
    NAV_QUERY_TIMEOUT = 30.0


# Follow person node constants
# -------------------------------------------------------------------
GOAL_UPDATE_TOPIC = "/goal_update"
FOLLOW_MODE_SERVICE = "/navigation/set_follow_mode"
FOLLOW_PERSON_NAV_SERVICE = "/navigation/follow_person"
# Follow state from person_goal_smoother (latched String, FOLLOW_STATUS_*).
FOLLOW_STATUS_TOPIC = "/navigation/follow_status"
FOLLOW_STATUS_IDLE = "idle"  # follow mode off
FOLLOW_STATUS_FOLLOWING = "following"  # tracker data flowing, goal chasing the person
FOLLOW_STATUS_LOST = "lost"  # tracker silent: driving to the last-known position
FOLLOW_STATUS_SEARCHING = (
    "searching"  # at the last-known position, sweeping yaw for the person
)
FOLLOW_STATUS_GAVE_UP = (
    "gave_up"  # search timed out: base halted, waiting for a re-lock
)

# Timeouts for the follow-person orchestration
FOLLOW_MODE_SERVICE_TIMEOUT = 3.0  # Wait for /navigation/set_follow_mode
FOLLOW_GOAL_UPDATE_TIMEOUT = (
    2.0  # Wait for first /goal_update before seeding initial goal
)
FOLLOW_ACTION_SERVER_TIMEOUT = 3.0  # Wait for NavigateToPose action server

# Lost-person recovery timings (smoother defaults; task managers wait for them).
FOLLOW_LOST_GOTO_TIMEOUT = 8.0  # s driving to the last-known position ("lost")
FOLLOW_SEARCH_TIMEOUT = 15.0  # s sweeping in place there ("searching") before "gave_up"
# Longest time navigation can stay out of "following" before reporting "gave_up".
FOLLOW_RECOVERY_MAX_S = FOLLOW_LOST_GOTO_TIMEOUT + FOLLOW_SEARCH_TIMEOUT

# General constants
GOAL_TOPIC = "/navigate_to_pose"
SCAN_TOPIC = "/scan"
CAMERA_RGB_TOPIC = "/zed/zed_node/rgb/image_rect_color"
CAMERA_INFO_TOPIC = "/zed/zed_node/rgb/camera_info"
CAMERA_DEPTH_TOPIC = "/zed/zed_node/depth/depth_registered"
MAP_TOPIC = "/map"

# People around the robot (social_costmap.py)
SOCIAL_GRID_TOPIC = "/navigation/social_grid"  # also in nav2_omni_social.yaml
NAV_PEOPLE_TOPIC = "/navigation/people"  # people remembered in the map, 2 Hz
SPEED_LIMIT_TOPIC = "/speed_limit"  # default of Nav2's controller_server
BLOCKED_BY_PEOPLE = "people"  # ApproachPoint.blocked_by
