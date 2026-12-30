# Navigation

Mapping, localization, path planning, semantic areas, table docking and person following for
FRIDA's omnidirectional base. Runs on `ROS 2` (Jazzy) with Nav2 and `slam_toolbox`.

## Tree structure

```bash
navigation/packages/
├── nav_main/                       # Core navigation
│   ├── bt/                         # Behavior trees (navigate, follow point)
│   ├── config/
│   │   ├── omni_config/            # Nav2 and slam_toolbox params of the omnibase
│   │   └── semantic_nav.yaml       # Patrol params
│   ├── launch/
│   │   ├── omni_setup/             # Base, lidars, SLAM, localization, Nav2
│   │   └── task_launch/            # Top-level launches
│   ├── nav_main/                   # Planning code without ROS, unit tested
│   ├── scripts/                    # ROS nodes
│   │   ├── nav_central.py          # Entry point for the other areas
│   │   ├── table_docker.py         # Table / shelf docking
│   │   ├── semantic_nav_node.py    # Patrol routes
│   │   ├── person_goal_smoother.py # Person following
│   │   └── node_monitor.py         # CPU / memory / GPU per node
│   └── test/
├── map_context/                    # Maps, tagged areas, nav_ui and the tagger
├── omnidriver/                     # ODrive base driver and web dashboard
├── sllidar_ros2/                   # Submodule: lidar driver
├── ira_laser_tools/                # Submodule: merges the lidars into /scan
└── PlayStation-JoyInterface-ROS2/  # Submodule: teleop
```

Interfaces are in `frida_interfaces/navigation/`, names and timeouts in
[`navigation_constants.py`](../frida_constants/frida_constants/navigation_constants.py), and the
container in `docker/navigation/`.

## Concepts

**`nav_central` is the only node other areas talk to.** It starts SLAM and Nav2, serves the
[navigation services](#navigation-services) and:

- Pauses Nav2 when a required topic or TF drops, and resumes it when they come back.
- Pauses it between goals to save CPU.
- Undocks before every new goal.

**Places are names, not coordinates.** Tasks ask for an area and a sublocation (`kitchen`, `sink`)
from `map_context/maps/areas/areas_<map>.json`.

## Setup with Docker

```bash
git submodule update --init --recursive navigation/packages/
./run.sh navigation           # shell in the container
./run.sh navigation --build   # build nav_main first
```

The repo is mounted at `/workspace/src`. To build inside the container:

```bash
colcon build --symlink-install --packages-up-to nav_main \
  --packages-ignore frida_interfaces frida_constants --cmake-args -Wno-dev
source install/setup.bash
```

### Selecting the map

The active map is `MAP_NAME`. The launch files derive the areas file, the posegraph and the
keepout mask from it.

```bash
./run.sh --update-map lab_23.db   # saves MAP_NAME in your .bashrc/.zshrc
source ~/.bashrc                  # or ~/.zshrc
```

For a single session, pass `map_name:=lab_23.db` to the launch.

## Running navigation

| `./run.sh navigation` | Launch file | Use |
| --- | --- | --- |
| `--mapping` | `mapping.launch.py` | Build a new map |
| `--gpsr`, `--ppc`, `--dlc`, `--hric`, `--safety`, `--finals` | `general_navigation.launch.py` | Localization + Nav2 on a saved map |
| `--restaurant` | `restaurant.launch.py` | Map an unknown place while serving |
| `--tagger` | *(runs `map_area_tagger.py`)* | Tag areas on a map |
| `--move` | `omni_basics.launch.py` | Base and lidars only |

Inside the container: `ros2 launch nav_main <launch file>`.

`nav_ui` opens with these launches (not with `--tagger` or `--move`). Use it to set the **initial
pose**, which `nav_central` waits for on a saved map, send goals, dock, and change or save maps.

### Building a map

1. Run `./run.sh navigation --mapping`.
2. Drive the robot around the whole arena.
3. Press **Save Map** in `nav_ui`. It writes the `.posegraph`, `.data`, `.yaml` and `.pgm` to
   `navigation/packages/map_context/maps/`.

### Tagging areas

With `./run.sh navigation --tagger`, load the map image, click and drag to place each location
(position and heading of the **robot**) and draw the polygon of each area. It exports
`map_context/maps/areas/areas_<map>.json`. The tagger can also paint obstacles on the map.

### Docking to a table / shelf

Nav2 brings the robot near the surface, and `table_docker.py` then leaves it square to it and close
enough for the arm. It detects the front face once with the lidar and point cloud (a line, or a circle
for round tables), locks it in `odom` and drives the base against it, with the lidar as safety stop.

```bash
# Detect the face without moving (shown in RViz)
ros2 service call /navigation/preview_dock std_srvs/srv/Trigger {}

# Dock. A larger offset stops further from the surface, 0.0 uses the default
ros2 service call /navigation/dock_table frida_interfaces/srv/DockTable "{offset: 0.0}"

# Back off
ros2 service call /navigation/undock_from_surface std_srvs/srv/Trigger {}
```

`nav_ui` can also dock, with the same offset.

## Navigation services

| Service | Type | Purpose |
| --- | --- | --- |
| `/navigation/go_to_map_area` | `MoveLocation` | Go to a named area/sublocation from `areas.json` |
| `/navigation/go_to_pose` | `GoToPose` | Go to a map-frame pose |
| `/navigation/approach_point` | `ApproachPoint` | Approach a point at a standoff distance |
| `/navigation/get_robot_pose` | `GetRobotPose` | Current pose from TF (map → base_link) |
| `/navigation/query_path` | `NavQuery` | Path distance between two areas (no motion) |
| `/navigation/dock_table` | `DockTable` | Dock to the surface in front (with offset) |
| `/navigation/is_door_open` | `CheckDoor` | Door open/closed via lidar |
| `/navigation/areas_json` | `MapAreas` | Return `areas.json` as a string |
| `/navigation/follow_person` | `SetBool` | Start/stop person following |
| `/navigation/resume_nav` | `Empty` | Resume paused Nav2 |
| `/navigation/get_area_for_point` | `GetAreaForPoint` | Which room and furniture a map point belongs to |
| `/navigation/plan_patrol` | `PlanPatrol` | Ordered route over the tagged furniture poses (no motion) |

### Example service calls

```bash
# Go to a named area
ros2 service call /navigation/go_to_map_area frida_interfaces/srv/MoveLocation \
  "{location: 'kitchen', sublocation: 'sink'}"

# Ask how far the kitchen sink is from the current pose (no motion)
ros2 service call /navigation/query_path frida_interfaces/srv/NavQuery \
  "{location_a: '', sublocation_a: '', location_b: 'kitchen', sublocation_b: 'sink'}"

# Start / stop following a person
ros2 service call /navigation/follow_person std_srvs/srv/SetBool "{data: true}"
ros2 service call /navigation/follow_person std_srvs/srv/SetBool "{data: false}"

# Which room / furniture is this point in? (the point may be in any TF frame)
ros2 service call /navigation/get_area_for_point frida_interfaces/srv/GetAreaForPoint \
  "{point: {header: {frame_id: map}, point: {x: -0.4, y: -12.8, z: 0.75}}}"

# Patrol route over every tagged piece of furniture (plans only, never drives)
ros2 service call /navigation/plan_patrol frida_interfaces/srv/PlanPatrol "{mode: full}"
```

## Following a person

`/navigation/follow_person` starts and stops it. `person_goal_smoother.py` turns the person tracked
by vision into Nav2 goals.

- `/navigation/follow_status` goes `following` → `lost` (drives to the last known position) →
  `searching` (turns in place) → `gave_up`.
- Start tracking, then navigation, then the arm. Stop in the opposite order.

## Patrol routes

The object detector only reaches 2 m, so the robot has to stop in front of each piece of furniture.
`/navigation/plan_patrol` returns the tagged furniture poses in the shortest order, with an arm pose
and a waiting time for each. It only plans: the task manager drives.

| Mode | Route |
| --- | --- |
| `full` | Every surface |
| `quick` | One per room |
| `revisit` | The ones not seen for longest first |

A surface counts as scanned only when the robot stops in front of it. The route is on
`/navigation/patrol/markers` and the age of each scan on `/navigation/patrol/staleness`.

## Testing

Unit tests, without ROS:

```bash
python3 -m pytest navigation/packages/nav_main/test
```

On the robot, `test_navigation_manager.py` checks the motors, voltage, `/scan`, TF and services, and
then runs the `NavigationTasks` functions. **It moves the robot.**

```bash
ros2 run task_manager test_navigation_manager.py
```

| Parameter | Default | |
| --- | --- | --- |
| `basics` | `true` | Run the base/lidar/TF/service checks |
| `sim` | `false` | Gazebo: skip the motor, voltage and wheel checks |
| `wheels` | `false` | Spin the base to test each wheel. Needs a clear floor and only `omni_basics.launch.py` |
| `dock` | `false` | Include `dock_table` |
| `mocked` | `false` | Use the subtask manager mocks |

To run navigation without the robot, see [`frida_gz_sim`](../simulation/frida_gz_sim/README.md).

## Where to change what

| I want to… | Touch |
| --- | --- |
| Tune speed or obstacle avoidance | `config/omni_config/nav2_omni*.yaml` |
| Tune SLAM / localization | `config/omni_config/mapper_params_*.yaml` |
| Change how it docks | `scripts/table_docker.py` |
| Add or move a place | The tagger |
| Add a service for the task manager | `frida_interfaces/navigation/`, `navigation_constants.py`, `nav_central.py` and `nav_tasks.py` |
