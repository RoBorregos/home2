# Navigation

Navigation handles mapping (SLAM), localization, path planning and following,
semantic areas, table docking and person following for FRIDA. It runs on `ROS 2`
(Jazzy) and Nav2 inside a single centralized container.

> FRIDA currently uses an **omnidirectional (holonomic) base**, which is why it is
> the default across this area. The previous **differential-drive base** (EAI
> Dashgo) is kept for backward compatibility and can still be selected, but the
> omnibase is the supported setup.

## Tree structure

```bash
home2/
│
│frida_constants/                       # Shared constants for the project
├── frida_constants/
│   └── navigation_constants.py         # Topic/service/action names, timeouts, limits
│
│frida_interfaces/                      # Custom ROS interfaces
├── navigation/
│   ├── action/
│   │   └── Move.action
│   ├── msg/
│   │   ├── MonitorReport.msg
│   │   └── NodeStatus.msg
│   └── srv/                            # ApproachPoint, DockTable, GetAreaForPoint,
│                                       # GetRobotPose, GoToPose, MapAreas, MoveLocation,
│                                       # NavQuery, PlanPatrol
│
│navigation/
├── packages/                           # ROS 2 packages for the area
│   ├── nav_main/                       # Core navigation: SLAM + Nav2 orchestration
│   │   ├── bt/                         # Behavior Trees (navigate, follow point)
│   │   ├── config/                     # Nav2 + RTABMap + slam_toolbox params
│   │   │   ├── nav2_standard.yaml
│   │   │   ├── nav2_following.yaml
│   │   │   ├── nav2_restaurant.yaml
│   │   │   ├── omni_config/            # Holonomic (omnibase) Nav2 profiles
│   │   │   └── rtabmap/               # RTABMap RGBD SLAM configs
│   │   ├── launch/
│   │   │   ├── omni_setup/             # Omni base bringup (slam_toolbox)
│   │   │   └── task_launch/            # Top-level launches per task
│   │   │       ├── general_navigation.launch.py
│   │   │       ├── mapping.launch.py
│   │   │       ├── restaurant.launch.py
│   │   │       ├── hric.launch.py
│   │   │       └── gpsr_hric.launch.py
│   │   ├── nav_main/                   # Importable Python package
│   │   │   └── semantic/               # Semantic nav core (no ROS, unit-testable)
│   │   │       ├── areas.py            # Point -> room / furniture
│   │   │       ├── surfaces.py         # Furniture typing, arm pose and dwell
│   │   │       ├── route.py            # Patrol ordering (exact per room)
│   │   │       ├── viewpoints.py       # Costmap check and relocation
│   │   │       └── staleness.py        # When each surface was last scanned
│   │   └── scripts/                    # ROS nodes (Python)
│   │       ├── nav_central.py          # Central navigation orchestrator
│   │       ├── semantic_nav_node.py    # Patrol routes + scan bookkeeping
│   │       ├── table_docker.py         # Perpendicular table/shelf docking
│   │       ├── person_goal_smoother.py # Person-following goal bridge
│   │       ├── adaptive_goal_publisher.py
│   │       ├── node_monitor.py
│   │       └── launch_nav.py
│   │
│   ├── map_context/                    # Maps, areas and the UIs
│   │   ├── maps/                       # Saved maps (.pgm/.yaml, RTABMap .db, posegraph)
│   │   │   └── areas/                  # areas_<map>.json (tagged semantic areas)
│   │   ├── scripts/
│   │   │   ├── nav_ui.py               # Live nav monitor + control panel (Qt)
│   │   │   ├── map_area_tagger.py      # Area/location tagging UI (Qt)
│   │   │   └── simulate_position.py
│   │   ├── src/map_service.cpp         # C++ map/areas service
│   │   └── launch/simulate_map.launch.py
│   │
│   └── omnidriver/                     # Holonomic (ODrive) base driver + dashboard
│
├── README.md                           # This file
└── ...
│
docker/navigation/                      # Docker image, compose and entrypoint
├── Dockerfile.{cpu,cuda,l4t}
├── docker-compose.yaml
└── run.sh                              # Area entrypoint (called by root run.sh)
```

## Concepts

The SLAM backend is chosen with the `nav_type` launch argument. The robot always
runs on the omnibase:

| `nav_type` | SLAM backend | Base |
| --- | --- | --- |
| `2d` (default) | `slam_toolbox` (lidar) | Holonomic (`omnidriver`) |
The **`nav_central`** node is the brain of the area. It:

- Waits for required topics/TF, starts the SLAM backend and (optionally) Nav2.
- **Monitors** the system continuously — if topics/TF drop it pauses SLAM/Nav2
  and resumes them automatically when they come back, reloading RTABMap if it
  crashes.
- Exposes the navigation services other areas call (see the table below).
- Keeps Nav2 active between goals and pauses SLAM/Nav2 after `nav2_idle_pause`
  seconds without one (20 by default, 0 pauses after every goal). It clears the
  costmaps only after a pause, an undock or a failed goal.
- Logs how long each goal spent in every phase and publishes it on
  `/navigation/phase_times`.

## Setup with Docker

### Requirements

- Docker Engine + Docker Compose
- NVIDIA Container Toolkit (for CUDA / L4T images)
- The robot's USB devices connected (lidar, STM32) for real hardware

### Building and entering the container

From the repo root (`home2`), the general `./run.sh` script forwards to
`docker/navigation/run.sh`. It auto-detects the environment (cpu / cuda / l4t),
sets up USB devices and CycloneDDS, builds `nav_main` and opens a shell:

```bash
# From home2/
./run.sh navigation
```

Inside the container the workspace lives at `/workspace` and the repo is mounted
at `/workspace/src`. To build manually:

```bash
colcon build --symlink-install --packages-up-to nav_main \
  --packages-ignore frida_interfaces frida_constants --cmake-args -Wno-dev
source install/setup.bash
```

### Selecting the map

The active map is read from the `MAP_NAME` variable (e.g. `lab_23.db`). Instead
of exporting it by hand, set it once with the root `run.sh`:

```bash
./run.sh --update-map lab_23.db   # persists export MAP_NAME in your .bashrc/.zshrc
source ~/.bashrc                  # (or ~/.zshrc) so the current shell sees it
./run.sh navigation --gpsr
```

From `MAP_NAME`, the launch files derive the `areas_<map>.json`, the slam_toolbox
posegraph and any keepout mask. To override it for a single session without
touching your rc file, pass `map_name:=<file>` to the launch (see below).

## Running navigation

Once inside the container (or via the task flags of `run.sh`), the top-level
launches are:

```bash
# Build a new map (SLAM only, no localization)
ros2 launch nav_main mapping.launch.py

# Localization + Nav2 — used by every competition task (gpsr/ppc/dlc/hric/safety)
ros2 launch nav_main general_navigation.launch.py

# Restaurant — maps the unknown venue live while serving, with table docking
ros2 launch nav_main restaurant.launch.py
```

Common launch arguments:

```bash
# Override the map for this session only
ros2 launch nav_main general_navigation.launch.py map_name:=lab_23.db
```

The equivalent shortcuts from the root `run.sh` are:

```bash
./run.sh navigation --mapping     # ros2 launch nav_main mapping.launch.py
./run.sh navigation --gpsr        # general_navigation.launch.py
./run.sh navigation --restaurant  # restaurant.launch.py
./run.sh navigation --tagger      # ros2 run map_context map_area_tagger.py
./run.sh navigation --move        # omni_basics.launch.py (base + teleop only)
```

### Building a map (mapping workflow)

1. Launch mapping: `ros2 launch nav_main mapping.launch.py` (or
   `./run.sh navigation --mapping`). This starts `nav_central` in mapping mode,
   the SLAM backend and the **`nav_ui`** control panel.
2. Drive the robot around the arena to cover the whole space.
3. In `nav_ui`, use **Save Map** to persist it:
      - `<name>.posegraph` + `<name>.data` + a `<name>.yaml`/`<name>.pgm` grid.
   Maps are written to `navigation/packages/map_context/maps/`.

### Tagging areas (the tagger)

Semantic areas ("kitchen", "bedroom", locations like "sink", "shelf" …) are what
`nav_central` navigates to by name. Define them with the **map area tagger**:

```bash
ros2 run map_context map_area_tagger.py   # or: ./run.sh navigation --tagger
```

The tagger loads a map image (`.pgm`/`.png`), lets you click to place named
locations and draw polygon area boundaries (pre-seeded with the RoboCup @Home
arena rooms/objects), and exports them to
`map_context/maps/areas/areas_<map>.json`. Each location stores a full pose
`[x, y, z, qx, qy, qz, qw]`. You can also hand-edit the `.pgm` to paint virtual
obstacles or draw a keepout mask that Nav2 will respect.

### Docking to a table / shelf (planned approach)

`table_docker.py` (started automatically by `general_navigation` /`restaurant`
on the omnibase) docks at a table, counter or shelf **without hardcoded
distances**. Callers name the **surface type**, and optionally the object to work
on. The docker then works through five steps:

1. **Detect.** It finds the front face from lidar/point cloud (a line for flat
   surfaces, a circle for round tables) and locks it in `odom`.
2. **Direct dock.** Most docks need no planning. If the pose straight in front of the
   object, at the surface's distance, and the straight way to it are free, the robot
   goes there and ends with step 5. The next two steps only run when something is in
   the way, or the arm would not reach from there.
3. **Base placement.** It samples candidate base poses along the face, or
   around the round table, inside that type's **reach band** `[gap_min, gap_max]`.
   - The full footprint of each candidate is checked against the obstacles seen,
     so a chair next to the table rejects the poses it overlaps.
   - If none fits (a cabinet niche), they are checked again with half the margin.
   - Without a target object, candidates more than 30 cm along the surface from
     where Nav2 left the robot are dropped (`max_shift_no_target`): further away it
     is another piece of furniture.
   - The remaining candidates are scored on gap, lateral offset from the object,
     and travel. Poses with less than 3 cm of extra room are penalised
     (`tight_penalty`): a few cm to the side are better than brushing a chair.
4. **Motion.** When the dock pose is within 1.2 m (`fast_path_max_dist`) and the
   straight sweep to it is free, the robot goes straight in with step 5.
   Otherwise it first drives to a pre-dock pose in front of the
   best candidate. The path is chosen in this order:
   1. the straight line, when the swept footprint is free;
   2. otherwise a footprint-aware A* that includes the remembered obstacles;
   3. as a last resort, the Nav2 planner.

   Nav2 stays paused for 1 and 2, because resuming and pausing it costs 2 to 3 s
   per dock: free space is checked on a 2.5 cm grid built from the last lidar
   scans and point clouds. The docker asks `nav_central` to resume Nav2
   (`/navigation/wake_nav2`) only when it finds no free pose or no path.

   The docker follows the path with its own holonomic controller, at
   `straight_speed` (0.30 m/s) on a free straight line and `path_speed` (0.20 m/s)
   around obstacles. MPPI only drives a straight line once Nav2 is awake: on
   paths that skirt obstacles, often ones only the docker remembers, such as chair
   legs, it would cut the corners (`follow_detours`). That controller settles on the pre-dock
   pose within `path_xy_tol` (2.5 cm), or 5 cm after a straight line. Paths keep the full `footprint_padding`
   from obstacles, and remembered obstacles get a soft cost ring
   (`memory_inflation`, 10 cm) so paths and scores keep away from them. During
   the motion, the robot stops if a remembered obstacle reaches the bare
   footprint or a live lidar point comes within `safety_clearance`.

   On arrival the docker re-detects and re-plans.
5. **Straight-in.** A holonomic controller closes the last centimetres against
   the locked face. Once docked, it re-detects up close and corrects. The live
   lidar keeps every point outside the footprint. The base coasts a little, so the
   dock is only accepted on a scan taken at rest, and it backs off when it ends more
   than 5 mm too close (`too_close_tol`).

Three safeguards keep the approach from trusting a single snapshot:

- **Obstacle memory.** During a dock, every lethal costmap cell seen since the
  request started is kept, and so is every lidar hit within
  `scan_memory_range` (2 m). The memory is cleared when the dock ends. nav2's
  costmap loses thin obstacles such as chair legs once rays pass beside them or
  they fall into the lidar's near blind zone. Legs thinner than a cell may never
  reach the costmap at all, while the lidar still sees them. Hits within 2 cm
  of the footprint are dropped, because they are the robot itself or a noisy
  ray. Hits within `scan_memory_face_margin` (12 cm) of the docked surface are
  also dropped: they scatter around the surface's own front over a dock, so near
  the surface only the costmap counts. The
  plan, the swept-path checks and the guard during the motion all use the
  remembered cells.
- **Same-surface check.** A re-detection more than 10 cm *closer* than the
  locked face is ignored, so the docker does not switch to a chair in front of
  the table. A face up to 35 cm *farther* is accepted only if the lidar shows the
  strip straight ahead is free up to it, for example the back of a cabinet niche
  once the side panels are out of view. Close-range re-detections of flat faces
  look only at the ±25° strip the arm will work on.
- **Face fusion.** Up close the lidar sees only a short piece of a flat face.
  A close-range fit shorter than `fuse_min_span` (40 cm) borrows the
  orientation of the longest stretch seen; a longer one keeps its own, since the
  far fit can be skewed by what stands next to the surface. The distance comes
  from the closest view, plus the nearest lidar point straight ahead.

The dock also guards against a few situations seen on the robot:

- **Someone standing in the way.** When no dock pose is free at the start, the
  docker keeps re-planning for `blocked_wait` (8 s) before failing, e.g. while
  an operator or a referee steps aside. Remembered obstacles are never wiped:
  after a full `memory_window` (4 s) only those not seen again in that window
  are forgotten. Something seen only now and then (a bin's rim, which only the
  camera sees) must not vanish and make the spot look free.
- **Contact.** If the live lidar sees something more than `contact_tolerance`
  (5 mm) inside the footprint during the straight-in, the robot stops and the
  dock fails instead of reporting docked; the next undock backs off.
- **Late sensors.** With lidar or odometry older than `max_data_age` (0.5 s) the
  robot holds still and cannot report docked. A re-plan made without sensor data
  cannot move the dock pose more than 10 cm.
- **Overall timeout.** `dock_timeout` (30 s) caps the whole request, below
  `nav_central`'s 50 s wait, so the robot never keeps driving after the caller
  gave up.
- **Stopped short.** If the base ends more than 3 cm past the reach band, something else
  stopped it: the dock fails instead of reporting success.
- **Under the table.** The lidar may only see the legs, so every path also keeps the
  footprint out of the detected surface itself.
- **Failed dock next to the surface.** A dock that drove and then failed with the
  front closer than `failed_retreat_gap` (30 cm) to something still backs off on
  the next undock, so nav2 does not plan from inside the inflation.
- **The robot itself.** Points inside the footprint (the arm or the body seen by
  the camera) are dropped before fitting the face.

The planning code is `nav_main/approach_planner.py` (pure Python, unit tested in
`nav_main/test/test_approach_planner.py`).

Distances live **per surface type** in
[`config/approach_profiles.yaml`](packages/nav_main/config/approach_profiles.yaml):

| Type | Preferred gap (robot front → surface) | Band | Used by |
| --- | --- | --- | --- |
| `table`, `counter`, `round_table` | 0.025 m | 0.02 to 0.045 m | PPC and GPSR tables / counters |
| `cabinet`, `shelf` | 0.165 m | 0.145 to 0.185 m | PPC cabinet, GPSR shelf-like furniture |
| `dishwasher` | 0.185 m | 0.165 to 0.205 m | PPC and GPSR dishwasher, PPC cooking table |
| `serving_table` | 0.185 m | 0.165 to 0.205 m | Restaurant |

The preferred gaps are exactly the stand-offs PPC and Restaurant used before
(`old offset + 0.19 − 0.325`), and the bands are only ±2 cm, so manipulation
sees the same distances it was calibrated at. GPSR used to dock at 2.5 cm
everywhere; it now uses these per-surface distances too. Widen a band only after
manipulation confirms the arm still reaches there.

The same file holds four more settings:

- the band for `approach_point`, which is the distance from the base centre to
  the person or object,
- the scoring weights, separate for docking and for `approach_point`,
- `footprint_padding`, the margin that candidate poses keep from every obstacle
  other than the surface being docked at,
- `reach_check`, the IK verification of candidate poses described below.

You can activate docking in three ways:

- **From the `nav_ui` panel**: pick the surface type and press
  **Approach Table**. **Preview Dock** detects and plans without moving (with
  Nav2 paused it checks obstacles on the sensors alone), and **Undock** backs off.
- **From a service call** (see below), or `nav_tasks.dock_table(surface_type=...,
  target=PointStamped)` in a task manager.
- **Automatically for undocking**: `nav_central` calls the undock service before
  every new location goal, so the robot backs off a docked surface before
  planning.

```bash
# Preview: detect + plan, show candidates in RViz (/approach_planner/candidates), no motion
ros2 service call /navigation/preview_dock std_srvs/srv/Trigger {}

# Dock at a counter, standing in front of an object seen by vision
ros2 service call /navigation/dock_table frida_interfaces/srv/DockTable \
  "{surface_type: counter, target: {header: {frame_id: base_link}, point: {x: 0.9, y: 0.3}}}"

# Undock / back off so Nav2 can plan the next goal
ros2 service call /navigation/undock_from_surface std_srvs/srv/Trigger {}
```

The old `offset` field still works when `surface_type` is empty: it is converted
to the gap it used to produce.

`nav_central` forwards the `DockTable` request unchanged to
table_docker's own typed service, `/table_docker/dock_table`, which returns the
diagnostics in its response. The request never goes through parameters, so two
callers (e.g. `nav_ui` and a task) cannot overwrite each other's request; docks
run one at a time. Both table_docker and `nav_central` take the robot
**footprint from nav2's costmaps** (`/local_costmap/local_costmap` and
`/global_costmap/global_costmap`), so `nav2_omni*.yaml` is its single source;
their own `footprint` parameter is only a fallback while nav2 is not up.

#### Reach check (the arm can actually reach the object)

The reach band says how far the robot stands from the surface. It does not
say whether the arm reaches *this* object from *this* pose. With
`check_reach: true` and a 3D `target` (the object to grasp), the docker checks
the best-ranked candidate poses with MoveIt's `/compute_ik` before moving:

- The object is expressed in the `base_link` the robot *would* have at each
  candidate, so nothing moves while checking.
- Both the grasp and the pre-grasp must have IK. The gripper approach
  (`grasp: top | front`) comes from the surface profile. Quaternions and
  pre-grasp distances are in `reach_check.grasps`, matching manipulation's place
  pipeline.
- The first candidate that passes wins, so the usual cost is one or two IK
  calls. If none passes, the ranking is kept and the response says
  `reach: unreachable`. Manipulation may still manage, since the check is
  kinematics only.
- Without `moveit_msgs`, without `/compute_ik`, or without a target `z`, the dock
  runs as before and reports `reach: unchecked`.

Use it only when `target` is the object to grasp, not for the centre of a
table.

#### Dock diagnostics (what blocked the robot)

Besides `success`, the `DockTable` response reports:

| Field | Meaning |
| --- | --- |
| `lateral_error` | Target position relative to the docked base, in m (+ = left) |
| `reach` | `ok`, `unreachable` or `unchecked` |
| `target_blocked` | The pose straight in front of the target (or of the staging pose) was blocked |
| `blocker`, `blocker_side` | Centre of what blocks it (map frame) and where it sits: `left`, `center`, `right` or `both` (obstacles on each side) |

`nav_tasks.dock_table` keeps these in `nav.last_dock_result`. Use them to decide
which chairs must be moved for the robot to fit.

To collect data across runs, set `table_docker`'s `result_log` parameter to a
file path. Every dock then appends one JSON line with the surface, the target,
the planned and measured gap, the lateral error, the reach verdict and the
blocker. Use this data to tune the bands in `approach_profiles.yaml`. The
measured gap is the nearest lidar point straight ahead, and the lidar sits about
14 cm above the floor. It is right for fronts that reach the floor (cabinets,
counters); under a table top it sees the legs, so measure tables with a tape.

```bash
ros2 param set /table_docker result_log /workspace/log/dock_results.jsonl
ros2 service call /navigation/dock_table frida_interfaces/srv/DockTable \
  "{surface_type: table, check_reach: true,
    target: {header: {frame_id: base_link}, point: {x: 0.8, y: 0.2, z: 0.78}}}"
```

## Navigation services

`nav_central` exposes the interface the rest of FRIDA uses. Names come from
[`frida_constants/navigation_constants.py`](../frida_constants/frida_constants/navigation_constants.py).

| Service | Type | Purpose |
| --- | --- | --- |
| `/navigation/go_to_map_area` | `MoveLocation` | Go to a named area/sublocation from `areas.json` |
| `/navigation/go_to_pose` | `GoToPose` | Go to a map-frame pose |
| `/navigation/approach_point` | `ApproachPoint` | Approach a point: planned pose in the standoff band, footprint-checked, with fallbacks |
| `/navigation/get_robot_pose` | `GetRobotPose` | Current pose from TF (map → base_link) |
| `/navigation/query_path` | `NavQuery` | Path distance between two areas (no motion) |
| `/navigation/dock_table` | `DockTable` | Planned dock at the surface in front (surface type + optional target) |
| `/navigation/go_to_and_dock` | `GoToAndDock` | Go to a sublocation and dock there, without stopping in between when the way in is free |
| `/navigation/is_door_open` | `CheckDoor` | Door open/closed via lidar |
| `/navigation/areas_json` | `MapAreas` | Return `areas.json` as a string |
| `/navigation/follow_person` | `SetBool` | Start/stop person following |
| `/navigation/resume_nav` | `Empty` | Resume paused Nav2 |
| `/navigation/get_area_for_point` | `GetAreaForPoint` | Which room and furniture a map point belongs to |
| `/navigation/plan_patrol` | `PlanPatrol` | Ordered route over the tagged furniture poses (no motion) |

### Keeping away from people

With `use_social:=true` (default in `hric.launch.py`, off in the other tasks) `social_costmap.py` turns the
people seen by vision into:

- **a layer of the global costmap**: personal space around each person, wider in front, and an ellipse around
  people who talk to each other. The cost is never lethal, so a doorway stays passable: the planner goes around
  when the extra way is short (up to ~4 m) and through when it is the only way,
- **a speed limit**: 0.35 m/s closer than 1.5 m to someone, 0.25 m/s next to a group.

People who leave are forgotten after 1.5 s if the camera sees their place, or 20 s if it does not. The layer is
empty while the robot follows a person.

`approach_point` uses the same people. It stops diagonally in front of the person at the point, away from the
others and out of any group. If a group shows up in the way while driving, it stops and plans again. If the way crosses a group it waits before it and answers `blocked_by: people`;
`composite_tasks.approach_person` then asks to pass, waits 3 s and, if they stay, calls it with
`allow_crossing`.

**What vision has to publish**: `PeopleState` on `/vision/people` (`PEOPLE_TOPIC`), 2-5 Hz.

- Everyone visible, also an **empty list** when there is nobody. That is what clears the people who left.
- `header.stamp` is the time of the image and `header.frame_id` any TF frame, e.g. the camera's.
- `position` of the torso. `facing` is a unit vector in the same frame, all zero if unknown: two people are then
  a group only within 1.2 m instead of 2 m, and the requester is taken to look at the robot.
- `_person_point` (`gpsr_commands.py`) and `personAngle` (`pose_detection.py`) already compute most of it.

Nothing changes in the robot until that topic is published. Test: `sim_social_test.py`, see
[`simulation/frida_gz_sim`](../simulation/frida_gz_sim/README.md). The distances and costs are at the top of
`nav_main/social_space.py`.

### Docking from the way in

`/navigation/go_to_and_dock` (`nav_tasks.go_to_and_dock`, used by
`navigate_and_dock`) saves the stop between the goal and the dock. From 1.5 m to
the goal (`handover_range`), `table_docker` looks for the surface while Nav2
drives. It takes the base over when all of this holds:

- two detections in a row agree, and the surface is the one ahead of the goal;
- the ideal dock pose and the straight way to it are free;
- the base can still brake before the surface.

It asks through `/navigation/release_base`. `nav_central` cancels the Nav2 goal
and answers once it has ended, so both never drive at once. In any other case
Nav2 finishes the goal and the usual dock runs from there.

### Timing a route

`nav_timing_route.py` drives a fixed route, on the robot or in simulation, and
prints a table with the phases of each goal and dock. `not driving` is the whole
request minus drive, align and dock. `stopped` is the time standing still while
Nav2 was driving. Add `-p handover:=true` to dock from the way in.

```bash
ros2 launch nav_main general_navigation.launch.py nav2_idle_pause:=20.0
ros2 run task_manager nav_timing_route.py --ros-args -p label:=after \
  -p route:="kitchen/counter:dock:5,living_room/sofa,kitchen/counter:dock:30"
```

To see what Nav2 costs while the arm works, compare the CPU of `nav2_container`
during a pick with Nav2 active and paused:

```bash
ros2 run nav_main node_monitor.py --ros-args \
  -p nodes_to_monitor:="[nav2_container, move_group]"
ros2 topic echo /system/node_monitor
```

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
```

```bash
# Which room / furniture is this point in? (the point may be in any TF frame)
ros2 service call /navigation/get_area_for_point frida_interfaces/srv/GetAreaForPoint \
  "{point: {header: {frame_id: map}, point: {x: -0.4, y: -12.8, z: 0.75}}}"

# Patrol route over every tagged piece of furniture (plans only, never drives)
ros2 service call /navigation/plan_patrol frida_interfaces/srv/PlanPatrol "{mode: full}"
```

## Semantic navigation (patrol routes and area lookup)

`semantic_nav_node.py` turns the furniture already tagged in `areas_<MAP_NAME>.json` into a patrol
route, and keeps track of when each surface was last looked at. It is the navigation half of the
semantic map (issue #1268): vision owns the objects, navigation owns *where to stand to see them*.

**Why it exists.** The object detector only reaches **2.0 m**, so patrolling is not visiting rooms —
it is parking in front of each piece of furniture. The exploration used until now drives to each
area's `safe_place`, i.e. the middle of the room, where nothing on a tabletop is in range.

**The poses are not invented.** A sublocation entry in `areas_<MAP_NAME>.json` is already a *robot*
pose: the tagger stores the operator's click as the base position and the drag as the heading, and
`nav_central.go_to_area` sends it straight to Nav2. The node selects those poses, checks each one
against the global costmap (relocating it around its furniture when something now blocks it), orders
them in the shortest order (exact, grouped by room), and annotates each with an arm "stare" pose and a dwell
time.

**Nav plans, the caller drives.** `PlanPatrol` returns a list; task_manager iterates it, navigates to
each pose, asks manipulation for `arm_poses[i]` and waits `dwell_s[i]` so vision can confirm what is
there. The node has no `cmd_vel` publisher and no action client — it cannot move the robot.

Modes: `full` (every surface), `quick` (one per room), `revisit` (stalest first — what the robot has
not looked at in a while, for Finals).

A surface counts as scanned only when the robot **stops** at it: within `scan_radius` of the pose,
facing it, without leaving a `scan_still_radius` circle for `scan_dwell_fraction` of its dwell. Driving
past does not count, so `revisit` never skips a surface vision did not get to look at.

Surface type, arm pose and dwell are inferred from the sublocation name (`table` → surface,
`shelf`/`cabinet` → shelf, `refrigerator`/`sink` → appliance, `trash`/`basket` → floor,
`bed`/`sofa` → low surface), and the sublocation pose is used as the viewpoint.

### Topics

| Topic | Type | Purpose |
| --- | --- | --- |
| `/navigation/patrol/markers` | `MarkerArray` | Viewpoints in RViz, coloured by how recently each was scanned |
| `/navigation/patrol/staleness` | `String` (JSON) | Age of the last scan per surface |

### Unit tests

Pure Python, no ROS: `python3 -m pytest navigation/packages/nav_main/test/test_semantic_nav.py`

## Testing

[`task_manager/scripts/test/test_navigation_manager.py`](../task_manager/scripts/test/test_navigation_manager.py)
first checks the basics — ODrive axis errors and states, bus voltage, the merged
`/scan`, the `map -> base_link` TF and the `nav_central` services — and then runs
the `NavigationTasks` functions, which do move the robot.

```bash
ros2 run task_manager test_navigation_manager.py
```

Failures print the reason, and the values read (voltages, axis states, scan
quality, how far `Explore Zone` moved and how close `Return to Origin` stopped)
are listed at the end. `Explore Zone` fails if the robot reports the goal reached
without advancing at least 0.5 m of its 1 m step.

`wheels:=true` spins the base in place while reading `/odrive/vel_est`, so it
reports any wheel that does not turn or that turns the wrong way. It needs a
clear floor and only `omni_basics.launch.py`:

```bash
ros2 run task_manager test_navigation_manager.py --ros-args -p wheels:=true
```

In the Gazebo sim (`./run.sh simulation --nav`, see
[`simulation/frida_gz_sim`](../simulation/frida_gz_sim/README.md)) there is no
ODrive, so `sim:=true` skips the motor, voltage and wheel checks:

```bash
./run.sh simulation   # shell in the sim container
ros2 run task_manager test_navigation_manager.py --ros-args -p sim:=true
```

| Parameter | Default | |
| --- | --- | --- |
| `basics` | `true` | Run the base/lidar/TF/service checks |
| `sim` | `false` | Gazebo sim: skip the ODrive motor, voltage and wheel checks |
| `wheels` | `false` | Spin the base to test each wheel |
| `dock` | `false` | Include `dock_table` |
| `mocked` | `false` | Use the subtask manager mocks, skips the basics |
| `clear_logs` | `true` | Hide the ROS logs while each test runs |
| `cmd_vel_topic` / `stamped_cmd_vel` | `/cmd_vel` / `true` | Where the base listens and whether it expects `TwistStamped` |

## Nav_ui — live monitor & control panel

`nav_ui.py` (launched automatically with mapping / general navigation) is the Qt
panel used on the field. It renders the map, robot pose, costmaps and planned
trajectories, and lets the operator:

- Set the **initial pose** (required before localized navigation starts —
  `nav_central` waits for it).
- Send goals, change the active map, save maps, resume paused navigation.
- Trigger docking for a chosen surface type.

## Robot bases

| Package | Base | Status | Notes |
| --- | --- | --- | --- |
| `omnidriver` | Holonomic ODrive base | Current | `odrive_serial_twist` (cmd_vel → wheels), `odrive_dashboard` web dashboard, `simple_rx` |

## External repositories

- **Dashgo base driver & launch files**: Moved to [RoBorregos/Dashgo](https://github.com/RoBorregos/Dashgo.git)