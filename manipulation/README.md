# Manipulation

Everything the robot does with its arm: **pick**, **place**, **pour**, and the perception and motion
services those three need. One ROS 2 action is the whole public surface; everything below it is an
implementation detail of this area.

---

## 1. System context

Who talks to manipulation, and what manipulation talks to.

```mermaid
flowchart TB
    tm["task_manager<br/><i>the robot's brain</i>"]
    subgraph area["Manipulation area"]
        core["manipulation_core<br/><i>THE node</i>"]
        svc["perception + motion services"]
    end
    vision["Vision area<br/><i>object detection, ZED camera</i>"]
    moveit["MoveIt 2 + ros2_control"]
    arm["xArm6 + gripper<br/><i>hardware</i>"]

    tm -->|"ManipulationAction<br/>pick / place / pour"| core
    core --> svc
    svc -->|"point clouds, labels"| vision
    core --> moveit
    moveit --> arm

    classDef ours fill:#2d6a4f,stroke:#95d5b2,color:#fff
    classDef ext fill:#343a40,stroke:#adb5bd,color:#fff
    class core,svc ours
    class tm,vision,moveit,arm ext
```

The contract with the rest of the robot is exactly one action:

```
/manipulation/manipulation_action_server   (frida_interfaces/action/ManipulationAction)
```

| `task_type` | Value | What it does |
|---|---|---|
| `PICK` | 0 | Find an object and grasp it |
| `PICK_CLOSEST` | 1 | **Not implemented** — fails loudly |
| `PLACE` | 2 | Put down what is held |
| `POUR` | 3 | Pour a held/grasped container into another |
| `SCAN_SHELF` | 4 | Survey the shelf in front: its levels and what is on each. Then `PICK` with `pick_params.from_shelf` and `PLACE` with `place_params.shelf_level` use it ([shelf](packages/pick_and_place/SHELF.md)) |

A `place` is only meaningful after a `pick` or `pour` **in the same process**: the node remembers the
last pick outcome and uses its measured object height to decide the drop height.

---

## 2. The packages

Only what the pick-and-place path uses.

### Ours (`manipulation/packages/`)

| Package | Runs | Responsibility |
|---|---|---|
| **`pick_and_place`** | `manipulation_core`, `keyboard_input`, `fix_position_to_plane` | The pipelines. Decides *what* to do |
| **`frida_motion_planning`** | `motion_planning_server` | The only node that commands the arm. Decides *how* to move |
| **`perception_3d`** | `test_only_orchestrator`, `pick_primitives`, `plane_service`, `grasp_generator`, `downsample_pc` | Segments objects and surfaces from the point cloud; `grasp_generator` fits flat objects and solids, ranks their grasps and measures shelves (`detect_shelf`) |
| **`place`** | `heatmapPlace_Server` | Scores a surface and returns the best free spot |
| **`arm_pkg`** | `gpd_service` | Wraps the GPD library; also owns the MoveIt launch files |
| **`manipulation_general`** | `manipulation_safeguard` | Task launch files (`ppc`, `gpsr`, …); watches the xArm state and clears errors / re-enables motion |
| **`frida_pymoveit2`** | *(library)* | xArm6 joint names and `JOINT_POSITION_LIMITS` |
| **`xarm_utils`** | `grasp_detector` | Publishes whether the gripper holds something |
| **`vamp_moveit_plugin`** | *(MoveIt plugin)* | VAMP planner, with OMPL fallback |
| **`xarm6_ikfast_plugin`** | *(MoveIt plugin)* | Analytical IK for the xArm6 |

### Submodules — pull before building

`gpd` · `pymoveit2` · `ufactory_teleop` · `vamp` · `xarm_ros2`

```bash
git submodule update --init --recursive manipulation/packages/
```

**`ufactory_teleop`** (our fork of UFACTORY's Xbox / SpaceMouse / Gello teleop) is plain Python, not a ROS package: colcon
skips it (its traceback is harmless) and `.bash_aliases` puts it on `PYTHONPATH`. Its pip dependencies are in the
image, so run `./run.sh manipulation --build-image` once. Pika and UMI are not set up: on the Orin
there is no Python 3.12 build of `pysurvive`, and UMI's bundled SDK is x86-only.

It drives the xArm directly, so **stop the manipulation launch first**. On connect it **moves the arm to `table_stare`**
(no collision checking) and **sets collision sensitivity to 0**; clear the area first. In the container:

```bash
sudo chmod a+rw /dev/input/eventX   # your controller
cd /workspace/src/manipulation/packages/ufactory_teleop/xbox_teleop
python3 uf_robot_xbox_teleop.py --config config/frida_xbox_teleop.yaml
```

Our fork adds FRIDA's gripper: it opens at startup and **LB toggles it**, even before motion is activated. START and
SELECT are swapped on Linux: hold View + Menu to activate, hold View alone to level the tool, and hold Menu alone to go
to `table_stare` (joint motion, no collision checking). SpaceMouse and Gello need `robot_ip` set in their config and don't
control FRIDA's gripper.

### Shared, outside `manipulation/`

| Path | What |
|---|---|
| `frida_interfaces/manipulation/` | Every `.msg` / `.srv` / `.action` used here |
| `frida_constants/` | Service and topic names, object name sets, arm configurations |
| `robot_description/frida_description/` | URDF and the MoveIt scene |

---

## 3. Architecture

Four layers. An arrow crosses a layer boundary only downward.

```mermaid
flowchart TB
    subgraph L1["① Decide — pick_and_place"]
        core["manipulation_core<br/>dispatch + pipelines"]
    end
    subgraph L2["② Perceive"]
        orch["test_only_orchestrator<br/><i>perception_3d</i>"]
        gen["grasp_generator<br/><i>perception_3d</i>"]
        gpd["gpd_service<br/><i>arm_pkg</i>"]
        heat["heatmapPlace_Server<br/><i>place</i>"]
    end
    subgraph L3["③ Move — frida_motion_planning"]
        mps["motion_planning_server"]
    end
    subgraph L4["④ Execute"]
        mg["move_group<br/><i>MoveIt 2</i>"]
        ctl["ros2_control<br/><i>xarm_ros2</i>"]
    end

    core -->|"pick_perception_service<br/>place_perception_service"| orch
    core -->|"generate_grasps"| gen
    core -->|"detect_grasps"| gpd
    core -->|"heatmap_place_service"| heat
    core -->|"move_to_pose · move_joints<br/>collision objects · gripper"| mps
    mps -->|"plan + execute"| mg
    mps -->|"mode 5 cartesian velocity"| ctl
    mg --> ctl

    classDef l1 fill:#1d3557,stroke:#a8dadc,color:#fff
    classDef l2 fill:#2d6a4f,stroke:#95d5b2,color:#fff
    classDef l3 fill:#6a4c93,stroke:#c8b6ff,color:#fff
    classDef l4 fill:#343a40,stroke:#adb5bd,color:#fff
    class core l1
    class orch,gen,gpd,heat l2
    class mps l3
    class mg,ctl l4
```

**The rule that keeps this readable:** the pipelines never create a ROS client. They call
`RobotArm` and `Perception` (in `pick_and_place/robot/`), and those two own every service and action
client in the area. A unit test enforces it.

### Two ways to reach the arm

`motion_planning_server` is the only node that commands hardware, but it does so through **two very
different paths**, and knowing which one is active explains most failures:

| | Path A — MoveIt | Path B — cartesian velocity |
|---|---|---|
| xArm mode | **1** | **5** |
| Used by | every `move_to_pose` / `move_joints`, and straight-line paths (`planner_id="cartesian"`, e.g. the shelf exit) | force-guarded and fixed-distance descents, the geometric approach, **the frontal approach into a shelf** (not checked against the shelf boxes; only the exit uses MoveIt) |
| Collision checking | yes, full planning scene | **none** |
| Stops on e-stop | via the controller | only because the pipeline polls it |

Mode 5 takes the trajectory controller offline. The code always restores mode 1 on the way out; if a
descent crashes without restoring it, every later plan fails until the arm is reset.

---

## 4. What actually runs

```
ros2 launch manipulation_general ppc.launch.py
│
├── arm_pkg/frida_moveit_config.launch.py
│   ├── frida_moveit_common.launch.py ──> move_group          (MoveIt 2)
│   ├── joint_state_publisher
│   └── controller spawners ────────────> ros2_control        (xarm_ros2)
│
└── pick_and_place/pick_and_place.launch.py
    ├── gpd_service                 (arm_pkg)      respawns after every call
    ├── manipulation_core           (pick_and_place)
    ├── perception_3d.launch.py ──> test_only_orchestrator, pick_primitives, plane_service
    ├── heatmapPlace_Server         (place)
    ├── motion_planning_server      (frida_motion_planning)
    ├── manipulation_safeguard      (manipulation_general)
    ├── fix_position_to_plane       (pick_and_place)
    └── grasp_generator             (perception_3d)
```

> **Naming trap:** `test_only_orchestrator` is **not** test-only. It serves
> `pick_perception_service` and `place_perception_service` — segmenting the object cluster and the
> place surface. Without it, every pick and place fails at perception.

---

## 5. A pick, end to end

```mermaid
sequenceDiagram
    participant TM as task_manager
    participant C as manipulation_core
    participant P as perception_3d
    participant N as grasp_generator
    participant G as gpd_service
    participant M as motion_planning_server

    TM->>C: ManipulationAction(PICK, "banana")
    C->>M: move_joints("flat_stare")
    Note over C: strategy resolved from the object name

    alt Flat, rim, peak or any solid (fork, basket, coke)
        C->>N: generate_grasps
        N-->>C: ranked grasp poses (+ fitted shape for a solid)
    else Shelf (frontal grasps from the cluster, then GPD)
        C->>P: pick_perception_service (inside the compartment)
        P-->>C: object cluster
    else GPD (no name, pour, or the geometric and shelf fallback)
        C->>P: pick_perception_service
        P-->>C: object cluster
        C->>G: detect_grasps(cluster)
        G-->>C: ranked grasp poses
    end

    loop each candidate until one works
        C->>M: move_to_pose(pre-grasp)
        C->>M: approach (guarded, fixed or cartesian)
        C->>M: close_gripper
    end

    C->>M: move_joints(carry pose)
    C-->>TM: success
```

### The seven pick strategies

Chosen by object name in `pipelines/classification.py`; tuned in `config/pick_profiles.yaml`.

| Strategy | For | Motion |
|---|---|---|
| `flat` | forks, plates, sponges | Descend until **joint effort** reports contact |
| `rim` | baskets | Descend a fixed distance, straddling the rim |
| `peak` | clothes piles | Same, onto the highest point |
| `bowl` | bowls | Straddle the rim, descend until contact |
| `geometric` | **any other name** (cans, boxes, fruit) | Back off along the generator's approach axis, drive straight in, close; falls back to `gpd` |
| `shelf` | **any shelf pick** | Frontal grasp into the compartment, straight in (mode 5), straight MoveIt exit; falls back to `gpd` ([shelf](packages/pick_and_place/SHELF.md)) |
| `gpd` | no name, pour picks, the geometric and shelf fallback | Plan straight to a GPD grasp, no descent |

Retuning any number is a YAML edit. Adding a behaviour that reuses an existing motion is a YAML entry
plus two lines. Only a genuinely new motion needs a new class.

---

## 6. Key interfaces

| Name | Provider | Used for |
|---|---|---|
| `/manipulation/manipulation_action_server` | `manipulation_core` | **The** entry point |
| `/manipulation/go_to_hand_action_server`, `/manipulation/fixed_distance_move`, `/follow_face`, `/follow_person` | `manipulation_core` | Hand-over, vertical move, follow toggles |
| `/manipulation/move_to_pose_action_server` | `motion_planning_server` | Any cartesian goal |
| `/manipulation/move_joints_action_server` | `motion_planning_server` | Named poses and joint goals |
| `/manipulation/pick_perception_service` | `test_only_orchestrator` | Object cluster |
| `/manipulation/place_perception_service` | `test_only_orchestrator` | Place surface cloud |
| `/manipulation/generate_grasps` | `grasp_generator` | Ranked grasp poses, plus the fitted shape of a solid |
| `/manipulation/detect_shelf` | `grasp_generator` | Internal to `SCAN_SHELF`: shelf levels, walls and their collision boxes, which only `manipulation_core` puts in the scene |
| `/manipulation/detect_grasps` | `gpd_service` | GPD grasp candidates |
| `/manipulation/heatmap_place_service` | `heatmapPlace_Server` | Best free spot on a surface |
| `/manipulation/estop` | *(topic)* | Aborts any motion in progress |

Names are constants in `frida_constants` (`manipulation_constants.py` / `..._cpp.hpp`) — never
hardcode them.

---

## 7. Face / person following

`manipulation_core` serves `/follow_face` and `/follow_person` (logic in `pick_and_place/pipelines/follow.py`), so it must be running.
While either one is active, the xArm is in velocity mode (4); any manipulation goal turns it off first and it is not resumed.
Face following also needs `face_recognition` enabled (it starts paused). If the arm doesn't move, check `ros2 topic hz /vision/follow_face`.

---

## 8. Where to change what

| I want to… | Touch |
|---|---|
| Retune a descent, force, speed or height | `pick_and_place/config/pick_profiles.yaml` |
| Make an object use another strategy | `frida_constants/manipulation_constants.py` (name sets) |
| Change *what* a pick/place/pour does | `pick_and_place/pipelines/` |
| Change *how* the arm moves | `pick_and_place/robot/arm.py` |
| Change where a place lands | `place/scripts/heatmapPlace_Server.py` |
| Change object/surface segmentation | `perception_3d/` |
| Change how flat objects and solids are grasped (geometry) | `perception_3d/perception_3d/geometric_grasps.py` |
| Change how shelves are measured | `perception_3d/perception_3d/shelf_geometry.py` (see [`SHELF.md`](packages/pick_and_place/SHELF.md)) |
| Change the gripper dimensions | `frida_constants/manipulation_constants.py` |
| Add a named arm pose | `frida_constants/xarm_configurations.py` |
| Tune face / person following | `pick_and_place/pipelines/follow.py` (person gains: `follow_person.*` parameters); face speed and tolerance are `FOLLOW_FACE_*` in `manipulation_constants.py` |
| Add a message, service or action | `frida_interfaces/manipulation/` |

---

## 9. Running it

### Build

```bash
./run.sh manipulation --build     # builds inside the container
```

Submodules must be initialised first (§2). Inside the container the workspace is `/workspace`, with
the repository mounted at `/workspace/src`.

### Launch

```bash
ros2 launch manipulation_general ppc.launch.py     # pick, place, carry
```

Other entry points in `manipulation_general/launch/`: `gpsr`, `restaurant`, `receptionist`, `carry`,
`hric`.

### Drive it by hand

```bash
ros2 run pick_and_place keyboard_input.py
```

A menu for pick / place / pour and the shelf helpers — the fastest way to test one behaviour without
the task manager.

### Tests

```bash
cd /workspace/src/manipulation/packages/pick_and_place
python3 -m pytest test/ -q
```

Fakes only, no ROS graph and no hardware. They pin decisions, not geometry: a green run says the
logic still makes the same choices, **not** that the robot works.

---

## 10. Docker setup

**Requirements:** Docker Engine, and the NVIDIA Container Toolkit for CUDA/L4T images.

```bash
git clone https://github.com/RoBorregos/home2
cd home2
./run.sh manipulation            # base image + manipulation image + container
./run.sh manipulation --build    # also runs colcon inside
```

The image is picked automatically: `cpu`, `cuda` (desktop with NVIDIA) or `l4t` (Jetson). The
repository is mounted, so edits on the host are visible inside without rebuilding.

To rebuild the image:

```bash
./run.sh manipulation --build-image
```

> `--clean` removes `build/`, `log/` and `install/` **from the repository root**, where they do not
> exist — the real build tree lives in `docker/manipulation/`. Delete that one by hand when a stale
> CMake cache bites (typically after switching branches).
