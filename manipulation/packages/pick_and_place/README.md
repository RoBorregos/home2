# Pick and Place

The manipulation task layer. One node, `manipulation_core`, accepts a task (pick, place, pour),
runs it start to finish, and reports success. It owns no motion planning and no perception of its
own -- it drives the nodes that do.

## External contract

Everything outside this package talks to it through exactly five interfaces. They are stable;
nothing else here is public.

| Interface | Type | Used by |
|---|---|---|
| `/manipulation/manipulation_action_server` | `ManipulationAction` | `task_manager` (pick / place / pour / scan_shelf / place_on_shelf / place_in_point / fold_shirt), `keyboard_input.py`, `pick_benchmark.py`, `manipulation_client.py` |
| `/manipulation/go_to_hand_action_server` | `GoToHand` | `task_manager` (handover) |
| `/manipulation/fixed_distance_move` | `FixedDistanceMove` | `task_manager` (`move_arm_vertical`) |
| `/follow_face`, `/follow_person` | `FollowFace` | `task_manager` (`follow_face`, `follow_person`) |

## System context

A node exists here only if it owns expensive state. MoveIt, GPD, the grasp generator and the
point-cloud pipeline each do; the pick, place and pour flows do not, so they are functions in one node rather than three.

```mermaid
flowchart TD
    tm[task_manager] -->|ManipulationAction, GoToHand| core

    subgraph pkg[pick_and_place]
        core[manipulation_core<br/>pick / place / pour pipelines]
    end

    core -->|MoveToPose, MoveJoints| mp[motion_planning_server<br/>owns MoveIt]
    core -->|GraspDetection| gpd[gpd_service<br/>owns GPD]
    core -->|GenerateGrasps| gen[grasp_generator<br/>owns the geometric grasp maths]
    core -->|PickPerceptionService<br/>PlacePerceptionService| p3d[perception_3d<br/>owns the cloud pipeline]
    core -->|HeatmapPlace| hm[heatmapPlace_Server]
    core -->|set_mode, set_state<br/>vc_set_cartesian_velocity| xarm[xArm driver]

    mp --> xarm
```

The arm is driven two ways. Normal motion goes through `motion_planning_server` and MoveIt. The
descents and the geometric approach bypass it: they switch the xArm into cartesian-velocity mode (mode 5) and close the loop
themselves, because MoveIt cannot plan into a basket the octomap has filled with noise. Mode 5 takes
the trajectory controller offline, so it is always entered through a context manager that restores
mode 1 on the way out.

## Package architecture

Three layers, each with a strict rule about what it may know.

```mermaid
flowchart TD
    subgraph edge[Edge -- knows ROS]
        core["manipulation_core.py<br/><i>dispatch task type to a pipeline</i>"]
    end

    subgraph pipe[Pipelines -- know the task]
        pick["pick.py"]
        place["place.py"]
        pour["pour.py"]
        shelf["shelf.py<br/><i>survey, scan cache, face a level</i>"]
        strat["strategies.py<br/><i>how the gripper closes</i>"]
        cls["classification.py<br/><i>object -> strategy</i>"]
        prof["profiles.py<br/><i>YAML tuning</i>"]
    end

    subgraph robot[Robot -- knows the hardware]
        arm["arm.py<br/><i>RobotArm: move, grip, scene, xArm modes</i>"]
        perc["perception.py<br/><i>Perception: detect, cluster, grasps, shelf</i>"]
    end

    core --> pick & place & pour & shelf
    pick --> strat --> prof
    pick --> cls
    pick & place & pour & shelf --> arm
    pick & place & pour & shelf --> perc
```

| Layer | May know | Must not |
|---|---|---|
| `manipulation_core.py` | ROS: action servers, goal handles, parameters | manipulation logic |
| `pipelines/*.py` | the task, start to finish | ROS clients — call `arm.*` / `perception.*` only |
| `robot/*.py` | MoveIt, xArm, the gripper, the planning scene | which task is running |

## Tree structure

```
pick_and_place/
├── config/
│   └── pick_profiles.yaml       every tuned number, per pick strategy
├── launch/
│   └── pick_and_place.launch.py brings up the whole manipulation stack
├── pick_and_place/
│   ├── manipulation_core.py     THE node: action servers + task dispatch
│   ├── pipelines/
│   │   ├── pick.py              stare -> perceive -> strategy -> return
│   │   ├── place.py             choose a pose -> reach it -> release -> return
│   │   ├── pour.py              find container -> grasp source -> tilt -> return
│   │   ├── shelf.py             SCAN_SHELF survey, the scan the core keeps, face a level
│   │   ├── strategies.py        the 4 grasp motions + the STRATEGIES table
│   │   ├── fold.py              T-shirt: look -> grasp -> arc to the other point -> release
│   │   ├── follow.py            face / person tracking velocity commands
│   │   ├── classification.py    object_name -> strategy key
│   │   ├── profiles.py          YAML loading and validation
│   │   └── errors.py            PickAttemptFailed / PickAborted / PickHardwareError
│   ├── robot/
│   │   ├── arm.py               RobotArm -- everything the robot can do
│   │   ├── perception.py        Perception -- everything it can see
│   │   └── geometry.py          pose maths
│   ├── utils/                   grasp + collision helpers shared with perception_3d
│   ├── keyboard_input.py        operator TUI
│   ├── pick_benchmark.py        success-rate harness
│   ├── experiment_trial.py      one benchmark step per call, without prompts
│   ├── generate_scenes.py       fixed clutter scenes for the benchmark
│   ├── scene_overlay.py         live camera over a saved scene, on port 8090
│   ├── manipulation_client.py   RViz clicked-point bridge
│   └── fix_position_to_plane.py separate node: where to stand for a surface
└── test/
```

## How a pick runs

`pipelines/pick.py::execute` is four steps; each is a function directly below it in the same file.

1. **Look** — `_move_to_stare_pose` moves to the named pose for this strategy
   (`STARE_POSES`, defaulting to `table_stare`).
2. **Perceive** — `_perceive` splits two ways. Every strategy except `gpd` asks the **grasp
   generator** (`_perceive_grasps`) for ranked grasp poses; it deliberately does *not* cluster,
   because clustering adds the table as an obstacle and MoveIt then rejects every near-table path.
   The generator answers per class: one top-down pose for flat, rim and peak objects; for a solid
   it fits a box, cylinder or sphere to the depth, tries every approach (top, diagonal, front, both
   closing axes, both flips) and returns the ones that clear the table, the neighbours and the
   gripper body, best first, plus the **fitted shape** as a collision object. `gpd` is detected,
   clustered and measured instead (`_perceive_cluster`).
3. **Grasp** — `_grasp_sets` yields batches of candidates: the generator's top five for a fitted
   shape, its one pose and the flip for a flat object, or one batch per GPD config so an
   unreachable config falls back to the next. `_run_strategy` applies the tip offset along the
   gripper's approach axis, then hands each candidate to the strategy until one succeeds.
4. **Return** — `_return_to_carry_pose`. Shelf picks first lift and back out of the compartment along straight MoveIt paths (`_shelf_exit`); rim picks hold
   position (a basket is carried where it was grasped); everything else returns to a stare pose.

The gripper opens *after* perceiving and *before* grasping — the fingers are in the camera's view
while it looks.

The pipeline never asks *which* strategy is running to decide these things; the data does:

| Decision | Driven by |
|---|---|
| Add the fitted shape to the planning scene, and report its heights to `place` | the generator's response carries a fitted object |
| Retry with GPD when perception or every candidate fails | `fallback_to_gpd` in the strategy's profile |
| Shelf picks use the `shelf` strategy, pour picks GPD | `resolve_pick_strategy(name, force_gpd=..., shelf=...)` |

### Where the flow goes

The same pick as a file map: boxes are files, and each line says what travels along it. Dotted lines
are read once at startup or leave the package.

```mermaid
flowchart TD
    TM([task_manager]) -->|"pick 'fork'"| Core[manipulation_core.py]
    Core -->|"dispatch on task_type"| Pick[pipelines/pick.py]

    Pick -->|"object name → strategy key"| Cls[pipelines/classification.py]
    Pick -->|"look for the object"| Perc[robot/perception.py]
    Perc -->|"ranked grasp poses, or a point cloud"| Pick
    Pick -->|"grasp pose → EE-link pose"| Geo[robot/geometry.py]
    Pick -->|"one candidate at a time"| Str[pipelines/strategies.py]
    Str -->|"move, descend, grip"| Arm[robot/arm.py]
    Str -->|"PickOutcome, or try the next"| Pick
    Pick -->|"success + PickOutcome"| Core
    Core -->|"kept as the next place's drop height"| Place[pipelines/place.py]

    Prof[pipelines/profiles.py] -.->|"tuned numbers, read once at startup"| Str
    Arm -.->|"MoveIt, xArm, gripper"| Ext([other nodes])
```

## Pick strategies

Which strategy runs is decided by `classification.resolve_pick_strategy(object_name, force_gpd, shelf)`.
Every shelf pick is `shelf`. Order matters for the rest: `bowl` is a member of `RIM_NAMES`, so it is
tested first. A name that is not listed is a solid and goes to `geometric`; pour picks (`force_gpd`)
send it to `gpd` instead.

| Profile | Objects | Class | How it grasps |
|---|---|---|---|
| `flat` | fork, knife, spoon, cutlery, plate, red_plate, toothpaste, sponge, dishwasher_tab | `ForceGuardedDescentPick` | Descends until joint effort jumps. A fixed descent onto a 3 mm object either stops short or drives into the table. |
| `rim` | basket, laundry_basket | `FixedDistanceDescentPick` | Straddles the rim; fingers close around the wall. |
| `bowl` | bowl | `ForceGuardedRimPick` | Straddles the rim and descends until contact. See [below](#bowl-pick-and-place). |
| `peak` | clothes | `FixedDistanceDescentPick` | Descends onto the highest content in a cavity. |
| `geometric` | any other name: cans, boxes, fruit | `CartesianApproachPick` | Backs off along the generator's approach axis, drives straight in under cartesian velocity, closes, then attaches the fitted shape and reports object heights to `place`. Falls back to `gpd` when it fails. |
| `shelf` | any shelf pick | `CartesianApproachPick` | Frontal grasps from the cluster inside the compartment (`geometric_grasps.shelf_frontal_grasps`), straight in, then two straight MoveIt paths out. Falls back to `gpd`. See [`SHELF.md`](SHELF.md). |
| `gpd` | no name, pour picks, the geometric and shelf fallback | `DirectGraspPick` | Plans straight to a GPD grasp. Attaches the object in the planning scene and reports object heights to `place`. |

Rim and peak are one algorithm with two parameter sets. The descent distance is always
`pre_grasp_height - grasp_z_tweak`:

| | pre_grasp_height | grasp_z_tweak | descent |
|---|---|---|---|
| rim | 0.10 | −0.05 | **0.15 m** |
| peak | 0.15 | 0.00 | **0.15 m** |

### Bowl pick and place

- **Pick:** descends until joint effort reports contact, then backs off, grips and lifts without leaving velocity mode. Contact too early (the rim) or none at all fails the attempt.
- **Place:** keeps the wrist height above the table measured at the grip, plus 1 cm. Falls back to `place_height` when that does not fit or the pose is forced.

### Fold

`fold.py` folds a T-shirt that lies flat on the table with four folds of two points: hem to collar,
side to side, sleeve in, in half. Before each one it looks from `table_stare` and asks
`grasp_generator` for the points (`Perception.generate_fold`), which come from the outline that
vision's `SegmentObjects` returns. The grasp is the `flat` strategy, and the carry is a chain of
straight MoveIt moves over an arc, so the cloth is lifted instead of dragged. The gripper opens even
when the carry fails, and a failed fold is retried once.

To try it on the robot, park facing the table with its edge about 16 cm in front of `base_link`, lay
the shirt flat and use option `-14` of `keyboard_input.py`: it does one fold at a time, or only looks
for the points. Both move the arm to `table_stare`. The points are drawn on `/manipulation/fold_points`.
Nothing checks that the cloth is in the gripper, so look before the next fold.

Straight down, the gripper reaches about 0.68 m from the robot. Farther out the hand leans back up to
`MAX_LEAN`, with the fingers closing across the reach so both tips touch the table together.
[`simulation/frida_gz_sim`](../../../simulation/frida_gz_sim/README.md#folding-a-t-shirt) folds a simulated T-shirt with it.

## Configuration

Every tuned number lives in [`config/pick_profiles.yaml`](config/pick_profiles.yaml) — pre-grasp
heights, descent distances and speeds, gripper settle times, and the flat and bowl strategies'
contact-force thresholds. Retuning is a YAML edit, not a code change.

Profiles are loaded and **validated at startup**, so a bad value fails at launch rather than
mid-descent with the arm in cartesian-velocity mode. Validation catches unknown and missing keys,
wrong types, a descent that resolves non-positive, a `jump_trip` above the hard ceiling, and a
force-guard timeout too short to cover the pre-grasp height.

The tip offsets stay ROS parameters because they are physical properties of the gripper:
`ee_link_offset` (−0.09 in the launch file), `rim_tip_offset`, `bowl_tip_offset` and
`geometric_tip_offset` (−`GRIPPER_REACH`, flange to fingertip). The gripper's dimensions live in
`frida_constants/manipulation_constants.py`.

`grasp_generator`'s `cylinder_diagonal` parameter (default `True`) replaces the top-down cylinder
grasps with a 45 degree one. The place then turns the gripper straight down, so the can hangs upright.

## Adding or tuning a pick behavior

- **Retune an existing behavior** — edit `pick_profiles.yaml`. No code, no rebuild.
- **New behavior, existing motion** — add a profile to the YAML, add its key to
  `classification.PICK_STRATEGY_KEYS` and `_STRATEGY_BY_OBJECT_NAME`, and add one line to
  `strategies.STRATEGIES` pointing at the class that serves it.
- **New motion algorithm** — add one class to `strategies.py` implementing
  `attempt(arm, candidate) -> PickOutcome`, then register it as above. Set `fallback_to_gpd: true`
  in its profile if a failed pick should be retried with GPD. It may only use `RobotArm`
  methods; if you need something the arm cannot do, add it to `robot/arm.py` first.

A profile whose key has no registered class fails at startup, not on the first pick of that type.

## Running

```bash
ros2 launch pick_and_place pick_and_place.launch.py                  # real robot
ros2 launch pick_and_place pick_and_place.launch.py use_sim_time:=true
```

Operator tools:

```bash
ros2 run pick_and_place keyboard_input.py                      # menu-driven pick/place/pour
ros2 run pick_and_place pick_benchmark.py --mode flat --trials 10
ros2 run pick_and_place pick_benchmark.py --mode object --method geometric --objects apple --place
ros2 run pick_and_place experiment_trial.py pick --method gpd --object apple
ros2 run pick_and_place generate_scenes.py
ros2 run pick_and_place scene_overlay.py --scene 1
ros2 run pick_and_place manipulation_client.py                 # pick an RViz clicked point
```

`pick_method` on `manipulation_core` selects the method for benchmarks: `auto` is the normal behavior, `gpd` forces GPD, and `geometric` turns off the GPD fallback through `PickRequest.gpd_fallback`, which overrides `fallback_to_gpd` in the profile. Flat, rim, bowl and peak picks keep their strategy with any value. The benchmark tools return it to `auto`. Results are in `manipulation/benchmarks/`.

Live phase state is published as action feedback (`execution_state`), e.g. `flat pose=0 alt=2/descend`.

## Testing

```bash
colcon build --symlink-install --packages-select frida_constants frida_interfaces pick_and_place
colcon test --packages-select pick_and_place && colcon test-result --verbose
```

Or directly, inside the container (pytest ships as a module, not a binary):

```bash
python3 -m pytest test/ -q      # 39 tests, 48 cases
```

No ROS graph and no hardware: the pipelines run against `FakeArm` / `FakePerception`.

`test/conftest.py` stubs sibling ROS packages *only* when they are not built, so a full workspace
tests against the real ones. Because `RobotArm` is a plain class rather than an ABC, the suite
asserts by introspection that `FakeArm` still covers its public surface -- that is what stops the
fakes drifting and the rest of the tests quietly becoming meaningless.

These pin decisions, not geometry. A green run means the logic still makes the same choices; it
says nothing about whether the arm reaches anything.
