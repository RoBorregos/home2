# Task manager

New task managers are written as behaviour trees. Read this before writing or changing one;
Pick and Place (`scripts/pickandplace_task_manager.py`) is the reference. Paths are
relative to this folder, and Python modules such as `utils/bt.py` live in `task_manager/`.

## Layers

```mermaid
flowchart TD
    SPEC["Spec: config/tasks/&lt;task&gt;.json<br/>rules and venue names"] --> TM
    TM["Task manager: scripts/&lt;task&gt;_task_manager.py<br/>state, rules and tree"] --> BT["utils/bt.py<br/>leaves, loops, log, runner"]
    TM --> COMP["sm.composite: composite_tasks.py<br/>steps that combine areas"]
    TM --> AREAS["sm.vision, sm.nav, sm.manipulation, sm.hri<br/>one area each"]
    COMP --> AREAS
```

| Code | Goes in |
|---|---|
| Time limits, furniture, objects, offsets | The spec JSON |
| Order of steps, what to do next, what to skip | The task manager |
| A step that uses two or more areas and another task could reuse | `CompositeTasks` |
| One service, action or topic of one area | That area's `*_tasks.py`, with `@mockable` |

Check `CompositeTasks` before writing a multi-area step. If a similar one exists, add a
parameter to it instead of copying it into the task manager.

## Runtime (`utils/bt.py`)

A small layer over `py_trees`:

| Piece | Behaviour |
|---|---|
| `Action(name, fn)` | Leaf that calls `fn()` once. The first tick only announces it; the second runs it. |
| `sequence(name, *children)` | Runs children in order and stops at the first failure. |
| `optional(child)` | A failure of `child` does not fail the parent. |
| `ForEach(name, next_item, build, on_done)` | Builds and runs one subtree per item until `next_item()` returns `None`. |
| `RunLog` | Writes the result, duration and state after every leaf. |
| `TreeRunner(root, log, should_stop)` | Ticks the tree until it ends or `should_stop()` is true. |

What to know when using it:

- **A leaf succeeds** if `fn` returns `True`, `Status.EXECUTION_SUCCESS` or a tuple that
  starts with it. Anything else is a failure, including `None` and exceptions, so always return a status.
- **Leaves block.** `should_stop()` is checked between ticks, so the time limit does not
  interrupt a leaf that is already running. Long calls need their own timeout.
- **`ForEach` succeeds even if an item fails.** `on_done(item, ok)` must change the item's
  status; otherwise `next_item()` returns the same item forever.
- **Subtrees are built when their turn comes**, so `build(item)` can use the current state.
  For example, PPC adds the pour step only if the bowl was already placed.

## Example: Pick and Place

```text
pick_and_place
├── wait_start                     # button, then door; starts the clock
├── optional(perceive_table)
├── ForEach cleanup_loop           # pending objects, until cleanup_until_s
│   └── clean_<object>
│       ├── navigate_to_table
│       ├── ensure_gripper_empty
│       ├── pick_object
│       ├── optional(request_dishwasher_help)   # only before the first trip there
│       ├── navigate_to_placement
│       └── place_object
├── ForEach breakfast              # pending breakfast items
│   └── breakfast_<item>
│       ├── ensure_gripper_empty
│       ├── navigate_to_item_source
│       ├── pick_breakfast_item
│       ├── navigate_to_dining
│       ├── optional(request_milk_help)   # only milk, before its first pour
│       ├── optional(pour_into_bowl)   # only if its container was placed
│       └── place_breakfast_item
└── ForEach retry                  # pending items first, then skipped ones
```

An item goes `pending → picked → placed`. If its subtree fails it becomes `skipped`, gets
one more try in `retry`, and ends as `failed` if that fails too.

`help_timeout_s` in the spec sets how long FRIDA waits for a "yes" after each help request before it continues.

The file has four parts:

1. **State** (`PPCState`, `Item`): dataclasses with everything the task remembers. They must
   convert to JSON, because they are saved after every leaf.
2. **Task** (`PickAndPlace`): leaves, loop functions and `build_tree(start_at)`. It gets
   `sm`, `spec`, `state` and `clock` as arguments, so it can be tested with fakes.
3. **Node** (`PickAndPlaceTM`): ROS parameters, `SubtaskManager`, `RunLog` and `TreeRunner`.
4. **Spec** (`ppc.json`): the values that change with the rulebook or the venue.

## Debugging

`./run.sh --ppc` runs the whole task. To run only the task manager with other options:

```bash
ros2 run task_manager pickandplace_task_manager.py --ros-args \
  -p start_at:=breakfast -p mock_areas:=navigation,vision -p step:=true
```

| Parameter | Use |
|---|---|
| `start_at` | First phase to run: `start`, `cleanup`, `breakfast` or `retry` |
| `state_file` | Load a saved state; use it with `start_at` to continue a run. The clock starts again. |
| `mock_areas` | Areas to mock, separated by commas |
| `step` | Wait for Enter before each leaf; needs an interactive terminal |
| `spec_file` | Use another spec JSON |
| `log_dir` | Log folder, `~/.ros/ppc_runs` by default |

Each run creates `<log_dir>/<date>_<time>/` with:

- `run_log.jsonl`: one line per leaf with its name, result, duration and error detail.
- `state_<n>_<leaf>.json`: the state after that leaf, ready for `state_file`.

To run the task in simulation, see the [task simulator README](../simulation/frida_task_sim/README.md).

## Adding a task

1. Write `config/tasks/<task>.json` with the rules and venue names.
2. Define the state dataclasses and the task class with its leaves.
3. Move reusable multi-area steps to `CompositeTasks`.
4. Write `build_tree(start_at)` with one entry per phase, to test each phase alone.
5. Add the node with the same parameters as PPC and rebuild; `CMakeLists.txt` installs every
   script in `scripts/`.
6. Run it with every area mocked, then in simulation or by phase on the robot.

## GPSR is different

GPSR also uses `py_trees`, but with its own code in `task_manager/gpsr/`. Its tree is built
from the commands it hears, with retries, timeouts and a sequential fallback. Do not use it
as the template for tasks with a fixed flow.
