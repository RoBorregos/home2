# frida_il

Imitation-learning demos for FRIDA's xArm: move the arm by hand (teach mode), record the ZED, joints and gripper, then replay the demo so the ZED records it without your hands in view.

## Run

On the robot, everything at once (ZED, arm driver, recorder and panel; it builds itself when needed, logs in `docker/manipulation/log/il`):

```bash
./run.sh --il
```

Lock the arm in the panel before Ctrl+C: stopping the recorder does not leave manual mode.

Or each part on its own:

```bash
ros2 launch frida_il demo_recorder.launch.py                      # robot: teach mode on
ros2 launch frida_il demo_recorder.launch.py teach_mode:=false use_sim_time:=true joint_topic:=/joint_states   # sim
ros2 run frida_il il_cli.py                                       # keyboard, optional
```

## Panel

The launch also serves a browser panel on port 8090 (`ui:=false` to skip it): live ZED, arm state, free/lock the arm, record, replay at 25-100% speed, stop a replay, and watch saved episodes and mark them good or failed. It has no login and moves the arm, so it only listens on the robot itself; from a laptop open a tunnel and then http://localhost:8091 (8090 is often taken by VS Code's port forwarding):

```bash
ssh -L 8091:localhost:8090 orin@<robot>
```

Neither a replay nor "Ir a la pose inicial" avoids obstacles: the arm goes straight to its target. "Detener brazo" is not an e-stop. The start pose is the `start_pose` parameter, a name from `xarm_configurations.py` (default `table_stare`).

For a task with several folds:

1. Go to the start pose and start recording.
2. Press "Terminé el doblez" when each fold is released, the last one included.
3. Return to the start pose, stay still for 2 s and save.
4. Mark the demo as good or failed.

## Keyboard

| Key | Does |
|---|---|
| `i` | Set the task instruction saved with the next demos |
| `s` | Teach mode (xArm mode 2) and start recording |
| `m` | End of a fold |
| `h` | Open the gripper and go to the start pose |
| `g` | Toggle the gripper (recorded as part of the action) |
| `e` | Stop, save, back to mode 1 |
| `d` | Drop the running demo, back to mode 1 |
| `r` | Replay the last demo in mode 1 and record it as a `replay` episode |

Nothing else may command the arm while recording: stop the pick pipeline first.

## Data

`data_dir/episode_NNNN/`: `frames/*.jpg` (`image_width` wide, default 320, camera aspect kept), `meta.json` (`kind` demo/replay, `source`, `instruction`, `rate`, `marks`, `quality`) and `data.npz`:

- `t` (s from the first frame), `state` = 6 joints (rad) + gripper (0 open, 1 closed)
- `action[t] = state[t+1]`: the next joint targets and gripper command
- `marks`: first frame after each fold; `quality`: `good`, `failed` or empty. Older episodes have neither and still work

Train on the `replay` episodes: same motion, no human in the frame.

## Dataset for training

Needs Python 3.12 and no ROS; `uv` installs LeRobot the first time.

```bash
uv run manipulation/packages/frida_il/training/to_lerobot.py il_data il_data/lerobot_apple --task "pick apple"
```

It takes the replays of that exact task, brings 25% and 50% replays to the same speed (`--speed`, default 0.5), cuts the still start, keeps up to 2 s of the still end so the policy learns to stop, and skips broken and failed episodes. `--exclude 8 10` leaves out others.

`--fold 2` exports only the second fold of each episode, from the same recordings. `--kind demo` uses the demos themselves, for those recorded without hands in view.
