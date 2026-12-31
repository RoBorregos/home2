# frida_il

Imitation-learning demos for FRIDA's xArm: move the arm by hand (teach mode), record the ZED, joints and gripper, then replay the demo so the ZED records it without your hands in view.

## Run

On the robot, everything at once (ZED, arm driver, recorder and panel; it builds itself when needed, logs in `docker/manipulation/log/il`):

```bash
./run.sh manipulation --il
```

Lock the arm in the panel before Ctrl+C: stopping the recorder does not leave manual mode.

With the Xbox controller (USB, on the Orin) instead of your hands, also recording the fixed RealSense:

```bash
./run.sh manipulation --il --xbox
```

Hold View + Menu to take control ([buttons and `min_height`](../../README.md#submodules--pull-before-building)). Write the task in the panel, then tap A to record and again to save, or hold A + B 1 s to discard. Control stays on between demos: **turn it off (View + Menu) before reaching in**. That also ends the running demo, and a demo dropped for bad data turns it off by itself. Ctrl+C loses a demo that is not saved yet. These demos have no hands in view, so they need no replay.

Or each part on its own:

```bash
ros2 launch frida_il demo_recorder.launch.py                      # robot: teach mode on
ros2 launch frida_il demo_recorder.launch.py teach_mode:=false use_sim_time:=true joint_topic:=/joint_states   # sim
ros2 run frida_il il_cli.py                                       # keyboard, optional
```

## Panel

The launch also serves a browser panel on port 8090 (`ui:=false` to skip it): live ZED, arm state, free/lock the arm, record, replay at 25-100% speed, stop a replay, and watch saved episodes. It has no login and moves the arm, so it only listens on the robot itself; from a laptop open a tunnel and then http://localhost:8091 (8090 is often taken by VS Code's port forwarding):

```bash
ssh -L 8091:localhost:8090 orin@<robot>
```

A replay does not avoid obstacles: it goes straight to the demo start first. "Stop replay" is not an e-stop. It starts with the gripper as the demo did, so it may drop what it holds.

## Keyboard

| Key | Does |
|---|---|
| `i` | Set the task instruction saved with the next demos |
| `s` | Teach mode (xArm mode 2) and start recording, asks first |
| `c` / `o` | Close / open the gripper (recorded as part of the action); needed once before the first demo, since its state cannot be read |
| `e` | Stop, save, back to mode 1 |
| `d` | Drop the running demo, back to mode 1 |
| `r` | Replay the last demo in mode 1 and record it as a `replay` episode, asks first; any key stops it |

Nothing else may command the arm while recording: stop the pick pipeline first. A recording is dropped on its own if the images, the joints or the arm state stop arriving, the xArm reports an error or it leaves its mode. The arm then locks where it is, except after an error or without its state: lock it from the panel or with `d`.

## Data

`data_dir/episode_NNNN/`: `frames/*.jpg` (`image_width` wide, default 320, camera aspect kept), `meta.json` (`kind` demo/replay, `control` hand/xbox/none, `source`, `instruction`, `rate`) and `data.npz`:

- `t` (s from the first frame), `state` = 6 joints (rad) + gripper (0 open, 1 closed)
- `action[t] = state[t+1]`: the next joint targets and gripper command

Train on the `replay` episodes: same motion, no human in the frame. With the Xbox controller, on the demos themselves.

Xbox episodes also have the RealSense in `fixed/*.jpg` and `depth/*.png` (mm, aligned to color, 0 = no reading; intrinsics in `meta.json`). Mount the camera for good before recording: moving it makes the old episodes useless.

## Dataset for training

Needs Python 3.12 and no ROS; `uv` installs LeRobot the first time.

```bash
uv run manipulation/packages/frida_il/training/to_lerobot.py il_data il_data/lerobot_apple --task "pick apple"
```

It takes the replays of that exact task, brings 25% and 50% replays to the same speed (`--speed`, default 0.5 like the recorder's `replay_speed`; faster replays are skipped, so use `--speed 1` for 100% ones), cuts the still start and end, and skips broken or unevenly timed episodes. Leave out failed ones with `--exclude 8 10`.

For T-shirt folds, one task text per fold, first add the 12 points in the vision container (again after training better weights), then convert:

```bash
python3 /workspace/src/vision/scripts/add_tshirt_points.py --task "fold the left sleeve"
uv run manipulation/packages/frida_il/training/to_lerobot.py il_data il_data/lerobot_left_sleeve --task "fold the left sleeve" --kind demo
```

It adds the RealSense as `observation.images.fixed` and the points as `observation.environment_state` (x, y from 0 to 1 and seen, per point), and cuts the pauses. `--kind demo` takes the Xbox demos only (`--control hand` for the hand-guided ones). Copy that folder to the training computer, which only needs `lerobot[dataset,training]==0.7.1`:

```bash
lerobot-train --dataset.repo_id=frida/il --dataset.root=lerobot_left_sleeve --policy.type=act --policy.push_to_hub=false --output_dir=train_left_sleeve
```
