# frida_il

Imitation-learning demos for FRIDA's xArm: move the arm by hand (teach mode), record the ZED, joints and gripper, then replay the demo so the ZED records it without your hands in view.

## Run

```bash
ros2 launch frida_il demo_recorder.launch.py                      # robot: teach mode on
ros2 launch frida_il demo_recorder.launch.py teach_mode:=false use_sim_time:=true joint_topic:=/joint_states   # sim
ros2 run frida_il il_cli.py                                       # keyboard
```

| Key | Does |
|---|---|
| `i` | Set the task instruction saved with the next demos |
| `s` | Teach mode (xArm mode 2) and start recording |
| `g` | Toggle the gripper (recorded as part of the action) |
| `e` | Stop, save, back to mode 1 |
| `d` | Drop the running demo, back to mode 1 |
| `r` | Replay the last demo in mode 1 and record it as a `replay` episode |

Nothing else may command the arm while recording: stop the pick pipeline first.

## Data

`data_dir/episode_NNNN/`: `frames/*.jpg` (`image_width` wide, default 320, camera aspect kept), `meta.json` (`kind` demo/replay, `source`, `instruction`, `rate`) and `data.npz`:

- `t` (s from the first frame), `state` = 6 joints (rad) + gripper (0 open, 1 closed)
- `action[t] = state[t+1]`: the next joint targets and gripper command

Train on the `replay` episodes: same motion, no human in the frame.
