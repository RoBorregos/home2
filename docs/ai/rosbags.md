# Rosbags of task runs

```bash
./run.sh --ppc --bag         # topics + RGB at 5 Hz
./run.sh --ppc --bag-depth   # same + depth at 2 Hz
```

Works with every task. Without the flags nothing is recorded. The recorder runs in the `integration`
container and never stops the task: if it fails, the task goes on without a bag.

Each run is saved on the main Orin in `logs/bags/<task>_<date>_<time>/`:

| File | Content |
| --- | --- |
| `bag/` | MCAP files, one per minute |
| `run.json` | Task, commit, branch, start, end, exit code, why recording stopped |
| `recorder.log` | Output of `ros2 bag record` |

The bag closes when the task ends or with `./run.sh --stop`. Closing the `screen` session does not stop
the task, so it keeps recording.

The topics are in `task_manager/config/bag_topics.yaml`. Topics that nobody publishes are skipped.
Raw images, point clouds and audio are not recorded.

**Bags show people's faces. Don't upload them anywhere without their consent.**

## Cost

Measured on the main Orin with the ZED on and no task running:

| | Camera data | ZED CPU | Recorder CPU | Camera rate |
| --- | --- | --- | --- | --- |
| Not recording | - | 52% of a core | - | not measured |
| `--bag` | 32 MB/min | 62% | 8% | 30 Hz |
| `--bag-depth` | 52 MB/min | 119% | 13% | **27 Hz** |

`--bag-depth` slows the camera a little, so use it to debug perception, not in timed runs.

## Disk

Recording stops, with a warning, when `logs/bags/` reaches 20 GB or less than 10 GB of disk is free.
Nothing is deleted automatically: copy old bags off the robot, then delete them.

```bash
rsync -a orin@<robot>:<checkout>/logs/bags/ ./bags/
```

## View it in Foxglove

1. Copy the run to your laptop: `scp -r orin@<robot>:<checkout>/logs/bags/<run> ~/bags/`
2. Open <https://app.foxglove.dev> in Chrome and sign in. A free account is enough.
3. Click the Foxglove logo (top left) > **Open local file(s)...** and select all the `.mcap` files in `<run>/bag/`.
   Opening a local file does not upload it.
4. Click the layout name (top right) > **Create new layout**. Foxglove reuses the last layout, so a new bag
   can look empty with "Image topic does not exist".
5. Add panels with the **Add panel** button, to the right of the layout name. Click a panel's settings icon to
   change its topic in the left sidebar.
6. Press play at the bottom, or drag the time bar. All the panels move together.

| Panel | What to set | What it shows |
| --- | --- | --- |
| Image | Topic: `/bag/rgb/compressed` | Camera |
| Log | Nothing | Logs of all the nodes (`/rosout`) |
| 3D | Nothing | Robot frames (TF) |
| Plot | Y-value: `/joint_states.position[1]` | A joint, counting from 0 |
| Raw Messages | Any topic | The message as text |

The **Topics** tab on the left lists what the bag has. Foxglove cannot show `/bag/depth/compressedDepth`
("The source image could not be decoded"): the depth is fine, but it has to be read with ROS.

## Use

- Look at it: see [View it in Foxglove](#view-it-in-foxglove).
- Summary: `ros2 bag info <run>/bag`
- Replay: `ros2 bag play <run>/bag --clock`. **Never replay on the robot's network**: the bag contains
  `/cmd_vel`. Add `--exclude-topics /cmd_vel` and use another `ROS_DOMAIN_ID`.
- Foxglove may not decode the `_action/status` topics, because their definition is not stored in the bag. ROS can.
- If the robot lost power and `metadata.yaml` is missing: `ros2 bag reindex -s mcap <run>/bag`
