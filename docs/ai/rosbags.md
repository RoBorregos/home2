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

The topics are in `task_manager/config/bag_topics.yaml`. Topics that nobody publishes are skipped.
Raw images, point clouds and audio are not recorded.

**Bags show people's faces. Don't upload them anywhere without their consent.**

## Disk

Recording stops, with a warning, when `logs/bags/` reaches 20 GB or less than 10 GB of disk is free.
Nothing is deleted automatically: copy old bags off the robot, then delete them.

```bash
rsync -a orin@<robot>:<checkout>/logs/bags/ ./bags/
```

## Use

- Look at it: open the `.mcap` files in [Foxglove](https://foxglove.dev).
- Summary: `ros2 bag info <run>/bag`
- Replay: `ros2 bag play <run>/bag --clock`. **Never replay on the robot's network**: the bag contains
  `/cmd_vel`. Add `--exclude-topics /cmd_vel` and use another `ROS_DOMAIN_ID`.
- If the robot lost power and `metadata.yaml` is missing: `ros2 bag reindex -s mcap <run>/bag`
