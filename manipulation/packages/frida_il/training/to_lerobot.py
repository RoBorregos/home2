#!/usr/bin/env python3
# /// script
# requires-python = ">=3.12"
# dependencies = ["lerobot[dataset]==0.7.1"]
# ///
"""Recorded episodes -> one LeRobot dataset. Runs outside ROS: uv run to_lerobot.py <il_data> <out> --task "pick apple"."""

import argparse
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "frida_il"))
import episode_io

STILL = 0.002  # rad per frame, below this the arm is not moving
MARGIN = 5  # frames kept before and after the motion
GRIPPER_TIME = 1.0  # s the gripper gets to open or close


def pick_frames(state: np.ndarray, step: int) -> np.ndarray:
    """Frames to keep: every step-th one, without the still start and end."""
    moving = np.abs(np.diff(state[:, :6], axis=0)).max(axis=1) > STILL / step
    moving |= np.diff(state[:, 6]) != 0
    if not moving.any():
        return np.array([], dtype=int)
    first, last = np.flatnonzero(moving)[[0, -1]]
    return np.arange(
        max(first - MARGIN, 0), min(last + MARGIN, len(state) - 1) + 1, step
    )


def cut_pauses(state: np.ndarray, keep: np.ndarray, rate: float) -> np.ndarray:
    """Drops the frames where the arm waits, common in teleoperated demos, or the policy learns to stop."""
    kept, since, limit = [], keep[0], MARGIN
    for k in keep:
        if state[k, 6] != state[since, 6]:
            since, limit = k, round(GRIPPER_TIME * rate)
        elif np.abs(state[k, :6] - state[since, :6]).max() > STILL:
            since, limit = k, max(MARGIN, limit - (k - since))
        if k - since <= limit:
            kept.append(k)
    return np.array(kept)


def load_points(root: str, indexes: list[int]):
    """(points per episode, their names) as policy inputs, ([], []) if no episode has them."""
    files = [
        os.path.join(episode_io.episode_dir(root, i), "points.npz") for i in indexes
    ]
    data = [np.load(f) if os.path.exists(f) else None for f in files]
    weights = {str(d["weights"]) if d else "no points" for d in data}
    if weights == {"no points"}:
        return [], []
    if len(weights) > 1:
        sys.exit(
            f"Points from {', '.join(sorted(weights))}: run add_tshirt_points.py again"
        )
    names = [f"{name}.{v}" for name in data[0]["names"] for v in ("x", "y", "seen")]
    return [episode_io.points_state(d["points"]) for d in data], names


def select(root: str, kind: str, task: str, speed: float, control: str):
    """Yields (index, state, frame numbers, rate) of the usable episodes, and prints why the others are not."""
    for index in range(episode_io.next_index(root)):
        try:
            t, state, meta = episode_io.load(root, index)
        except episode_io.UNREADABLE as e:
            print(f"skip {index}: unreadable ({e})")
            continue
        if meta["kind"] != kind or meta["instruction"].strip() != task:
            continue
        # Hand-guided demos show the hands and move unlike the arm does by itself
        if kind == "demo" and meta.get("control", "hand") != control:
            print(f"skip {index}: control is {meta.get('control', 'hand')}")
            continue
        folder = episode_io.episode_dir(root, index)
        # Episodes recorded without the RealSense have no fixed/
        folders = [
            f for f in ("frames", "fixed") if f in ("frames", *os.listdir(folder))
        ]
        if any(
            not os.path.isdir(os.path.join(folder, f))
            or len(os.listdir(os.path.join(folder, f))) < len(state)
            for f in folders
        ):
            print(f"skip {index}: frames missing, copy it again")
            continue
        uneven = episode_io.timing_problem(t, meta["rate"])
        if uneven:
            print(f"skip {index}: {uneven}")
            continue
        step = 1
        if kind == "replay":
            # Replays were run at different speeds: bring them all to the same one
            try:
                demo_t, _, _ = episode_io.load(root, meta["source"])
            except episode_io.UNREADABLE:
                print(f"skip {index}: its demo {meta['source']} is missing or broken")
                continue
            ratio = speed * t[-1] / demo_t[-1]
            step = round(ratio)
            if step < 1 or abs(ratio - step) > 0.15 * step:
                print(
                    f"skip {index}: replayed at {demo_t[-1] / t[-1]:.0%}, cannot become {speed:.0%}"
                )
                continue
        keep = pick_frames(state, step)
        if len(keep) < 2:
            print(f"skip {index}: the arm never moved")
            continue
        if kind == "demo":
            keep = cut_pauses(state, keep, meta["rate"])
        yield index, state, keep, meta["rate"]


def one_rate(chosen) -> int:
    """A dataset has a single fps: mixed rates would play some demos at the wrong speed."""
    rates = {rate: index for index, _, _, rate in chosen}
    if len(rates) > 1:
        sys.exit(f"Episodes with different rate {rates} (Hz: episode): use --exclude")
    return round(next(iter(rates)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", help="il_data folder")
    parser.add_argument("out", help="new folder for the dataset")
    parser.add_argument("--task", required=True, help="exact task text of the episodes")
    parser.add_argument("--kind", default="replay", choices=["replay", "demo"])
    parser.add_argument(
        "--control",
        default="xbox",
        choices=["xbox", "hand", "none"],
        help="how the demos of --kind demo were recorded",
    )
    # Same default as replay_speed in demo_recorder. Frames can be dropped but not
    # invented, so replays faster than this are skipped
    parser.add_argument(
        "--speed", type=float, default=0.5, help="replay speed of the dataset"
    )
    parser.add_argument(
        "--exclude", type=int, nargs="*", default=[], help="failed episodes"
    )
    args = parser.parse_args()

    chosen = [
        e
        for e in select(args.root, args.kind, args.task, args.speed, args.control)
        if e[0] not in args.exclude
    ]
    if not chosen:
        sys.exit(f"No usable {args.kind} with task '{args.task}'")
    fps = one_rate(chosen)
    indexes = [e[0] for e in chosen]
    fixed = [
        i
        for i in indexes
        if os.path.isdir(os.path.join(episode_io.episode_dir(args.root, i), "fixed"))
    ]
    if fixed and fixed != indexes:
        missing = sorted(set(indexes) - set(fixed))
        sys.exit(f"No RealSense in {missing}: leave them out with --exclude")
    points, point_names = load_points(args.root, indexes)
    if fixed and not points:
        print("No T-shirt points in these episodes, see add_tshirt_points.py")

    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    _, _, meta = episode_io.load(args.root, chosen[0][0])
    first = cv2.imread(
        os.path.join(
            episode_io.episode_dir(args.root, chosen[0][0]), "frames", "000000.jpg"
        )
    )
    names = [*meta["joints"], "gripper"]
    vector = {"dtype": "float32", "shape": (7,), "names": names}
    # ACT needs every camera at the same size
    camera = {
        "dtype": "video",
        "shape": first.shape,
        "names": ["height", "width", "channels"],
    }
    features = {
        "observation.state": vector,
        "action": vector,
        "observation.images.wrist": camera,
    }
    if fixed:
        features["observation.images.fixed"] = camera
    if points:
        features["observation.environment_state"] = {
            "dtype": "float32",
            "shape": (len(point_names),),
            "names": point_names,
        }
    dataset = LeRobotDataset.create(
        repo_id="frida/il",
        root=args.out,
        fps=fps,
        robot_type="frida_xarm6",
        features=features,
    )
    for n, (index, state, keep, _) in enumerate(chosen):
        folder = episode_io.episode_dir(args.root, index)
        # The action is the next kept state, so it has to be rebuilt after dropping frames
        for now, after in zip(keep, [*keep[1:], keep[-1]]):
            image = cv2.imread(os.path.join(folder, "frames", f"{now:06d}.jpg"))
            row = {
                "observation.state": state[now].astype(np.float32),
                "action": state[after].astype(np.float32),
                "observation.images.wrist": cv2.cvtColor(image, cv2.COLOR_BGR2RGB),
                "task": args.task,
            }
            if fixed:
                image = cv2.imread(os.path.join(folder, "fixed", f"{now:06d}.jpg"))
                image = cv2.resize(
                    image, first.shape[1::-1], interpolation=cv2.INTER_AREA
                )
                row["observation.images.fixed"] = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
            if points:
                row["observation.environment_state"] = points[n][now]
            dataset.add_frame(row)
        dataset.save_episode()
        print(f"episode {index}: {len(keep)} of {len(state)} frames")
    dataset.finalize()
    print(f"{len(chosen)} episodes -> {args.out}")


if __name__ == "__main__":
    main()
