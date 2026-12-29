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
MARGIN = 5  # frames kept before the motion
HOLD = 2.0  # s kept after it, so the policy learns to stay still when it is done


def fold_range(marks: list, fold: int, frames: int) -> tuple[int, int]:
    """(first, end) frames of a fold, counted from 1; fold 0 is the whole episode."""
    if fold == 0:
        return 0, frames
    if fold > len(marks):
        raise ValueError(f"has {len(marks)} marks, fold {fold} needs {fold}")
    return ([0, *marks][fold - 1], min(marks[fold - 1], frames))


def pick_frames(state: np.ndarray, step: int, hold: int = MARGIN) -> np.ndarray:
    """Frames to keep: every step-th one, without the still start and only `hold` still ones at the end."""
    moving = np.abs(np.diff(state[:, :6], axis=0)).max(axis=1) > STILL / step
    moving |= np.diff(state[:, 6]) != 0
    if not moving.any():
        return np.array([], dtype=int)
    first, last = np.flatnonzero(moving)[[0, -1]]
    return np.arange(max(first - MARGIN, 0), min(last + hold, len(state) - 1) + 1, step)


def select(root: str, kind: str, task: str, speed: float, fold: int = 0):
    """Yields (index, state, frame numbers) of the usable episodes, and prints why the others are not."""
    for index in range(episode_io.next_index(root)):
        try:
            t, state, meta = episode_io.load(root, index)
        except (OSError, ValueError, KeyError) as e:
            print(f"skip {index}: unreadable ({e})")
            continue
        if meta["kind"] != kind or meta["instruction"].strip() != task:
            continue
        if meta.get("quality") == "failed":
            print(f"skip {index}: marked as failed")
            continue
        frames = os.path.join(episode_io.episode_dir(root, index), "frames")
        if not os.path.isdir(frames) or len(os.listdir(frames)) < len(state):
            print(f"skip {index}: frames missing, copy it again")
            continue
        step = 1
        if kind == "replay":
            # Replays were run at different speeds: bring them all to the same one
            try:
                demo_t, _, demo = episode_io.load(root, meta["source"])
            except (OSError, ValueError, KeyError):
                print(f"skip {index}: its demo {meta['source']} is missing")
                continue
            if demo.get("quality") == "failed":
                print(f"skip {index}: its demo {meta['source']} is marked as failed")
                continue
            ratio = speed * t[-1] / demo_t[-1]
            step = round(ratio)
            if step < 1 or abs(ratio - step) > 0.15 * step:
                print(
                    f"skip {index}: replayed at {demo_t[-1] / t[-1]:.0%}, cannot become {speed:.0%}"
                )
                continue
        try:
            first, end = fold_range(meta.get("marks", []), fold, len(state))
        except ValueError as e:
            print(f"skip {index}: {e}")
            continue
        keep = first + pick_frames(
            state[first:end], step, round(HOLD * meta["rate"] * step)
        )
        if len(keep) < 2:
            print(f"skip {index}: the arm never moved")
            continue
        yield index, state, keep


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", help="il_data folder")
    parser.add_argument("out", help="new folder for the dataset")
    parser.add_argument("--task", required=True, help="exact task text of the episodes")
    parser.add_argument("--kind", default="replay", choices=["replay", "demo"])
    parser.add_argument(
        "--speed", type=float, default=0.5, help="replay speed of the dataset"
    )
    parser.add_argument(
        "--exclude", type=int, nargs="*", default=[], help="episodes to leave out"
    )
    parser.add_argument(
        "--fold", type=int, default=0, help="only this fold, from 1 (default: all)"
    )
    args = parser.parse_args()
    if args.fold < 0:
        parser.error("--fold counts from 1")

    chosen = [
        e
        for e in select(args.root, args.kind, args.task, args.speed, args.fold)
        if e[0] not in args.exclude
    ]
    if not chosen:
        sys.exit(f"No usable {args.kind} with task '{args.task}'")

    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    _, _, meta = episode_io.load(args.root, chosen[0][0])
    first = cv2.imread(
        os.path.join(
            episode_io.episode_dir(args.root, chosen[0][0]), "frames", "000000.jpg"
        )
    )
    names = [*meta["joints"], "gripper"]
    vector = {"dtype": "float32", "shape": (7,), "names": names}
    dataset = LeRobotDataset.create(
        repo_id="frida/il",
        root=args.out,
        fps=round(meta["rate"]),
        robot_type="frida_xarm6",
        features={
            "observation.state": vector,
            "action": vector,
            "observation.images.wrist": {
                "dtype": "video",
                "shape": first.shape,
                "names": ["height", "width", "channels"],
            },
        },
    )
    for index, state, keep in chosen:
        frames = os.path.join(episode_io.episode_dir(args.root, index), "frames")
        # The action is the next kept state, so it has to be rebuilt after dropping frames
        for now, after in zip(keep, [*keep[1:], keep[-1]]):
            image = cv2.imread(os.path.join(frames, f"{now:06d}.jpg"))
            dataset.add_frame(
                {
                    "observation.state": state[now].astype(np.float32),
                    "action": state[after].astype(np.float32),
                    "observation.images.wrist": cv2.cvtColor(image, cv2.COLOR_BGR2RGB),
                    "task": args.task,
                }
            )
        dataset.save_episode()
        print(f"episode {index}: {len(keep)} of {len(state)} frames")
    dataset.finalize()
    print(f"{len(chosen)} episodes -> {args.out}")


if __name__ == "__main__":
    main()
