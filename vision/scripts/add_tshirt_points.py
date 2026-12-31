#!/usr/bin/env python3
"""Adds the 12 T-shirt points to the recorded episodes of one task (./run.sh manipulation --il --xbox), for to_lerobot.py.

Run it in the vision container, and again with --weights after training better ones:

  python3 /workspace/src/vision/scripts/add_tshirt_points.py --task "fold the left sleeve"
"""

import argparse
import json
import sys
from pathlib import Path

import cv2
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [
    str(REPO_ROOT / "vision/packages/vision_general/scripts"),
    str(REPO_ROOT / "manipulation/packages/frida_il/frida_il"),
    str(REPO_ROOT / "frida_constants"),
]
import episode_io  # noqa: E402
from frida_constants.vision_constants import TSHIRT_KEYPOINTS_MODEL  # noqa: E402
from models.tshirt_keypoints import TshirtKeypointDetector  # noqa: E402


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--task", required=True, help="exact task text of the episodes")
    parser.add_argument("--root", type=Path, default=REPO_ROOT / "il_data")
    parser.add_argument("--weights", default=TSHIRT_KEYPOINTS_MODEL)
    args = parser.parse_args()

    detector = TshirtKeypointDetector(
        str(REPO_ROOT / "docker/vision/trt_cache" / args.weights)
    )
    names = detector.names
    done = 0
    for meta in sorted(args.root.glob("episode_*/meta.json")):
        folder = meta.parent
        photos = sorted((folder / "fixed").glob("*.jpg"))
        if (
            not photos
            or json.loads(meta.read_text())["instruction"].strip() != args.task
        ):
            continue
        points = np.full((len(photos), len(names), 2), np.nan, np.float32)
        for i, photo in enumerate(photos):
            frame = cv2.imread(str(photo))
            for name, u, v, _ in detector.detect(frame):
                points[i, names.index(name)] = u / frame.shape[1], v / frame.shape[0]
        episode_io.save_points(str(folder), points, names, args.weights)
        done += 1
        seen = ~np.isnan(points[..., 0])
        print(f"{folder.name}: {seen.mean():.0%} of the points seen")
        never = [n for n, visible in zip(names, seen.any(axis=0)) if not visible]
        if never:
            print(f"  never seen: {', '.join(never)}")
    if not done:
        sys.exit(
            f"No episodes with RealSense frames and task '{args.task}' in {args.root}"
        )


if __name__ == "__main__":
    main()
