"""Episode folders on disk: frames/NNNNNN.jpg + data.npz + meta.json; with the RealSense also fixed/*.jpg, depth/*.png (mm) and points.npz."""

import json
import os
import shutil
import zipfile

import cv2
import numpy as np

# What load() raises on a missing, truncated or empty episode
UNREADABLE = (OSError, ValueError, KeyError, EOFError, zipfile.BadZipFile)
MAX_GAP = 0.3  # s between frames; LeRobot assumes they are evenly spaced


def episode_dir(root: str, index: int) -> str:
    return os.path.join(root, f"episode_{index:04d}")


def next_index(root: str) -> int:
    """First unused episode index under root."""
    os.makedirs(root, exist_ok=True)
    used = [
        int(name.split("_")[1])
        for name in os.listdir(root)
        if name.startswith("episode_") and name.split("_")[1].isdigit()
    ]
    return max(used, default=-1) + 1


def last_index(root: str, kind: str = "demo") -> int:
    """Newest saved episode of a kind, -1 if none."""
    found = -1
    for index in range(next_index(root)):
        try:
            with open(os.path.join(episode_dir(root, index), "meta.json")) as f:
                if json.load(f).get("kind") == kind:
                    found = index
        except UNREADABLE:
            continue
    return found


def save(
    root: str, index: int, frames, stamps, joints, gripper, meta: dict, fixed=()
) -> str:
    """Writes one episode; action[t] = state[t+1] (joints + gripper), last frame repeats; fixed = RealSense (JPEG, depth PNG) bytes."""
    path = episode_dir(root, index)
    try:
        _write(path, frames, stamps, joints, gripper, meta, fixed)
    except Exception:
        shutil.rmtree(path, ignore_errors=True)  # half an episode is not training data
        raise
    return path


def _write(path: str, frames, stamps, joints, gripper, meta: dict, fixed):
    os.makedirs(os.path.join(path, "frames"))
    for i, frame in enumerate(frames):
        # imwrite returns False on a full disk instead of raising
        if not cv2.imwrite(os.path.join(path, "frames", f"{i:06d}.jpg"), frame):
            raise OSError(f"could not write frame {i}")
    for i, images in enumerate(fixed):
        for name, image in zip(("fixed/{:06d}.jpg", "depth/{:06d}.png"), images):
            file = os.path.join(path, name.format(i))
            os.makedirs(os.path.dirname(file), exist_ok=True)
            with open(file, "wb") as f:
                f.write(image)
    state = np.hstack([np.asarray(joints), np.asarray(gripper)[:, None]]).astype(
        np.float32
    )
    action = np.vstack([state[1:], state[-1:]])
    stamps = np.asarray(stamps, dtype=np.float64)
    np.savez(path + "/data.npz", t=stamps - stamps[0], state=state, action=action)
    with open(os.path.join(path, "meta.json"), "w") as f:
        json.dump({**meta, "frames": len(frames)}, f, indent=2)


def load(root: str, index: int):
    """(t, state, meta) of one episode, without the frames."""
    path = episode_dir(root, index)
    data = np.load(os.path.join(path, "data.npz"))
    with open(os.path.join(path, "meta.json")) as f:
        meta = json.load(f)
    t, state = data["t"], data["state"]
    if len(t) < 2 or len(t) != len(state):
        raise ValueError("data.npz has no usable rows")
    return t, state, meta


def save_points(path: str, points, names: list[str], weights: str):
    """T-shirt points of each RealSense frame of one episode: x, y from 0 to 1, NaN if not seen."""
    np.savez(
        os.path.join(path, "points.npz"), points=points, names=names, weights=weights
    )


def points_state(points: np.ndarray) -> np.ndarray:
    """(frames, points, xy) -> policy input: x, y, seen per point; a hidden point keeps its last position, 0 before the first."""
    seen = ~np.isnan(points[..., 0])
    state = np.zeros((*seen.shape, 3), np.float32)
    last = np.zeros((seen.shape[1], 2), np.float32)
    for i, visible in enumerate(seen):
        last[visible] = points[i, visible]
        state[i] = np.column_stack([last, visible])
    return state.reshape(len(points), -1)


def timing_problem(t, rate: float) -> str:
    """Why these frame times cannot be played at `rate`, '' if they can."""
    gap, real = np.diff(t).max(), (len(t) - 1) / (t[-1] - t[0])
    if gap > MAX_GAP or abs(real / rate - 1) > 0.1:
        return f"uneven timing ({real:.1f} of {rate:.0f} Hz, gap of {gap:.2f} s)"
    return ""


def list_episodes(root: str) -> list[dict]:
    """Saved episodes, newest first: the meta.json plus the index and how far each joint moved (rad)."""
    episodes = []
    for index in range(next_index(root) - 1, -1, -1):
        try:
            t, state, meta = load(root, index)
        except UNREADABLE:
            continue  # missing, or still being written
        episodes.append(
            {
                **meta,
                "index": index,
                "seconds": round(float(t[-1]), 1),
                "moved": [round(float(m), 3) for m in np.ptp(state[:, :6], axis=0)],
                "grips": int(np.abs(np.diff(state[:, 6])).sum()),
            }
        )
    return episodes
