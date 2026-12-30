"""Episode folders on disk: frames/NNNNNN.jpg + data.npz + meta.json."""

import json
import os
import zipfile

import cv2
import numpy as np

# What load() raises on a missing, truncated or empty episode
UNREADABLE = (OSError, ValueError, KeyError, EOFError, zipfile.BadZipFile)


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


def save(root: str, index: int, frames, stamps, joints, gripper, meta: dict) -> str:
    """Writes one episode; action[t] = state[t+1] (joints + gripper), last frame repeats."""
    path = episode_dir(root, index)
    os.makedirs(os.path.join(path, "frames"), exist_ok=True)
    for i, frame in enumerate(frames):
        # imwrite returns False on a full disk instead of raising
        if not cv2.imwrite(os.path.join(path, "frames", f"{i:06d}.jpg"), frame):
            raise OSError(f"could not write frame {i} in {path}")
    state = np.hstack([np.asarray(joints), np.asarray(gripper)[:, None]]).astype(
        np.float32
    )
    action = np.vstack([state[1:], state[-1:]])
    stamps = np.asarray(stamps, dtype=np.float64)
    np.savez(path + "/data.npz", t=stamps - stamps[0], state=state, action=action)
    with open(os.path.join(path, "meta.json"), "w") as f:
        json.dump({**meta, "frames": len(frames)}, f, indent=2)
    return path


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
