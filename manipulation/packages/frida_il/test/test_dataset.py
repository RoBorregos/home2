"""Marks, quality and frame selection; no ROS needed: pytest manipulation/packages/frida_il/test"""

import json
import os
import sys

import numpy as np
import pytest

PACKAGE = os.path.join(os.path.dirname(__file__), "..")
sys.path[:0] = [os.path.join(PACKAGE, "frida_il"), os.path.join(PACKAGE, "training")]
import episode_io  # noqa: E402
import to_lerobot  # noqa: E402

RATE = 15
TASK = "fold t-shirt"


def record(root, marks=None, stretch=1, **meta):
    """30 still frames, 90 moving, 60 still; stretch 2 is a replay at half speed."""
    index = episode_io.next_index(str(root))
    joint = np.concatenate([np.zeros(30), np.linspace(0, 1, 90), np.ones(60)])
    joint = np.repeat(joint, stretch)
    n = len(joint)
    joints = np.tile(joint[:, None], (1, 6))
    if marks is not None:
        meta["marks"] = marks
    episode_io.save(
        str(root),
        index,
        [np.zeros((4, 4, 3), np.uint8)] * n,
        np.arange(n) / RATE,
        joints,
        np.zeros(n),
        {"kind": "demo", "source": -1, "instruction": TASK, "rate": RATE, **meta},
    )
    return index


def chosen(root, fold=0):
    return {
        i: keep for i, _, keep in to_lerobot.select(str(root), "demo", TASK, 0.5, fold)
    }


def test_old_episode_keeps_two_still_seconds(tmp_path):
    record(tmp_path)
    keep = chosen(tmp_path)[0]
    assert keep[0] == 30 - to_lerobot.MARGIN
    assert 118 + 2 * RATE <= keep[-1] <= 120 + 2 * RATE


def test_folds_split_the_demo(tmp_path):
    record(tmp_path, marks=[60, 90, 180])
    folds = [chosen(tmp_path, n)[0] for n in (1, 2, 3)]
    assert folds[0][-1] == 59
    assert (folds[1][0], folds[1][-1]) == (60, 89)
    assert folds[2][0] == 90
    whole = chosen(tmp_path)[0]
    assert np.array_equal(np.concatenate(folds), whole)


def test_missing_mark_is_skipped(tmp_path):
    record(tmp_path, marks=[60])
    assert chosen(tmp_path, 1) and not chosen(tmp_path, 2)


def test_failed_is_left_out_and_can_be_restored(tmp_path):
    record(tmp_path)
    record(tmp_path, marks=[60])
    episode_io.set_quality(str(tmp_path), 1, "failed")
    assert list(chosen(tmp_path)) == [0]
    episode_io.set_quality(str(tmp_path), 1, "good")
    assert list(chosen(tmp_path)) == [0, 1]
    with open(tmp_path / "episode_0001" / "meta.json") as f:
        assert json.load(f)["marks"] == [60]


def test_replay_of_a_failed_demo_is_left_out(tmp_path):
    record(tmp_path)
    record(tmp_path, stretch=2, kind="replay", source=0)

    def replays():
        return list(to_lerobot.select(str(tmp_path), "replay", TASK, 1.0))

    ((_, _, keep),) = replays()
    assert keep[1] - keep[0] == 2  # back to the demo's speed
    still = (keep >= 240).sum() / RATE
    assert 1.8 < still < 2.2
    episode_io.set_quality(str(tmp_path), 0, "failed")
    assert replays() == []


def test_unknown_quality_changes_nothing(tmp_path):
    record(tmp_path)
    with pytest.raises(ValueError):
        episode_io.set_quality(str(tmp_path), 0, "meh")
    assert "quality" not in episode_io.list_episodes(str(tmp_path))[0]
