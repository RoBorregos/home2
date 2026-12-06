"""Synthetic-cloud tests for the door leaf angle (pure numpy)."""

import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from perception_3d.approach_door import leaf_angle  # noqa: E402

# Seen from in front of the doorway (base_link): the hinge ahead-right, the shut leaf toward +y
HINGE = np.array([1.27, -0.40, 0.0])
CLOSED = np.array([0.0, 1.0, 0.0])
TOWARD_ROBOT = np.array([-1.0, 0.0, 0.0])
WIDTH = 0.80
RNG = np.random.default_rng(3)


def _face(start, direction, lengths, heights):
    s, z = np.meshgrid(lengths, heights)
    points = start + s.reshape(-1, 1) * direction + z.reshape(-1, 1) * [0, 0, 1.0]
    return points + RNG.normal(scale=0.003, size=points.shape)


def _scene(angle, leaf=True):
    theta = np.radians(angle)
    along = np.cos(theta) * CLOSED + np.sin(theta) * TOWARD_ROBOT
    opening = np.cos(theta) * TOWARD_ROBOT - np.sin(theta) * CLOSED
    # The face toward the robot (at the origin): the back one, 4 cm behind, past ~70 deg
    face = 0.0 if opening @ -HINGE > 0 else -0.04
    heights = np.arange(0.2, 2.0, 0.02)
    parts = [
        # The wall either side of the doorway, and the floor
        _face(HINGE, CLOSED, np.arange(WIDTH + 0.05, 1.6, 0.01), heights),
        _face(HINGE, -CLOSED, np.arange(0.05, 0.8, 0.01), heights),
        _face(np.zeros(3), [1.0, 0, 0], np.arange(0.3, 2.0, 0.02), [0.0]),
    ]
    if leaf:
        parts.append(
            _face(HINGE + face * opening, along, np.arange(0.03, WIDTH, 0.01), heights)
        )
    return np.vstack(parts)


@pytest.mark.parametrize("angle", [30.0, 60.0, 85.0, 95.0])
@pytest.mark.parametrize("hinge_error", [0.0, 0.08])
def test_leaf_angle_comes_from_its_face_not_the_hinge_guess(angle, hinge_error):
    # A wider door than assumed puts the real hinge further along -closed
    guess = HINGE + hinge_error * CLOSED
    found, count = leaf_angle(_scene(angle), guess, CLOSED, WIDTH)
    assert found == pytest.approx(angle, abs=2.0)
    assert count >= 200


def test_no_leaf_angle_without_a_leaf():
    assert leaf_angle(_scene(30.0, leaf=False), HINGE, CLOSED, WIDTH) is None


# Odometry drift turns the shut line the robot remembers; the wall seen beside the doorway does not drift
@pytest.mark.parametrize("drift", [-6.0, 6.0])
def test_leaf_angle_is_taken_from_the_wall_not_the_remembered_shut_line(drift):
    turn = np.radians(drift)
    c, s = np.cos(turn), np.sin(turn)
    remembered = np.array(
        [c * CLOSED[0] - s * CLOSED[1], s * CLOSED[0] + c * CLOSED[1], 0.0]
    )
    found, _ = leaf_angle(_scene(60.0), HINGE + [0.03, 0.02, 0.0], remembered, WIDTH)
    assert found == pytest.approx(60.0, abs=1.5)


# A face 30 deg off the remembered shut line (a cabinet beside the door) is not taken for the wall
def test_leaf_angle_keeps_the_shut_line_when_the_face_beside_is_not_the_wall():
    turn = np.radians(30.0)
    cabinet = np.cos(turn) * CLOSED + np.sin(turn) * TOWARD_ROBOT
    heights = np.arange(0.2, 2.0, 0.02)
    scene = np.vstack(
        [
            _face(
                HINGE + (WIDTH + 0.15) * CLOSED,
                cabinet,
                np.arange(0.0, 0.6, 0.01),
                heights,
            ),
            _face(
                HINGE + 0.04 * TOWARD_ROBOT,
                TOWARD_ROBOT,
                np.arange(0.03, WIDTH, 0.01),
                heights,
            ),
        ]
    )
    found, _ = leaf_angle(scene, HINGE, CLOSED, WIDTH)
    assert found == pytest.approx(90.0, abs=1.5)
