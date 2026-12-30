"""Fold points on a synthetic T-shirt outline (numpy and OpenCV only)."""

import sys
from pathlib import Path

import cv2
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from perception_3d.fold_geometry import (
    MAX_REACH,
    FoldNotFound,
    fold_points,
    hem_and_collar,
    longest_ends,
)

# Hem middle at the origin, collar at (0, 0.59)
HALF = [
    (0.225, 0),
    (0.225, 0.405),
    (0.3, 0.36),
    (0.38, 0.47),
    (0.225, 0.61),
    (0, 0.594),
]
SHIRT = np.array(HALF + [(-x, y) for x, y in HALF[-2::-1]])
COLLAR = np.array([0.0, 0.594])


def outline(corners, yaw=0.0, x=0.0, y=0.0):
    """Dense border of a polygon, as the camera gives it."""
    grid = np.zeros((400, 400), np.uint8)
    cv2.fillPoly(grid, [np.int32(np.round((np.array(corners) + 0.4) / 0.003))], 1)
    border = cv2.findContours(grid, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0][0]
    return (border[:, 0] * 0.003 - 0.4) @ turn(yaw).T + [x, y]


def turn(yaw):
    return np.array([[np.cos(yaw), -np.sin(yaw)], [np.sin(yaw), np.cos(yaw)]])


@pytest.mark.parametrize("yaw", np.arange(0.0, 6.2, 0.5))
def test_hem_and_collar_in_any_orientation(yaw):
    hem, collar = hem_and_collar(outline(SHIRT, yaw))
    assert np.linalg.norm(hem) < 0.03
    assert np.linalg.norm(collar - turn(yaw) @ COLLAR) < 0.03


def test_the_ends_of_a_folded_strip():
    strip = outline([(0, 0), (0.5, 0), (0.5, 0.2), (0, 0.2)])
    ends = sorted(longest_ends(strip), key=lambda p: p[0])
    assert np.allclose(ends, [(0, 0.1), (0.5, 0.1)], atol=0.02)


def test_the_first_fold_goes_from_the_hem_towards_the_collar():
    a, b = fold_points(outline(SHIRT, -np.pi / 2, x=0.2), 1)
    assert a[0] == pytest.approx(0.215, abs=0.03)
    assert b[0] > 0.6
    assert max(np.linalg.norm(a), np.linalg.norm(b)) <= MAX_REACH + 0.01


def test_a_shirt_too_far_away_is_rejected():
    with pytest.raises(FoldNotFound, match="cannot reach"):
        fold_points(outline(SHIRT, -np.pi / 2, x=0.6), 1)


def test_the_sleeve_fold_needs_the_fold_before():
    with pytest.raises(FoldNotFound, match="step 2"):
        fold_points(outline(SHIRT), 3)
