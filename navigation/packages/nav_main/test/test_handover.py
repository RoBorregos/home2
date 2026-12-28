"""Handover of the moving base from Nav2 to table_docker."""

import math
import os
import sys
import threading
import time
from types import SimpleNamespace

import numpy as np
import pytest

ROOT = os.path.join(os.path.dirname(__file__), "..")
sys.path[:0] = [ROOT, os.path.join(ROOT, "scripts")]
from table_docker import TableDocker  # noqa: E402
from nav_main.handover import BaseHandover, can_stop, faces_goal, same_face  # noqa: E402


def ask(handover, timeout=1.0):
    out = []
    thread = threading.Thread(target=lambda: out.append(handover.request(timeout)))
    thread.start()
    return thread, out


def driving():
    handover, cancelled = BaseHandover(), threading.Event()
    handover.open()
    handover.driving(cancelled.set)
    return handover, cancelled


def test_base_is_given_only_after_nav2_stopped():
    handover, cancelled = driving()
    thread, out = ask(handover)
    assert cancelled.wait(1.0)
    time.sleep(0.05)
    assert out == []  # Nav2 has not let go yet
    assert handover.goal_ended(stopped=True)
    handover.close()  # must not take back what was given
    thread.join()
    assert out == [True]


def test_goal_that_fails_meanwhile_keeps_the_base():
    handover, cancelled = driving()
    thread, out = ask(handover)
    assert cancelled.wait(1.0)
    assert not handover.goal_ended(stopped=False)
    thread.join()
    assert out == [False]


def test_late_answer_is_not_a_handover():
    handover, _ = driving()
    assert not handover.request(0.01)
    assert not handover.goal_ended(stopped=True)


@pytest.mark.parametrize("state", ["never opened", "no goal", "goal ended", "closed"])
def test_no_handover_without_a_goal_being_driven(state):
    handover = BaseHandover()
    if state != "never opened":
        handover.open()
    if state != "no goal":
        handover.driving(lambda: pytest.fail("cancelled"))
    if state == "goal ended":
        assert not handover.goal_ended(stopped=True)
    if state == "closed":
        handover.close()
    assert not handover.request(0.01)


def flat(x, turn=0.0, y=0.0, half=0.5):
    n = (math.cos(turn), math.sin(turn))
    return {
        "normal": n,
        "centroid": (x, y),
        "p1": (x + n[1] * half, y - n[0] * half),
        "p2": (x - n[1] * half, y + n[0] * half),
    }


def test_same_face():
    assert same_face(flat(1.0), flat(1.03, math.radians(3)))
    assert same_face(flat(1.0), flat(1.0, y=0.3))  # another part of the same edge
    assert not same_face(flat(1.0), flat(1.10))
    assert not same_face(flat(1.0), flat(1.0, math.radians(10)))
    disc = {**flat(1.0), "center": (1.4, 0.0), "radius": 0.4}
    assert not same_face(flat(1.0), disc)
    assert same_face(disc, {**disc, "center": (1.43, 0.0)})


def test_faces_goal():
    goal = (0.0, 0.0, 0.0)
    assert faces_goal(flat(0.6), goal)
    assert not faces_goal(flat(2.0), goal)  # beyond the goal's surface
    assert not faces_goal(flat(0.6, math.radians(60)), goal)
    assert not faces_goal(flat(0.6, y=1.0), goal)  # furniture beside it
    assert not faces_goal(flat(-0.6), goal)
    disc = {**flat(0.6), "center": (1.0, 0.1), "radius": 0.4}
    assert faces_goal(disc, goal)
    assert not faces_goal({**disc, "center": (1.0, 0.8)}, goal)


def test_can_stop():
    assert can_stop(0.5, 0.6)
    assert not can_stop(0.5, 0.4)
    assert can_stop(0.0, 0.2)


def pose(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]), np.array([x, y, 0.0])


class Docker:
    """The part of table_docker that looks for the surface."""

    _in_view, _scan_points = TableDocker._in_view, TableDocker._scan_points
    _seen_from, _fit_line_face = TableDocker._seen_from, TableDocker._fit_line_face
    max_detect_range, frontal_fov = 1.5, math.radians(70)
    footprint = [[0.325, 0.25], [0.325, -0.25], [-0.325, -0.25], [-0.325, 0.25]]
    ransac_iters, ransac_thresh, ransac_min_inliers = 200, 0.02, 10

    def __init__(self, robot):
        self._base_in_odom_at = lambda _: robot


def scan_of_walls(robot, wall_x, side_y):
    """What a lidar at `robot` sees of a table edge at x=wall_x and a longer wall at y=side_y."""
    (R, t), angles = robot, np.arange(-math.pi, math.pi, math.radians(0.5))
    ranges = []
    for a in angles:
        d = (R @ np.array([math.cos(a), math.sin(a), 0.0]))[:2]
        hits = [np.inf]
        if d[0] > 1e-6 and abs(t[1] + (wall_x - t[0]) / d[0] * d[1]) < 0.6:
            hits.append((wall_x - t[0]) / d[0])
        if d[1] < -1e-6:
            hits.append((side_y - t[1]) / d[1])
        ranges.append(min(hits))
    return SimpleNamespace(ranges=ranges, angle_min=-math.pi, angle_increment=math.radians(0.5), range_min=0.05)


@pytest.mark.parametrize("robot", [(0.0, 0.0, 0.0), (-0.6, 0.3, -0.9), (-0.8, -0.2, 0.7)])
def test_surface_is_the_one_ahead_of_the_goal_from_anywhere(robot):
    robot, goal = pose(*robot), pose(0.0, 0.0, 0.0)
    docker = Docker(robot)
    points = docker._scan_points(scan_of_walls(robot, 0.7, -1.2), True)
    face = docker._fit_line_face(*[docker._seen_from(points, None, goal)] * 2)
    assert face["normal"] @ np.array([1.0, 0.0]) > 0.999
    assert abs(face["normal"] @ face["centroid"] - 0.7) < 0.02
