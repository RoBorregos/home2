"""Handover of the moving base from Nav2 to table_docker."""

import math
import threading
import time

import pytest

from nav_main.handover import BaseHandover, can_stop, faces_goal, same_face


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
