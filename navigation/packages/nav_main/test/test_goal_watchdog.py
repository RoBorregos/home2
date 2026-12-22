import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from nav_main.goal_watchdog import STALLED, TIMED_OUT, GoalWatchdog  # noqa: E402


def make(now=100.0):
    return GoalWatchdog(now, stall_s=18.0, max_s=90.0, radius=0.5)


def test_blocked_robot_stalls():
    dog = make()
    dog.update(100.1, 0.0, 0.0)
    assert dog.expired(117.9) is None
    assert dog.expired(118.0) == STALLED


def test_backing_up_is_not_progress():
    dog = make()
    dog.update(100.1, 0.0, 0.0)
    for i in range(18):
        dog.update(101.0 + i, -0.3 if i % 2 else 0.0, 0.0)
    assert dog.expired(118.0) == STALLED


def test_moving_robot_only_hits_the_total_limit():
    dog = make()
    for i in range(90):
        dog.update(100.0 + i, 0.3 * i, 0.0)
        assert dog.expired(100.0 + i) is None
    assert dog.expired(190.0) == TIMED_OUT


def test_stall_counts_from_the_last_progress():
    dog = make()
    dog.update(100.0, 0.0, 0.0)
    dog.update(110.0, 1.0, 0.0)
    assert dog.expired(127.9) is None
    assert dog.expired(128.0) == STALLED


def test_no_position_at_all_still_expires():
    assert make().expired(118.0) == STALLED


def test_remaining():
    dog = make()
    assert dog.remaining(100.0) == 18.0
    assert dog.remaining(200.0) == 0.0
