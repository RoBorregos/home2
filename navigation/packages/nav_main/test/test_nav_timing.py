import os
import sys
import threading
from types import SimpleNamespace as Reply

import pytest

ROOT = os.path.join(os.path.dirname(__file__), "..")
sys.path[:0] = [ROOT, os.path.join(ROOT, "scripts")]
from nav_central import HANDED_OVER, Nav_Central  # noqa: E402
from nav_main.handover import BaseHandover  # noqa: E402
from nav_main.idle_pause import IdlePause  # noqa: E402
from nav_main.phase_timer import PhaseTimer, summary  # noqa: E402


class Clock:
    now = 0.0

    def __call__(self):
        return self.now


@pytest.fixture
def clock():
    return Clock()


def test_phases_of_a_goal(clock):
    timer = PhaseTimer(clock)
    timer.begin("goal")
    with timer.phase("undock"):
        clock.now += 1.0
    timer.goal_sent()
    clock.now += 0.5
    timer.path_received()
    clock.now += 4.0
    timer.path_received()  # replanning is part of the drive
    timer.recoveries(1)
    clock.now += 6.0
    timer.goal_ended()
    report = timer.finish(True)
    assert report["phases"] == {"undock": 1.0, "plan": 0.5, "drive": 10.0}
    assert (report["total"], report["not_driving"]) == (11.5, 1.5)
    assert (report["attempts"], report["recoveries"]) == (1, 1)
    assert "not_driving=1.50s" in summary(report)


def test_retry_wait_counts_as_not_driving(clock):
    timer = PhaseTimer(clock)
    timer.begin("goal")
    for _ in range(2):
        timer.goal_sent()
        timer.path_received()
        clock.now += 3.0
        timer.goal_ended()
        clock.now += 2.0
    report = timer.finish(False)
    assert (report["attempts"], report["not_driving"]) == (2, 4.0)


def test_time_stopped_while_driving(clock):
    timer = PhaseTimer(clock)
    timer.begin("goal")
    timer.speed(0.0, 0.0)  # not driving yet
    timer.goal_sent()
    timer.path_received()
    for speed, turn in ((0.5, 0.0), (0.0, 0.0), (0.0, 0.0), (0.0, 0.5)):
        timer.speed(speed, turn)
        clock.now += 0.1
    timer.goal_ended()
    assert timer.finish(True)["stopped_in_drive"] == 0.2


def test_time_between_goals(clock):
    timer = PhaseTimer(clock)
    assert timer.finish(True) is None
    timer.begin("a")
    assert timer.finish(True)["since_last"] is None
    clock.now += 7.0
    timer.begin("b")
    assert timer.finish(True)["since_last"] == 7.0


def test_idle_pause(clock):
    idle = IdlePause(20.0, clock)
    clock.now = 100.0
    assert not idle.due()  # not used yet
    with idle.in_use():
        clock.now += 60.0
        assert not idle.due()
    assert not idle.due()
    clock.now += 20.0
    assert idle.due()


def test_idle_pause_waits_for_external_goals(clock):
    idle = IdlePause(20.0, clock)
    idle.set_external(True)
    clock.now += 60.0
    assert not idle.due()
    idle.set_external(False)
    assert not idle.due()
    clock.now += 20.0
    assert idle.due()


def test_zero_delay_pauses_after_each_goal(clock):
    idle = IdlePause(0.0, clock)
    idle.touch()
    clock.now += 60.0
    assert not idle.keeps_awake and not idle.due()


class Nav:
    """nav_central's goal pipeline with every ROS call replaced."""

    for _name in ("_navigate", "_navigate_any", "_drive_goals", "_ready_to_drive", "_release",
                  "_undock_and_resume", "_set_paused", "_pause_if_idle"):
        locals()[_name] = getattr(Nav_Central, _name)

    def __init__(self, clock, delay):
        self.idle, self.timer = IdlePause(delay, clock), PhaseTimer(clock)
        self._pause_lock = threading.Lock()
        self.nav2_paused = self.slam_paused = False
        self.rtabmap_loaded = self.nodes_status = True
        self._costmaps_stale = self.docked = False
        self.calls = []

    def nav_logger(self, *_):
        pass

    _report_phases = nav_logger

    def _apply_paused(self, paused):
        if self.nav2_paused != paused:
            self.calls.append("pause" if paused else "resume")
            self.nav2_paused, self._costmaps_stale = paused, True

    def _retreat_if_docked(self):
        if self.docked:
            self.docked, self._costmaps_stale = False, True

    def _clear_costmaps(self):
        self.calls.append("clear")
        self._costmaps_stale = False

    def send_nav_goal(self, *_):
        self.calls.append("goal")
        return True, ""


def test_consecutive_goals_neither_pause_nor_clear(clock):
    nav = Nav(clock, 20.0)
    nav._navigate(None, "a")
    nav._navigate(None, "b")
    assert nav.calls == ["goal", "goal"]


def test_clears_after_undocking(clock):
    nav = Nav(clock, 20.0)
    nav.docked = True
    nav._navigate(None, "a")
    assert nav.calls == ["clear", "goal"]


def test_idle_pause_then_resume_and_clear(clock):
    nav = Nav(clock, 20.0)
    nav._navigate(None, "a")
    nav._pause_if_idle()
    clock.now += 20.0
    nav._pause_if_idle()
    nav._navigate(None, "b")
    nav._pause_if_idle()
    assert nav.calls == ["goal", "pause", "resume", "clear", "goal"]


def test_zero_delay_keeps_the_old_cycle(clock):
    nav = Nav(clock, 0.0)
    nav._navigate(None, "a")
    nav._navigate(None, "b")
    assert nav.calls == ["goal", "pause", "resume", "clear", "goal", "pause"]


def test_goal_that_arrives_while_pausing_gets_nav2_back(clock):
    nav = Nav(clock, 20.0)
    nav._navigate(None, "a")
    clock.now += 20.0
    pausing, go_on = threading.Event(), threading.Event()
    apply = nav._apply_paused

    def slow(paused):
        if paused:
            pausing.set()
            go_on.wait(5.0)
        apply(paused)

    nav._apply_paused = slow
    idle = threading.Thread(target=nav._pause_if_idle)
    idle.start()
    pausing.wait(5.0)
    goal = threading.Thread(target=nav._navigate, args=(None, "b"))
    goal.start()
    go_on.set()
    idle.join(5.0)
    goal.join(5.0)
    assert nav.calls == ["goal", "pause", "resume", "clear", "goal"]
    assert not nav.nav2_paused


class Watch:
    """Future of table_docker's watch."""

    def __init__(self, reply):
        self.reply, self.ended = reply, False

    def done(self):
        return self.ended

    def result(self):
        return self.reply


class DockNav(Nav):
    _navigate_and_dock = Nav_Central._navigate_and_dock
    _stop_watch = Nav_Central._stop_watch

    def __init__(self, clock, goals, watch_reply=None):
        super().__init__(clock, 20.0)
        self.goals, self.watch = list(goals), Watch(watch_reply)
        self.handover = BaseHandover()
        self.dock_client = Reply(service_is_ready=lambda: True, call_async=lambda _: self._start())
        self.stop_watch_client = Reply(service_is_ready=lambda: True, call_async=lambda _: self._stop())

    def _start(self):
        self.calls.append("watch")
        return self.watch

    def _stop(self):
        self.calls.append("stop")
        self.watch.ended = True

    def _wait(self, *_):
        return True

    def _approach_table(self, _):
        self.calls.append("dock")
        return Reply(success=True, error="")

    def send_nav_goal(self, *_):
        self.calls.append("goal")
        return self.goals.pop(0)


REQUEST = Reply(surface_type="", target=None, check_reach=False)


def test_docks_from_the_goal_without_a_handover(clock):
    nav = DockNav(clock, [(True, "")])
    reached, reply = nav._navigate_and_dock(None, REQUEST)
    assert reached and reply.success
    assert nav.calls == ["watch", "goal", "stop", "dock"]


def test_handover_docks_once(clock):
    nav = DockNav(clock, [(True, HANDED_OVER)], Reply(success=True, error=""))
    reached, reply = nav._navigate_and_dock(None, REQUEST)
    assert reached and reply.success
    assert nav.calls == ["watch", "goal"]


def test_failed_handover_docks_from_the_goal(clock):
    nav = DockNav(clock, [(True, HANDED_OVER), (True, "")], Reply(success=False, error="blocked"))
    reached, reply = nav._navigate_and_dock(None, REQUEST)
    assert reached and reply.success
    assert nav.calls == ["watch", "goal", "goal", "dock"]


def test_failed_navigation_does_not_dock(clock):
    nav = DockNav(clock, [(False, "aborted")])
    reached, reply = nav._navigate_and_dock(None, REQUEST)
    assert not reached and reply is None
    assert nav.calls == ["watch", "goal", "stop"]
