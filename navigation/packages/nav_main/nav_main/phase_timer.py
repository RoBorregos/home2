"""Time spent in each phase of a navigation goal. No ROS, so it can be tested offline."""

import threading
from contextlib import contextmanager

# Phases with the base on its way to the goal; everything else is overhead.
MOVING = ("drive", "align", "dock")
STOPPED_SPEED = 0.03  # m/s
STOPPED_TURN = 0.05  # rad/s
MAX_ODOM_GAP = 0.5  # s


class PhaseTimer:
    def __init__(self, clock):
        self._clock = clock
        self._lock = threading.Lock()
        self._last_end = None
        self._active = False
        self.begin("")
        self._active = False

    def begin(self, tag):
        with self._lock:
            now = self._clock()
            self._active = True
            self._tag, self._start = tag, now
            self._since_last = None if self._last_end is None else now - self._last_end
            self._phases = {}
            self._attempts = self._recoveries = self._goal_recoveries = 0
            self._stopped = 0.0
            self._sent = self._path = self._odom = None

    def _add(self, name, seconds):
        self._phases[name] = self._phases.get(name, 0.0) + seconds

    @contextmanager
    def phase(self, name):
        start, counted = self._clock(), sum(self._phases.values())
        try:
            yield
        finally:
            with self._lock:
                # A goal sent inside the phase (final yaw) already counted its own time
                inner = sum(self._phases.values()) - counted
                self._add(name, self._clock() - start - inner)

    def goal_sent(self):
        with self._lock:
            self._attempts += 1
            self._goal_recoveries = 0
            self._sent, self._path, self._odom = self._clock(), None, None

    def path_received(self):
        """The first path after goal_sent ends the plan phase and starts drive."""
        with self._lock:
            if self._sent is not None and self._path is None:
                self._path = self._clock()
                self._add("plan", self._path - self._sent)

    def recoveries(self, count):
        with self._lock:
            self._goal_recoveries = max(self._goal_recoveries, count)

    def speed(self, linear, angular):
        """Odometry sample: adds up the time standing still while driving."""
        with self._lock:
            if self._path is None:
                return
            now = self._clock()
            if self._odom is not None and linear < STOPPED_SPEED and abs(angular) < STOPPED_TURN:
                self._stopped += min(now - self._odom, MAX_ODOM_GAP)
            self._odom = now

    def goal_ended(self):
        with self._lock:
            if self._sent is None:
                return
            now = self._clock()
            if self._path is None:
                self._add("plan", now - self._sent)
            else:
                self._add("drive", now - self._path)
            self._recoveries += self._goal_recoveries
            self._sent = self._path = None

    def finish(self, ok):
        """Close the goal and return its report, or None if none was open."""
        with self._lock:
            if not self._active:
                return None
            self._active = False
            now = self._last_end = self._clock()
            total = now - self._start
            moving = sum(self._phases.get(p, 0.0) for p in MOVING)
            return {
                "tag": self._tag,
                "ok": bool(ok),
                "total": round(total, 2),
                "not_driving": round(total - moving, 2),
                "phases": {k: round(v, 2) for k, v in self._phases.items()},
                "stopped_in_drive": round(self._stopped, 2),
                "attempts": self._attempts,
                "recoveries": self._recoveries,
                "since_last": None if self._since_last is None else round(self._since_last, 2),
            }


def summary(report):
    phases = " ".join(f"{k}={v:.2f}" for k, v in report["phases"].items())
    return (f"not_driving={report['not_driving']:.2f}s of {report['total']:.2f}s | {phases} | "
            f"stopped_in_drive={report['stopped_in_drive']:.2f} attempts={report['attempts']} "
            f"recoveries={report['recoveries']}")
