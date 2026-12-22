"""Decides when a navigation goal is not worth pursuing any longer.

ROS-free so it can be unit tested. Progress is the robot leaving a circle around
the last place it made progress, not the remaining distance: a detour makes the
path longer while the robot is doing fine, and a recovery back-up moves it
without getting anywhere.
"""

import math

STALLED = "stalled"
TIMED_OUT = "timed_out"


class GoalWatchdog:
    """One instance per goal; it outlives the Nav2 retries of that goal."""

    def __init__(self, now, stall_s, max_s, radius):
        self.start = now
        self.stall_s = stall_s
        self.max_s = max_s
        self.radius = radius
        self.last_progress = now
        self._anchor = None

    def update(self, now, x, y):
        """Feed the robot position (map frame)."""
        if self._anchor is None:
            self._anchor = (x, y)
        elif math.hypot(x - self._anchor[0], y - self._anchor[1]) > self.radius:
            self._anchor = (x, y)
            self.last_progress = now

    def remaining(self, now):
        """Seconds left before one of the limits is reached (never negative)."""
        return max(0.0, min(self.last_progress + self.stall_s, self.start + self.max_s) - now)

    def expired(self, now):
        """STALLED, TIMED_OUT or None while the goal is still worth pursuing."""
        if now - self.start >= self.max_s:
            return TIMED_OUT
        if now - self.last_progress >= self.stall_s:
            return STALLED
        return None
