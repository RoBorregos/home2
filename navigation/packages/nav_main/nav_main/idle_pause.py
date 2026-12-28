"""When to pause Nav2 for being idle. No ROS, so it can be tested offline."""

import threading
from contextlib import contextmanager


class IdlePause:
    """`delay` seconds without use before pausing; 0 pauses right after every goal."""

    def __init__(self, delay, clock):
        self.delay = delay
        self._clock = clock
        self._lock = threading.Lock()
        self._users = 0
        self._external = False
        self._last_used = None  # nothing used Nav2 yet: never due

    @property
    def keeps_awake(self):
        return self.delay > 0.0

    def touch(self):
        self._last_used = self._clock()

    @contextmanager
    def in_use(self):
        with self._lock:
            self._users += 1
        try:
            yield
        finally:
            with self._lock:
                self._users -= 1
                self.touch()

    def set_external(self, active):
        """Goals Nav2 runs for others (nav_ui's /goal_pose, person following)."""
        if active or self._external:
            self.touch()
        self._external = active

    def due(self):
        with self._lock:
            return (self.keeps_awake and self._users == 0 and not self._external
                    and self._last_used is not None
                    and self._clock() - self._last_used >= self.delay)
