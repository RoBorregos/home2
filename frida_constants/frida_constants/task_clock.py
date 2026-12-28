"""Wall clock on the robot, /clock when the node runs on sim time."""

import time

# A stalled /clock never holds a sleep longer than this many times its length
MAX_SLOWDOWN = 20.0
POLL_PERIOD = 0.002


class TaskClock:
    """time() and sleep() that follow the node's clock when use_sim_time is set."""

    def __init__(self, node):
        self._node = node
        self.simulated = bool(node.get_parameter("use_sim_time").value)

    def time(self) -> float:
        if not self.simulated:
            return time.time()
        return self._node.get_clock().now().nanoseconds / 1e9

    def sleep(self, seconds: float) -> None:
        if not self.simulated:
            time.sleep(seconds)
            return
        end = self.time() + seconds
        give_up = time.monotonic() + seconds * MAX_SLOWDOWN
        while self.time() < end and time.monotonic() < give_up:
            time.sleep(POLL_PERIOD)
