"""Handover of a moving base from Nav2 to table_docker. No ROS, so it can be tested offline."""

import math
import threading


class _Request:
    def __init__(self):
        self.answered = threading.Event()
        self.granted = False


class BaseHandover:
    """nav_central side: gives the base away only once Nav2 has let go of it."""

    def __init__(self):
        self._lock = threading.Lock()
        self._open, self._cancel, self._request = False, None, None

    def open(self):
        with self._lock:
            self._open, self._cancel, self._request = True, None, None

    def close(self):
        with self._lock:
            self._open, self._cancel = False, None
            self._answer(False)

    def _answer(self, granted):
        request, self._request = self._request, None
        if request is not None:
            request.granted = granted
            request.answered.set()
        return request is not None and granted

    def driving(self, cancel):
        """A goal was accepted; `cancel` stops it."""
        with self._lock:
            self._cancel = cancel

    def goal_ended(self, stopped):
        """The goal ended (`stopped`: cancelled or reached). True if the base was handed over."""
        with self._lock:
            self._cancel = None
            return self._answer(stopped)

    def request(self, timeout):
        """Ask for the base: cancels the goal and waits for it to end. True if granted."""
        with self._lock:
            if not self._open or self._cancel is None or self._request is not None:
                return False
            request = self._request = _Request()
            cancel = self._cancel
        cancel()
        request.answered.wait(timeout)
        with self._lock:
            if self._request is request:
                self._request = None  # too late: Nav2 keeps the base
            return request.granted


def angle_diff(a, b):
    return abs((a - b + math.pi) % (2 * math.pi) - math.pi)


def same_face(a, b, max_shift=0.05, max_turn=math.radians(5.0)):
    """Whether two detections (odom) are the same surface. Along a flat face the centre
    moves with the view, so only its distance counts."""
    if ("center" in a) != ("center" in b):
        return False
    if "center" in a:
        return math.dist(a["center"], b["center"]) <= max_shift
    (ax, ay), (bx, by), (nx, ny) = a["centroid"], b["centroid"], b["normal"]
    turn = angle_diff(math.atan2(a["normal"][1], a["normal"][0]), math.atan2(ny, nx))
    return turn <= max_turn and abs((ax - bx) * nx + (ay - by) * ny) <= max_shift


def faces_goal(face, goal, max_ahead=1.2, max_turn=math.radians(30.0), margin=0.15):
    """Whether the surface is the one ahead of the goal (x, y, yaw), not other furniture."""
    x, y, yaw = goal
    c, s = math.cos(yaw), math.sin(yaw)
    if "center" in face:
        dx, dy = face["center"][0] - x, face["center"][1] - y
        ahead, side = c * dx + s * dy, -s * dx + c * dy
        return 0.0 < ahead - face["radius"] <= max_ahead and abs(side) <= face["radius"]
    nx, ny = face["normal"]
    if angle_diff(math.atan2(ny, nx), yaw) > max_turn:
        return False
    ahead = ((face["centroid"][0] - x) * nx + (face["centroid"][1] - y) * ny) / (c * nx + s * ny)
    hit = (x + ahead * c, y + ahead * s)
    along = sorted(-ny * p[0] + nx * p[1] for p in (face["p1"], face["p2"]))
    return (0.0 < ahead <= max_ahead
            and along[0] - margin <= -ny * hit[0] + nx * hit[1] <= along[1] + margin)


def can_stop(speed, distance, decel=0.5, latency=0.4, margin=0.10):
    """Whether the base stops within `distance` m even if the handover takes `latency` s."""
    return speed * latency + speed * speed / (2.0 * decel) + margin <= distance
