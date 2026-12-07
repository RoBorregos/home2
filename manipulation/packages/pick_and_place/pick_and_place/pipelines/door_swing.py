"""Swing an unlatched pull door open: the base turns about the hinge while the arm holds the lever still.

Turning the whole robot rigidly about the hinge axis moves the gripper exactly as the
door moves its handle, so the arm never has to follow the arc itself.
"""

import math
import time

import numpy as np
from geometry_msgs.msg import PointStamped

from pick_and_place.robot.base import ODOM_FRAME

DOOR_WIDTH = 0.80  # m, leaf width
LEVER_PIVOT_INSET = 0.07  # m from the latch edge to the lever pivot
# The lever tip points at the hinge; "right" as seen from the robot
HINGE_SIDE = "right"
HINGE_SIDES = ("left", "right")
# Nav leaves the robot away from the latch, so the hinge is on the side opposite the handle
AUTO_SIDE = "auto"
SWING_ANGLE = 75.0  # deg the base turns
SWING_RATE = 0.12  # rad/s
RAMP_TIME = 1.0  # s to reach SWING_RATE
SLOW_DOWN = 10.0  # deg before the end the rate ramps down
MIN_RATE = 0.03  # rad/s at the end of the ramp
LOOP_PERIOD = 0.05  # s
# N(m) any arm joint may rise above its start effort before the swing stops
EFFORT_LIMIT = 15.0
EFFORT_SAMPLES = 10
SWING_TIMEOUT = 40.0  # s
# Where the base lines up for the grasp: handle centre in base_link, door square on
HANDLE_AHEAD = 0.69  # m
HANDLE_SIDE = 0.03  # m, + to the robot's left
# The arc pull's spot: the base beside the door on the latch side, 6-8 cm out of the leaf's sweep, the arm following it to ~40 deg
ARC_HANDLE_AHEAD = 0.66  # m
ARC_HANDLE_SIDE = 0.30  # m toward the hinge
ALIGN_TOLERANCE = 0.015  # m
ALIGN_HEADING_TOLERANCE = math.radians(2.0)
# Base footprint corners in base_link, counter-clockwise (nav2's footprint)
FOOTPRINT = np.array([[0.32, -0.21], [0.32, 0.21], [-0.17, 0.21], [-0.17, -0.21]])
# m the footprint stays outside the leaf's sweep disc: a 0.10 m wider door reaches ~0.2 m further, odometry drifts ~5 cm; +5 cm more room at the push
LEAF_MARGIN = 0.45
ARC_STEP = 15.0  # deg between the base's waypoints round the free edge
WAYPOINT_TOLERANCE = 0.05  # m
WAYPOINT_HEADING_TOLERANCE = math.radians(6.0)
# The paddle (closed gripper) behind the leaf
LEAF_THICKNESS = 0.04  # m
PADDLE_GAP = 0.08  # m off the leaf's back face it slides in at
# m past the free edge it goes round; a 0.10 m wider door's edge is up to ~0.08 m further out
EDGE_CLEARANCE = 0.15
# m in from the free edge it meets the leaf; still on the leaf when the door is 0.05 m narrower
PUSH_INSET = 0.15


def hinge_point(
    handle, side: str = HINGE_SIDE, width: float = DOOR_WIDTH
) -> np.ndarray:
    """Hinge axis (x, y) in the handle's frame, from the lever on the door face."""
    c, n = handle.center.point, handle.door_normal
    centre = np.array([c.x, c.y])
    normal = np.array([n.x, n.y])
    normal /= np.linalg.norm(normal)
    # z x normal: the robot's right while it faces the door
    right = np.array([-normal[1], normal[0]])
    toward = right if side == "right" else -right
    reach = width - LEVER_PIVOT_INSET - handle.length / 2.0
    return centre - normal * handle.standoff + toward * reach


def hinge_side(handle) -> str:
    """The hinge side opposite the handle as seen from the robot (base_link +y is its left)."""
    return "right" if handle.center.point.y > 0.0 else "left"


def swing_sign(side: str = HINGE_SIDE) -> float:
    """Yaw direction that pulls the door toward the robot (counter-clockwise for a right hinge)."""
    return 1.0 if side == "right" else -1.0


def base_twist(hinge_xy: np.ndarray, rate: float) -> tuple:
    """(vx, vy, wz) in the base frame turning the base at ``rate`` about ``hinge_xy`` (base frame)."""
    # v = w z x (0 - h)
    return rate * hinge_xy[1], -rate * hinge_xy[0], rate


def grasp_spot(swing_mode: str = "rigid", side: str = HINGE_SIDE) -> tuple:
    """(ahead, left) of the handle in base_link where the base lines up for ``swing_mode``."""
    if swing_mode == "arc":
        return ARC_HANDLE_AHEAD, -swing_sign(side) * ARC_HANDLE_SIDE
    return HANDLE_AHEAD, HANDLE_SIDE


def alignment(handle, spot=(HANDLE_AHEAD, HANDLE_SIDE)) -> np.ndarray:
    """(dx, dy, dyaw) in the base frame that puts the handle at the grasp ``spot`` with the door square on."""
    c, n = handle.center.point, handle.door_normal
    # Turning by the door yaw points the door normal straight back at the robot
    yaw = math.atan2(-n.y, -n.x)
    cos, sin = math.cos(yaw), math.sin(yaw)
    centre = np.array([cos * c.x + sin * c.y, -sin * c.x + cos * c.y])
    shift = centre - np.array(spot)
    return np.array(
        [cos * shift[0] - sin * shift[1], sin * shift[0] + cos * shift[1], yaw]
    )


def alignment_needed(handle, spot=(HANDLE_AHEAD, HANDLE_SIDE)) -> bool:
    """Whether the handle is off the grasp spot by more than the alignment tolerances."""
    move = alignment(handle, spot)
    return bool(
        np.linalg.norm(move[:2]) >= ALIGN_TOLERANCE
        or abs(move[2]) >= ALIGN_HEADING_TOLERANCE
    )


def align(arm, base, handle, spot=(HANDLE_AHEAD, HANDLE_SIDE)) -> bool:
    """Drive the base so the handle sits at the grasp spot; False when it could not."""
    move = alignment(handle, spot)
    pose = base.pose()
    if pose is None:
        return False
    cos, sin = math.cos(pose[2]), math.sin(pose[2])
    target = np.array(
        [
            pose[0] + cos * move[0] - sin * move[1],
            pose[1] + sin * move[0] + cos * move[1],
            pose[2] + move[2],
        ]
    )
    arm.logger.info(
        f"Door: lining the base up by ({move[0] * 1000:.0f}, {move[1] * 1000:.0f}) mm, {math.degrees(move[2]):.1f} deg"
    )
    return base.move_to(
        target,
        tolerance=ALIGN_TOLERANCE / 2,
        heading_tolerance=ALIGN_HEADING_TOLERANCE / 2,
    )


def odom_hinge(
    arm, handle, side: str = HINGE_SIDE, width: float = DOOR_WIDTH, frame=ODOM_FRAME
):
    """The hinge as an odom (or ``frame``) PointStamped, or None without TF."""
    x, y = hinge_point(handle, side, width)
    point = PointStamped()
    point.header.frame_id = handle.center.header.frame_id
    point.point.x, point.point.y, point.point.z = float(x), float(y), 0.0
    return arm.to_frame(point, frame)


def odom_closed(arm, handle, hinge):
    """Unit vector (odom) along the shut leaf from ``hinge`` (odom) toward the latch, or None without TF."""
    c, n = handle.center.point, handle.door_normal
    normal = np.array([n.x, n.y]) / math.hypot(n.x, n.y)
    face = PointStamped()
    face.header.frame_id = handle.center.header.frame_id
    face.point.x, face.point.y = map(float, [c.x, c.y] - normal * handle.standoff)
    face = arm.to_frame(face, ODOM_FRAME)
    if face is None:
        return None
    along = np.array([face.point.x - hinge.point.x, face.point.y - hinge.point.y])
    return along / np.linalg.norm(along)


def leaf_direction(closed, angle: float, side: str = HINGE_SIDE) -> np.ndarray:
    """Unit vector from the hinge along the leaf opened ``angle`` deg from ``closed``."""
    turn = math.radians(swing_sign(side) * angle)
    c, s = math.cos(turn), math.sin(turn)
    return np.array([c * closed[0] - s * closed[1], s * closed[0] + c * closed[1]])


def free_edge(hinge_xy, closed, width: float, angle: float, side: str = HINGE_SIDE):
    """The leaf's free (latch) edge, ``angle`` deg open."""
    return np.asarray(hinge_xy) + width * leaf_direction(closed, angle, side)


def paddle_points(hinge_xy, closed, width: float, angle: float, side=HINGE_SIDE):
    """(past, pushing, opening): paddle points (odom) behind the leaf, past its free edge and PUSH_INSET in, and its opening normal."""
    along = leaf_direction(closed, angle, side)
    # The leaf's face toward the robot turns this way as it opens
    opening = leaf_direction(closed, angle + 90.0, side)
    behind = np.asarray(hinge_xy) - (LEAF_THICKNESS + PADDLE_GAP) * opening
    return (
        behind + (width + EDGE_CLEARANCE) * along,
        behind + (width - PUSH_INSET) * along,
        opening,
    )


def footprint_clearance(pose, point) -> float:
    """Distance (m) from ``point`` to the base footprint's outline at ``pose`` (x, y, yaw)."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    corners = np.asarray(pose[:2]) + FOOTPRINT @ np.array([[c, s], [-s, c]])
    gaps = []
    for a, b in zip(corners, np.roll(corners, -1, axis=0)):
        edge, rel = b - a, np.asarray(point) - a
        t = np.clip(rel.dot(edge) / edge.dot(edge), 0.0, 1.0)
        gaps.append(np.linalg.norm(rel - t * edge))
    return float(min(gaps))


def push_stance(hinge_xy, closed, width: float, angle: float, side: str = HINGE_SIDE):
    """(x, y, yaw) on the open leaf's line past its free edge, facing the hinge, LEAF_MARGIN out of its sweep."""
    along = leaf_direction(closed, angle, side)
    x, y = np.asarray(hinge_xy) + stance_distance(width) * along
    return np.array([x, y, math.atan2(-along[1], -along[0])])


def stance_distance(width: float) -> float:
    """m from the hinge that keeps a base facing it LEAF_MARGIN out of the leaf's sweep."""
    return width + LEAF_MARGIN + FOOTPRINT[:, 0].max()


def doorway_view(hinge_xy, closed, width: float, side: str = HINGE_SIDE):
    """(x, y, yaw) in front of the doorway's middle, facing it, as far out as the push stance: the leaf is not edge-on from there."""
    out = leaf_direction(closed, 90.0, side)
    middle = np.asarray(hinge_xy) + width / 2.0 * np.asarray(closed)
    x, y = middle + stance_distance(width) * out
    return np.array([x, y, math.atan2(-out[1], -out[0])])


def arc_to(pose, hinge_xy, stance) -> list:
    """Waypoints (x, y, yaw) facing the hinge at the stance's distance, from ``pose``'s bearing round to ``stance``."""
    h = np.asarray(hinge_xy)
    radius = float(np.linalg.norm(stance[:2] - h))
    start = math.atan2(pose[1] - h[1], pose[0] - h[0])
    span = math.remainder(
        math.atan2(stance[1] - h[1], stance[0] - h[0]) - start, 2 * math.pi
    )
    steps = max(1, math.ceil(abs(math.degrees(span)) / ARC_STEP))
    path = []
    for k in range(steps + 1):
        bearing = start + span * k / steps
        out = np.array([math.cos(bearing), math.sin(bearing)])
        yaw = math.remainder(bearing + math.pi, 2 * math.pi)
        path.append(np.array([*(h + radius * out), yaw]))
    return path


def reposition(arm, base, hinge, closed, width: float, angle: float, side=HINGE_SIDE):
    """Drive the base round the free edge of a leaf ``angle`` deg open to the push stance; False when it could not."""
    pose = base.pose()
    if pose is None:
        return False
    h = np.array([hinge.point.x, hinge.point.y])
    stance = push_stance(h, closed, width, angle, side)
    path = arc_to(pose, h, stance)
    gap = min(footprint_clearance(p, h) for p in path) - width
    arm.logger.info(
        f"Door: base round the free edge to ({stance[0]:.2f}, {stance[1]:.2f}) in {len(path)} moves, {gap * 1000:.0f} mm out of the leaf's sweep"
    )
    for point in path[:-1]:
        if not base.move_to(
            point,
            tolerance=WAYPOINT_TOLERANCE,
            heading_tolerance=WAYPOINT_HEADING_TOLERANCE,
        ):
            return False
    return base.move_to(
        stance,
        tolerance=ALIGN_TOLERANCE / 2,
        heading_tolerance=ALIGN_HEADING_TOLERANCE / 2,
    )


def _efforts(arm) -> np.ndarray | None:
    state = arm.joint_state
    if state is None or len(state.effort) < 6:
        return None
    return np.array(state.effort[:6], dtype=float)


def _rate(elapsed: float, turned: float, target: float) -> float:
    """Ramped turn rate (rad/s) for ``turned`` of ``target`` degrees."""
    up = SWING_RATE * min(1.0, elapsed / RAMP_TIME)
    left = target - turned
    down = SWING_RATE * max(0.0, min(1.0, left / SLOW_DOWN))
    return max(MIN_RATE, min(up, down))


def swing_open(arm, base, hinge, side: str = HINGE_SIDE, angle: float = SWING_ANGLE):
    """Turn the base ``angle`` deg about ``hinge`` (odom PointStamped); returns degrees turned."""
    start = base.pose()
    samples = []
    for _ in range(EFFORT_SAMPLES):
        efforts = _efforts(arm)
        if efforts is not None:
            samples.append(efforts)
        time.sleep(0.02)
    if start is None or not samples:
        arm.logger.error("Door swing: no odometry or joint efforts")
        return 0.0
    baseline = np.median(samples, axis=0)
    sign = swing_sign(side)
    h = np.array([hinge.point.x, hinge.point.y])
    radius = float(np.linalg.norm(h - start[:2]))
    arm.logger.info(
        f"Door swing: turning {angle:.0f} deg about the hinge {radius:.2f} m away"
    )
    turned = 0.0
    began = time.time()
    try:
        while True:
            elapsed = time.time() - began
            arm.check_abort()
            pose = base.pose()
            if pose is None:
                arm.logger.error("Door swing: lost odometry")
                break
            turned = math.degrees(
                sign * math.remainder(pose[2] - start[2], 2 * math.pi)
            )
            if turned >= angle:
                break
            if elapsed > SWING_TIMEOUT:
                arm.logger.warn(f"Door swing: timed out at {turned:.0f} deg")
                break
            efforts = _efforts(arm)
            if efforts is not None:
                rise = float(np.max(np.abs(efforts - baseline)))
                if rise > EFFORT_LIMIT:
                    arm.logger.warn(
                        f"Door swing: arm effort up {rise:.1f} at {turned:.0f} deg, stopping"
                    )
                    break
            yaw = pose[2]
            offset = h - pose[:2]
            # The hinge in the base frame
            local = np.array(
                [
                    math.cos(yaw) * offset[0] + math.sin(yaw) * offset[1],
                    -math.sin(yaw) * offset[0] + math.cos(yaw) * offset[1],
                ]
            )
            base.send(*base_twist(local, sign * _rate(elapsed, turned, angle)))
            time.sleep(LOOP_PERIOD)
    finally:
        base.stop()
    arm.logger.info(f"Door swing: turned {turned:.0f} deg")
    return turned


__all__ = [
    "align",
    "alignment",
    "alignment_needed",
    "arc_to",
    "base_twist",
    "doorway_view",
    "footprint_clearance",
    "free_edge",
    "grasp_spot",
    "hinge_point",
    "hinge_side",
    "leaf_direction",
    "odom_closed",
    "odom_hinge",
    "paddle_points",
    "push_stance",
    "reposition",
    "stance_distance",
    "swing_open",
    "swing_sign",
]
