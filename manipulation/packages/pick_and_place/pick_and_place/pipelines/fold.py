"""The fold pipeline: fold a T-shirt that lies flat on a table with four two-point folds.

each fold: look -> grasp with the flat strategy -> arc to the release point -> open -> return
"""

import copy
from math import atan2, hypot, pi

import numpy as np
from frida_constants.manipulation_constants import (
    CARTESIAN_PLANNER,
    EEF_LINK_NAME,
    GRIPPER_REACH,
)
from geometry_msgs.msg import PointStamped, PoseStamped
from scipy.spatial.transform import Rotation

from pick_and_place.pipelines import pick as pick_pipeline
from pick_and_place.robot.geometry import (
    approach_axis,
    offset_along_approach,
    offset_z,
    set_quaternion,
)

BASE_FRAME = "base_link"
STARE_POSE = "table_stare"
SETTLE = 1.0  # s for the arm and the cloth to stop before looking
STEPS = 4
ATTEMPTS = 2  # per fold, looking again each time
# Peak of the arc, as a fraction of the distance between the two points.
ARC_HEIGHT_RATIO = 0.2
ARC_WAYPOINTS = 5
ARC_VELOCITY = 0.3
# Fingertip height over the release point when the gripper opens.
RELEASE_CLEARANCE = 0.02  # m
RISE_HEIGHT = 0.12  # m
# The hand leans back towards the robot past this reach, to go farther than straight down.
LEAN_START = 0.7  # m
LEAN_PER_M = 2.9  # rad/m
LEAN_HEIGHT_RATIO = 0.8  # a metre of height counts as this much reach
MAX_LEAN = 1.0  # rad
# A carry that turns the arm this far clockwise starts flipped, or joint 6 reaches its limit.
FLIP_SWEEP = 0.5  # rad


def execute(arm, perception, params, strategy) -> bool:
    """Do one fold, or all four with ``params.step`` 0. True on success."""
    arm.set_context("fold")
    for step in [params.step] if params.step else range(1, STEPS + 1):
        for _ in range(ATTEMPTS):
            arm.check_abort()
            if not pick_pipeline._already_at(arm, STARE_POSE):
                with arm.phase(f"stare/{STARE_POSE}"):
                    if not arm.move_to_named_position(STARE_POSE):
                        return False
            arm.clock.sleep(SETTLE)
            points = perception.generate_fold(step)
            if points is None:
                return False
            if params.look_only:
                break
            if _fold(arm, points.grasp, points.release, strategy):
                break
            arm.logger.warn(f"Fold {step} failed")
        else:
            return False
    return True


def _fold(arm, point: PointStamped, target: PoseStamped, strategy) -> bool:
    """Take the cloth at ``point`` and lay it on ``target``. True on success."""
    log = arm.logger
    start = arm.to_frame(point, BASE_FRAME)
    end = arm.to_frame(target, BASE_FRAME)
    if start is None or end is None:
        log.error("Could not transform the fold points")
        return False
    a = np.array([start.point.x, start.point.y, start.point.z])
    b = np.array([end.pose.position.x, end.pose.position.y, end.pose.position.z])

    grasps = pick_pipeline.GraspSet(
        poses=_grasp_poses(a, b, strategy.profile.pre_grasp_height),
        scores=[1.0, 0.9],
        source="fold",
    )
    if pick_pipeline._run_strategy(arm, strategy, grasps) is None:
        return False

    folded = _carry(arm, a, b, strategy.profile.pre_grasp_height)
    # Let go even after a failed carry, so the arm never drags the cloth back.
    with arm.phase("release"):
        arm.open_gripper()
    if not _rise(arm):
        log.warn("Could not rise straight after the release")
    pick_pipeline._return_to_carry_pose(arm, strategy.name)
    return folded


def _lean(x: float, y: float, height: float) -> Rotation:
    """How far the hand leans back with the fingertips ``height`` over the cloth."""
    distance = hypot(x, y)
    reach = distance + LEAN_HEIGHT_RATIO * height
    angle = float(np.clip(LEAN_PER_M * (reach - LEAN_START), 0.0, MAX_LEAN))
    return Rotation.from_rotvec(angle * np.array([y, -x, 0.0]) / distance)


def _grasp_poses(a: np.ndarray, b: np.ndarray, height: float) -> list:
    """Grasps at ``a`` and their flip, closing across the reach so both tips stay level."""
    pose = PoseStamped()
    pose.header.frame_id = BASE_FRAME
    pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = map(float, a)
    down = Rotation.from_euler("y", pi)
    lean = _lean(a[0], a[1], height)
    azimuth = atan2(a[1], a[0])
    flipped = azimuth - atan2(b[1], b[0]) > FLIP_SWEEP
    grasps = []
    for turn in (pi, 0.0) if flipped else (0.0, pi):
        yaw = Rotation.from_euler("z", azimuth + turn)
        grasp = set_quaternion(copy.deepcopy(pose), (lean * yaw * down).as_quat())
        grasps.append(offset_along_approach(grasp, -pick_pipeline.FLAT_GRASP_Z_TWEAK))
    return grasps


def _carry(arm, a: np.ndarray, b: np.ndarray, height: float) -> bool:
    """Carry the held point over an arc that ends just above ``b``."""
    held = arm.link_pose(EEF_LINK_NAME, BASE_FRAME)
    if held is None:
        return False
    q = held.pose.orientation
    upright = _lean(a[0], a[1], height).inv() * Rotation.from_quat([q.x, q.y, q.z, q.w])
    first = held.pose.position.z + GRIPPER_REACH * approach_axis(held)[2]
    last = float(b[2]) + RELEASE_CLEARANCE
    peak = ARC_HEIGHT_RATIO * float(np.linalg.norm(b[:2] - a[:2]))
    with arm.phase("carry"):
        for step in np.linspace(0.0, 1.0, ARC_WAYPOINTS + 1)[1:]:
            arm.check_abort()
            tip = a + step * (b - a)
            tip[2] = first + step * (last - first) + peak * np.sin(pi * step)
            waypoint = copy.deepcopy(held)
            lean = _lean(tip[0], tip[1], tip[2] - b[2])
            set_quaternion(waypoint, (lean * upright).as_quat())
            position = waypoint.pose.position
            position.x, position.y, position.z = map(float, tip)
            if not _straight(arm, offset_along_approach(waypoint, -GRIPPER_REACH)):
                arm.logger.error("No straight path for the carry")
                return False
    return True


def _rise(arm) -> bool:
    held = arm.link_pose(EEF_LINK_NAME, BASE_FRAME)
    with arm.phase("rise"):
        return held is not None and _straight(arm, offset_z(held, RISE_HEIGHT))


def _straight(arm, pose: PoseStamped) -> bool:
    arm.clear_octomap()
    return arm.move_to_pose(
        pose,
        velocity=ARC_VELOCITY,
        planner_id=CARTESIAN_PLANNER,
        target_link=EEF_LINK_NAME,
    )
