"""OPEN_DOOR: find the handle, grasp it, press the lever, push, else pull and crack the door open with the base."""

import copy
import math
import time
from dataclasses import replace

import numpy as np
from frida_constants.manipulation_constants import (
    DOOR_HANDLE_LABEL,
    DOOR_HANDLE_STARE_POSE,
    FAST_VELOCITY,
    GRASP_LINK_FRAME,
    GRIPPER_MAX_APERTURE,
    GRIPPER_REACH,
    SHELF_SURVEY_SETTLE,
)
from frida_interfaces.msg import CollisionObject
from geometry_msgs.msg import PoseStamped
from scipy.spatial.transform import Rotation

from pick_and_place.pipelines import door_compliance, door_swing
from pick_and_place.pipelines.profiles import ForceGuardProfile
from pick_and_place.robot.base import ODOM_FRAME
from pick_and_place.robot.geometry import offset_along_approach, set_quaternion

PUSH = np.array([0.0, -1.0, 0.0])
PULL = np.array([0.0, 1.0, 0.0])
APPROACH = PUSH
DOWN = np.array([0.0, 0.0, -1.0])
# deg down, in order: a pitch puts the upper finger deeper.
PITCHES = (0.0, 10.0, 20.0)
# m the deepest fingertip stays in front of the measured door.
FINGER_CLEARANCE = 0.025
# m from the grasp axis to an open finger's outer edge.
FINGER_SPAN = GRIPPER_MAX_APERTURE / 2 + 0.015
# deg joint 1 may turn to the pre-grasp (more swings round the robot, through unseen space).
MAX_BASE_TURN = 90.0
MAX_PREGRASP_SWING = 130.0  # deg any joint may move to reach the pre-grasp
GRASP_VELOCITY = 0.3  # the joint move to the pre-grasp, next to the door
GRASP_PAST = 0.03  # m the fingertips go past the handle's front
PRE_GRASP = 0.08  # m back from the grasp, closed in on by the guarded approach
# m fixed drop pressing the lever (an effort stop ends too early).
LEVER_DROP = 0.06
PRESS_SPEED = 12.0  # mm/s
# deg rolled during the press: + for a pivot left of the grasp, - right.
LEVER_ROLL = 40.0
LEVER_VELOCITY = 0.1
# deg joint 5 turns to press the lever.
LEVER_TURN = 25.0
OPEN_DISTANCE = 0.15  # m of straight pull the grasp check covers
# m the handle may leave the door's arc in a straight pull: pull = R sin(acos(1 - tol / R)).
HINGE_TOLERANCE = 0.02
FALLBACK_PULL = 0.10  # m pulled when the hinge distance is unknown
UNLATCH_DISTANCE = 0.02  # m driven with the lever down, then the lever is let back up
# s for a fresh vision door_handle point (the gallery runs at ~1.2 Hz).
GALLERY_WAIT = 3.0
# Joint 5 must move the fingertips mostly up/down to press a lever, not sideways.
MIN_VERTICAL_SWING = 0.7
# rad/s any joint may need along a drive, as the plate's wrist singularity skip (xArm C24).
MAX_DRIVE_JOINT_SPEED = 0.5
# The plate's guard for sideways drives (free air jumps ~1.4 N on j3/j4).
OPEN_GUARD = ForceGuardProfile(
    descent_speed=12.0,  # mm/s
    timeout=16.0,  # s, covers OPEN_DISTANCE at 12 mm/s
    grace_period=0.3,
    contact_settle=1.0,  # s, skip the motion-onset spike, as the plate
    min_contact_descent=0.005,
    # As the plate: J1/J6 see little, J2's gravity drift false-trips.
    ignore_joints=(0, 1, 5),
    jump_window=0.3,
    jump_trip=3.0,  # N
    jump_sustain=5,
    hard_ceiling=6.0,  # N, push/pull stop before ramming the door (approach keeps 15)
    max_descent=OPEN_DISTANCE,
)
PULL_SPEED = (
    8.0  # mm/s, the unguarded pull once the push showed it does not open that way
)
# Closing in on the handle, stopping at the door; contact only counts in the last 3.5 cm.
APPROACH_GUARD = replace(
    OPEN_GUARD,
    max_descent=PRE_GRASP,
    min_contact_descent=PRE_GRASP - 0.035,
    hard_ceiling=15.0,
)


# m the gripper backs off the lever after letting go of a swung door
RETREAT_DISTANCE = 0.10
# deg the door is held open to before letting go, the straight pull's share included
CRACK_ANGLE = 30.0
ANGLE_SLACK = 5.0  # deg short of the crack angle that still counts
SWEEP_ATTEMPTS = 2  # sweeps before giving up, so the task manager can ask for help
OPEN_ANGLE = (
    80.0  # deg the door must be open to count (seen with depth, else by odometry)
)
# m off the leaf before the paddle slides back out; a leaf lagging the base 15 deg is ~8 cm nearer past its edge
PADDLE_BACKOFF = 0.10
# deg by odometry the paddle sweeps the door open to; a 0.10 m wider door lags ~15% (its hinge is further)
SWEEP_ANGLE = 100.0
TUCK_POSE = "nav_pose"  # the arm over the base while it drives round the leaf
# On the way from the open leaf to TUCK_POSE: the arm folded further back, its fingertips ~0.23 m nearer the robot
TUCK_WAYPOINT = DOOR_HANDLE_STARE_POSE
# m below the handle the paddle meets the leaf, clear of the lever on its back
PUSH_DROP = 0.20
FREE_SPEED = 40.0  # mm/s, moves clear of the door: off the lever, the paddle in and out behind the leaf
# Closing in on the leaf's back: contact counts past 2 cm, up to 5 cm past where it should be
PADDLE_GUARD = replace(
    OPEN_GUARD,
    max_descent=door_swing.PADDLE_GAP + 0.05,
    min_contact_descent=0.02,
)
# "compliant": the arm yields to the door while the base turns; "rigid": the arm holds still;
# "arc": from beside the door the arm alone pulls the lever round the hinge, the base only sweeps it open after
SWING_MODE = "rigid"
SWING_MODES = ("compliant", "rigid", "arc")
# deg the arc pull aims for, short of the arm's reach (~40): a right hinge's joint 1 is at -176 of its 178 deg by 33
ARC_ANGLE = 30.0
# deg the arc must crack the door; the paddle goes in ~0.22 m behind the leaf
ARC_MIN_CRACK = 20.0
ARC_SPEED = 0.02  # m/s of the fingertips along the arc
ARC_STEP = 5.0  # deg between the reach checks along the arc
# m the fingers draw in toward the arm base after backing off the lever, away from the leaf before the tuck
ARC_PULL_IN = 0.20
# The open leaf the tuck after the arc plans round: the sim's octomap drops it (above 0.76 m), the ZED barely sees it this close
LEAF_ID = "door_leaf"
LEAF_THICKNESS = 0.04  # m behind the face the hinge point sits on
LEAF_SPAN = (
    0.4,
    2.0,
)  # m above the floor: the arm's height, clear of the base beside the leaf
ARC_GAIN = 1.0  # 1/s back onto the fingertips' start radius and height
ARC_TIMEOUT = 120.0  # s; ~25 s at ARC_SPEED, the sim runs down to ~0.3 real time


def execute(
    arm,
    perception,
    base=None,
    door_width=door_swing.DOOR_WIDTH,
    swing_mode=SWING_MODE,
    side=door_swing.HINGE_SIDE,
) -> bool:
    """Go to the door handle stare pose, find the handle and open the door with it (swung with ``base``)."""
    arm.set_context("open_door")
    with arm.phase("door_handle_stare"):
        if not arm.move_to_named_position(
            DOOR_HANDLE_STARE_POSE, velocity=FAST_VELOCITY
        ):
            arm.logger.error(f"Could not reach {DOOR_HANDLE_STARE_POSE}")
            return False
    # The depth and TF catch up, as after a shelf survey pose.
    time.sleep(SHELF_SURVEY_SETTLE)
    with arm.phase("detect_door_handle"):
        seed = vision_point(perception)
        handle = perception.detect_door_handle(seed=seed)  # logs its own failure
        if handle is None and seed is not None:
            # A big gallery box puts its centre point on the wall.
            arm.logger.warn(
                "Nothing lever-like at the vision point: segmenting the whole view"
            )
            handle = perception.detect_door_handle()
    if handle is None:
        return False
    arm.logger.info(f"Door handle {describe(handle)}")
    if side == door_swing.AUTO_SIDE:
        # Nav leaves the robot away from the latch: the hinge is on the other side of the handle
        side = door_swing.hinge_side(handle)
        y = handle.center.point.y
        arm.logger.info(
            f"Door: handle {abs(y) * 1000:.0f} mm to the {'left' if y > 0.0 else 'right'}, so the hinge is on the {side}"
        )
    if base is not None:
        spot = door_swing.grasp_spot(swing_mode, side)
        handle = line_up(arm, perception, base, handle, spot)
        if handle is None:
            return False
    return pick_handle(arm, handle, base, door_width, swing_mode, perception, side)


def line_up(
    arm,
    perception,
    base,
    handle,
    spot=(door_swing.HANDLE_AHEAD, door_swing.HANDLE_SIDE),
):
    """Move the base to the grasp ``spot`` (ahead, left of the handle) and measure it again; None on failure."""
    with arm.phase("line_up_base"):
        if door_swing.alignment_needed(handle, spot) and not door_swing.align(
            arm, base, handle, spot
        ):
            arm.logger.error("Door: could not line the base up with the handle")
            return None
    if not door_swing.alignment_needed(handle, spot):
        return handle
    time.sleep(SHELF_SURVEY_SETTLE)
    with arm.phase("detect_door_handle"):
        again = perception.detect_door_handle()
    if again is not None:
        arm.logger.info(f"Door handle after lining up {describe(again)}")
    return again


def vision_point(perception):
    """The vision model's handle point to segment at, or None to segment the whole view."""
    point = perception.gallery_point(DOOR_HANDLE_LABEL, wait=GALLERY_WAIT)
    if point is None:
        perception.logger.info(
            f"No vision {DOOR_HANDLE_LABEL} in {GALLERY_WAIT:.0f} s: segmenting the whole view"
        )
        return None
    perception.logger.info(
        f"Vision {DOOR_HANDLE_LABEL} at ({point.point.x:.3f}, {point.point.y:.3f}, {point.point.z:.3f}) {point.header.frame_id}"
    )
    return point


def pick_handle(
    arm,
    handle,
    base=None,
    door_width=door_swing.DOOR_WIDTH,
    swing_mode=SWING_MODE,
    perception=None,
    side=door_swing.HINGE_SIDE,
) -> bool:
    """Grasp straight on (-y), press the lever, push (-y), else pull (+y) and swing with ``base``, let go."""
    poses = grasp_poses(arm, handle)
    if not poses:
        arm.logger.error("Door grasp: no TF from the handle to link_base")
        return False
    with arm.phase("choose_grasp"):
        choice = choose_grasp(arm, poses)
    if choice is None:
        arm.logger.error("Door grasp: no candidate passed the checks")
        return False
    label, joints = choice
    with arm.phase("open_gripper"):
        arm.open_gripper(settle_s=0.0)
    with arm.phase("approach_pre_grasp"):
        # To the checked IK solution; no octomap clear, so MoveIt still avoids the door.
        if not arm.move_joints(joints, velocity=GRASP_VELOCITY):
            arm.logger.error(f"Door pre-grasp ({label}): the joint move failed")
            return False
        arm.logger.info(f"Door pre-grasp reached ({label})")
    with arm.phase("grasp_handle"):
        arm.check_abort()
        # Stops where the fingertips touch the door, as the plate's contact drive.
        result = arm.force_guarded_descent(APPROACH_GUARD, APPROACH)
        if result.descended_m <= 0.0:
            arm.logger.error("Door handle approach could not start")
            return let_go(arm, False)
        arm.logger.info(
            f"Door handle approach: {'touched the door' if result.contact else 'no contact'} after {result.descended_m * 1000:.0f} mm"
        )
        arm.close_gripper()
        # Before the press and pull load the grip, for the compliant swing
        baseline = door_compliance.effort_baseline(arm)
    with arm.phase("press_lever"):
        unpress = press_lever(arm, side)
        if unpress is None:
            return let_go(arm, False)
    with arm.phase("push_door"):
        arm.check_abort()
        opened, _, latched = guarded_open(arm, PUSH, "push", unpress)
    # Pull only when the push never unlatched (the lever is still held down); no force guard.
    if not opened and latched:
        with arm.phase("pull_door"):
            arm.check_abort()
            c = handle.center.point
            # The handle's distance from the hinge, from the door width
            hinge = float(
                np.linalg.norm(
                    door_swing.hinge_point(handle, side, door_width) - [c.x, c.y]
                )
            )
            # No further than drive_blocked checked the pull; the arc pull only unlatches straight
            pull = (
                UNLATCH_DISTANCE
                if swing_mode == "arc"
                else min(pull_distance(hinge), OPEN_DISTANCE)
            )
            arm.logger.info(
                f"Door pull: {pull * 1000:.0f} mm straight (hinge {hinge * 1000:.0f} mm away, {HINGE_TOLERANCE * 1000:.0f} mm off the arc)"
            )
            opened = pull_open(arm, unpress, pull)
        if opened and base is not None:
            # The door angle the straight pull opened
            pulled = math.degrees(math.asin(pull / max(hinge, pull)))
            return swing(
                arm,
                base,
                handle,
                door_width,
                swing_mode,
                baseline,
                pulled,
                perception,
                side,
            )
    return let_go(arm, opened)


def swing(
    arm,
    base,
    handle,
    door_width=door_swing.DOOR_WIDTH,
    swing_mode=SWING_MODE,
    baseline=None,
    pulled=0.0,
    perception=None,
    side=door_swing.HINGE_SIDE,
) -> bool:
    """Crack the door (``pulled`` deg open) to CRACK_ANGLE turning the base about the hinge holding the lever (or the arm alone, "arc"), let go, back off, push it open."""
    angle = (ARC_ANGLE if swing_mode == "arc" else CRACK_ANGLE) - pulled
    with arm.phase("swing_door"):
        hinge = door_swing.odom_hinge(arm, handle, side, door_width)
        closed = None if hinge is None else door_swing.odom_closed(arm, handle, hinge)
        if closed is None:
            arm.logger.error("Door swing: no TF from the handle to odom")
            return let_go(arm, False)
        if swing_mode == "compliant":
            turned = door_compliance.compliant_swing(
                arm, base, hinge, side=side, angle=angle, baseline=baseline
            )
        elif swing_mode == "arc":
            turned = arc_pull(arm, handle, side, door_width, angle)
        else:
            turned = door_swing.swing_open(arm, base, hinge, side=side, angle=angle)
    let_go(arm, True)
    with arm.phase("retreat_from_door"):
        if swing_mode == "arc":
            backed = arc_retreat(arm, door_swing.swing_sign(side) * turned)
        else:
            backed = arm.cartesian_approach(PULL, RETREAT_DISTANCE, FREE_SPEED)
        if not backed:
            arm.logger.warn("Door: backing off the lever did not complete")
        if swing_mode == "arc" and not tuck_round_leaf(
            arm, hinge, closed, door_width, pulled + turned, side
        ):
            arm.logger.warn(f"Door: could not tuck the arm in {TUCK_POSE}")
    least = ARC_MIN_CRACK if swing_mode == "arc" else CRACK_ANGLE - ANGLE_SLACK
    cracked = pulled + turned >= least
    arm.logger.info(
        f"Door {'cracked open' if cracked else 'not cracked open'}: swung {turned:.0f} of {angle:.0f} deg"
    )
    if not cracked:
        return False
    angle = pulled + turned
    return push_open(
        arm, base, handle, hinge, closed, door_width, angle, perception, side
    )


def arc_pull(arm, handle, side, door_width, angle) -> float:
    """Pull the held lever ``angle`` deg round the hinge with the arm alone, the gripper turning with the leaf, as far as it reaches; degrees turned."""
    sign = door_swing.swing_sign(side)
    hinge = door_swing.odom_hinge(arm, handle, side, door_width, "link_base")
    grasp = arm.link_pose(GRASP_LINK_FRAME)
    if hinge is None or grasp is None:
        arm.logger.error("Door arc: no TF from the handle or the gripper to link_base")
        return 0.0
    h = np.array([hinge.point.x, hinge.point.y])
    reach = arc_exit(arm, grasp, h, sign, arc_reach(arm, grasp, h, sign, angle))
    baseline = door_compliance.effort_baseline(arm)
    eef = door_compliance._in_frame(arm, "link_base", door_compliance.EEF_LINK)
    if reach <= 0.0 or baseline is None or eef is None:
        arm.logger.error("Door arc: no reach, joint efforts or TF")
        return 0.0
    start = eef[0] + eef[1].apply([0.0, 0.0, GRIPPER_REACH])
    radius = float(np.linalg.norm(start[:2] - h))
    # The whole gripper turns about the hinge at ARC_SPEED on the fingertips
    spin = np.array([0.0, 0.0, sign * ARC_SPEED / radius])
    turned, why = 0.0, "timed out"
    began = time.time()
    with arm.cartesian_velocity_mode("arc_pull"):
        while time.time() - began < ARC_TIMEOUT:
            arm.check_abort()
            eef = door_compliance._in_frame(arm, "link_base", door_compliance.EEF_LINK)
            efforts = door_compliance._efforts(arm)
            if eef is None or efforts is None:
                why = "lost TF or joint efforts"
                break
            tip = eef[0] + eef[1].apply([0.0, 0.0, GRIPPER_REACH])
            turned = door_compliance.door_angle(tip[:2], start[:2], h, sign)
            if turned >= reach:
                why = "reached the angle" if reach >= angle else "at the arm's reach"
                break
            rise = float(np.max(np.abs(efforts - baseline)))
            if rise > door_swing.EFFORT_LIMIT:
                why = f"arm effort up {rise:.1f}"
                break
            # Fingertips held on their start radius and height
            out = door_compliance.radial(tip[:2], h)
            off = radius - float(np.linalg.norm(tip[:2] - h))
            hold = ARC_GAIN * np.array([*(off * out), start[2] - tip[2]])
            # At link_eef, the xArm TCP the twist is about
            velocity = np.cross(spin, eef[0] - [*h, 0.0]) + hold
            arm.send_cartesian_velocity(
                velocity, spin, duration=door_compliance.ARM_COMMAND_DURATION
            )
            time.sleep(door_compliance.LOOP_PERIOD)
    arm.logger.info(
        f"Door arc: pulled {turned:.0f} deg round the hinge {radius:.2f} m away ({why})"
    )
    return turned


def arc_reach(arm, grasp, hinge_xy, sign: float, angle: float) -> float:
    """Degrees round ``hinge_xy`` (link_base) the ``grasp`` pose can be turned: IK along each chord, no wrist singularity (as drive_blocked)."""
    # Voxels of the leaf and the lever in the hand would block the IK at the grip
    arm.clear_octomap()
    angles = np.append(np.arange(0.0, angle, ARC_STEP), angle)
    poses = [_turned(grasp, hinge_xy, sign * a) for a in angles]
    for a, start, end in zip(angles, poses, poses[1:]):
        chord = _position(end) - _position(start)
        length = float(np.linalg.norm(chord))
        rate = arm.drive_joint_rate(start, chord / length, length)
        if rate is None or rate * ARC_SPEED > MAX_DRIVE_JOINT_SPEED:
            why = "no IK" if rate is None else f"{rate * ARC_SPEED:.2f} rad/s"
            arm.logger.info(f"Door arc: the arm reaches {a:.0f} deg ({why} past it)")
            return float(a)
    arm.logger.info(f"Door arc: the arm reaches all {angle:.0f} deg")
    return angle


def arc_exit(arm, grasp, hinge_xy, sign: float, reach: float) -> float:
    """Degrees, from ``reach`` down in ARC_STEP, the arc pull may stop at and still back off the lever and draw in (IK as drive_blocked)."""
    angle = reach
    while angle > 0.0:
        pose = _turned(grasp, hinge_xy, sign * angle)
        back = _back_off(sign * angle)
        clear = _shifted(pose, back * RETREAT_DISTANCE)
        moves = ((pose, back, RETREAT_DISTANCE), (clear, _inward(clear), ARC_PULL_IN))
        rates = (arm.drive_joint_rate(*move) for move in moves)
        if all(
            r is not None and r * FREE_SPEED / 1000.0 <= MAX_DRIVE_JOINT_SPEED
            for r in rates
        ):
            arm.logger.info(
                f"Door arc: stopping at {angle:.0f} deg, where the arm backs off the lever"
            )
            return angle
        angle -= ARC_STEP
    arm.logger.info(
        f"Door arc: the arm cannot back off the lever anywhere short of {reach:.0f} deg"
    )
    return 0.0


def arc_retreat(arm, turn: float) -> bool:
    """Back off the lever the arc pull turned ``turn`` deg, then draw in toward the arm base, clear of the leaf."""
    if not arm.cartesian_approach(_back_off(turn), RETREAT_DISTANCE, FREE_SPEED):
        return False
    pose = arm.link_pose(GRASP_LINK_FRAME)
    return pose is not None and arm.cartesian_approach(
        _inward(pose), ARC_PULL_IN, FREE_SPEED
    )


def tuck_round_leaf(arm, hinge, closed, width, angle, side) -> bool:
    """Tuck by TUCK_WAYPOINT with the leaf ``angle`` deg open in the planning scene, so the arm swings round it, not through it."""
    box = leaf_box(arm, hinge, closed, width, angle, side)
    if box is not None:
        arm.add_collision_object(box)
    try:
        if not arm.move_to_named_position(TUCK_WAYPOINT):
            arm.logger.warn(f"Door: no plan to {TUCK_WAYPOINT}, tucking from here")
        return tuck(arm)
    finally:
        if box is not None:
            arm.remove_collision_object(LEAF_ID)


def leaf_box(arm, hinge, closed, width, angle, side):
    """The leaf ``angle`` deg open about ``hinge`` (odom) as a base_link CollisionObject box, or None without TF."""
    along = door_swing.leaf_direction(closed, angle, side)
    # Away from the robot's side of the leaf, which turns toward it
    behind = door_swing.swing_sign(side) * np.array([along[1], -along[0]])
    centre = (
        np.array([hinge.point.x, hinge.point.y])
        + along * width / 2.0
        + behind * LEAF_THICKNESS / 2.0
    )
    pose = PoseStamped()
    pose.header.frame_id = ODOM_FRAME
    pose.pose.position.x, pose.pose.position.y = map(float, centre)
    pose.pose.position.z = sum(LEAF_SPAN) / 2.0
    yaw = math.atan2(along[1], along[0])
    set_quaternion(pose, Rotation.from_euler("z", yaw).as_quat())
    pose = arm.to_frame(pose, "base_link")
    if pose is None:
        return None
    box = CollisionObject()
    box.id, box.type, box.pose = LEAF_ID, "box", pose
    size = box.dimensions
    size.x, size.y, size.z = float(width), LEAF_THICKNESS, LEAF_SPAN[1] - LEAF_SPAN[0]
    return box


def tuck(arm) -> bool:
    """The arm to TUCK_POSE round the octomap (the leaf); once more after clearing it, when the leaf's smear blocks the plan."""
    if arm.move_to_named_position(TUCK_POSE):
        return True
    arm.logger.warn(f"Door: no plan to {TUCK_POSE} round the octomap, clearing it")
    arm.clear_octomap()
    return arm.move_to_named_position(TUCK_POSE)


def push_open(
    arm,
    base,
    handle,
    hinge,
    closed,
    door_width,
    angle,
    perception=None,
    side=door_swing.HINGE_SIDE,
) -> bool:
    """Push the leaf ``angle`` deg open to SWEEP_ANGLE from behind, check it with depth, once more if short, tuck."""
    opened = False
    for attempt in range(1, SWEEP_ATTEMPTS + 1):
        swept = sweep_open(arm, base, handle, hinge, closed, door_width, angle, side)
        if swept is None:
            break
        angle = swept
        if perception is not None:
            angle = measure_door(
                arm, base, perception, hinge, closed, door_width, swept, side
            )
        opened = angle >= OPEN_ANGLE
        arm.logger.info(
            f"Door {angle:.0f} deg open after sweep {attempt}{'' if opened else f', short of {OPEN_ANGLE:.0f}'}"
        )
        if opened:
            break
    with arm.phase("retract_arm"):
        if not tuck(arm):
            arm.logger.warn(f"Door: could not tuck the arm in {TUCK_POSE}")
    return opened


def sweep_open(
    arm, base, handle, hinge, closed, door_width, angle, side=door_swing.HINGE_SIDE
):
    """Base round the free edge, paddle behind the leaf, sweep to SWEEP_ANGLE, paddle out: the door angle by odometry, None on failure."""
    with arm.phase("reposition_base"):
        if not tuck(arm):
            arm.logger.error(f"Door: could not tuck the arm in {TUCK_POSE}")
            return None
        if not door_swing.reposition(arm, base, hinge, closed, door_width, angle, side):
            arm.logger.error("Door: could not drive the base round the free edge")
            return None
    with arm.phase("insert_paddle"):
        moves = insert_paddle(arm, handle, hinge, closed, door_width, angle, side)
        if moves is None:
            return None
    with arm.phase("sweep_door"):
        # The base turns about the hinge with the arm still, the paddle pushing the leaf
        turned = door_swing.swing_open(
            arm, base, hinge, side=side, angle=SWEEP_ANGLE - angle
        )
    with arm.phase("retract_paddle"):
        # The base turned with the leaf: the insertion's link_base moves, reversed
        slide, push = moves
        length = float(np.linalg.norm(slide))
        if not (
            arm.cartesian_approach(-push, PADDLE_BACKOFF, FREE_SPEED)
            and arm.cartesian_approach(-slide / length, length, FREE_SPEED)
        ):
            arm.logger.error("Door paddle: backing out from behind the leaf failed")
            return None
    arm.logger.info(f"Door swept to {angle + turned:.0f} deg by odometry")
    return angle + turned


def measure_door(
    arm,
    base,
    perception,
    hinge,
    closed,
    door_width,
    swept,
    side=door_swing.HINGE_SIDE,
) -> float:
    """Degrees the door is open by depth from in front of the doorway; ``swept`` (odometry) when unseen."""
    with arm.phase("check_door"):
        # The base turned with the leaf, so it sees the leaf edge-on until it steps aside
        h = np.array([hinge.point.x, hinge.point.y])
        view = door_swing.doorway_view(h, closed, door_width, side)
        if not (
            tuck(arm)
            and base.move_to(view)
            and arm.move_to_named_position(
                DOOR_HANDLE_STARE_POSE, velocity=FAST_VELOCITY
            )
        ):
            arm.logger.warn("Door: could not look at the doorway, going by odometry")
            return swept
        time.sleep(SHELF_SURVEY_SETTLE)
        answer = perception.detect_door_angle(hinge, closed, door_width)
    if answer is None:
        return swept
    arm.logger.info(f"Door seen {answer.angle:.0f} deg open (odometry {swept:.0f})")
    return float(answer.angle)


def insert_paddle(
    arm, handle, hinge, closed, door_width, angle, side=door_swing.HINGE_SIDE
):
    """Close the gripper into a paddle, take it round the free edge behind the leaf, slide it in, close in on the leaf: (slide, push) in link_base, None on failure."""
    h = np.array([hinge.point.x, hinge.point.y])
    past, pushing, opening = door_swing.paddle_points(
        h, closed, door_width, angle, side
    )
    centre = arm.to_frame(handle.center, ODOM_FRAME)
    if centre is None:
        arm.logger.error("Door paddle: no TF from the handle to odom")
        return None
    height = centre.point.z - PUSH_DROP
    arm.close_gripper()
    # Voxels of the leaf at its earlier angles would block the IK behind it
    arm.clear_octomap()
    # Fingers closing toward the leaf first, then away (the wrist turned over)
    for closing in (opening, -opening):
        points = (past, pushing, pushing + opening)
        poses = [paddle_pose(arm, p, height, pushing - past, closing) for p in points]
        if any(pose is None for pose in poses):
            arm.logger.error("Door paddle: no TF from odom to link_base")
            return None
        slide = _position(poses[1]) - _position(poses[0])
        length = float(np.linalg.norm(slide))
        ik = arm.nearest_ik(poses[0])
        rate = None
        if ik is not None:
            rate = arm.drive_joint_rate(poses[0], slide / length, length, ik[2])
        if rate is not None and rate * FREE_SPEED / 1000.0 <= MAX_DRIVE_JOINT_SPEED:
            break
        why = (
            "unreachable"
            if rate is None
            else f"slide at {rate * FREE_SPEED / 1000.0:.2f} rad/s"
        )
        arm.logger.warn(
            f"Door paddle: {why} with the fingers closing along {np.round(closing, 2).tolist()}"
        )
    else:
        arm.logger.error("Door paddle: no way round the free edge")
        return None
    if not arm.move_joints(ik[0], velocity=GRASP_VELOCITY):
        arm.logger.error("Door paddle: the joint move past the free edge failed")
        return None
    if not arm.cartesian_approach(slide / length, length, FREE_SPEED):
        arm.logger.error("Door paddle: the slide behind the leaf did not complete")
        return None
    push = _position(poses[2]) - _position(poses[1])
    result = arm.force_guarded_descent(PADDLE_GUARD, push / np.linalg.norm(push))
    if result.descended_m <= 0.0:
        arm.logger.error("Door paddle: closing in on the leaf could not start")
        return None
    arm.logger.info(
        f"Door paddle: {'touched the leaf' if result.contact else 'no contact'} after {result.descended_m * 1000:.0f} mm"
    )
    return slide, push / np.linalg.norm(push)


def paddle_pose(arm, point, height: float, axis, closing):
    """link_base pose putting the fingertips at odom (``point``, ``height``), pointing ``axis``, closing along ``closing``."""
    z = np.append(axis / np.linalg.norm(axis), 0.0)
    y = np.append(closing, 0.0)
    pose = PoseStamped()
    pose.header.frame_id = ODOM_FRAME
    pose.pose.position.x, pose.pose.position.y = map(float, point)
    pose.pose.position.z = float(height)
    quat = Rotation.from_matrix(np.column_stack((np.cross(y, z), y, z))).as_quat()
    set_quaternion(pose, quat)
    tip = offset_along_approach(pose, arm.tip_offset("geometric_tip_offset"))
    return arm.to_frame(tip, "link_base")


def grasp_poses(arm, handle) -> list:
    """(label, link_base pose) straight-on grasps per pitch, camera toward the middle first."""
    centre = arm.to_frame(handle.center, "link_base")
    if centre is None:
        return []
    point = centre.point
    front = np.array([point.x, point.y, point.z])
    # link_base x is the robot's left: a handle on the left puts the camera on the right first.
    ups = [1.0, -1.0] if point.x > 0 else [-1.0, 1.0]
    poses = []
    for pitch in PITCHES:
        down = math.radians(pitch)
        # The deepest fingertip stays FINGER_CLEARANCE off the door.
        deepest = FINGER_SPAN * math.sin(down)
        room = handle.standoff - FINGER_CLEARANCE - deepest
        past = min(GRASP_PAST, room) if handle.standoff > 0 else GRASP_PAST - deepest
        tip = front + APPROACH * past
        axis = np.array([0.0, -math.cos(down), -math.sin(down)])
        for up in ups:
            # The fingers close along the grasp frame's y: about vertical, across the lever.
            closing = up * np.array([0.0, -math.sin(down), math.cos(down)])
            side = np.cross(closing, axis)
            pose = PoseStamped()
            pose.header.frame_id = "link_base"
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = map(
                float, tip
            )
            quat = Rotation.from_matrix(
                np.column_stack((side, closing, axis))
            ).as_quat()
            set_quaternion(pose, quat)
            # The ZED sits on the grasp frame's -x.
            camera = "left" if side[0] < 0 else "right"
            label = f"pitch {pitch:.0f} deg, camera {camera}"
            grasp = offset_along_approach(pose, arm.tip_offset("geometric_tip_offset"))
            poses.append((label, grasp))
    return poses


def choose_grasp(arm, poses):
    """(label, pre-grasp joints) of the first candidate passing every check, or None."""
    for label, grasp in poses:
        ik = arm.nearest_ik(_shifted(grasp, -APPROACH * PRE_GRASP))
        if ik is None:
            arm.logger.warn(f"Door grasp ({label}) skipped: pre-grasp unreachable")
            continue
        joints, change, solution = ik
        swing = float(np.abs(change).max())
        if abs(change[0]) > MAX_BASE_TURN or swing > MAX_PREGRASP_SWING:
            arm.logger.warn(
                f"Door grasp ({label}) skipped: joint changes {change.round(0).tolist()} deg"
            )
            continue
        why = drive_blocked(arm, grasp, solution)
        if why:
            arm.logger.warn(f"Door grasp ({label}) skipped: {why}")
            continue
        arm.logger.info(
            f"Door grasp ({label}) chosen: joint changes {change.round(0).tolist()} deg"
        )
        return label, joints
    return None


def drive_blocked(arm, grasp, seed=None) -> str:
    """Why the approach or push/pull drive crosses the wrist singularity, or ""."""
    drives = (
        (
            _shifted(grasp, -APPROACH * PRE_GRASP),
            APPROACH,
            PRE_GRASP,
            APPROACH_GUARD.descent_speed,
        ),
        # The unlatch pull back to the unlatch push, at the pressed lever's height.
        (
            _shifted(grasp, PULL * UNLATCH_DISTANCE + DOWN * LEVER_DROP),
            PUSH,
            2 * UNLATCH_DISTANCE,
            OPEN_GUARD.descent_speed,
        ),
        # The straight pull at the grasp height (about a 0.6-0.9 m hinge).
        (grasp, PULL, OPEN_DISTANCE, PULL_SPEED),
    )
    # Seeded with the pre-grasp solution, so the drives are checked on the branch the arm will be in.
    for start, direction, distance, speed in drives:
        rate = arm.drive_joint_rate(start, direction, distance, seed)
        if rate is None:
            return "no IK along the drive"
        joint_speed = rate * speed / 1000.0
        if joint_speed > MAX_DRIVE_JOINT_SPEED:
            return f"drive crosses the wrist singularity ({joint_speed:.2f} rad/s)"
    return ""


def press_lever(arm, side=door_swing.HINGE_SIDE):
    """Press with joint 5, else straight down; returns the undo, None on failure."""
    joint5, grasp = arm.link_pose("link5"), arm.link_pose(GRASP_LINK_FRAME)
    if joint5 is None or grasp is None:
        return None
    axis = _rotation(joint5).apply([0.0, 0.0, 1.0])
    tip = _position(grasp) + _rotation(grasp).apply([0.0, 0.0, GRIPPER_REACH])
    # Fingertip motion per radian of +joint5.
    swing = np.cross(axis, tip - _position(joint5))
    radius = float(np.linalg.norm(swing))
    if radius < 1e-3 or abs(swing[2]) < MIN_VERTICAL_SWING * radius:
        # A handle off to the side rolls joint 4, so joint 5 swings sideways.
        arm.logger.info(
            "Joint 5 swings the gripper sideways here: pressing the lever straight down"
        )
        # The pivot sits opposite the hinge: left of the grasp for a right hinge
        roll = LEVER_ROLL if side == "right" else -LEVER_ROLL
        # Roll about +x_base, ending with the drop.
        roll_rate = math.radians(roll) * PRESS_SPEED / (LEVER_DROP * 1000)
        if not arm.cartesian_approach(
            DOWN, LEVER_DROP, PRESS_SPEED, angular=APPROACH * roll_rate
        ):
            arm.logger.error(
                f"Pressing the lever {LEVER_DROP * 1000:.0f} mm down did not complete"
            )
            return None
        arm.logger.info(
            f"Lever pressed {LEVER_DROP * 1000:.0f} mm, rolled {roll:+.0f} deg"
        )
        return lambda: arm.cartesian_approach(
            -DOWN, LEVER_DROP, PRESS_SPEED, angular=-APPROACH * roll_rate
        )
    turn = -math.copysign(LEVER_TURN, swing[2])
    joints = arm.get_joints(degrees=True)
    joints["joints"]["joint5"] += turn
    arm.logger.info(
        f"Pressing the lever: joint 5 {turn:+.1f} deg, {radius * math.sin(math.radians(LEVER_TURN)) * 1000:.0f} mm down at the fingertips"
    )
    arm.clear_octomap()
    if not arm.move_joints(joints, velocity=LEVER_VELOCITY):
        return None

    def unpress():
        back = arm.get_joints(degrees=True)
        back["joints"]["joint5"] -= turn
        return arm.move_joints(back, velocity=LEVER_VELOCITY)

    return unpress


def guarded_open(arm, direction, name: str, unpress):
    """Unlatch under OPEN_GUARD, then ``unpress``: (opened, m moved, latched)."""
    first = arm.force_guarded_descent(
        replace(OPEN_GUARD, max_descent=UNLATCH_DISTANCE), direction
    )
    moved = first.descended_m
    if first.contact or moved < UNLATCH_DISTANCE:
        why = "too much effort" if first.contact else "stalled"
        arm.logger.warn(
            f"Door {name}: {why} after {moved * 1000:.0f} mm, it does not open this way"
        )
        return False, moved, True
    arm.logger.info(f"Door {name}: unlatched, back up to the grasp height")
    if not unpress():
        arm.logger.warn(
            f"Door {name}: going back up to the grasp height did not complete"
        )
        return False, moved, False
    arm.logger.info(f"Door opened by a {name} of {moved * 1000:.0f} mm")
    return True, moved, False


def pull_open(arm, unpress, distance: float) -> bool:
    """Pull UNLATCH_DISTANCE with the lever down, ``unpress``, pull the rest; cartesian, no force guard."""
    if not arm.cartesian_approach(PULL, UNLATCH_DISTANCE, PULL_SPEED):
        arm.logger.warn("Door pull: the unlatch pull did not complete")
        return False
    arm.logger.info("Door pull: unlatched, back up to the grasp height")
    if not unpress():
        arm.logger.warn("Door pull: going back up to the grasp height did not complete")
        return False
    rest = distance - UNLATCH_DISTANCE
    if rest > 0.0 and not arm.cartesian_approach(PULL, rest, PULL_SPEED):
        arm.logger.warn("Door pull: the rest of the pull did not complete")
        return False
    arm.logger.info(f"Door opened by a pull of {distance * 1000:.0f} mm")
    return True


def pull_distance(hinge: float) -> float:
    """Straight pull that keeps the handle within HINGE_TOLERANCE of its arc about the hinge."""
    if hinge <= HINGE_TOLERANCE:
        return FALLBACK_PULL
    return hinge * math.sin(math.acos(1.0 - HINGE_TOLERANCE / hinge))


def let_go(arm, result: bool) -> bool:
    """Open the gripper and stay there; returns ``result``."""
    with arm.phase("release_handle"):
        arm.open_gripper()
    return result


def describe(handle) -> str:
    """One line with where the handle is and how big (a DetectDoorHandle response)."""
    c, n = handle.center.point, handle.door_normal
    yaw = math.degrees(math.atan2(-n.y, -n.x))
    return (
        f"at ({c.x:.3f}, {c.y:.3f}, {c.z:.3f}) {handle.center.header.frame_id} | length {handle.length * 1000:.0f} mm, "
        f"thickness {handle.thickness * 1000:.0f} mm, stand-off {handle.standoff * 1000:.0f} mm | door yaw {yaw:.1f} deg, "
        f"fit {handle.residual * 1000:.1f} mm | frames {handle.frames_found}/{handle.frames_used}"
    )


def _shifted(pose, vector) -> PoseStamped:
    """Copy of ``pose`` moved by ``vector`` (m, in its frame), same orientation."""
    moved = copy.deepcopy(pose)
    p = moved.pose.position
    p.x, p.y, p.z = (float(a + b) for a, b in zip((p.x, p.y, p.z), vector))
    return moved


def _back_off(turn: float) -> np.ndarray:
    """Straight off the lever (link_base) once the arc pull turned it ``turn`` deg with the leaf."""
    return Rotation.from_euler("z", turn, degrees=True).apply(PULL)


def _inward(pose) -> np.ndarray:
    """Level unit vector (link_base) from ``pose`` toward the arm base."""
    p = pose.pose.position
    flat = -np.array([p.x, p.y, 0.0])
    return flat / np.linalg.norm(flat)


def _turned(pose, hinge_xy, degrees: float) -> PoseStamped:
    """Copy of ``pose`` turned ``degrees`` about the vertical axis through ``hinge_xy`` (its frame)."""
    turn = Rotation.from_euler("z", degrees, degrees=True)
    moved = copy.deepcopy(pose)
    p = moved.pose.position
    p.x, p.y = map(
        float, hinge_xy + turn.apply([p.x - hinge_xy[0], p.y - hinge_xy[1], 0.0])[:2]
    )
    set_quaternion(moved, (turn * _rotation(pose)).as_quat())
    return moved


def _position(pose) -> np.ndarray:
    p = pose.pose.position
    return np.array([p.x, p.y, p.z])


def _rotation(pose) -> Rotation:
    o = pose.pose.orientation
    return Rotation.from_quat([o.x, o.y, o.z, o.w])


__all__ = [
    "arc_exit",
    "arc_pull",
    "arc_reach",
    "arc_retreat",
    "choose_grasp",
    "describe",
    "drive_blocked",
    "execute",
    "grasp_poses",
    "guarded_open",
    "insert_paddle",
    "leaf_box",
    "measure_door",
    "pick_handle",
    "press_lever",
    "pull_open",
    "pull_distance",
    "push_open",
    "sweep_open",
    "swing",
    "tuck",
    "tuck_round_leaf",
]
