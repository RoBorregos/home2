import copy
import numpy as np
from geometry_msgs.msg import PoseStamped
from moveit_msgs.srv import GetPositionIK, GetStateValidity
from moveit_msgs.msg import ContactInformation
from frida_constants.manipulation_constants import GRASP_LINK_FRAME
from frida_motion_planning.utils.ros_utils import wait_for_future
from frida_pymoveit2.robots.xarm6 import MOVE_GROUP_ARM, joint_names
from sensor_msgs.msg import JointState

IK_TIMEOUT_SEC = 0.2
DRIVE_STEP = 0.005
SEARCH_IK_TIMEOUT_SEC = 0.05
SEARCH_TRIES = 12


def compute_ik(
    compute_ik_client,
    pose_stamped,
    avoid_collisions: bool,
    seed_joint_state=None,
    timeout_sec: float = IK_TIMEOUT_SEC,
):
    """
    Solve inverse kinematics for `pose_stamped`

    Args:
        compute_ik_client: client for /compute_ik (GetPositionIK).
        pose_stamped: target pose of GRASP_LINK_FRAME.
        avoid_collisions: whether the IK solution must be collision-free.
        seed_joint_state: optional JointState used as the IK seed.

    Returns:
        The GetPositionIK response (inspect `.error_code` / `.solution`), or
        None if the service is unavailable or the call failed.
    """
    if not compute_ik_client.wait_for_service(timeout_sec=2.0):
        return None

    req = GetPositionIK.Request()
    req.ik_request.group_name = MOVE_GROUP_ARM
    req.ik_request.ik_link_name = GRASP_LINK_FRAME
    req.ik_request.pose_stamped = pose_stamped
    req.ik_request.avoid_collisions = avoid_collisions
    req.ik_request.timeout.sec = 0
    req.ik_request.timeout.nanosec = int(timeout_sec * 1e9)
    if seed_joint_state is not None:
        req.ik_request.robot_state.joint_state = seed_joint_state

    future = compute_ik_client.call_async(req)
    wait_for_future(future)
    return future.result()


def endpoint_self_collides(
    compute_ik_client,
    state_validity_client,
    pose_stamped: PoseStamped,
    latest_joint_state=None,
    logger=None,
) -> bool:
    """
    Check whether the robot would be in self-collision at the given pose.

    Uses MoveIt's /compute_ik followed by /check_state_validity, filtering the
    reported contacts to ROBOT_LINK <-> ROBOT_LINK pairs only. Collisions with
    WORLD_OBJECT (clothes/basket) are intentionally ignored.

    Args:
        compute_ik_client: client for /compute_ik (GetPositionIK).
        state_validity_client: client for /check_state_validity (GetStateValidity).
        pose_stamped: target pose of GRASP_LINK_FRAME to validate.
        latest_joint_state: optional JointState used as the IK seed.
        logger: optional rclpy logger for diagnostics.

    Returns:
        True if the pose should be skipped (self-collision or unreachable),
        False if it is safe to attempt. Fails open (False) if the MoveIt
        services are unavailable.
    """

    def _warn(msg):
        if logger is not None:
            logger.warn(msg)

    ik_resp = compute_ik(
        compute_ik_client,
        pose_stamped,
        avoid_collisions=False,
        seed_joint_state=latest_joint_state,
    )
    if ik_resp is None:
        _warn("[SelfCollision] /compute_ik unavailable, skipping check")
        return False
    if ik_resp.error_code.val != ik_resp.error_code.SUCCESS:
        _warn(
            f"[SelfCollision] IK failed (error_code={ik_resp.error_code.val}); "
            "treating endpoint as unreachable"
        )
        return True

    if not state_validity_client.wait_for_service(timeout_sec=2.0):
        _warn("[SelfCollision] /check_state_validity unavailable, skipping check")
        return False

    sv_req = GetStateValidity.Request()
    sv_req.robot_state = ik_resp.solution
    sv_req.group_name = MOVE_GROUP_ARM

    sv_future = state_validity_client.call_async(sv_req)
    wait_for_future(sv_future)
    sv_resp = sv_future.result()
    if sv_resp is None:
        _warn("[SelfCollision] state validity call returned None, skipping check")
        return False

    if sv_resp.valid:
        return False

    # Not valid: only treat robot-robot contacts as a blocking self-collision.
    for c in sv_resp.contacts:
        if (
            c.body_type_1 == ContactInformation.ROBOT_LINK
            and c.body_type_2 == ContactInformation.ROBOT_LINK
        ):
            _warn(
                f"[SelfCollision] Robot self-collision between "
                f"'{c.contact_body_1}' and '{c.contact_body_2}'"
            )
            return True

    # Invalid only due to world/attached objects (e.g. clothes) -> allowed.
    return False


def drive_joint_rate(
    compute_ik_client,
    pose_stamped: PoseStamped,
    direction,
    distance: float,
    seed=None,
    check_start: bool = True,
    timeout_sec: float = IK_TIMEOUT_SEC,
):
    """Largest rad/m any joint needs along the drive (xArm C24 check); None without IK."""
    steps = int(np.ceil(distance / DRIVE_STEP - 1e-6))
    previous, rate = None, 0.0
    for step in range(steps + 1):
        travelled = min(step * DRIVE_STEP, distance)
        pose = copy.deepcopy(pose_stamped)
        pose.pose.position.x += float(direction[0]) * travelled
        pose.pose.position.y += float(direction[1]) * travelled
        pose.pose.position.z += float(direction[2]) * travelled
        response = compute_ik(
            compute_ik_client,
            pose,
            avoid_collisions=check_start and step == 0,
            seed_joint_state=seed,
            timeout_sec=timeout_sec,
        )
        if response is None or response.error_code.val != response.error_code.SUCCESS:
            return None
        seed = response.solution.joint_state
        joints = np.array(seed.position)
        if previous is not None:
            rate = max(
                rate, np.abs(joints - previous[1]).max() / (travelled - previous[0])
            )
        previous = (travelled, joints)
    return rate


def find_drive_start(
    compute_ik_client,
    pose_stamped,
    direction,
    distance: float,
    current,
    good_rate: float,
    max_rate: float,
):
    """Joints at the pose whose drive needs the least rad/m; None if all exceed max_rate.

    IK gives one arm position per seed, so it is seeded around the current joints,
    nearest first, until a drive needs no more than ``good_rate``.
    """
    now = dict(zip(current.name, current.position))
    now = np.array([now[name] for name in joint_names()])
    offsets = np.random.default_rng(0).normal(0.0, 1.0, (SEARCH_TRIES, len(now)))
    offsets[0] = 0.0
    best, best_rate = None, max_rate
    for offset in sorted(offsets, key=np.linalg.norm):
        seed = JointState(name=joint_names(), position=(now + offset).tolist())
        response = compute_ik(
            compute_ik_client, pose_stamped, True, seed, SEARCH_IK_TIMEOUT_SEC
        )
        if response is None or response.error_code.val != response.error_code.SUCCESS:
            continue
        start = response.solution.joint_state
        rate = drive_joint_rate(
            compute_ik_client,
            pose_stamped,
            direction,
            distance,
            start,
            timeout_sec=SEARCH_IK_TIMEOUT_SEC,
        )
        if rate is not None and rate <= best_rate:
            best, best_rate = start, rate
            if rate <= good_rate:
                break
    return best
