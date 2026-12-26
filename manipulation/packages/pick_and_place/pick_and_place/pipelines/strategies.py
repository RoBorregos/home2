"""Pick motion strategies: how the arm actually closes on an object.

Five algorithms cover every object the robot picks. Which one runs is decided
by ``resolve_pick_strategy(object_name)`` and looked up in ``STRATEGIES`` at the
bottom of this file; the numbers each one uses come from
``config/pick_profiles.yaml``.
"""

from dataclasses import dataclass
from typing import Optional

from frida_constants.manipulation_constants import GRASP_LINK_FRAME
from geometry_msgs.msg import PoseStamped

from pick_and_place.pipelines.classification import (
    PICK_STRATEGY_BOWL,
    PICK_STRATEGY_FLAT,
    PICK_STRATEGY_GEOMETRIC,
    PICK_STRATEGY_SHELF,
    PICK_STRATEGY_GPD,
    PICK_STRATEGY_PEAK,
    PICK_STRATEGY_RIM,
)
from pick_and_place.pipelines.errors import PickAttemptFailed, PickHardwareError
from pick_and_place.pipelines.profiles import PickProfile
from pick_and_place.robot.geometry import (
    approach_axis,
    offset_along_approach,
    offset_z,
)


@dataclass(frozen=True)
class GraspCandidate:
    """One grasp attempt: a pose in the EE-link frame plus its provenance.

    The tip offset and the per-alternative step are already applied to ``pose``
    by the pick pipeline, so strategies work in EE-link coordinates throughout.
    """

    pose: PoseStamped
    score: float
    pose_index: int
    alternative_index: int
    surface_z: Optional[float] = None  # table under the object, base_link

    def label(self) -> str:
        return f"pose={self.pose_index} alt={self.alternative_index}"


@dataclass
class PickOutcome:
    """What a successful pick achieved.

    Carried from the pick pipeline to the place pipeline. The height fields stay
    zero for strategies that attach no collision object, and the place pipeline
    treats zero as "unknown".
    """

    pick_pose: Optional[PoseStamped] = None
    grasp_score: float = 0.0
    object_name: str = ""
    object_pick_height: float = 0.0
    object_height: float = 0.0
    place_top_down: bool = False
    place_height: float = 0.0
    release_height: Optional[float] = None  # wrist above the pick table


class PickStrategy:
    """Base for the motion strategies."""

    def __init__(self, profile: PickProfile):
        self.profile = profile

    @property
    def name(self) -> str:
        return self.profile.name

    def attempt(self, arm, candidate: GraspCandidate) -> PickOutcome:
        """Execute one grasp attempt.

        Returns a PickOutcome on success. Raises PickAttemptFailed to move on to
        the next candidate, or PickAborted / PickHardwareError to stop the task.
        """
        raise NotImplementedError


class FixedDistanceDescentPick(PickStrategy):
    """Rise to a pre-grasp above the target, then descend a known distance.

    Used where the target height is trustworthy: the rim of a basket, or
    the top of a pile of clothes. The descent runs under xArm cartesian velocity
    closed on TCP Z, so the octomap noise these cavities generate cannot affect
    it. Rim and peak differ only in their profile, the descent being
    ``pre_grasp_height - grasp_z_tweak``.
    """

    def attempt(self, arm, candidate: GraspCandidate) -> PickOutcome:
        profile = self.profile

        if profile.validate_endpoint:
            with arm.phase("validate_endpoint"):
                endpoint = offset_z(candidate.pose, profile.grasp_z_tweak)
                if arm.endpoint_self_collides(endpoint):
                    raise PickAttemptFailed("descent endpoint self-collides with robot")

        with arm.phase("open_gripper"):
            arm.open_gripper()

        pre_grasp = offset_z(candidate.pose, profile.pre_grasp_height)
        with arm.phase("approach_pre_grasp"):
            arm.clear_octomap()
            if not arm.move_to_pregrasp(pre_grasp, profile.pre_grasp_velocity):
                raise PickAttemptFailed("pre-grasp unreachable")

        with arm.phase("descend"):
            # Clear again: the arm has moved
            arm.clear_octomap()
            arm.check_abort()
            descent = profile.effective_descent_distance
            if not arm.fixed_distance_descent(descent, profile.descent_speed):
                raise PickAttemptFailed(
                    f"fixed-distance descent of {descent * 1000:.0f} mm did not complete"
                )

        with arm.phase("close_gripper"):
            arm.close_gripper(settle_s=profile.close_settle)

        # No lift: the pick pipeline chooses the return pose.
        return PickOutcome(pick_pose=candidate.pose, grasp_score=candidate.score)


class CartesianApproachPick(PickStrategy):
    """Back off along the grasp's approach axis, then close straight in on it.

    The rim strategy, tilted: the arm moves to a pre-grasp behind the grasp, drives
    straight forward along the approach axis, closes, attaches the fitted object and
    saves the PickOutcome data like height.
    """

    def attempt(self, arm, candidate: GraspCandidate) -> PickOutcome:
        profile = self.profile

        if profile.validate_endpoint:
            with arm.phase("validate_endpoint"):
                if arm.endpoint_self_collides(candidate.pose):
                    raise PickAttemptFailed("grasp pose self-collides with robot")

        # No settle: the gripper finishes opening during the pre-grasp move.
        with arm.phase("open_gripper"):
            arm.open_gripper(settle_s=0.0)

        pre_grasp = offset_along_approach(candidate.pose, -profile.pre_grasp_height)
        with arm.phase("approach_pre_grasp"):
            arm.clear_octomap()
            if profile.max_drive_joint_speed is not None:
                self._check_drive(arm, pre_grasp, approach_axis(candidate.pose))
            if not arm.move_to_pregrasp(pre_grasp, profile.pre_grasp_velocity):
                raise PickAttemptFailed("pre-grasp unreachable")

        with arm.phase("cartesian_approach"):
            arm.check_abort()
            distance = profile.effective_descent_distance
            if not arm.cartesian_approach(
                approach_axis(candidate.pose),
                distance,
                profile.descent_speed,
                close_on_reach=True,
            ):
                raise PickAttemptFailed(
                    f"approach of {distance * 1000:.0f} mm did not complete"
                )

        with arm.phase("attach_object"):
            arm.attach_pick_object()

        if profile.lift_after_grasp:
            with arm.phase("lift"):
                arm.clear_octomap()
                arm.move_to_pose(
                    offset_z(candidate.pose, profile.post_grasp_height), velocity=0.6
                )

        return PickOutcome(pick_pose=candidate.pose, grasp_score=candidate.score)

    def _check_drive(self, arm, pre_grasp, direction) -> None:
        """Skip the candidate before moving if its drive crosses the wrist singularity."""
        profile = self.profile
        rate = arm.drive_joint_rate(
            pre_grasp, direction, profile.effective_descent_distance
        )
        if rate is None:
            raise PickAttemptFailed("no IK along the drive")
        joint_speed = rate * profile.descent_speed / 1000.0
        if joint_speed > profile.max_drive_joint_speed:
            raise PickAttemptFailed(
                f"drive crosses the wrist singularity ({joint_speed:.2f} rad/s)"
            )


class ForceGuardedDescentPick(PickStrategy):
    """Descend onto a flat object until joint effort reports contact.

    Forks, plates and sponges are too thin to descend onto by position: the
    perceived height is not accurate to the millimetre, so a fixed descent
    either stops short or drives into the table.

    The pre-grasp seeds IK from the current joints, to avoid a flipped-wrist
    solution that would hit the table on descent.
    """

    def _descend(self, arm, candidate: GraspCandidate, on_contact=None):
        """Open, go above the target and descend. Returns (pre_grasp, ContactResult)."""
        profile = self.profile

        # No settle: the gripper finishes opening during the pre-grasp move.
        with arm.phase("open_gripper"):
            arm.open_gripper(settle_s=0.0)

        pre_grasp = offset_z(candidate.pose, profile.pre_grasp_height)
        with arm.phase("approach_pre_grasp"):
            arm.clear_octomap()
            if not arm.move_to_pregrasp(pre_grasp, profile.pre_grasp_velocity):
                raise PickAttemptFailed("pre-grasp unreachable")

        with arm.phase("descend"):
            arm.clear_octomap()
            arm.check_abort()
            result = arm.force_guarded_descent(profile.force_guard, on_contact)
        return pre_grasp, result

    def attempt(self, arm, candidate: GraspCandidate) -> PickOutcome:
        profile = self.profile

        pre_grasp, result = self._descend(arm, candidate)
        if not result.contact:
            raise PickAttemptFailed(
                f"no contact after descending {result.descended_m * 1000:.0f} mm"
            )

        with arm.phase("retract"):
            # Retract from the measured contact point, never the nominal target.
            contact_z = pre_grasp.pose.position.z - result.descended_m
            retract_pose = offset_z(pre_grasp, 0.0)
            retract_pose.pose.position.z = contact_z + profile.post_contact_retract
            arm.move_to_pose(retract_pose, velocity=0.1)

        with arm.phase("close_gripper"):
            arm.close_gripper(settle_s=profile.close_settle)

        if profile.lift_after_grasp:
            with arm.phase("lift"):
                arm.move_to_pose(pre_grasp, velocity=0.35)

        # Grasp point's height above the measured contact: how far retract
        # moved it up, so place knows how high to release above the surface.
        return PickOutcome(
            pick_pose=candidate.pose,
            grasp_score=candidate.score,
            object_pick_height=profile.post_contact_retract,
        )


class ForceGuardedRimPick(ForceGuardedDescentPick):
    """Straddle a bowl's rim, descend until contact, grip and lift straight up."""

    def attempt(self, arm, candidate: GraspCandidate) -> PickOutcome:
        profile = self.profile
        guard = profile.force_guard

        if profile.validate_endpoint:
            with arm.phase("validate_endpoint"):
                if arm.endpoint_self_collides(candidate.pose):
                    raise PickAttemptFailed("grasp pose self-collides with robot")

        release_height = None

        def on_contact(descended):
            nonlocal release_height
            release_height = self._grip_and_lift(arm, descended, candidate)

        _, result = self._descend(arm, candidate, on_contact)

        depth_mm = result.descended_m * 1000
        if not result.contact:
            self._back_out(arm, result.descended_m)
            raise PickAttemptFailed(f"no contact after {depth_mm:.0f} mm")
        if result.descended_m < guard.early_contact_descent:
            self._back_out(arm, result.descended_m)
            raise PickAttemptFailed(
                f"contact after only {depth_mm:.0f} mm, probably the rim"
            )

        return PickOutcome(
            pick_pose=candidate.pose,
            grasp_score=candidate.score,
            place_height=profile.place_height,
            release_height=release_height,
        )

    def _grip_and_lift(
        self, arm, descended: float, candidate: GraspCandidate
    ) -> Optional[float]:
        """Grip, lift and return the wrist height above the table to release at."""
        profile = self.profile
        guard = profile.force_guard
        if profile.post_contact_retract:
            arm.rise(profile.post_contact_retract, guard.descent_speed)
        if descended < guard.early_contact_descent:
            return None
        with arm.phase("close_gripper"):
            arm.close_gripper(settle_s=profile.close_settle)
        # Read before the lift, while the bowl rests on the table.
        grip = arm.link_pose(GRASP_LINK_FRAME, "base_link")
        with arm.phase("lift"):
            arm.check_abort()
            arm.rise(profile.post_grasp_height, guard.descent_speed)
        if grip is None or candidate.surface_z is None:
            return None
        return grip.pose.position.z - candidate.surface_z + profile.place_clearance

    def _back_out(self, arm, distance: float) -> None:
        if distance > 0.0:
            with arm.phase("back_out"):
                self._rise(arm, distance)

    def _rise(self, arm, distance: float) -> None:
        arm.check_abort()
        if not arm.fixed_distance_descent(
            distance, self.profile.force_guard.descent_speed, descend=False
        ):
            # Stops the task: a planned move could hit the bowl.
            raise PickHardwareError("could not rise straight up from the bowl")


class DirectGraspPick(PickStrategy):
    """Plan straight to a GPD-generated grasp and close on it.

    The default for anything without a specialised behavior. GPD grasps already
    approach from a reachable direction, so MoveIt plans the whole approach in
    one go, with no pre-grasp or descent phase. It is also the only strategy
    that attaches the object in the planning scene, which is what lets it report
    the heights the place pipeline needs.
    """

    def attempt(self, arm, candidate: GraspCandidate) -> PickOutcome:
        with arm.phase("move_to_grasp"):
            if not arm.move_to_pregrasp(candidate.pose, allow_pose_goal=False):
                raise PickAttemptFailed("grasp pose unreachable")

        with arm.phase("attach_object"):
            attachment = arm.attach_pick_object()

        with arm.phase("close_gripper"):
            arm.close_gripper(settle_s=self.profile.close_settle)

        outcome = PickOutcome(pick_pose=candidate.pose, grasp_score=candidate.score)

        if not attachment.attached:
            arm.logger.error(
                "Failed to attach object to the planning scene; "
                "reporting the pick without object heights"
            )
            return outcome

        if attachment.lowest_object is not None:
            outcome.object_pick_height = arm.object_pick_height(
                attachment.lowest_object, candidate.pose
            )
        if (
            attachment.lowest_object is not None
            and attachment.highest_object is not None
        ):
            outcome.object_height = arm.object_height(
                attachment.lowest_object, attachment.highest_object
            )
        return outcome


# Which strategy handles which profile.
STRATEGIES = {
    PICK_STRATEGY_FLAT: ForceGuardedDescentPick,
    PICK_STRATEGY_RIM: FixedDistanceDescentPick,
    PICK_STRATEGY_BOWL: ForceGuardedRimPick,
    PICK_STRATEGY_PEAK: FixedDistanceDescentPick,
    PICK_STRATEGY_GEOMETRIC: CartesianApproachPick,
    PICK_STRATEGY_SHELF: CartesianApproachPick,
    PICK_STRATEGY_GPD: DirectGraspPick,
}


def build_strategies(profiles):
    """Instantiate one strategy per loaded profile.

    Called once at node startup so a missing or mismatched profile fails loudly
    at launch rather than on the first pick of that type.
    """
    unclaimed = set(profiles) - set(STRATEGIES)
    if unclaimed:
        raise KeyError(
            f"No strategy registered for profile(s): {sorted(unclaimed)}. "
            f"Known: {sorted(STRATEGIES)}"
        )
    return {key: STRATEGIES[key](profile) for key, profile in profiles.items()}
