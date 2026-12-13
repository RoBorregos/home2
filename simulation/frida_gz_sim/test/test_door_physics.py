"""door_physics.py on the real robot model: a scripted arm (IK on the MuJoCo arm) grasps, presses and pulls the door.

The URDF comes from DOOR_TEST_URDF if set, else from description.build_robot_description (inside the sim container).
Checked on mujoco 3.3.7, Dockerfile.simulation's pin (4.1 reads contact forces as 0).
"""

import math
import os

import numpy as np
import pytest
from scipy.spatial.transform import Rotation as R

mujoco = pytest.importorskip("mujoco")
from frida_gz_sim import door as door_model  # noqa: E402
from frida_gz_sim import door_physics as dp  # noqa: E402

TICK = 0.02
LOW = np.array([-3.11, -2.059, -3.11, -3.11, -1.69, -3.11])
HIGH = np.array([3.11, 2.094, 0.19, 3.11, 3.11, 3.11])
# Side stance as door.py's arc mode stands (handle ahead, the base on the latch side) and an arm pose reaching the lever
ARC_BASE = (0.70, -0.58, math.pi)
ARC_SEED = (-2.29, -0.11, -1.13, 1.93, 0.79, 0.3)
# Pads' middle in the gripper frame (finger origin z 0.017 + PAD_OFFSET 0.06)
PADS = np.array([0.0, 0.0, 0.077])
# Approach (gripper z) into the door (-x), closing axis (gripper x) vertical
GRASP = np.column_stack([[0, 0, 1], [0, 1, 0], [-1, 0, 0]]).astype(float)
PRESS = -0.6  # rad the scripted press turns the lever
REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))


@pytest.fixture(scope="module")
def urdf():
    path = os.environ.get("DOOR_TEST_URDF")
    if path:
        with open(path) as f:
            return f.read()
    description = pytest.importorskip("frida_gz_sim.description")
    try:
        return description.build_robot_description(mobile_base=True)
    except Exception as error:  # noqa: BLE001 - xacro or a package missing outside the container
        pytest.skip(f"no robot description: {error}")


def mesh_roots():
    """Meshes from the source tree when the test runs outside the sim container."""
    if not os.environ.get("DOOR_TEST_URDF"):
        return None
    return {
        "xarm_description": os.path.join(
            REPO, "manipulation/packages/xarm_ros2/xarm_description"
        ),
        "frida_description": os.path.join(REPO, "robot_description/frida_description"),
    }


def about(origin, axis, angle, point, rot):
    turn = R.from_rotvec(np.asarray(axis, float) * angle)
    return origin + turn.apply(point - origin), (turn * R.from_matrix(rot)).as_matrix()


class Arm:
    """The robot parked at ``base``, its arm moved tick by tick to IK solutions, as Gazebo would feed door_sim."""

    def __init__(self, urdf, width=0.8, side="right", base=ARC_BASE, **params):
        self.p = dp.DoorPhysics(
            urdf, width, side, (0, 0, 0), dp.DoorParams(**params), mesh_roots()
        )
        self.width, self.s = width, door_model.sign(side)
        self.base = (
            np.array([base[0], base[1], 0.0]),
            R.from_euler("z", base[2]).as_quat(),
        )
        self.scratch = mujoco.MjData(self.p.m)
        self.q = np.array(ARC_SEED, float)
        self.torques = []

    def fk(self, q):
        m, d = self.p.m, self.scratch
        d.mocap_pos[0], d.mocap_quat[0] = self.base[0], np.roll(self.base[1], 1)
        d.qpos[:] = self.p.d.qpos
        d.qpos[self.p.arm_qpos] = q
        mujoco.mj_kinematics(m, d)
        mujoco.mj_comPos(m, d)
        g = m.body("gripper").id
        rot = d.xmat[g].reshape(3, 3).copy()
        return d.xpos[g] + rot @ PADS, rot, g

    def ik(self, point, rot, iters=150):
        q = self.q.copy()
        for _ in range(iters):
            x, xr, g = self.fk(q)
            error = np.concatenate(
                [point - x, (R.from_matrix(rot) * R.from_matrix(xr).inv()).as_rotvec()]
            )
            if np.linalg.norm(error) < 1e-4:
                break
            jp, jr = np.zeros((3, self.p.m.nv)), np.zeros((3, self.p.m.nv))
            mujoco.mj_jac(self.p.m, self.scratch, jp, jr, x, g)
            jac = np.vstack([jp[:, self.p.arm_dof], jr[:, self.p.arm_dof]])
            q = np.clip(
                q + jac.T @ np.linalg.solve(jac @ jac.T + 1e-4 * np.eye(6), error),
                LOW,
                HIGH,
            )
        return q

    def tick(self, q=None, closed=None):
        if q is not None:
            self.q = q
        if closed is not None:
            self.p.set_gripper(closed)
        self.p.set_robot(*self.base, dict(zip(dp.ARM_JOINTS, self.q)))
        self.p.step(TICK)
        self.torques.append(self.p.arm_torques())

    def wait(self, seconds, closed=None):
        for _ in range(round(seconds / TICK)):
            self.tick(closed=closed)

    def sweep(self, pose_at, seconds):
        n = round(seconds / TICK)
        for k in range(1, n + 1):
            self.tick(self.ik(*pose_at(k / n)))

    def pivot(self):
        y = door_model.hinge_y(self.width) + door_model.pivot_y(self.width)
        return np.array([0.0, self.s * y, door_model.PIVOT_HEIGHT])

    def hinge_point(self):
        return np.array([0.0, self.s * door_model.hinge_y(self.width), 0.0])

    def bar(self):
        return self.pivot() + np.array([dp.BAR_X, self.s * 0.07, 0.0])

    def grasp(self):
        """Reach in from 10 cm out and close on the bar."""
        bar, rot = self.bar(), self.grasp_rot()
        pre = bar + [0.10, 0.0, 0.0]
        self.q = self.ik(pre, rot, iters=300)
        self.p.set_robot(*self.base, dict(zip(dp.ARM_JOINTS, self.q)))
        self.wait(0.3)
        self.sweep(lambda a: (pre + a * (bar - pre), rot), 1.5)
        self.wait(1.0, closed=True)

    def grasp_rot(self):
        # A left door is the right one mirrored: the bar runs the other way, so the gripper turns about its approach
        return (
            GRASP if self.s > 0 else R.from_rotvec([math.pi, 0, 0]).as_matrix() @ GRASP
        )

    def press(self, angle=PRESS, seconds=1.5):
        bar, rot = self.bar(), self.grasp_rot()
        self.sweep(
            lambda a: about(self.pivot(), [self.s, 0, 0], a * angle, bar, rot), seconds
        )
        return about(self.pivot(), [self.s, 0, 0], angle, bar, rot)

    def pull(self, start, angle, seconds):
        self.sweep(
            lambda a: about(self.hinge_point(), [0, 0, self.s], a * angle, *start),
            seconds,
        )


def test_idle_door_stays_shut_and_latched(urdf):
    arm = Arm(urdf)
    levers = []
    for _ in range(100):
        arm.tick()
        levers.append(arm.p.lever)
    assert arm.p.latched and min(levers) > -0.02
    assert abs(arm.p.hinge) < 1e-3 and abs(arm.p.lever) < 0.02
    assert np.abs(arm.p.arm_torques()).max() < 1e-6
    assert arm.p.base_clearance() == pytest.approx(0.38, abs=0.01)


def test_grasp_press_pull_open_and_let_go(urdf):
    arm = Arm(urdf)
    arm.grasp()
    assert arm.p.gripping()
    fingers = arm.p.d.qpos[arm.p.finger_qpos]
    # Each finger stops on the 20 mm bar: 56 mm stroke minus half the bar
    assert fingers == pytest.approx([0.046, 0.046], abs=0.002)
    start = arm.press()
    assert math.degrees(arm.p.lever) == pytest.approx(math.degrees(PRESS), abs=2)
    assert not arm.p.latched
    arm.pull(start, 0.55, 5.0)
    assert math.degrees(arm.p.hinge) == pytest.approx(31.5, abs=1.5)
    assert arm.p.gripping()
    # No closer: a light door
    assert np.abs(arm.torques[-250:]).max() < 5.0
    arm.wait(1.0, closed=False)
    arm.wait(2.0)
    assert not arm.p.gripping()
    assert math.degrees(arm.p.hinge) == pytest.approx(31.5, abs=1.5)


def test_closer_set_live_shuts_and_relatches_the_door_after_let_go(urdf):
    arm = Arm(urdf)
    arm.grasp()
    start = arm.press()
    arm.pull(start, 0.2, 2.0)
    # A closer fitted live, mid-pull, changes no state
    arm.p.apply(dp.DoorParams(closer_closed=10.0, closer_open=20.0))
    assert arm.p.gripping() and not arm.p.latched
    arm.pull(about(arm.hinge_point(), [0, 0, 1], 0.2, *start), 0.35, 3.0)
    assert math.degrees(arm.p.hinge) > 28
    # The closer loads the grip: joint 1 carries most of it
    assert np.abs(arm.torques[-1]).max() > 5.0
    arm.wait(1.0, closed=False)
    arm.wait(3.0)
    assert arm.p.hinge < 0.01
    assert arm.p.latched


def test_latched_door_only_gives_its_play_and_loads_the_bolt(urdf):
    arm = Arm(urdf)
    arm.grasp()
    bar, rot = arm.bar(), arm.grasp_rot()
    loads = []
    for k in range(1, 51):
        arm.tick(arm.ik(*about(arm.hinge_point(), [0, 0, 1], k / 50 * 0.1, bar, rot)))
        loads.append(arm.p.latch_load())
    assert arm.p.latched
    assert arm.p.hinge <= arm.p.params.latch_play / arm.width + 1e-3
    # The pull went into the bolt and the arm before the pads let the bar go
    assert max(loads) > 10.0
    assert np.abs(arm.torques).max() > 5.0


def test_weak_grip_slips_off_against_a_closer(urdf):
    arm = Arm(urdf, grip_force=5.0, closer_closed=20.0, closer_open=30.0)
    arm.grasp()
    start = arm.press()
    # The fingers move as one, so the press holds; the pull only has the pads' friction, ~10 N against ~30 N
    assert not arm.p.latched
    arm.pull(start, 0.3, 3.0)
    assert not arm.p.gripping()
    assert math.degrees(arm.p.hinge) < 5.0


def test_forearm_into_the_jamb_is_a_hit_with_saturated_torques(urdf):
    arm = Arm(urdf, base=(0.45, -0.55, math.pi))
    arm.q = np.array([-2.0, -0.3, -1.0, 0.0, 1.0, 0.0])
    arm.p.set_robot(*arm.base, dict(zip(dp.ARM_JOINTS, arm.q)))
    arm.wait(0.2)
    # Swing joint 1 until the arm meets the frame or wall
    for k in range(150):
        arm.tick(arm.q + [0.01, 0, 0, 0, 0, 0])
        force, pair = arm.p.hit()
        if force > 50:
            break
    assert force > 50, pair
    assert not pair.startswith(("right_finger", "left_finger"))
    # The rigid frame stops the arm: joint 1 pushes at its 50 N m limit
    for _ in range(25):
        arm.tick(arm.q + [0.01, 0, 0, 0, 0, 0])
    assert abs(arm.p.arm_torques()[0]) == pytest.approx(50.0, abs=1.0)
    assert arm.p.latched and arm.p.hinge < arm.p.params.latch_play / arm.width + 1e-3


def test_base_bump_swings_an_unlatched_leaf(urdf):
    arm = Arm(urdf, base=(0.40, -0.10, math.pi))
    arm.p._set_latch(False)
    arm.q = np.array([-1.57, -0.79, -1.57, 0.0, 0.87, 0.79])  # tucked
    arm.p.set_robot(*arm.base, dict(zip(dp.ARM_JOINTS, arm.q)))
    arm.wait(0.2)
    # Drive the base back toward the door: a pull door does not move that way, it stops on the frame
    start = arm.base[0].copy()
    for k in range(1, 51):
        arm.base = (start - [k * 0.004, 0, 0], arm.base[1])
        arm.tick()
    force, pair = arm.p.hit()
    assert arm.p.base_clearance() < 0.01
    assert "base_link" in pair and force > 0
    assert arm.p.hinge < 0.01


def test_left_door_is_the_mirror(urdf):
    arm = Arm(urdf, side="left", base=(ARC_BASE[0], -ARC_BASE[1], math.pi))
    arm.q = np.array([2.44, -1.87, -1.48, -0.88, -1.44, 2.52])
    arm.grasp()
    assert arm.p.gripping()
    start = arm.press()
    assert not arm.p.latched
    arm.pull(start, 0.4, 4.0)
    assert math.degrees(arm.p.hinge) == pytest.approx(22.9, abs=1.5)


def test_live_params_and_reset(urdf):
    arm = Arm(urdf, base=(1.6, 0.0, math.pi))
    arm.p._set_latch(False)
    arm.p.apply(dp.DoorParams(closer_closed=5.0, closer_open=5.0, leaf_mass=40.0))
    assert arm.p.m.body_mass[arm.p.leaf_body] == 40.0
    arm.p.d.qpos[arm.p.m.jnt_qposadr[arm.p.hinge_id]] = 0.5
    arm.p.set_robot(*arm.base, dict(zip(dp.ARM_JOINTS, arm.q)))
    arm.wait(2.0)
    assert arm.p.hinge < 0.01 and arm.p.latched
    arm.p._set_latch(False)
    arm.p.d.qpos[arm.p.m.jnt_qposadr[arm.p.hinge_id]] = 0.3
    arm.p.reset()
    assert arm.p.hinge == 0.0 and arm.p.latched and not arm.p.closed


def test_grip_readouts_while_pulling(urdf):
    arm = Arm(urdf)
    arm.grasp()
    start = arm.press()
    speeds, grips = [], []
    for k in range(1, 101):
        arm.tick(arm.ik(*about(arm.hinge_point(), [0, 0, 1], k / 100 * 0.55, *start)))
        speeds.append(arm.p.hinge_velocity())
        grips.append(arm.p.grip())
    along, across, twist, slip = np.mean(grips[-50:], axis=0)
    # The pads pull the leaf open along its arc; nothing slides
    assert along > 2.0 and twist < 5.0 and slip < 0.005
    assert np.mean(speeds[-50:]) == pytest.approx(0.27, abs=0.05)
    assert np.abs(arm.p.motor_torques()).max() <= 50.0


def test_weak_grip_slides_on_the_bar(urdf):
    arm = Arm(urdf, grip_force=5.0, closer_closed=20.0, closer_open=30.0)
    arm.grasp()
    start = arm.press()
    slips = []
    for k in range(1, 61):
        arm.tick(arm.ik(*about(arm.hinge_point(), [0, 0, 1], k / 60 * 0.3, *start)))
        slips.append(arm.p.grip()[3])
    assert max(slips) > 0.01


def test_geometry_is_a_model_argument(urdf):
    geo = dp.Geometry(bar_length=0.15, pivot_height=1.05, pivot_inset=0.08)
    p = dp.DoorPhysics(urdf, 0.8, "right", (0, 0, 0), None, mesh_roots(), geo)
    bar = p.m.geom("bar")
    assert bar.size[1] * 2 + 2 * bar.size[0] == pytest.approx(0.15)
    assert p.m.body("lever").pos[2] == pytest.approx(1.05)
    # pivot: width + hinge inset - inset from the hinge side's leaf edge, right door at -y
    assert p.m.body("lever").pos[1] == pytest.approx(
        -(0.8 + door_model.HINGE_INSET - 0.08)
    )
