"""Rigid-body office_door for door_sim.py: MuJoCo runs the leaf, lever and latch and their contacts with the whole robot.

Gazebo keeps the robot, sensors and rendering. Here the robot is rebuilt from its URDF: the base is a mocap body on the
Gazebo pose and every joint is a stiff, torque-limited servo toward the Gazebo joints, so the leaf, lever, frame and wall
push back on any link and the fingers hold the lever by friction. No ROS.
"""

import dataclasses
import math
import os
import xml.etree.ElementTree as ET
from collections import defaultdict

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from frida_gz_sim import door as door_model

ARM_JOINTS = [f"joint{i}" for i in range(1, 7)]
FINGER_JOINTS = ("rightfinger", "leftfinger")
ROOT_LINK = "base_link"
# Links whose contact with the bar or panel is the job (grasp, press, paddle); any other robot contact is a hit
GRIP_LINKS = ("right_finger", "left_finger", "gripper")
HANDLE_GEOMS = ("bar",)
PADDLE_GEOMS = (
    ("panel",) + HANDLE_GEOMS
)  # the gripper may grasp the bar and push the leaf, not jam the rose or shaft
# nav2's footprint in base_link (door_swing.FOOTPRINT), up to the arm mount: the sim URDF base has no collisions
BASE_BOX = ((-0.17, -0.21, 0.03), (0.32, 0.21, 0.5))
LEAF_THICKNESS = 0.04  # m behind the leaf frame's x = 0 face
LEAF_HEIGHT = 1.99
HINGE_LIMIT = 1.75  # rad, the open stop
LEVER_LIMIT = -0.75  # rad, the lever pressed fully down
BAR_X = 0.06  # bar axis off the door face
BAR_RADIUS = 0.01
BAR_LENGTH = 0.13  # from 0.01 behind the pivot toward the hinge
# door_house.sdf's walls round the doorway (centre, size), in the door frame
WALLS = {
    "wall_left": ((-0.06, -1.775, 1.2), (0.12, 2.45, 2.4)),
    "wall_right": ((-0.06, 1.775, 1.2), (0.12, 2.45, 2.4)),
    "wall_top": ((-0.06, 0.0, 2.25), (0.12, door_model.OPENING, 0.3)),
}
TIMESTEP = 0.002  # s, the longest physics step
MAX_STEP = (
    0.1  # s integrated at most per call: a stalled sim does not catch up in one jump
)
TELEPORT = 0.2  # m the base may jump between calls before it is placed instead of swept (episode resets)
RELATCH_TIME = (
    0.2  # s the leaf must stay shut with the lever up before the bolt drops in
)
FINGER_SPEED = 0.08  # m/s the fingers close and open at
FINGER_OVERTRAVEL = (
    0.01  # m the closing target goes past the finger stop, so the grip force saturates
)


@dataclasses.dataclass
class DoorParams:
    """Door and robot numbers; door_sim.py declares each as a ROS param, settable live."""

    leaf_mass: float = 20.0  # kg
    closer_closed: float = (
        0.0  # N m the closer shuts the leaf with at the frame (0 = no closer)
    )
    closer_open: float = 0.0  # N m at 90 deg, linear in between
    hinge_damping: float = (
        8.0  # N m s/rad (the old grip damping: 15 N per m/s at the lever)
    )
    hinge_friction: float = 0.5  # N m
    latch_play: float = 0.002  # m the latched leaf gives at its latch edge
    unlatch_angle: float = -0.35  # rad of lever that pulls the bolt in
    relatch_angle: float = (
        0.005  # rad of hinge under which the bolt drops in again (lever up)
    )
    lever_rest_torque: float = 0.8  # N m the lever spring holds the lever up with
    lever_pressed_torque: float = 1.6  # N m at the lever stop
    lever_friction: float = 0.05  # N m
    latch_bind: float = 0.006  # N m of extra lever friction per N on the bolt: a door pulled while latched is stiffer to unlatch
    grip_force: float = 25.0  # N each finger squeezes with
    pad_friction: float = 1.0
    arm_stiffness: float = 3000.0  # N m/rad of each arm joint servo
    arm_damping: float = 80.0  # N m s/rad


@dataclasses.dataclass
class Geometry:
    """Door shape, fixed per model (the RL env builds several); the defaults are the Gazebo door's."""

    leaf_thickness: float = LEAF_THICKNESS
    bar_length: float = BAR_LENGTH
    bar_radius: float = BAR_RADIUS
    bar_x: float = BAR_X
    pivot_height: float = door_model.PIVOT_HEIGHT
    pivot_inset: float = door_model.PIVOT_INSET  # m from the latch edge to the pivot


def _quat(rpy) -> np.ndarray:
    """URDF rpy as a MuJoCo (w, x, y, z) quaternion."""
    x, y, z, w = Rotation.from_euler("xyz", rpy).as_quat()
    return np.array([w, x, y, z])


def _vec(values) -> str:
    return " ".join(f"{float(v):.6g}" for v in values)


def _origin(element):
    origin = element.find("origin") if element is not None else None
    if origin is None:
        return np.zeros(3), _quat([0.0, 0.0, 0.0])
    xyz = [float(v) for v in origin.get("xyz", "0 0 0").split()]
    rpy = [float(v) for v in origin.get("rpy", "0 0 0").split()]
    return np.array(xyz), _quat(rpy)


def resolve_mesh(uri: str, roots: dict | None = None) -> str:
    """File path of a URDF mesh URI: ``roots`` maps package names to folders, else the ament index."""
    if uri.startswith("file://"):
        return uri[len("file://") :]
    if not uri.startswith("package://"):
        return uri
    package, _, rest = uri[len("package://") :].partition("/")
    if roots and package in roots:
        return os.path.join(roots[package], rest)
    from ament_index_python.packages import get_package_share_directory

    return os.path.join(get_package_share_directory(package), rest)


class _Robot:
    """MJCF of the URDF tree under base_link: one body per link, joints only for the arm and fingers."""

    def __init__(self, urdf: str, mesh_roots=None):
        root = ET.fromstring(urdf)
        self.links = {link.get("name"): link for link in root.findall("link")}
        self.children = defaultdict(list)
        for joint in root.findall("joint"):
            self.children[joint.find("parent").get("link")].append(joint)
        self.mesh_roots = mesh_roots
        self.assets = {}
        self.limits = {}

    def _geoms(self, link) -> list[str]:
        out = []
        for i, collision in enumerate(link.findall("collision")):
            pos, quat = _origin(collision)
            shape = collision.find("geometry")[0]
            name = f"{link.get('name')}_{i}"
            kind = (
                "pad"
                if link.get("name") in ("right_finger", "left_finger")
                else "robot"
            )
            common = (
                f'name="{name}" pos="{_vec(pos)}" quat="{_vec(quat)}" class="{kind}"'
            )
            if shape.tag == "box":
                size = np.array([float(v) for v in shape.get("size").split()]) / 2
                out.append(f'<geom {common} type="box" size="{_vec(size)}"/>')
            elif shape.tag == "cylinder":
                size = (float(shape.get("radius")), float(shape.get("length")) / 2)
                out.append(f'<geom {common} type="cylinder" size="{_vec(size)}"/>')
            elif shape.tag == "sphere":
                out.append(
                    f'<geom {common} type="sphere" size="{shape.get("radius")}"/>'
                )
            elif shape.tag == "mesh":
                path = resolve_mesh(shape.get("filename"), self.mesh_roots)
                with open(path, "rb") as f:
                    self.assets[f"{name}.stl"] = f.read()
                scale = shape.get("scale", "1 1 1")
                self.meshes.append(
                    f'<mesh name="{name}" file="{name}.stl" scale="{scale}"/>'
                )
                out.append(f'<geom {common} type="mesh" mesh="{name}"/>')
        return out

    def _inertial(self, link) -> str:
        inertial = link.find("inertial")
        if inertial is None or float(inertial.find("mass").get("value")) <= 0.0:
            return ""
        pos, quat = _origin(inertial)
        i = inertial.find("inertia")
        full = [
            float(i.get(k, 0.0)) for k in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")
        ]
        mass = inertial.find("mass").get("value")
        # URDF inertia is about the COM in the inertial frame; diagonalized here so a slightly off one still loads
        values, vectors = np.linalg.eigh(_matrix(full))
        if np.linalg.det(vectors) < 0:
            vectors[:, 0] *= -1
        frame = Rotation.from_quat(np.roll(quat, -1)) * Rotation.from_matrix(vectors)
        x, y, z, w = frame.as_quat()
        return f'<inertial pos="{_vec(pos)}" quat="{_vec((w, x, y, z))}" mass="{mass}" diaginertia="{_vec(np.maximum(values, 1e-6))}"/>'

    def _joint(self, joint) -> str:
        name = joint.get("name")
        axis = joint.find("axis")
        axis = axis.get("xyz", "1 0 0") if axis is not None else "1 0 0"
        limit = joint.find("limit")
        if name in ARM_JOINTS:
            self.limits[name] = float(limit.get("effort"))
            return f'<joint name="{name}" type="hinge" axis="{axis}" armature="0.05"/>'
        if name in FINGER_JOINTS:
            self.limits[name] = (float(limit.get("lower")), float(limit.get("upper")))
            return f'<joint name="{name}" type="slide" axis="{axis}" range="{limit.get("lower")} {limit.get("upper")}" limited="true" armature="0.01" damping="5"/>'
        return ""  # fixed, or a joint the door does not need: welded to its parent

    def body(self, name: str, pos, quat, joint: str = "") -> str:
        link = self.links[name]
        inner = [joint, self._inertial(link), *self._geoms(link)]
        for child in self.children[name]:
            child_pos, child_quat = _origin(child)
            inner.append(
                self.body(
                    child.find("child").get("link"),
                    child_pos,
                    child_quat,
                    self._joint(child),
                )
            )
        return f'<body name="{name}" pos="{_vec(pos)}" quat="{_vec(quat)}" gravcomp="1">{"".join(inner)}</body>'

    def mjcf(self) -> tuple[str, str]:
        """(the mocap base body with the robot under it, the mesh assets)."""
        self.meshes = []
        low, high = np.array(BASE_BOX[0]), np.array(BASE_BOX[1])
        inner = [
            f'<geom name="base_box" class="robot" type="box" pos="{_vec((low + high) / 2)}" size="{_vec((high - low) / 2)}"/>',
            *self._geoms(self.links[ROOT_LINK]),
        ]
        for child in self.children[ROOT_LINK]:
            pos, quat = _origin(child)
            inner.append(
                self.body(
                    child.find("child").get("link"), pos, quat, self._joint(child)
                )
            )
        base = f'<body name="{ROOT_LINK}" mocap="true">{"".join(inner)}</body>'
        return base, "".join(self.meshes)


def _matrix(full) -> np.ndarray:
    ixx, iyy, izz, ixy, ixz, iyz = full
    return np.array([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]])


def _door_mjcf(width: float, side: str, pose, params: DoorParams, geo: Geometry) -> str:
    """The frame, walls, leaf and lever of door.model_sdf's office_door, as MJCF, at ``pose`` (x, y, yaw)."""
    s = door_model.sign(side)
    jamb = door_model.OPENING / 2 - width / 2 - door_model.JAMB_GAP
    jamb_y = width / 2 + door_model.JAMB_GAP + jamb / 2
    leaf_y = -s * (width / 2 + door_model.HINGE_INSET)
    pivot = -s * (width + door_model.HINGE_INSET - geo.pivot_inset)
    thick = geo.leaf_thickness
    height = geo.pivot_height
    boxes = {
        "jamb_left": ((-0.06, -jamb_y, 1.05), (0.12, jamb, 2.1)),
        "jamb_right": ((-0.06, jamb_y, 1.05), (0.12, jamb, 2.1)),
        "header": ((-0.06, 0.0, 2.05), (0.12, door_model.OPENING, 0.1)),
        **WALLS,
    }
    static = "".join(
        f'<geom name="{name}" class="env" type="box" pos="{_vec(c)}" size="{_vec(np.array(size) / 2)}"/>'
        for name, (c, size) in boxes.items()
    )
    yaw = _quat([0.0, 0.0, pose[2]])
    lever_k, lever_ref = _lever_spring(params)
    return f"""
<body name="door" pos="{pose[0]} {pose[1]} 0" quat="{_vec(yaw)}">
  {static}
  <body name="leaf" pos="0 {s * door_model.hinge_y(width):.4f} 0">
    <joint name="hinge" type="hinge" axis="0 0 {s:.0f}" range="0 {HINGE_LIMIT}" limited="true"
           damping="{params.hinge_damping}" frictionloss="{params.hinge_friction}"/>
    <inertial pos="{-thick / 2} {leaf_y:.4f} {LEAF_HEIGHT / 2 + 0.01}" mass="{params.leaf_mass}"
              diaginertia="{_vec(_leaf_inertia(width, params.leaf_mass, thick))}"/>
    <geom name="panel" class="env" type="box" pos="{-thick / 2} {leaf_y:.4f} {LEAF_HEIGHT / 2 + 0.01}"
          size="{thick / 2} {width / 2:.4f} {LEAF_HEIGHT / 2}"/>
    <geom name="rose" class="env" type="cylinder" pos="0.005 {pivot:.4f} {height}"
          size="0.028 0.005" quat="0.7071068 0 0.7071068 0"/>
    <body name="lever" pos="0 {pivot:.4f} {height}">
      <joint name="lever_joint" type="hinge" axis="{s:.0f} 0 0" range="{LEVER_LIMIT} 0" limited="true"
             stiffness="{lever_k}" springref="{lever_ref}" damping="0.01" frictionloss="{params.lever_friction}"/>
      <inertial pos="0.05 {s * 0.05:.2f} 0" mass="0.3" diaginertia="0.0005 0.0005 0.0002"/>
      <geom name="shaft" class="env" type="cylinder" pos="0.035 0 0" size="0.008 0.025" quat="0.7071068 0 0.7071068 0"/>
      <geom name="bar" class="env" type="capsule" pos="{geo.bar_x} {s * (geo.bar_length / 2 - 0.01):.3f} 0"
            size="{geo.bar_radius} {geo.bar_length / 2 - geo.bar_radius}" quat="0.7071068 0.7071068 0 0"/>
    </body>
  </body>
</body>"""


def _leaf_inertia(
    width: float, mass: float, thickness: float = LEAF_THICKNESS
) -> tuple:
    """Principal inertia of the leaf box about its centre."""
    t, w, h = thickness, width, LEAF_HEIGHT
    return (
        mass * (w**2 + h**2) / 12,
        mass * (t**2 + h**2) / 12,
        mass * (t**2 + w**2) / 12,
    )


def _lever_spring(params: DoorParams) -> tuple[float, float]:
    """(stiffness, spring reference) giving lever_rest_torque up at 0 and lever_pressed_torque at the stop."""
    k = max(
        (params.lever_pressed_torque - params.lever_rest_torque) / -LEVER_LIMIT, 1e-3
    )
    return k, params.lever_rest_torque / k


def model_xml(
    urdf: str,
    width: float,
    side: str,
    pose,
    params: DoorParams,
    mesh_roots=None,
    geometry: Geometry | None = None,
):
    """(MJCF text, mesh assets) of the door scene with the robot of ``urdf``."""
    robot = _Robot(urdf, mesh_roots)
    base, meshes = robot.mjcf()
    actuators = []
    for joint in ARM_JOINTS:
        limit = robot.limits[joint]
        actuators.append(
            f'<general name="{joint}" joint="{joint}" biastype="affine" gainprm="{params.arm_stiffness}" '
            f'biasprm="0 {-params.arm_stiffness} {-params.arm_damping}" forcelimited="true" forcerange="{-limit} {limit}"/>'
        )
    for joint in FINGER_JOINTS:
        actuators.append(
            f'<general name="{joint}" joint="{joint}" biastype="affine" gainprm="3000" biasprm="0 -3000 -60" '
            f'forcelimited="true" forcerange="{-params.grip_force} {params.grip_force}"/>'
        )
    xml = f"""<mujoco model="door_scene">
  <compiler angle="radian" inertiafromgeom="false" boundmass="0.001" boundinertia="1e-6"/>
  <option timestep="{TIMESTEP}" integrator="implicitfast" cone="elliptic" impratio="10"/>
  <asset>{meshes}</asset>
  <default>
    <joint solreflimit="0.004 1"/>
    <default class="robot"><geom contype="1" conaffinity="0" friction="0.4 0.005 0.0001" solref="0.004 1"/></default>
    <default class="pad"><geom contype="1" conaffinity="0" priority="1" condim="4" friction="{params.pad_friction} 0.01 0.0001" solref="0.004 1"/></default>
    <default class="env"><geom contype="0" conaffinity="1" friction="0.6 0.005 0.0001" solref="0.004 1"/></default>
  </default>
  <worldbody>
    <geom name="floor" class="env" type="plane" size="20 20 0.1"/>
    {base}
    {_door_mjcf(width, side, pose, params, geometry or Geometry())}
  </worldbody>
  <actuator>{"".join(actuators)}</actuator>
  <!-- One drive moves both fingers: a load on the held bar goes into the gripper, not into one finger's actuator -->
  <equality><joint joint1="{FINGER_JOINTS[0]}" joint2="{FINGER_JOINTS[1]}" solref="0.004 1"/></equality>
</mujoco>"""
    return xml, robot.assets


class DoorPhysics:
    """The door scene: feed it the Gazebo robot each tick, step it and read the door and the contacts back."""

    def __init__(
        self,
        urdf: str,
        width: float = door_model.WIDTH,
        side: str = "right",
        pose=(0.0, 0.0, 0.0),
        params: DoorParams | None = None,
        mesh_roots=None,
        geometry: Geometry | None = None,
    ):
        self.params = params or DoorParams()
        self.width = width
        self.geometry = geometry or Geometry()
        xml, assets = model_xml(
            urdf, width, side, pose, self.params, mesh_roots, self.geometry
        )
        self.m = mujoco.MjModel.from_xml_string(xml, assets)
        self.d = mujoco.MjData(self.m)
        m = self.m
        self.hinge_id = m.joint("hinge").id
        self.lever_id = m.joint("lever_joint").id
        self.hinge_dof = m.jnt_dofadr[self.hinge_id]
        self.lever_dof = m.jnt_dofadr[self.lever_id]
        self.arm_qpos = np.array([m.jnt_qposadr[m.joint(j).id] for j in ARM_JOINTS])
        self.arm_dof = np.array([m.jnt_dofadr[m.joint(j).id] for j in ARM_JOINTS])
        self.finger_qpos = np.array(
            [m.jnt_qposadr[m.joint(j).id] for j in FINGER_JOINTS]
        )
        self.finger_ranges = np.array(
            [m.jnt_range[m.joint(j).id] for j in FINGER_JOINTS]
        )
        self.arm_act = np.array([m.actuator(j).id for j in ARM_JOINTS])
        self.finger_act = np.array([m.actuator(j).id for j in FINGER_JOINTS])
        self.leaf_body = m.body("leaf").id
        self.leaf_inertia = m.body_inertia[self.leaf_body] / m.body_mass[self.leaf_body]
        # The leaf's mid-plane line at floor level, hinge edge to latch edge, in the leaf frame
        panel = m.geom("panel").id
        half = m.geom_size[panel][1]
        centre = m.geom_pos[panel] * [1.0, 1.0, 0.0]
        self.leaf_start, self.leaf_end = (
            centre + [0.0, half, 0.0],
            centre - [0.0, half, 0.0],
        )
        names = {
            i: mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, i) for i in range(m.ngeom)
        }
        self.geom_names = names
        self.robot_geom = m.geom_contype == 1
        self.body_names = [m.body(i).name for i in range(m.nbody)]
        self.finger_geoms = {
            m.geom(f"{link}_0").id
            for link in ("right_finger", "left_finger")
            if f"{link}_0" in names.values()
        }
        self.handle_geoms = {m.geom(n).id for n in HANDLE_GEOMS}
        self.latched = True
        self.closed = False
        self._finger_target = self.finger_ranges[:, 0].copy()
        self._shut_for = 0.0
        self._base = None  # (position, xyzw quaternion) last set
        self._joints = None
        self.apply(self.params)
        self._set_latch(True)

    # ---- inputs ----

    def set_robot(self, position, quat_xyzw, joints: dict) -> None:
        """Gazebo's base_link pose (world) and arm joints for the end of the next step."""
        q = np.array([joints.get(j, 0.0) for j in ARM_JOINTS], dtype=float)
        target = (np.asarray(position, dtype=float), np.asarray(quat_xyzw, dtype=float))
        if self._base is None or np.linalg.norm(target[0] - self._base[0]) > TELEPORT:
            self._place(target, q)
        self._next = (target, q)

    def set_gripper(self, closed: bool) -> None:
        self.closed = bool(closed)

    def _place(self, base, q) -> None:
        """Put the robot there at once (start, teleport)."""
        self._base, self._joints = base, q
        self.d.mocap_pos[0] = base[0]
        self.d.mocap_quat[0] = np.roll(base[1], 1)
        self.d.qpos[self.arm_qpos] = q
        self.d.qvel[self.arm_dof] = 0.0
        self.d.ctrl[self.arm_act] = q
        mujoco.mj_forward(self.m, self.d)

    # ---- stepping ----

    def step(self, dt: float) -> None:
        """Advance ``dt`` s, sweeping the robot from the last set pose to the new one."""
        if self._base is None or dt <= 0.0:
            return
        dt = min(dt, MAX_STEP)
        n = max(1, math.ceil(dt / TIMESTEP - 1e-9))
        self.m.opt.timestep = dt / n
        (start_pos, start_quat), start_q = self._base, self._joints
        (end_pos, end_quat), end_q = self._next
        a = np.arange(1, n + 1)[:, None] / n
        positions = start_pos + a * (end_pos - start_pos)
        slerp = Slerp([0.0, 1.0], Rotation.from_quat([start_quat, end_quat]))
        quats = np.roll(slerp(a[:, 0]).as_quat(), 1, axis=1)
        arm = start_q + a * (end_q - start_q)
        closing = self.finger_ranges[:, 1] + FINGER_OVERTRAVEL
        goal = closing if self.closed else self.finger_ranges[:, 0]
        travel = FINGER_SPEED * self.m.opt.timestep
        self._bind_lever()
        for i in range(n):
            self.d.mocap_pos[0] = positions[i]
            self.d.mocap_quat[0] = quats[i]
            self.d.ctrl[self.arm_act] = arm[i]
            self._finger_target += np.clip(goal - self._finger_target, -travel, travel)
            self.d.ctrl[self.finger_act] = self._finger_target
            self._closer()
            mujoco.mj_step(self.m, self.d)
            self._update_latch(self.m.opt.timestep)
        self._base, self._joints = self._next

    def _closer(self) -> None:
        """Closer torque, linear in the angle, as an applied force on the hinge."""
        p = self.params
        angle = max(self.hinge, 0.0)
        torque = p.closer_closed + (p.closer_open - p.closer_closed) * angle / (
            math.pi / 2
        )
        self.d.qfrc_applied[self.hinge_dof] = -torque

    def _bind_lever(self) -> None:
        """The bolt binds under load: pulling a latched door makes its lever stiffer to press."""
        bind = self.params.latch_bind * self.latch_load() if self.latched else 0.0
        self.m.dof_frictionloss[self.lever_dof] = self.params.lever_friction + bind

    def _update_latch(self, dt: float) -> None:
        if self.latched:
            if self.lever < self.params.unlatch_angle:
                self._set_latch(False)
            return
        shut = self.hinge < self.params.relatch_angle and self.lever > -0.1
        self._shut_for = self._shut_for + dt if shut else 0.0
        if self._shut_for >= RELATCH_TIME:
            self._set_latch(True)

    def _set_latch(self, latched: bool) -> None:
        self.latched = latched
        self._shut_for = 0.0
        play = self.params.latch_play / self.width
        self.m.jnt_range[self.hinge_id] = (0.0, play if latched else HINGE_LIMIT)

    def latch_load(self) -> float:
        """N the bolt holds the leaf with (from the open-side limit of the latched hinge)."""
        d = self.d
        rows = (d.efc_type[: d.nefc] == mujoco.mjtConstraint.mjCNSTR_LIMIT_JOINT) & (
            d.efc_id[: d.nefc] == self.hinge_id
        )
        torque = float(np.abs(d.efc_force[: d.nefc][rows]).sum()) if rows.any() else 0.0
        return (
            torque / self.width
            if self.hinge > 0.5 * self.params.latch_play / self.width
            else 0.0
        )

    # ---- outputs ----

    @property
    def hinge(self) -> float:
        return float(self.d.qpos[self.m.jnt_qposadr[self.hinge_id]])

    @property
    def lever(self) -> float:
        return float(self.d.qpos[self.m.jnt_qposadr[self.lever_id]])

    def arm_torques(self) -> np.ndarray:
        """N m the door, frame and wall put on joints 1-6 (the external torque, as joint_effort_sim reports)."""
        return self.d.qfrc_constraint[self.arm_dof].copy()

    def contacts(self) -> list[tuple[str, str, float]]:
        """(robot link, door part, N) of every robot contact."""
        out = []
        force = np.zeros(6)
        for i in range(self.d.ncon):
            c = self.d.contact[i]
            g1, g2 = c.geom1, c.geom2
            if not self.robot_geom[g1]:
                g1, g2 = g2, g1
            mujoco.mj_contactForce(self.m, self.d, i, force)
            link = self.body_names[self.m.geom_bodyid[g1]]
            out.append((link, self.geom_names[g2], float(abs(force[0]))))
        return out

    def hit(self) -> tuple[float, str]:
        """Largest contact force that is not the gripper on the bar or panel, and which pair."""
        worst = (0.0, "")
        for link, part, force in self.contacts():
            if link in GRIP_LINKS and part in PADDLE_GEOMS:
                continue
            if force > worst[0]:
                worst = (force, f"{link} on {part}")
        return worst

    def gripping(self) -> bool:
        """Both fingers touch the lever."""
        touching = set()
        for i in range(self.d.ncon):
            c = self.d.contact[i]
            for a, b in ((c.geom1, c.geom2), (c.geom2, c.geom1)):
                if a in self.finger_geoms and b in self.handle_geoms:
                    touching.add(a)
        return len(touching) == 2

    def hinge_velocity(self) -> float:
        return float(self.d.qvel[self.hinge_dof])

    def motor_torques(self) -> np.ndarray:
        """N m each arm servo drives, saturating at the xArm's joint limits (the external load is arm_torques)."""
        return self.d.actuator_force[self.arm_act].copy()

    def grip(self) -> tuple[float, float, float, float]:
        """What the finger pads do to the bar: (N along the leaf's arc, N across it, twist N m about the grip, slip m/s)."""
        d, f, hits = self.d, np.zeros(6), []
        for i in range(d.ncon):
            c = d.contact[i]
            for pad, bar, sign in ((c.geom1, c.geom2, 1.0), (c.geom2, c.geom1, -1.0)):
                if pad in self.finger_geoms and bar in self.handle_geoms:
                    mujoco.mj_contactForce(self.m, d, i, f)
                    frame = c.frame.reshape(3, 3)
                    # f acts on geom2 in the contact frame, whose rows are its axes in the world
                    force = sign * (frame.T @ f[:3])
                    hits.append(
                        (c.pos.copy(), force, self._slip(pad, bar, c.pos, frame[0]))
                    )
        if not hits:
            return 0.0, 0.0, 0.0, 0.0
        points, forces, slips = zip(*hits)
        total, centre = np.sum(forces, axis=0), np.mean(points, axis=0)
        twist = np.sum(
            [np.cross(p - centre, force) for p, force in zip(points, forces)], axis=0
        )
        # The way the grip moves as the hinge opens
        arc = np.cross(
            d.xaxis[self.hinge_id], (centre - d.xanchor[self.hinge_id]) * [1, 1, 0]
        )
        arc /= max(np.linalg.norm(arc), 1e-9)
        along = float(total @ arc)
        return (
            along,
            float(np.linalg.norm(total - along * arc)),
            float(np.linalg.norm(twist)),
            max(slips),
        )

    def _slip(self, pad: int, bar: int, point, normal) -> float:
        """m/s the pad slides on the bar at ``point``."""
        bodies = self.m.geom_bodyid
        v = self._velocity_at(bodies[pad], point) - self._velocity_at(
            bodies[bar], point
        )
        return float(np.linalg.norm(v - v.dot(normal) * normal))

    def _velocity_at(self, body: int, point) -> np.ndarray:
        """World velocity of the point fixed to ``body``."""
        v = np.zeros(6)
        mujoco.mj_objectVelocity(self.m, self.d, mujoco.mjtObj.mjOBJ_BODY, body, v, 0)
        return v[3:] + np.cross(v[:3], point - self.d.xipos[body])

    def base_clearance(self) -> float:
        """m from nav2's base footprint to the leaf (<= 0 touching), in the floor plane, as the old door_sim measured it."""
        d, leaf = self.d, self.leaf_body
        base = np.array(d.mocap_quat[0])
        to_base = Rotation.from_quat(np.roll(base, -1)).inv()
        rotation = d.xmat[leaf].reshape(3, 3)
        along = np.linspace(0.0, 1.0, 21)[:, None] * (self.leaf_end - self.leaf_start)
        middle = d.xpos[leaf] + (self.leaf_start + along) @ rotation.T
        local = to_base.apply(middle - d.mocap_pos[0])[:, :2]
        low, high = np.array(BASE_BOX[0][:2]), np.array(BASE_BOX[1][:2])
        outside = np.maximum(np.maximum(low - local, local - high), 0.0)
        return (
            float(np.linalg.norm(outside, axis=1).min())
            - self.geometry.leaf_thickness / 2
        )

    # ---- params and reset ----

    def apply(self, params: DoorParams) -> None:
        """Push ``params`` into the running model."""
        self.params = params
        m = self.m
        m.body_mass[self.leaf_body] = params.leaf_mass
        m.body_inertia[self.leaf_body] = self.leaf_inertia * params.leaf_mass
        m.dof_damping[self.hinge_dof] = params.hinge_damping
        m.dof_frictionloss[self.hinge_dof] = params.hinge_friction
        m.dof_frictionloss[self.lever_dof] = params.lever_friction
        k, ref = _lever_spring(params)
        m.jnt_stiffness[self.lever_id] = k
        m.qpos_spring[m.jnt_qposadr[self.lever_id]] = ref
        m.actuator_forcerange[self.finger_act] = (-params.grip_force, params.grip_force)
        m.actuator_gainprm[self.arm_act, 0] = params.arm_stiffness
        m.actuator_biasprm[self.arm_act, 1] = -params.arm_stiffness
        m.actuator_biasprm[self.arm_act, 2] = -params.arm_damping
        for geom in self.finger_geoms:
            m.geom_friction[geom, 0] = params.pad_friction
        # mj_setConst leaves qpos at the springs' rest (the lever 43 deg past its stop): keep the state
        state = self.d.qpos.copy(), self.d.qvel.copy()
        mujoco.mj_setConst(m, self.d)
        self.d.qpos[:], self.d.qvel[:] = state
        mujoco.mj_forward(m, self.d)

    def reset(self) -> None:
        """Door shut and latched, lever up, fingers open; the robot stays where Gazebo has it."""
        base, q = self._base, self._joints
        mujoco.mj_resetData(self.m, self.d)
        self._finger_target = self.finger_ranges[:, 0].copy()
        self.closed = False
        self._set_latch(True)
        if base is not None:
            self._place(base, q)
            self._next = (base, q)
