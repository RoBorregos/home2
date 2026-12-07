#!/usr/bin/env python3
"""Kinematic office_door: the hinge and lever follow a closed gripper, with the latch and grip emulated.

Contact and welds on a lever deep in a joint chain are not usable in Gazebo's DART, so the
door joints are position-driven from here:
- A gripper closed around the bar holds it firmly: it may slide along the bar (unless ``slide`` is off), push it up to
  ``depth_slack`` deeper once the push beats the pads' friction (which then keeps it there) and turn about the bar.
- The lever turns with the grip (spring back to 0 when free); past ``unlatch_angle`` the
  latch lets the leaf go, and the leaf then swings with the grip. A shut door latches again.
- Whatever the grip cannot follow becomes a spring force on the gripper
  (/sim/door/virtual_wrench, base_link), which joint_effort_sim.py adds to the joint efforts;
  past ``lose_distance`` the grip is lost.
- An unlatched, free leaf is pushed by the fingers from either face (the paddle behind it); against its stop the
  overlap is the spring force instead.
- /sim/door/joint_states, /sim/door/latched and /sim/door/base_clearance (m from the base footprint to the leaf)
  are the ground truth for scoring.
"""

import math
import threading
import time

import numpy as np
import rclpy
import tf2_ros
from geometry_msgs.msg import WrenchStamped
from gz.msgs10.double_pb2 import Double
from gz.msgs10.model_pb2 import Model
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
from gz.transport13 import SubscribeOptions
from rclpy.node import Node
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from frida_gz_sim import door as door_model
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float32, String

ROBOT_MODEL = "frida"
# Finger pads sit this far along the finger link Z from its origin
PAD_OFFSET = 0.06
# Door geometry in a right door's model frame (frida_gz_sim/door.py); the hinge and pivot follow the width
LEAF_THICKNESS = 0.04  # m behind the leaf frame's x = 0 face
PADDLE_RADIUS = 0.03  # m of closed fingers round the pads' middle (description.GRIPPER_BOXES half thickness)
# nav2's footprint in base_link (door_swing.FOOTPRINT): lowest and highest corner
FOOTPRINT = (np.array([-0.17, -0.21]), np.array([0.32, 0.21]))
BAR_X = 0.06  # bar axis off the door face
BAR_SPAN = (-0.01, 0.12)  # bar along the lever, from the pivot
LEVER_LIMITS = (-0.75, 0.0)
HINGE_LIMITS = (0.0, 1.75)


def _rot_x(angle: float) -> Rotation:
    return Rotation.from_euler("x", angle)


def _rot_z(angle: float) -> Rotation:
    return Rotation.from_euler("z", angle)


class DoorSim(Node):
    def __init__(self):
        super().__init__("door_sim")
        self.world = self.declare_parameter("world", "door_house").value
        self.width = self.declare_parameter("width", door_model.WIDTH).value
        side = self.declare_parameter("hinge_side", "right").value
        # A left door is the right one mirrored in y: points go into the right door's frame, forces come back out
        self.mirror = np.array([1.0, door_model.sign(side), 1.0])
        self.hinge_point = np.array([0.0, door_model.hinge_y(self.width), 0.0])
        self.pivot = np.array(
            [0.0, door_model.pivot_y(self.width), door_model.PIVOT_HEIGHT]
        )
        self.unlatch_angle = self.declare_parameter("unlatch_angle", -0.35).value
        self.relatch_angle = self.declare_parameter("relatch_angle", 0.005).value
        self.max_gap = self.declare_parameter("max_gap", 0.03).value
        self.close_delay = self.declare_parameter("close_delay", 0.8).value
        self.depth_slack = self.declare_parameter("depth_slack", 0.015).value
        self.stiffness = self.declare_parameter("stiffness", 1500.0).value
        # N/m once the bar is bottomed in the pads and the leaf cannot give (latched or on its stop), as a real closed door
        self.stop_stiffness = self.declare_parameter("stop_stiffness", 30000.0).value
        # N the pads hold before the bar slips deeper between them
        self.slip_force = self.declare_parameter("slip_force", 15.0).value
        # N per m/s of the grip along the swing, like a door closer's damper
        self.swing_damping = self.declare_parameter("swing_damping", 15.0).value
        self.lose_distance = self.declare_parameter("lose_distance", 0.05).value
        self.lose_height = self.declare_parameter("lose_height", 0.12).value
        # False holds the pads where they closed along the bar, as a firm grip on a real lever
        self.slide = self.declare_parameter("slide", True).value
        self.grip_along = None
        door_pose = self.declare_parameter("door_pose", [0.0, 0.0, 0.0]).value
        self.door_origin = np.array([door_pose[0], door_pose[1], 0.0])
        self.door_rotation = _rot_z(door_pose[2])

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self._lock = threading.Lock()
        self.hinge = 0.0
        self.lever = 0.0
        self.hinge_cmd = 0.0
        self.lever_cmd = 0.0
        self.latched = True
        self.closed = False
        self.grip_depth = (
            None  # grip x in the leaf frame when it closed, None when free
        )
        self.base_position = None
        self.base_rotation = None
        self._close_at = None
        self._shut_since = None
        self._last_hinge = (time.monotonic(), 0.0)
        self._last_report = 0.0

        self.gz = GzNode()
        self.hinge_pub = self.gz.advertise("/sim/door/cmd/hinge", Double)
        self.lever_pub = self.gz.advertise("/sim/door/cmd/lever", Double)
        self.gz.subscribe(Model, "/sim/door/joint_state", self._on_door_joints)
        pose_options = SubscribeOptions()
        pose_options.msgs_per_sec = 50
        self.gz.subscribe(
            Pose_V, f"/world/{self.world}/pose/info", self._on_poses, pose_options
        )

        self.joints_pub = self.create_publisher(
            JointState, "/sim/door/joint_states", 10
        )
        self.latched_pub = self.create_publisher(Bool, "/sim/door/latched", 10)
        self.wrench_pub = self.create_publisher(
            WrenchStamped, "/sim/door/virtual_wrench", 10
        )
        self.clearance_pub = self.create_publisher(
            Float32, "/sim/door/base_clearance", 10
        )
        # Same topics as grasp_attach.py, so the gripper bridge reports the grasp and stops squeezing
        self.attached_pub = self.create_publisher(Bool, "/sim/grasp_attached", 10)
        self.object_pub = self.create_publisher(
            String, "/sim/grasp_attached_object", 10
        )
        self.create_subscription(Bool, "/sim/gripper_closed", self._on_gripper, 10)
        self.create_timer(0.02, self._tick)
        self.get_logger().info("Door sim ready")

    def _on_door_joints(self, msg: Model):
        for joint in msg.joint:
            if joint.name == "hinge":
                self.hinge = joint.axis1.position
            elif joint.name == "lever_joint":
                self.lever = joint.axis1.position

    def _on_poses(self, msg: Pose_V):
        for p in msg.pose:
            if p.name == ROBOT_MODEL:
                q = p.orientation
                self.base_position = np.array(
                    [p.position.x, p.position.y, p.position.z]
                )
                self.base_rotation = Rotation.from_quat([q.x, q.y, q.z, q.w])
                return

    def _on_gripper(self, msg: Bool):
        with self._lock:
            self.closed = msg.data
            if msg.data:
                self._close_at = time.monotonic() + self.close_delay
            else:
                self._close_at = None
                self._release("gripper opened")

    def _grasp_point(self):
        """Middle of the finger pads in base_link, or None."""
        points = []
        for finger in ("right_finger", "left_finger"):
            try:
                tf = self.tf_buffer.lookup_transform("base_link", finger, Time())
            except tf2_ros.TransformException:
                return None
            t, q = tf.transform.translation, tf.transform.rotation
            pad = Rotation.from_quat([q.x, q.y, q.z, q.w]).apply([0.0, 0.0, PAD_OFFSET])
            points.append(np.array([t.x, t.y, t.z]) + pad)
        return (points[0] + points[1]) / 2.0

    def _to_leaf(self, point_door: np.ndarray, hinge: float) -> np.ndarray:
        return _rot_z(-hinge).apply(point_door - self.hinge_point)

    def _nearest_on_bar(self, leaf: np.ndarray, x_range) -> tuple[np.ndarray, float]:
        """Closest admissible grip point (leaf frame) to ``leaf`` and the lever angle it gives."""
        rel = leaf - self.pivot
        angle = float(np.clip(math.atan2(rel[2], rel[1]), *LEVER_LIMITS))
        span = BAR_SPAN if self.grip_along is None else (self.grip_along,) * 2
        along = float(np.clip(math.hypot(rel[1], rel[2]), *span))
        x = float(np.clip(leaf[0], *x_range))
        point = self.pivot + np.array(
            [x, along * math.cos(angle), along * math.sin(angle)]
        )
        return point, angle

    def _swing_to(self, v: np.ndarray, target_x: float, current: float) -> float:
        """Hinge angle putting the leaf-frame x of ``v`` (from the hinge) at ``target_x``."""
        radius = math.hypot(v[0], v[1])
        if radius < 1e-3 or abs(target_x) > radius:
            return current
        beta = math.atan2(v[1], v[0])
        spread = math.acos(target_x / radius)
        options = [beta + spread, beta - spread]
        best = min(options, key=lambda a: abs(math.remainder(a - current, 2 * math.pi)))
        best = current + math.remainder(best - current, 2 * math.pi)
        return float(np.clip(best, *HINGE_LIMITS))

    def _tick(self):
        with self._lock:
            self._step()

    def _step(self):
        now = time.monotonic()
        force_door = np.zeros(3)
        grasp_base = None
        if self.base_position is not None:
            grasp_base = self._grasp_point()
        grasp_door = None
        if grasp_base is not None:
            world = self.base_position + self.base_rotation.apply(grasp_base)
            local = self.door_rotation.inv().apply(world - self.door_origin)
            grasp_door = local * self.mirror

        if self._close_at is not None and now >= self._close_at:
            self._close_at = None
            self._try_grip(grasp_door)

        if self.grip_depth is not None and grasp_door is not None:
            x_range = (self.grip_floor, self.grip_depth)
            hinge = self.hinge_cmd
            if not self.latched:
                leaf = self._to_leaf(grasp_door, hinge)
                if not x_range[0] <= leaf[0] <= x_range[1]:
                    target = float(np.clip(leaf[0], *x_range))
                    hinge = self._swing_to(grasp_door - self.hinge_point, target, hinge)
            leaf = self._to_leaf(grasp_door, hinge)
            # Pads pushed deeper slip once the push beats their friction, then stay there
            slipped = leaf[0] + self.slip_force / self.stiffness
            self.grip_depth = float(np.clip(slipped, self.grip_floor, self.grip_depth))
            nearest, angle = self._nearest_on_bar(
                leaf, (self.grip_floor, self.grip_depth)
            )
            error_leaf = leaf - nearest
            self.hinge_cmd, self.lever_cmd = hinge, angle
            # Deeper than the bottomed bar means the leaf could not swing away from the push: rigid along the door normal
            stiffness = np.full(3, self.stiffness)
            if error_leaf[0] < 0.0:
                stiffness[0] = self.stop_stiffness
            force_door = -_rot_z(hinge).apply(stiffness * error_leaf)
            # Resistance to the swing, along the grip's motion about the hinge
            t_prev, h_prev = self._last_hinge
            rate = (self.hinge - h_prev) / max(now - t_prev, 1e-3)
            radius_vec = grasp_door - self.hinge_point
            tangent = np.cross([0.0, 0.0, 1.0], radius_vec)
            force_door = force_door - self.swing_damping * rate * tangent
            # In the lever frame: x off the door face, y along the bar, z across it
            depth, along, across = _rot_x(-angle).apply(error_leaf)
            if now - self._last_report > 1.0:
                self._last_report = now
                self.get_logger().info(
                    f"grip: hinge {math.degrees(hinge):.1f} deg, lever {math.degrees(angle):.0f} deg, error deep {depth * 1000:.0f} along {along * 1000:.0f} across {across * 1000:.0f} mm, slack {(self.grip_depth - self.grip_floor) * 1000:.0f} mm"
                )
            # Pressing past the lever stop slides the pads round the bar, so across gets more room
            if (
                max(abs(depth), abs(along)) > self.lose_distance
                or abs(across) > self.lose_height
            ):
                self._release(
                    f"grip lost: {depth * 1000:.0f} mm deep, {along * 1000:.0f} mm along, {across * 1000:.0f} mm across the bar"
                )
                force_door = np.zeros(3)
        elif self.grip_depth is None:
            # Free lever springs back up; a free leaf stays where it was left unless the fingers push it
            self.lever_cmd = 0.0
            if not self.latched:
                self.hinge_cmd, force_door = self._push(grasp_door)
        self._last_hinge = (now, self.hinge)

        self._update_latch(now)
        if self.latched:
            self.hinge_cmd = 0.0
        self.hinge_pub.publish(Double(data=float(self.hinge_cmd)))
        self.lever_pub.publish(Double(data=float(self.lever_cmd)))
        self._publish(force_door)

    def _update_latch(self, now: float):
        if self.latched and self.lever < self.unlatch_angle:
            self.latched = False
            self.get_logger().info(
                f"Lever at {math.degrees(self.lever):.0f} deg: door unlatched"
            )
        elif not self.latched:
            shut = self.hinge < self.relatch_angle and self.lever > -0.1
            if not shut:
                self._shut_since = None
            elif self._shut_since is None:
                self._shut_since = now
            elif now - self._shut_since > 1.0:
                self.latched = True
                self._shut_since = None
                self.get_logger().info("Door shut: latched again")

    def _try_grip(self, grasp_door):
        if not self.closed or self.grip_depth is not None or grasp_door is None:
            return
        leaf = self._to_leaf(grasp_door, self.hinge)
        bar_x = (BAR_X - 0.02, BAR_X + 0.02)  # the bar's thickness plus the pads
        nearest, _ = self._nearest_on_bar(leaf, bar_x)
        gap = float(np.linalg.norm(leaf - nearest))
        if gap > self.max_gap:
            self.get_logger().info(
                f"Gripper closed {gap * 1000:.0f} mm off the lever bar: no grip"
            )
            return
        self.grip_depth = float(leaf[0])
        self.grip_floor = self.grip_depth - self.depth_slack
        if not self.slide:
            rel = nearest - self.pivot
            self.grip_along = float(math.hypot(rel[1], rel[2]))
        self.hinge_cmd = self.hinge
        self.attached_pub.publish(Bool(data=True))
        self.object_pub.publish(String(data="door_lever"))
        self.get_logger().info(
            f"Gripping the lever ({gap * 1000:.0f} mm off the bar axis, {self.grip_depth * 1000:.0f} mm off the door)"
        )

    def _push(self, point):
        """(hinge angle, force on the fingers) of a free leaf the fingers at ``point`` (door frame) push."""
        if point is None:
            return self.hinge, np.zeros(3)
        leaf = self._to_leaf(point, self.hinge)
        r, t = PADDLE_RADIUS, LEAF_THICKNESS
        span = -(self.width + door_model.HINGE_INSET) - r <= leaf[1] <= r
        if not (span and -t - r < leaf[0] < r and 0.0 < point[2] < 2.0):
            return self.hinge, np.zeros(3)
        # From behind they open it until its back face touches them; from the front, shut
        target = -t - r if leaf[0] < -t / 2 else r
        hinge = self._swing_to(point - self.hinge_point, target, self.hinge)
        # Against a stop, the overlap left pushes back on the fingers
        overlap = self._to_leaf(point, hinge)[0] - target
        return hinge, _rot_z(hinge).apply([-self.stiffness * overlap, 0.0, 0.0])

    def _base_clearance(self):
        """m from the base footprint to the leaf (<= 0 touching), or None before the robot pose."""
        if self.base_rotation is None:
            return None
        to_door = self.door_rotation.inv()
        origin = to_door.apply(self.base_position - self.door_origin) * self.mirror
        ahead = (
            to_door.apply(self.base_rotation.apply([1.0, 0.0, 0.0])) * self.mirror
        )[:2]
        ahead /= np.linalg.norm(ahead)
        # The footprint is symmetric across, so the mirror's flipped left does not matter
        left = np.array([-ahead[1], ahead[0]])
        along = -np.linspace(
            door_model.HINGE_INSET, self.width + door_model.HINGE_INSET, 21
        )
        middle = np.column_stack(
            [np.full_like(along, -LEAF_THICKNESS / 2), along, 0.0 * along]
        )
        rel = (self.hinge_point + _rot_z(self.hinge).apply(middle) - origin)[:, :2]
        local = np.column_stack([rel @ ahead, rel @ left])
        low, high = FOOTPRINT
        outside = np.maximum(np.maximum(low - local, local - high), 0.0)
        return float(np.linalg.norm(outside, axis=1).min()) - LEAF_THICKNESS / 2

    def _release(self, why: str):
        if self.grip_depth is None:
            return
        self.grip_depth = None
        self.grip_along = None
        self.attached_pub.publish(Bool(data=False))
        self.object_pub.publish(String(data=""))
        self.get_logger().info(f"Released the lever ({why})")

    def _publish(self, force_door: np.ndarray):
        stamp = self.get_clock().now().to_msg()
        state = JointState()
        state.header.stamp = stamp
        state.name = ["hinge", "lever_joint"]
        state.position = [float(self.hinge), float(self.lever)]
        self.joints_pub.publish(state)
        self.latched_pub.publish(Bool(data=self.latched))
        clearance = self._base_clearance()
        if clearance is not None:
            self.clearance_pub.publish(Float32(data=clearance))
        wrench = WrenchStamped()
        wrench.header.stamp = stamp
        wrench.header.frame_id = "base_link"
        if self.base_rotation is not None:
            force_world = self.door_rotation.apply(force_door * self.mirror)
            force = self.base_rotation.inv().apply(force_world)
            wrench.wrench.force.x, wrench.wrench.force.y, wrench.wrench.force.z = map(
                float, force
            )
        self.wrench_pub.publish(wrench)


def main(args=None):
    rclpy.init(args=args)
    node = DoorSim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
