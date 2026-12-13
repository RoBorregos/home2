#!/usr/bin/env python3
"""office_door with rigid-body physics: door_physics.py (MuJoCo) runs the leaf, lever and latch against the whole robot.

Each sim-time tick the Gazebo base pose, arm joints and gripper command go in and the door comes out:
- the hinge and lever angles drive the Gazebo door joints (its leaf and frame are visual only, so contact lives here alone);
- /sim/door/joint_torques: what the door, frame and wall put on joints 1-6, which joint_effort_sim.py adds to the efforts;
- /sim/grasp_attached while both fingers hold the lever, so the gripper bridge stops squeezing;
- ground truth for scoring: /sim/door/joint_states, /sim/door/latched, /sim/door/base_clearance (m from the base footprint
  to the leaf) and /sim/door/hit (N of the largest robot contact that is not the gripper on the bar or panel).
Every DoorParams field is a ROS param, settable live (ros2 param set, episodes.py --params); /sim/door/reset shuts and latches it.
"""

import dataclasses
import math
import threading

import numpy as np
import rclpy
from frida_gz_sim import door as door_model
from frida_gz_sim.door_physics import ARM_JOINTS, DoorParams, DoorPhysics
from gz.msgs10.double_pb2 import Double
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
from gz.transport13 import SubscribeOptions
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import Trigger

ROBOT_MODEL = "frida"
REPORT_PERIOD = 1.0  # sim s between grip and hit logs
ATTACH_AFTER = 0.1  # sim s both fingers must hold the lever before the bridge is told
DETACH_AFTER = 0.3  # sim s without the lever before the grip counts as lost
HIT_LOG = 20.0  # N of an unintended contact worth a log line


class DoorSim(Node):
    def __init__(self):
        super().__init__("door_sim")
        self.world = self.declare_parameter("world", "door_house").value
        self.width = self.declare_parameter("width", door_model.WIDTH).value
        self.side = self.declare_parameter("hinge_side", "right").value
        self.door_pose = self.declare_parameter("door_pose", [0.0, 0.0, 0.0]).value
        number = ParameterDescriptor(dynamic_typing=True)
        self.params = DoorParams(
            **{
                f.name: float(self.declare_parameter(f.name, f.default, number).value)
                for f in dataclasses.fields(DoorParams)
            }
        )
        self.add_on_set_parameters_callback(self._on_params)
        self._lock = threading.Lock()
        self.physics = None
        self.joints = {}
        self.base = None
        self.closed = False
        self._last = None
        self._last_report = -math.inf
        self._attached = False
        self._grip_time = (
            0.0  # sim s the fingers have held (> 0) or missed (< 0) the lever
        )
        self._latched = True

        self.gz = GzNode()
        self.hinge_pub = self.gz.advertise("/sim/door/cmd/hinge", Double)
        self.lever_pub = self.gz.advertise("/sim/door/cmd/lever", Double)
        options = SubscribeOptions()
        options.msgs_per_sec = 50
        self.gz.subscribe(
            Pose_V, f"/world/{self.world}/pose/info", self._on_poses, options
        )

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(
            String, "/robot_description", self._on_description, latched
        )
        self.create_subscription(
            JointState, "/joint_state_broadcaster/joint_states", self._on_joints, 10
        )
        self.create_subscription(Bool, "/sim/gripper_closed", self._on_gripper, 10)
        self.joints_pub = self.create_publisher(
            JointState, "/sim/door/joint_states", 10
        )
        self.latched_pub = self.create_publisher(Bool, "/sim/door/latched", 10)
        self.torques_pub = self.create_publisher(
            JointState, "/sim/door/joint_torques", 10
        )
        self.clearance_pub = self.create_publisher(
            Float32, "/sim/door/base_clearance", 10
        )
        self.hit_pub = self.create_publisher(Float32, "/sim/door/hit", 10)
        # Same topics as grasp_attach.py, so the gripper bridge reports the grasp and stops squeezing
        self.attached_pub = self.create_publisher(Bool, "/sim/grasp_attached", 10)
        self.object_pub = self.create_publisher(
            String, "/sim/grasp_attached_object", 10
        )
        self.create_service(Trigger, "/sim/door/reset", self._reset)
        self.create_timer(0.02, self._tick)
        self.get_logger().info("Waiting for /robot_description")

    def _on_description(self, msg: String):
        if self.physics is not None:
            return
        physics = DoorPhysics(
            msg.data, self.width, self.side, self.door_pose, self.params
        )
        with self._lock:
            self.physics = physics
        self.get_logger().info(
            f"Door sim ready: {self.width:.3f} m leaf hinged {self.side}, {physics.m.ngeom} geoms"
        )

    def _on_poses(self, msg: Pose_V):
        for p in msg.pose:
            if p.name == ROBOT_MODEL:
                q = p.orientation
                base = (
                    np.array([p.position.x, p.position.y, p.position.z]),
                    np.array([q.x, q.y, q.z, q.w]),
                )
                with self._lock:
                    self.base = base
                return

    def _on_joints(self, msg: JointState):
        with self._lock:
            self.joints.update(zip(msg.name, msg.position))

    def _on_gripper(self, msg: Bool):
        with self._lock:
            self.closed = msg.data

    def _on_params(self, params) -> SetParametersResult:
        fields = {f.name for f in dataclasses.fields(DoorParams)}
        values = {}
        for param in params:
            if param.name in fields:
                if not isinstance(param.value, (int, float)):
                    return SetParametersResult(
                        successful=False, reason=f"{param.name} takes a number"
                    )
                values[param.name] = float(param.value)
        if not values:
            return SetParametersResult(successful=True)
        new = dataclasses.replace(self.params, **values)
        if new.lever_pressed_torque < new.lever_rest_torque:
            return SetParametersResult(
                successful=False,
                reason="lever_pressed_torque must be at least lever_rest_torque",
            )
        with self._lock:
            self.params = new
            if self.physics is not None:
                self.physics.apply(new)
        self.get_logger().info(f"Door params: {values}")
        return SetParametersResult(successful=True)

    def _reset(self, _request, response):
        with self._lock:
            if self.physics is not None:
                self.physics.reset()
            self._set_attached(False, "door reset")
        response.success = self.physics is not None
        response.message = (
            "door shut and latched" if response.success else "no door yet"
        )
        return response

    def _tick(self):
        now = self.get_clock().now().nanoseconds / 1e9
        with self._lock:
            physics, base = self.physics, self.base
            if (
                physics is None
                or base is None
                or not all(j in self.joints for j in ARM_JOINTS)
            ):
                return
            dt = 0.0 if self._last is None else now - self._last
            self._last = now
            physics.set_gripper(self.closed)
            physics.set_robot(base[0], base[1], self.joints)
            physics.step(dt)
            self._report(physics, now, dt)

    def _report(self, physics: DoorPhysics, now: float, dt: float):
        hinge, lever = physics.hinge, physics.lever
        self.hinge_pub.publish(Double(data=hinge))
        self.lever_pub.publish(Double(data=lever))
        if physics.latched != self._latched:
            self._latched = physics.latched
            self.get_logger().info(
                f"Lever at {math.degrees(lever):.0f} deg: door unlatched"
                if not physics.latched
                else "Door shut: latched again"
            )
        # The bridge hears of a grip once it holds, and of a loss once it stays lost
        gripping = physics.gripping() and self.closed
        if gripping:
            self._grip_time = max(self._grip_time, 0.0) + dt
        else:
            self._grip_time = min(self._grip_time, 0.0) - dt
        if not self._attached and self._grip_time >= ATTACH_AFTER:
            self._set_attached(True, "both fingers on the lever")
        elif self._attached and (not self.closed or self._grip_time <= -DETACH_AFTER):
            self._set_attached(
                False, "gripper opened" if not self.closed else "grip lost"
            )
        force, pair = physics.hit()
        torques = physics.arm_torques()
        if now - self._last_report >= REPORT_PERIOD and (
            self._attached or force > HIT_LOG or np.abs(torques).max() > HIT_LOG
        ):
            self._last_report = now
            # The strongest contacts, the gripper on the door included, say what the arm is pushing on
            top = sorted(physics.contacts(), key=lambda c: -c[2])[:3]
            self.get_logger().info(
                f"hinge {math.degrees(hinge):.1f} deg, lever {math.degrees(lever):.0f} deg, "
                f"joint torques {np.round(torques, 1).tolist()} N m"
                + (f", hit {force:.0f} N ({pair})" if force > HIT_LOG else "")
                + "".join(f", {link} on {part} {n:.0f} N" for link, part, n in top)
            )
        stamp = self.get_clock().now().to_msg()
        state = JointState(name=["hinge", "lever_joint"], position=[hinge, lever])
        state.header.stamp = stamp
        self.joints_pub.publish(state)
        effort = JointState(name=list(ARM_JOINTS), effort=[float(t) for t in torques])
        effort.header.stamp = stamp
        self.torques_pub.publish(effort)
        self.latched_pub.publish(Bool(data=physics.latched))
        self.clearance_pub.publish(Float32(data=physics.base_clearance()))
        self.hit_pub.publish(Float32(data=force))

    def _set_attached(self, attached: bool, why: str):
        if attached == self._attached:
            return
        self._attached = attached
        self._grip_time = 0.0
        self.attached_pub.publish(Bool(data=attached))
        self.object_pub.publish(String(data="door_lever" if attached else ""))
        self.get_logger().info(
            f"{'Gripping' if attached else 'Released'} the lever ({why})"
        )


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
