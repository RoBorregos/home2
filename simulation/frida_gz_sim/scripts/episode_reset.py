#!/usr/bin/env python3
"""Resets the running sim between episodes instead of relaunching it; every wait is on sim time.

/sim/episode/save snapshots the arm joints, the robot and object poses and the planning scene;
/sim/episode/reset stops the arm and base, opens the gripper (releasing any weld), drives the arm
back, teleports the robot and objects, drops what the episode added to the planning scene, clears
the octomap and calls every extra_resets Trigger service (scene props such as a door).
"""

import json
import subprocess
import threading
import time

import rclpy
from builtin_interfaces.msg import Duration
from frida_constants.manipulation_constants import (
    XARM_SET_DIGITAL_TGPIO_SERVICE,
    XARM_SETMODE_SERVICE,
)
from frida_gz_sim.objects import GRASPABLE_OBJECTS, ROBOT_MODEL, WORLD_NAME
from geometry_msgs.msg import Twist
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
from gz.transport13 import SubscribeOptions
from moveit_msgs.msg import (
    AttachedCollisionObject,
    CollisionObject,
    PlanningScene,
    PlanningSceneComponents,
)
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import Empty, Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from xarm_msgs.srv import SetDigitalIO, SetInt16

JOINTS = [f"joint{i}" for i in range(1, 7)]
JOINT_SPEED = 0.5  # rad/s of the joint with the farthest to go
JOINT_TOLERANCE = 0.01  # rad
POSE_TOLERANCE = 0.01  # m off the saved pose that triggers another teleport
SETTLE = 1.0  # sim s for teleported objects to come to rest


class EpisodeReset(Node):
    def __init__(self):
        super().__init__("episode_reset")
        group = ReentrantCallbackGroup()
        self.world = self.declare_parameter("world", WORLD_NAME).value
        objects_file = self.declare_parameter("objects_file", "").value
        mobile_base = self.declare_parameter("mobile_base", False).value
        extra_resets = self.declare_parameter("extra_resets", [""]).value
        objects = GRASPABLE_OBJECTS
        if objects_file:
            with open(objects_file) as f:
                objects = json.load(f)["objects"]
        self.models = set(objects) | ({ROBOT_MODEL} if mobile_base else set())
        self.joints: dict[str, float] = {}
        self.poses: dict[str, tuple] = {}
        self.saved = None
        self._lock = threading.Lock()

        self.gz = GzNode()
        options = SubscribeOptions()
        options.msgs_per_sec = 10
        self.gz.subscribe(
            Pose_V, f"/world/{self.world}/pose/info", self._on_poses, options
        )
        self.create_subscription(
            JointState, "/joint_states", self._on_joints, 10, callback_group=group
        )
        self.traj_pub = self.create_publisher(
            JointTrajectory, "/xarm6_traj_controller/joint_trajectory", 10
        )
        self.base_pub = self.create_publisher(Twist, "/sim/cmd_vel", 10)
        self.set_mode = self.create_client(
            SetInt16, XARM_SETMODE_SERVICE, callback_group=group
        )
        self.gripper = self.create_client(
            SetDigitalIO, XARM_SET_DIGITAL_TGPIO_SERVICE, callback_group=group
        )
        self.get_scene = self.create_client(
            GetPlanningScene, "/get_planning_scene", callback_group=group
        )
        self.apply_scene = self.create_client(
            ApplyPlanningScene, "/apply_planning_scene", callback_group=group
        )
        self.clear_octomap = self.create_client(
            Empty, "/clear_octomap", callback_group=group
        )
        self.extra_resets = {
            name: self.create_client(Trigger, name, callback_group=group)
            for name in extra_resets
            if name
        }
        self.create_service(
            Trigger, "/sim/episode/save", self._save, callback_group=group
        )
        self.create_service(
            Trigger, "/sim/episode/reset", self._reset, callback_group=group
        )
        self.get_logger().info(
            f"Episode reset ready for {sorted(self.models)} in {self.world}"
        )

    def _on_poses(self, msg: Pose_V):
        poses = {}
        for p in msg.pose:
            if p.name in self.models:
                q = p.orientation
                poses[p.name] = (
                    (p.position.x, p.position.y, p.position.z),
                    (q.x, q.y, q.z, q.w),
                )
        with self._lock:
            self.poses.update(poses)

    def _on_joints(self, msg: JointState):
        self.joints.update(zip(msg.name, msg.position))

    def _wait(self, done, seconds: float) -> bool:
        """Waits until done() for up to `seconds` of sim time, with a 10x wall backstop for a stalled clock."""
        end = self.get_clock().now().nanoseconds + seconds * 1e9
        wall_end = time.monotonic() + 10.0 * seconds + 5.0
        while not done():
            if (
                self.get_clock().now().nanoseconds >= end
                or time.monotonic() >= wall_end
            ):
                return False
            time.sleep(0.01)
        return True

    def _call(self, client, request, timeout: float = 10.0):
        if not self._wait(client.service_is_ready, timeout):
            return None
        future = client.call_async(request)
        return future.result() if self._wait(future.done, timeout) else None

    def _scene(self) -> PlanningScene | None:
        request = GetPlanningScene.Request()
        request.components.components = (
            PlanningSceneComponents.WORLD_OBJECT_NAMES
            | PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS
        )
        response = self._call(self.get_scene, request)
        return response.scene if response is not None else None

    def _save(self, request, response):
        scene = self._scene()
        with self._lock:
            poses = {n: self.poses[n] for n in self.models if n in self.poses}
        if len(set(JOINTS) & set(self.joints)) < len(JOINTS) or scene is None:
            response.success = False
            response.message = "no joint states or planning scene yet"
            return response
        self.saved = {
            "joints": [self.joints[j] for j in JOINTS],
            "poses": poses,
            "scene": {o.id for o in scene.world.collision_objects},
        }
        response.success = True
        response.message = f"saved the arm, {sorted(poses)} and {len(self.saved['scene'])} scene objects"
        self.get_logger().info(response.message)
        return response

    def _set_pose(self, name: str, pose) -> bool:
        (x, y, z), (qx, qy, qz, qw) = pose
        request = (
            f'name: "{name}", position: {{x: {x}, y: {y}, z: {z}}}, '
            f"orientation: {{x: {qx}, y: {qy}, z: {qz}, w: {qw}}}"
        )
        reply = subprocess.run(
            ["gz", "service", "-s", f"/world/{self.world}/set_pose"]
            + ["--reqtype", "gz.msgs.Pose", "--reptype", "gz.msgs.Boolean"]
            + ["--timeout", "5000", "--req", request],
            capture_output=True,
            text=True,
            timeout=15,
            check=False,
        )
        return "true" in reply.stdout

    def _arm_back(self, target: list[float]) -> bool:
        current = [self.joints[j] for j in JOINTS]
        seconds = max(
            1.0, max(abs(a - b) for a, b in zip(target, current)) / JOINT_SPEED
        )
        point = JointTrajectoryPoint(positions=target)
        point.time_from_start = Duration(
            sec=int(seconds), nanosec=int((seconds % 1.0) * 1e9)
        )
        self.traj_pub.publish(JointTrajectory(joint_names=JOINTS, points=[point]))
        return self._wait(
            lambda: all(
                abs(self.joints[j] - t) < JOINT_TOLERANCE
                for j, t in zip(JOINTS, target)
            ),
            seconds + 10.0,
        )

    def _distance(self, name: str) -> float:
        now, saved = self.poses[name][0], self.saved["poses"][name][0]
        return sum((a - b) ** 2 for a, b in zip(now, saved)) ** 0.5

    def _teleport(self) -> list[str]:
        """Objects and robot back to their saved poses; returns those still off after three tries."""
        off = list(self.saved["poses"])
        for _ in range(3):
            for name in off:
                self._set_pose(name, self.saved["poses"][name])
            self._wait(lambda: False, SETTLE)
            with self._lock:
                off = [n for n in off if self._distance(n) > POSE_TOLERANCE]
            if not off:
                break
        return off

    def _restore_scene(self) -> int:
        """Detach every attached object and remove the world objects added since the save."""
        scene = self._scene()
        if scene is None:
            return -1
        attached = [a.object.id for a in scene.robot_state.attached_collision_objects]
        added = [
            o.id
            for o in scene.world.collision_objects
            if o.id not in self.saved["scene"]
        ]
        diff = PlanningScene(is_diff=True)
        diff.robot_state.is_diff = True
        if attached:
            # An empty id and link detach every attached object
            remove_all = AttachedCollisionObject()
            remove_all.object.operation = CollisionObject.REMOVE
            diff.robot_state.attached_collision_objects = [remove_all]
        diff.world.collision_objects = [
            CollisionObject(id=i, operation=CollisionObject.REMOVE)
            for i in set(attached + added)
        ]
        self._call(self.apply_scene, ApplyPlanningScene.Request(scene=diff))
        self._call(self.clear_octomap, Empty.Request())
        return len(set(attached + added))

    def _reset(self, request, response):
        if self.saved is None:
            response.success = False
            response.message = "nothing saved: call /sim/episode/save first"
            return response
        started = self.get_clock().now()
        # Mode 1 stops a velocity-mode line the episode left running
        self._call(self.set_mode, SetInt16.Request(data=1), timeout=5.0)
        self.base_pub.publish(Twist())
        self._call(self.gripper, SetDigitalIO.Request(ionum=0, value=0), timeout=5.0)
        arm = self._arm_back(self.saved["joints"])
        off = self._teleport()
        removed = self._restore_scene()
        failed = []
        for name, client in self.extra_resets.items():
            result = self._call(client, Trigger.Request())
            if result is None or not result.success:
                failed.append(name)
        response.success = arm and not off and removed >= 0 and not failed
        response.message = (
            f"reset in {(self.get_clock().now() - started).nanoseconds / 1e9:.1f} sim s: arm {'ok' if arm else 'NOT back'}, "
            f"{len(self.saved['poses']) - len(off)}/{len(self.saved['poses'])} poses, "
            f"{removed} scene objects removed"
            + (f", failed {failed}" if failed else "")
        )
        self.get_logger().info(response.message)
        return response


def main(args=None):
    rclpy.init(args=args)
    node = EpisodeReset()
    executor = MultiThreadedExecutor(4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
