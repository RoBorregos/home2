#!/usr/bin/env python3
"""Fold the simulated T-shirt with four two-point folds and score the result.

Hem to collar, side to side, sleeve in, in half. Each fold is one FOLD goal to the real
manipulation stack. The hem and collar middles come from cloth_sim.py; the points of the
other folds come from the shirt outline seen by the ZED.
"""

import json

import cv2
import numpy as np
import rclpy
import tf2_ros
from frida_constants.manipulation_constants import MANIPULATION_ACTION_SERVER
from frida_constants.vision_constants import (
    CAMERA_FRAME,
    CAMERA_INFO_TOPIC,
    CAMERA_TOPIC,
)
from frida_interfaces.action import ManipulationAction
from frida_interfaces.msg import ManipulationTask
from geometry_msgs.msg import Pose2D
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool
from task_manager.subtask_managers.manipulation_tasks import ManipulationTasks
from task_manager.utils.task import Task

TABLE_Z = 0.75
TABLE_EDGE_X = 0.16  # the edge next to the robot, as cloth_sim.py places the table
# Grasps land this far inside the outline (m)
INSET = 0.015
# The arm cannot grasp or release cloth farther than this from its base (m)
MAX_REACH = 0.83
# Letting go this fraction of the fold early keeps the cloth from sliding past the target
RELEASE_SHORT = 0.1
# A folded shirt covers at most this share of the flat one (the hand-folded one: 0.23)
FOLDED_AREA = 0.4


def longest_ends(outline: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Middles of the outline at both ends of its longest side."""
    box = cv2.boxPoints(cv2.minAreaRect(np.float32(outline)))
    sides = [np.linalg.norm(box[j + 1] - box[j]) for j in range(2)]
    j = int(np.argmax(sides))
    along = (box[j + 1] - box[j]) / sides[j]
    across = np.array([-along[1], along[0]])
    rel = outline - box.mean(axis=0)
    ends = []
    for sign in (-1, 1):
        t = sign * rel @ along
        middle = np.median(rel[t > 0.38 * sides[j]] @ across)
        off = np.abs(rel @ across - middle)
        near = np.flatnonzero((t > 0) & (off < off[t > 0].min() + 0.01))
        ends.append(outline[near[np.argmax(t[near])]])
    return ends[0], ends[1]


def tip_and_crease(outline: np.ndarray, move: np.ndarray):
    """The point farthest from the crease that a fold along ``move`` left, and its foot there."""
    hull = cv2.convexHull(np.float32(outline))
    corners = cv2.approxPolyDP(hull, 0.015 * cv2.arcLength(hull, True), True)
    corners = corners[:, 0].astype(float)
    edges = np.roll(corners, -1, axis=0) - corners
    lengths = np.linalg.norm(edges, axis=1)
    behind = (corners + edges / 2 - corners.mean(axis=0)) @ move < 0
    j = int(np.argmax((lengths - np.abs(edges @ move)) * behind))
    along = edges[j] / lengths[j]
    normal = np.array([-along[1], along[0]])
    tip = outline[np.abs((outline - corners[j]) @ normal).argmax()]
    return tip, corners[j] + along * ((tip - corners[j]) @ along)


def inset(a: np.ndarray, b: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """The grasp moved inside the cloth and the arm's reach, and the release short of the target."""
    along = (b - a) / np.linalg.norm(b - a)
    step = INSET
    while np.linalg.norm(a + step * along) > MAX_REACH and step < 0.2:
        step += 0.005
    return a + step * along, b - step * along - RELEASE_SHORT * (b - a)


def covered_area(points: np.ndarray) -> float:
    """Table area under the shirt particles (m2), on a 1 cm grid."""
    cells = np.round((points[:, :2] - points[:, :2].min(axis=0)) * 100).astype(int) + 2
    grid = np.zeros(cells.max(axis=0) + 3, np.uint8)
    grid[cells[:, 0], cells[:, 1]] = 1
    return float(cv2.dilate(grid, np.ones((3, 3), np.uint8)).sum()) * 1e-4


class FoldTest(Node):
    def __init__(self):
        super().__init__(
            "sim_fold_test", parameter_overrides=[Parameter("use_sim_time", value=True)]
        )
        self.runs = self.declare_parameter("runs", 1).value
        self.seed = self.declare_parameter("seed", 0).value
        self.x = self.declare_parameter("x", 0.52).value
        self.y = self.declare_parameter("y", 0.0).value
        self.yaw = self.declare_parameter("yaw", 1.5708).value
        # Random offset of each run (m, rad)
        self.shift = self.declare_parameter("shift", 0.02).value
        self.turn = self.declare_parameter("turn", 0.09).value

        self.image = self.info = self.points = None
        self.was_held = False
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.create_subscription(Image, CAMERA_TOPIC, self._on_image, 10)
        self.create_subscription(CameraInfo, CAMERA_INFO_TOPIC, self._on_info, 10)
        self.create_subscription(PointCloud2, "/sim/cloth/points", self._on_points, 10)
        self.create_subscription(Bool, "/sim/grasp_attached", self._on_held, 10)
        self.reset_pub = self.create_publisher(Pose2D, "/sim/cloth/reset", 10)
        self.manipulation = ManipulationTasks(self, task=Task.DEBUG)
        self.client = ActionClient(self, ManipulationAction, MANIPULATION_ACTION_SERVER)

    def _on_image(self, msg):
        self.image = msg

    def _on_info(self, msg):
        self.info = msg

    def _on_points(self, msg):
        cloud = point_cloud2.read_points_numpy(msg, ("x", "y", "z"))
        self.points = np.asarray(cloud, dtype=float)

    def _on_held(self, msg):
        self.was_held |= msg.data

    def wait(self, seconds: float):
        """Spin for some sim time."""
        end = self.now() + seconds
        while self.now() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def outline(self) -> np.ndarray:
        """The shirt outline on the table (m, base_link), from the camera."""
        self.image = None
        while self.image is None or self.info is None:
            rclpy.spin_once(self, timeout_sec=0.1)
        msg = self.image
        frame = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
        frame = frame[:, : msg.width * (msg.step // msg.width)]
        frame = frame.reshape(msg.height, msg.width, -1)[:, :, :3].astype(int)
        if msg.encoding.startswith("bgr"):
            frame = frame[:, :, ::-1]
        red = frame[:, :, 0] - frame[:, :, 1:].max(axis=2)
        mask = cv2.morphologyEx(
            np.uint8(red > 40), cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8)
        )
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        if not contours:
            raise RuntimeError("no shirt in the camera image")
        pixels = max(contours, key=cv2.contourArea)[:, 0].astype(float)
        if (pixels <= 1).any() or (pixels >= [msg.width - 2, msg.height - 2]).any():
            self.get_logger().warn("The shirt leaves the camera image")
        tf = self.tf_buffer.lookup_transform("base_link", CAMERA_FRAME, Time())
        t, q = tf.transform.translation, tf.transform.rotation
        k = np.array(self.info.k).reshape(3, 3)
        rays = np.column_stack([pixels, np.ones(len(pixels))]) @ np.linalg.inv(k).T
        rays = Rotation.from_quat([q.x, q.y, q.z, q.w]).apply(rays)
        reach = (TABLE_Z - t.z) / rays[:, 2]
        return np.array([t.x, t.y]) + rays[:, :2] * reach[:, None]

    def fold(self, a: np.ndarray, b: np.ndarray) -> bool:
        """Send one FOLD goal; True when it succeeds with the cloth in the gripper."""
        goal = ManipulationAction.Goal()
        goal.task_type = ManipulationTask.FOLD
        point = goal.pick_params.object_point
        point.header.frame_id = "base_link"
        point.point.x, point.point.y, point.point.z = float(a[0]), float(a[1]), TABLE_Z
        target = goal.place_params.forced_pose
        target.header.frame_id = "base_link"
        target.pose.position.x, target.pose.position.y = float(b[0]), float(b[1])
        target.pose.position.z = TABLE_Z
        target.pose.orientation.w = 1.0
        self.was_held = False
        future = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        result = future.result().get_result_async()
        rclpy.spin_until_future_complete(self, result)
        return bool(result.result().result.success) and self.was_held

    def run_once(self, rng) -> dict:
        """Lay the shirt out, fold it four times and score it."""
        pose = Pose2D(
            x=self.x + rng.uniform(-self.shift, self.shift),
            y=self.y + rng.uniform(-self.shift, self.shift),
            theta=self.yaw + rng.uniform(-self.turn, self.turn),
        )
        self.manipulation.open_gripper()
        self.manipulation.move_to_position("table_stare")
        self.reset_pub.publish(pose)
        self.wait(3.0)
        start = self.now()
        flat_area = covered_area(self.points)
        move = None
        done = retries = 0
        for index in range(4):
            for attempt in range(2):
                if index == 0:
                    a, b = self.points[0, :2], self.points[1, :2]
                elif index == 2:
                    a, b = tip_and_crease(self.outline(), move)
                else:
                    # The last fold moves the shirt away from the robot's edge of the table
                    a, b = sorted(longest_ends(self.outline()), key=np.linalg.norm)
                    if index == 1 or np.linalg.norm(inset(a, b)[1]) > MAX_REACH:
                        a, b = b, a
                a, b = inset(a, b)
                self.get_logger().info(
                    f"Fold {index + 1}: {np.round(a, 3)} -> {np.round(b, 3)}, "
                    f"nearest cloth at x = {self.points[:, 0].min():.2f}"
                )
                folded = self.fold(a, b)
                self.wait(2.0)
                if folded:
                    break
                retries += attempt == 0
            if not folded:
                break
            done += 1
            move = (b - a) / np.linalg.norm(b - a)
        share = covered_area(self.points) / flat_area
        size = cv2.minAreaRect(np.float32(self.points[:, :2]))[1]
        on_table = bool(self.points[:, 0].min() > TABLE_EDGE_X)
        return {
            "pose": [round(pose.x, 3), round(pose.y, 3), round(pose.theta, 3)],
            "folds": done,
            "retries": retries,
            "seconds": round(self.now() - start, 1),
            "area_share": round(share, 3),
            "size": [round(side, 2) for side in size],
            "on_table": on_table,
            "complete": bool(done == 4 and share < FOLDED_AREA and on_table),
        }

    def run(self):
        while not self.client.wait_for_server(timeout_sec=1.0) or self.points is None:
            rclpy.spin_once(self, timeout_sec=0.5)
        rng = np.random.default_rng(self.seed)
        results = []
        for index in range(self.runs):
            results.append(self.run_once(rng))
            self.get_logger().info(f"Run {index + 1}: {json.dumps(results[-1])}")
        complete = sum(r["complete"] for r in results)
        self.get_logger().info(f"{complete} of {self.runs} runs complete")


def main(args=None):
    rclpy.init(args=args)
    node = FoldTest()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
