#!/usr/bin/env python3
"""Fold a T-shirt that lies flat on the table with four two-point folds.

Hem to collar, side to side, sleeve in, in half. The points come from the shirt outline that
shirt_outline_node.py finds; each fold is one FOLD goal to the manipulation stack. On the robot
it waits for Enter before each fold, and points_only:=true only looks. sim:=true lays out the
shirt of cloth_sim.py at random and scores the result.
"""

import json

import cv2
import numpy as np
import rclpy
import tf2_ros
from cv_bridge import CvBridge
from frida_constants.manipulation_constants import MANIPULATION_ACTION_SERVER
from frida_constants.vision_constants import (
    CAMERA_FRAME,
    CAMERA_INFO_TOPIC,
    CAMERA_TOPIC,
    DEPTH_IMAGE_TOPIC,
    SHIRT_OUTLINE_SERVICE,
)
from frida_interfaces.action import ManipulationAction
from frida_interfaces.msg import ManipulationTask
from frida_interfaces.srv import ObjectPoints
from geometry_msgs.msg import Pose2D
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool
from task_manager.subtask_managers.manipulation_tasks import ManipulationTasks
from task_manager.utils.status import Status
from task_manager.utils.task import Task

TABLE_EDGE_X = 0.16  # the edge next to the robot in sim, as cloth_sim.py places the table
# Grasps land this far inside the outline (m)
INSET = 0.015
# The arm cannot grasp or release cloth farther than this from its base (m)
MAX_REACH = 0.83
# Letting go this fraction of the fold early keeps the cloth from sliding past the target
RELEASE_SHORT = 0.1
# A folded shirt covers at most this share of the flat one (the hand-folded one: 0.23)
FOLDED_AREA = 0.4


def hem_and_collar(outline: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Ends of the symmetry axis of a flat shirt; the collar is at the end with the sleeves."""
    cell, margin = 0.01, 30
    origin = outline.min(axis=0) - margin * cell
    size = np.ceil(np.ptp(outline, axis=0) / cell).astype(int) + 2 * margin
    grid = np.zeros(size[::-1], np.uint8)
    cv2.fillPoly(grid, [np.int32(np.round((outline - origin) / cell))], 1)
    cells = np.argwhere(grid)[:, ::-1].astype(float)
    best = (0.0,)
    for angle in np.radians(np.arange(0, 180, 2)):
        across = np.array([-np.sin(angle), np.cos(angle)])
        for shift in range(-6, 7):
            rel = cells - cells.mean(axis=0) - shift * across
            offset = rel @ across
            mirrored = np.round(cells - 2 * offset[:, None] * across)
            x, y = np.clip(mirrored, 0, size - 1).astype(int).T
            along = rel @ [across[1], -across[0]]
            middle = (along.min() + along.max()) / 2
            low, high = (
                np.percentile(np.abs(offset[side]), 98)
                for side in (along < middle, along >= middle)
            )
            # The body alone is symmetric both ways; only the right axis has one end wider
            score = grid[y, x].mean() * min(max(low, high) / min(low, high), 1.2)
            if score > best[0]:
                best = (score, along, offset, high > low)
    _, along, offset, collar_last = best
    axis = np.flatnonzero(np.abs(offset) < 1.0)
    ends = [origin + cells[axis[pick(along[axis])]] * cell for pick in (np.argmin, np.argmax)]
    return (ends[0], ends[1]) if collar_last else (ends[1], ends[0])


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
        super().__init__("test_fold_shirt")
        self.points_only = self.declare_parameter("points_only", False).value
        self.sim = self.declare_parameter("sim", False).value
        if self.sim:
            self.set_parameters([Parameter("use_sim_time", value=True)])
        # The rest is for the sim only
        self.runs = self.declare_parameter("runs", 1).value
        self.seed = self.declare_parameter("seed", 0).value
        self.x = self.declare_parameter("x", 0.52).value
        self.y = self.declare_parameter("y", 0.0).value
        self.yaw = self.declare_parameter("yaw", 1.5708).value
        # Random offset of each run (m, rad)
        self.shift = self.declare_parameter("shift", 0.02).value
        self.turn = self.declare_parameter("turn", 0.09).value

        self.image = self.depth = self.info = self.points = None
        self.was_held = False
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        qos = qos_profile_sensor_data
        self.create_subscription(Image, CAMERA_TOPIC, self._on_image, qos)
        self.create_subscription(Image, DEPTH_IMAGE_TOPIC, self._on_depth, qos)
        self.create_subscription(CameraInfo, CAMERA_INFO_TOPIC, self._on_info, qos)
        self.create_subscription(PointCloud2, "/sim/cloth/points", self._on_points, 10)
        self.create_subscription(Bool, "/sim/grasp_attached", self._on_held, 10)
        self.reset_pub = self.create_publisher(Pose2D, "/sim/cloth/reset", 10)
        self.manipulation = ManipulationTasks(self, task=Task.DEBUG)
        self.outline_client = self.create_client(ObjectPoints, SHIRT_OUTLINE_SERVICE)
        self.client = ActionClient(self, ManipulationAction, MANIPULATION_ACTION_SERVER)

    def _on_image(self, msg):
        self.image = msg

    def _on_depth(self, msg):
        self.depth = msg

    def _on_info(self, msg):
        self.info = msg

    def _on_points(self, msg):
        cloud = point_cloud2.read_points_numpy(msg, ("x", "y", "z"))
        self.points = np.asarray(cloud, dtype=float)

    def _on_held(self, msg):
        self.was_held |= msg.data

    def wait(self, seconds: float):
        """Spin for some seconds."""
        end = self.now() + seconds
        while self.now() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def look(self):
        """Find the shirt outline on the table (m, base_link) and the height of the table."""
        self.image = self.depth = None
        while self.image is None or self.depth is None or self.info is None:
            rclpy.spin_once(self, timeout_sec=0.1)
        future = self.outline_client.call_async(ObjectPoints.Request(subject="t-shirt"))
        rclpy.spin_until_future_complete(self, future)
        if not future.result().success:
            raise RuntimeError("no shirt in the camera image")
        pixels = np.array([(p.x, p.y) for p in future.result().points])
        # Saved before the checks, to see what went wrong when one fails
        self.frame = CvBridge().imgmsg_to_cv2(self.image, "bgr8").copy()
        cv2.polylines(self.frame, [np.int32(pixels)], True, (0, 255, 255), 2)
        cv2.imwrite("/tmp/shirt_outline.png", self.frame)
        width, height = self.image.width, self.image.height
        cut = (pixels <= 1) | (pixels >= [width - 2, height - 2])
        # A sleeve tip on the border does not move the fold points
        if cut.any(axis=1).mean() > 0.05:
            raise RuntimeError("the shirt leaves the camera image")
        tf = self.tf_buffer.lookup_transform("base_link", CAMERA_FRAME, Time())
        t, q = tf.transform.translation, tf.transform.rotation
        self.camera = np.array([t.x, t.y, t.z])
        self.rotation = Rotation.from_quat([q.x, q.y, q.z, q.w])
        self.k = np.array(self.info.k).reshape(3, 3)
        rays = np.column_stack([pixels, np.ones(len(pixels))]) @ np.linalg.inv(self.k).T
        rays = self.rotation.apply(rays)
        depth = np.frombuffer(self.depth.data, np.float32).reshape(self.depth.height, -1)
        u, v = pixels.astype(int).T
        self.table_z = t.z + float(np.nanmedian(depth[v, u] * rays[:, 2]))
        reach = (self.table_z - t.z) / rays[:, 2]
        return self.camera[:2] + rays[:, :2] * reach[:, None]

    def draw(self, index: int, a: np.ndarray, b: np.ndarray):
        """Save the camera image with the outline and the two points of the fold."""
        ends = np.array([[*a, self.table_z], [*b, self.table_z]])
        ends = self.rotation.inv().apply(ends - self.camera) @ self.k.T
        start, end = np.int32(np.round(ends[:, :2] / ends[:, 2:])).tolist()
        cv2.arrowedLine(self.frame, start, end, (255, 80, 0), 3, cv2.LINE_AA)
        cv2.circle(self.frame, start, 7, (0, 200, 0), -1)
        cv2.circle(self.frame, end, 7, (0, 0, 230), -1)
        path = f"/tmp/fold_{index + 1}.png"
        cv2.imwrite(path, self.frame)
        self.get_logger().info(f"Points saved in {path} (green: grasp, red: release)")

    def find_points(self, index: int, move) -> tuple[np.ndarray, np.ndarray]:
        """The grasp and release points of a fold, after the previous one moved along ``move``."""
        outline = self.look()
        if index == 0:
            a, b = hem_and_collar(outline)
        elif index == 2:
            a, b = tip_and_crease(outline, move)
        else:
            # The last fold moves the shirt away from the robot's edge of the table
            a, b = sorted(longest_ends(outline), key=np.linalg.norm)
            if index == 1 or np.linalg.norm(inset(a, b)[1]) > MAX_REACH:
                a, b = b, a
        a, b = inset(a, b)
        # A release just out of reach is pulled in; the fold ends a little short
        if MAX_REACH < np.linalg.norm(b) < MAX_REACH + 0.05:
            b = b * MAX_REACH / np.linalg.norm(b)
        self.get_logger().info(
            f"Fold {index + 1}: {np.round(a, 3)} -> {np.round(b, 3)}, table at {self.table_z:.3f} m"
        )
        self.draw(index, a, b)
        if max(np.linalg.norm(a), np.linalg.norm(b)) > MAX_REACH + 0.01:
            raise RuntimeError("the arm cannot reach this fold, park closer")
        return a, b

    def fold(self, a: np.ndarray, b: np.ndarray) -> bool:
        """Send one FOLD goal; True when it succeeds (in sim, with the cloth in the gripper)."""
        goal = ManipulationAction.Goal()
        goal.task_type = ManipulationTask.FOLD
        point = goal.pick_params.object_point
        point.header.frame_id = "base_link"
        point.point.x, point.point.y, point.point.z = float(a[0]), float(a[1]), self.table_z
        target = goal.place_params.forced_pose
        target.header.frame_id = "base_link"
        target.pose.position.x, target.pose.position.y = float(b[0]), float(b[1])
        target.pose.position.z = self.table_z
        target.pose.orientation.w = 1.0
        self.was_held = False
        future = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        result = future.result().get_result_async()
        rclpy.spin_until_future_complete(self, result)
        return bool(result.result().result.success) and (self.was_held or not self.sim)

    def fold_shirt(self) -> tuple[int, int]:
        """Look and fold four times. Returns the folds done and the retries."""
        move = None
        retries = 0
        for index in range(4):
            for attempt in range(2):
                self.wait(1.0)
                try:
                    a, b = self.find_points(index, move)
                except RuntimeError as error:
                    self.get_logger().error(f"Fold {index + 1}: {error}")
                    return index, retries
                if self.points_only:
                    return index, retries
                if not self.sim:
                    input(f"Enter to do fold {index + 1}, Ctrl+C to stop: ")
                folded = self.fold(a, b)
                if folded:
                    break
                self.get_logger().warn(f"Fold {index + 1} failed")
                retries += attempt == 0
            if not folded:
                return index, retries
            move = (b - a) / np.linalg.norm(b - a)
        return 4, retries

    def run_sim(self, rng) -> dict:
        """Lay the simulated shirt out, fold it and score it."""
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
        done, retries = self.fold_shirt()
        self.wait(2.0)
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
        while not (self.client.wait_for_server(1.0) and self.outline_client.wait_for_service(1.0)):
            self.get_logger().info("Waiting for manipulation and shirt_outline_node.py")
        if not self.sim:
            if self.manipulation.move_to_position("table_stare") != Status.EXECUTION_SUCCESS:
                self.get_logger().error("Could not move to table_stare")
                return
            done, _ = self.fold_shirt()
            if not self.points_only:
                self.get_logger().info(f"{done} of 4 folds done")
            return
        while self.points is None:
            rclpy.spin_once(self, timeout_sec=0.5)
        rng = np.random.default_rng(self.seed)
        results = []
        for index in range(self.runs):
            results.append(self.run_sim(rng))
            self.get_logger().info(f"Run {index + 1}: {json.dumps(results[-1])}")
        complete = sum(r["complete"] for r in results)
        self.get_logger().info(f"{complete} of {self.runs} runs complete")


def main(args=None):
    rclpy.init(args=args)
    node = FoldTest()
    try:
        node.run()
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
