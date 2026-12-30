#!/usr/bin/env python3
"""Lay the T-shirt of cloth_sim.py on the table at random, fold it and score the result.

The fold is one FOLD goal to the real manipulation stack, which finds the points with the
real vision. The simulator's true shirt is used only for the score.
"""

import json

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Pose2D
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from task_manager.subtask_managers.manipulation_tasks import ManipulationTasks
from task_manager.utils.status import Status
from task_manager.utils.task import Task

TABLE_EDGE_X = 0.16  # the edge next to the robot, as cloth_sim.py places the table
# A folded shirt covers at most this share of the flat one (the hand-folded one: 0.23)
FOLDED_AREA = 0.4


def covered_area(points: np.ndarray) -> float:
    """Table area under the shirt particles (m2), on a 1 cm grid."""
    cells = np.round((points[:, :2] - points[:, :2].min(axis=0)) * 100).astype(int) + 2
    grid = np.zeros(cells.max(axis=0) + 3, np.uint8)
    grid[cells[:, 0], cells[:, 1]] = 1
    return float(cv2.dilate(grid, np.ones((3, 3), np.uint8)).sum()) * 1e-4


class SimFoldTest(Node):
    def __init__(self):
        super().__init__("sim_fold_test")
        self.set_parameters([Parameter("use_sim_time", value=True)])
        self.runs = self.declare_parameter("runs", 1).value
        self.seed = self.declare_parameter("seed", 0).value
        self.x = self.declare_parameter("x", 0.52).value
        self.y = self.declare_parameter("y", 0.0).value
        self.yaw = self.declare_parameter("yaw", 1.5708).value
        # Random offset of each run (m, rad)
        self.shift = self.declare_parameter("shift", 0.02).value
        self.turn = self.declare_parameter("turn", 0.09).value

        self.points = None
        self.create_subscription(PointCloud2, "/sim/cloth/points", self._on_points, 10)
        self.reset_pub = self.create_publisher(Pose2D, "/sim/cloth/reset", 10)
        self.manipulation = ManipulationTasks(self, task=Task.DEBUG)

    def _on_points(self, msg):
        cloud = point_cloud2.read_points_numpy(msg, ("x", "y", "z"))
        self.points = np.asarray(cloud, dtype=float)

    def wait(self, seconds: float):
        """Spin for some seconds."""
        end = self.now() + seconds
        while self.now() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def run_once(self, rng) -> dict:
        """Lay the shirt out, fold it and score it."""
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
        done = self.manipulation.fold_shirt() == Status.EXECUTION_SUCCESS
        self.wait(2.0)
        share = covered_area(self.points) / flat_area
        size = cv2.minAreaRect(np.float32(self.points[:, :2]))[1]
        on_table = bool(self.points[:, 0].min() > TABLE_EDGE_X)
        return {
            "pose": [round(pose.x, 3), round(pose.y, 3), round(pose.theta, 3)],
            "seconds": round(self.now() - start, 1),
            "area_share": round(share, 3),
            "size": [round(side, 2) for side in size],
            "on_table": on_table,
            "complete": bool(done and share < FOLDED_AREA and on_table),
        }

    def run(self):
        while self.points is None:
            self.get_logger().info("Waiting for cloth_sim.py")
            rclpy.spin_once(self, timeout_sec=1.0)
        rng = np.random.default_rng(self.seed)
        complete = 0
        for index in range(self.runs):
            result = self.run_once(rng)
            complete += result["complete"]
            self.get_logger().info(f"Run {index + 1}: {json.dumps(result)}")
        self.get_logger().info(f"{complete} of {self.runs} runs complete")


def main(args=None):
    rclpy.init(args=args)
    node = SimFoldTest()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
