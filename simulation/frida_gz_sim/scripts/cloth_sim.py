#!/usr/bin/env python3
"""A T-shirt on the dining table: Gazebo has no cloth, so its physics runs here.

The shirt is a grid of particles held together by distance constraints (position-based
dynamics). A gripper that closes on it carries the particles between the pads, and the
shirt is drawn in Gazebo as thin tiles without collisions, which the ZED sees.
"""

import subprocess

import cv2
import numpy as np
import rclpy
import tf2_ros
from frida_gz_sim.objects import GRASPABLE_OBJECTS, WORLD_NAME
from geometry_msgs.msg import Pose2D
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_factory_v_pb2 import EntityFactory_V
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool, Header

GRAVITY = 9.81
TABLE_Z = 0.75
# Shirt outline (m): x across, y from the hem (0) to the collar
OUTLINE = [
    (-0.25, 0.0),
    (0.25, 0.0),
    (0.25, 0.45),
    (0.33, 0.40),
    (0.42, 0.52),
    (0.25, 0.68),
    (0.09, 0.70),
    (0.0, 0.66),
    (-0.09, 0.70),
    (-0.25, 0.68),
    (-0.42, 0.52),
    (-0.33, 0.40),
    (-0.25, 0.45),
]
HEM_MIDDLE, COLLAR_MIDDLE = (0.0, 0.0), (0.0, 0.66)
# Fingertip corners in the finger link, as its sim collision box
TIP_CORNERS = np.array([[0.0, -0.0308, 0.1], [0.0, 0.0308, 0.1]])
# Cloth this close to the lowest part of the fingertips can be pinched (m)
PINCH_RADIUS = 0.025
# Cloth this far under the fingertips is still caught (m)
CATCH_DEPTH = 0.001


class Shirt:
    """Position-based cloth on a plane at z = 0; no ROS."""

    THICKNESS = 0.003
    TABLE_FRICTION, LAYER_FRICTION = 0.6, 0.4
    BEND_STIFFNESS = 0.02
    AIR_DRAG = 1.0
    ITERATIONS = 4
    MAX_SPEED = 2.0

    def __init__(self, spacing: float = 0.03, dt: float = 0.004, scale: float = 1.0):
        self.spacing, self.dt = spacing, dt
        self.rest, self.cells = self._grid(np.array(OUTLINE) * scale)
        self.landmarks = [
            int(np.linalg.norm(self.rest - np.array(p) * scale, axis=1).argmin())
            for p in (HEM_MIDDLE, COLLAR_MIDDLE)
        ]
        self._build_constraints()
        self.lay(0.0, 0.0, 0.0)

    def _grid(self, outline: np.ndarray):
        """Grid vertices inside the outline and the square cells they form."""
        half = np.floor(outline[:, 0].max() / self.spacing)
        xs = np.arange(-half, half + 1) * self.spacing
        ys = np.arange(0.0, outline[:, 1].max() + 1e-6, self.spacing)
        contour = np.float32(outline)
        index = -np.ones((len(ys), len(xs)), int)
        points = []
        for j, y in enumerate(ys):
            for i, x in enumerate(xs):
                if cv2.pointPolygonTest(contour, (float(x), float(y)), True) > -1e-3:
                    index[j, i] = len(points)
                    points.append((x, y))
        corners = np.stack(
            [index[:-1, :-1], index[:-1, 1:], index[1:, 1:], index[1:, :-1]], axis=-1
        ).reshape(-1, 4)
        cells = corners[(corners >= 0).all(axis=1)]
        used, cells = np.unique(cells, return_inverse=True)
        return np.array(points)[used], cells.reshape(-1, 4)

    def _build_constraints(self):
        """Stretch, shear and bend links, coloured so each group updates at once."""
        keys = np.round(self.rest / self.spacing).astype(int)
        at = {tuple(k): i for i, k in enumerate(keys)}
        stretch, bend = [], []
        for (i, j), a in at.items():
            for di, dj in ((1, 0), (0, 1), (1, 1), (1, -1)):
                if (i + di, j + dj) in at:
                    stretch.append((a, at[i + di, j + dj]))
            for di, dj in ((1, 0), (0, 1)):
                if (i + di, j + dj) in at and (i + 2 * di, j + 2 * dj) in at:
                    bend.append((a, at[i + 2 * di, j + 2 * dj]))
        self.groups = []
        for links, stiffness in ((stretch, 1.0), (bend, self.BEND_STIFFNESS)):
            groups: list[tuple[set, list]] = []
            for link in links:
                group = next((g for g in groups if g[0].isdisjoint(link)), None)
                if group is None:
                    group = (set(), [])
                    groups.append(group)
                group[0].update(link)
                group[1].append(link)
            for _, members in groups:
                a, b = np.array(members).T
                length = np.linalg.norm(self.rest[a] - self.rest[b], axis=1)
                self.groups.append((a, b, length, stiffness))
        pairs = np.sort(np.array(stretch), axis=1)
        self.linked = pairs[:, 0] * len(self.rest) + pairs[:, 1]

    def lay(self, x: float, y: float, yaw: float):
        """Lay the shirt flat with its centre at (x, y)."""
        c, s = np.cos(yaw), np.sin(yaw)
        centred = self.rest - [0.0, self.rest[:, 1].max() / 2]
        flat = centred @ np.array([[c, s], [-s, c]]) + [x, y]
        self.x = np.column_stack([flat, np.zeros(len(flat))])
        self.v = np.zeros_like(self.x)
        self.held = np.zeros(0, int)
        self.steps = 0

    def _find_layers(self):
        """Pairs of particles lying over each other, and which one is on top."""
        pairs = cKDTree(self.x[:, :2]).query_pairs(
            0.95 * self.spacing, output_type="ndarray"
        )
        linked = np.isin(pairs[:, 0] * len(self.rest) + pairs[:, 1], self.linked)
        self.pairs = pairs[~linked]
        a, b = self.pairs.T
        self.top = np.where(self.x[a, 2] >= self.x[b, 2], 1.0, -1.0)

    def step(self, target: np.ndarray | None = None):
        """Advance one time step, with the held particles at ``target``."""
        dt, before = self.dt, self.x.copy()
        free = np.ones(len(before))
        self.v[:, 2] -= GRAVITY * dt
        self.v *= 1.0 - self.AIR_DRAG * dt
        x = before + self.v * dt
        if len(self.held):
            x[self.held], free[self.held] = target, 0.0
        if self.steps % 4 == 0:
            self._find_layers()
        self.steps += 1
        for _ in range(self.ITERATIONS):
            for a, b, length, stiffness in self.groups:
                self._solve_links(x, free, a, b, length, stiffness)
            self._solve_layers(x, before, free)
            self._solve_table(x, before, free)
        v = (x - before) / dt
        speed = np.linalg.norm(v, axis=1, keepdims=True)
        self.v = v * np.minimum(1.0, self.MAX_SPEED / np.maximum(speed, 1e-9))
        self.x = x

    @staticmethod
    def _solve_links(x, free, a, b, length, stiffness):
        d = x[a] - x[b]
        now = np.linalg.norm(d, axis=1) + 1e-9
        share = free[a] + free[b]
        gain = stiffness * (now - length) / now / np.maximum(share, 1e-9)
        fix = (gain * (share > 0))[:, None] * d
        x[a] -= fix * free[a][:, None]
        x[b] += fix * free[b][:, None]

    def _solve_layers(self, x, before, free):
        """Keep stacked layers apart and rubbing against each other."""
        if not len(self.pairs):
            return
        a, b = self.pairs.T
        apart = np.linalg.norm(x[a, :2] - x[b, :2], axis=1)
        need = self.THICKNESS * np.clip(1.6 - 1.6 * apart / self.spacing, 0.0, 1.0)
        push = np.clip(need - self.top * (x[a, 2] - x[b, 2]), 0.0, 0.002)
        on = push > 0
        if not on.any():
            return
        a, b, push, top = a[on], b[on], push[on], self.top[on]
        share = np.maximum(free[a] + free[b], 1e-9)
        lift = 0.5 * push * top / share
        slip = ((x[a] - before[a]) - (x[b] - before[b]))[:, :2]
        size = np.linalg.norm(slip, axis=1) + 1e-12
        grip = 0.3 * np.minimum(1.0, self.LAYER_FRICTION * push / size) / share
        fix = np.column_stack([-grip[:, None] * slip, lift])
        np.add.at(x, a, fix * free[a][:, None])
        np.add.at(x, b, -fix * free[b][:, None])

    def _solve_table(self, x, before, free):
        on = (x[:, 2] < 0) & (free > 0)
        slip = (x - before)[on, :2]
        size = np.linalg.norm(slip, axis=1) + 1e-12
        limit = self.TABLE_FRICTION * (GRAVITY * self.dt**2 - x[on, 2])
        x[on, :2] -= np.minimum(1.0, limit / size)[:, None] * slip
        x[on, 2] = 0.0


class ClothSim(Node):
    def __init__(self):
        super().__init__(
            "cloth_sim", parameter_overrides=[Parameter("use_sim_time", value=True)]
        )
        x = self.declare_parameter("x", 0.52).value
        y = self.declare_parameter("y", 0.0).value
        yaw = self.declare_parameter("yaw", 1.5708).value  # collar towards the robot
        scale = self.declare_parameter("scale", 0.9).value
        # The base parks partly under the table: 18 cm closer than in the pick sim
        self.table_x = self.declare_parameter("table_x", 0.56).value
        self.close_delay = self.declare_parameter("close_delay", 0.9).value
        self.shirt = Shirt(scale=scale)
        self.shirt.lay(x, y, yaw)
        self.grip = None  # last (origin, rotation) of the pads while holding
        self.offsets = None  # held particles in the pads frame
        self.close_at = None
        self.time = None
        self.moving_until = 0.0

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.gz = GzNode()
        self._setup_world()

        self.create_subscription(Bool, "/sim/gripper_closed", self._on_gripper, 10)
        self.create_subscription(Pose2D, "/sim/cloth/reset", self._on_reset, 10)
        # The gripper bridge stops squeezing and reports a grasp while this is true
        self.attached_pub = self.create_publisher(Bool, "/sim/grasp_attached", 10)
        # Ground truth in base_link: the hem and collar middles, then every particle
        self.points_pub = self.create_publisher(PointCloud2, "/sim/cloth/points", 10)
        self.create_timer(0.02, self._tick)
        self.create_timer(0.05, self._draw)
        self.create_timer(0.5, self._publish_points)
        self.get_logger().info(f"Cloth sim ready ({len(self.shirt.rest)} particles)")

    def _service(self, name: str, kind: str, request: str):
        """Call a gz world service through the CLI."""
        subprocess.run(
            ["gz", "service", "-s", f"/world/{WORLD_NAME}/{name}", "--reqtype"]
            + [f"gz.msgs.{kind}", "--reptype", "gz.msgs.Boolean"]
            + ["--timeout", "5000", "--req", request],
            capture_output=True,
            check=False,
        )

    def _setup_world(self):
        """Clear and place the table, hold real time (the cloth's limit) and add the tiles."""
        for name in GRASPABLE_OBJECTS:
            self._service("remove", "Entity", f'name: "{name}", type: MODEL')
        self._service(
            "set_pose", "Pose", f'name: "dining_table", position: {{x: {self.table_x}}}'
        )
        self._service(
            "set_physics", "Physics", "max_step_size: 0.001, real_time_factor: 1.0"
        )
        side = 1.12 * self.shirt.spacing
        request = EntityFactory_V()
        for i in range(len(self.shirt.cells)):
            tile = request.data.add()
            tile.name = f"cloth_{i}"
            tile.sdf = (
                f'<sdf version="1.9"><model name="cloth_{i}"><static>true</static>'
                '<link name="link"><visual name="visual"><geometry><box>'
                f"<size>{side} {side} 0.002</size></box></geometry><material>"
                "<ambient>0.55 0.03 0.08 1</ambient><diffuse>0.65 0.04 0.10 1</diffuse>"
                "</material></visual></link></model></sdf>"
            )
        self.gz.request(
            f"/world/{WORLD_NAME}/create_multiple",
            request,
            EntityFactory_V,
            Boolean,
            10000,
        )

    def _on_reset(self, msg: Pose2D):
        self.offsets = self.grip = None
        self.shirt.lay(msg.x, msg.y, msg.theta)
        self.attached_pub.publish(Bool(data=False))

    def _on_gripper(self, msg: Bool):
        if msg.data:
            if self.offsets is None and self.close_at is None:
                self.close_at = self._now() + self.close_delay
            return
        self.close_at = None
        if self.offsets is not None:
            self.offsets = self.grip = None
            self.shirt.held = np.zeros(0, int)
            self.attached_pub.publish(Bool(data=False))
            self.get_logger().info("Cloth released")
        self.moving_until = self._now() + 3.0

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _pads(self):
        """Lowest point of the fingertips over the table and the gripper rotation, or None."""
        corners, rotation = [], None
        for finger in ("right_finger", "left_finger"):
            try:
                tf = self.tf_buffer.lookup_transform("base_link", finger, Time())
            except tf2_ros.TransformException:
                return None
            t, q = tf.transform.translation, tf.transform.rotation
            rotation = Rotation.from_quat([q.x, q.y, q.z, q.w])
            corners.append([t.x, t.y, t.z] + rotation.apply(TIP_CORNERS))
        # Level pads touch along their whole edge, leaned ones only at the lower corner
        edge = np.mean(corners, axis=0) - [0.0, 0.0, TABLE_Z]
        low = edge[edge[:, 2] <= edge[:, 2].min() + 0.002]
        return low.mean(axis=0), rotation

    def _try_grip(self, pads):
        """Hold every layer between the closed pads that the fingertips reach."""
        self.close_at = None
        tip, rotation = pads
        beside = np.linalg.norm(self.shirt.x[:, :2] - tip[:2], axis=1)
        reached = self.shirt.x[:, 2] + Shirt.THICKNESS / 2 >= tip[2] - CATCH_DEPTH
        near = beside < max(PINCH_RADIUS, min(beside.min() + 0.004, 0.03))
        held = np.flatnonzero(near & reached)
        self.get_logger().info(
            f"Gripper closed with the fingertips {tip[2] * 1000:.1f} mm over the table: "
            f"{len(held)} of {np.count_nonzero(near)} particles held"
        )
        if not len(held):
            return
        self.shirt.held = held
        self.offsets = rotation.inv().apply(self.shirt.x[held] - tip)
        self.grip = pads
        self.attached_pub.publish(Bool(data=True))

    def _tick(self):
        now = self._now()
        if self.time is None or now < self.time:
            self.time = now
            return
        pads = self._pads() if self.offsets is not None or self.close_at else None
        if self.close_at is not None and now >= self.close_at and pads is not None:
            self._try_grip(pads)
        count = int((now - self.time) / self.shirt.dt)
        self.time += count * self.shirt.dt
        if self.offsets is None and now > self.moving_until:
            return
        targets = [None] * count
        if self.offsets is not None and pads is not None and count:
            start = self.shirt.x[self.shirt.held]
            goal = pads[0] + pads[1].apply(self.offsets)
            goal[:, 2] = np.maximum(goal[:, 2], 0.0)
            targets = [start + (goal - start) * (k + 1) / count for k in range(count)]
        elif self.offsets is not None:
            targets = [self.shirt.x[self.shirt.held]] * count
        for target in targets:
            self.shirt.step(target)

    def _draw(self):
        """Move each tile onto its cell of the shirt."""
        corners = self.shirt.x[self.shirt.cells]
        centre = corners.mean(axis=1)
        along = corners[:, 1] + corners[:, 2] - corners[:, 0] - corners[:, 3]
        across = corners[:, 2] + corners[:, 3] - corners[:, 0] - corners[:, 1]
        normal = np.cross(along, across)
        normal /= np.linalg.norm(normal, axis=1, keepdims=True) + 1e-9
        along /= np.linalg.norm(along, axis=1, keepdims=True) + 1e-9
        frames = np.stack([along, np.cross(normal, along), normal], axis=-1)
        frames[np.abs(np.linalg.det(frames)) < 0.5] = np.eye(3)
        quats = Rotation.from_matrix(frames).as_quat()
        msg = Pose_V()
        for i, (p, q) in enumerate(zip(centre, quats)):
            pose = msg.pose.add()
            pose.name = f"cloth_{i}"
            pose.position.x, pose.position.y = float(p[0]), float(p[1])
            pose.position.z = float(p[2]) + TABLE_Z + Shirt.THICKNESS / 2
            pose.orientation.x, pose.orientation.y = float(q[0]), float(q[1])
            pose.orientation.z, pose.orientation.w = float(q[2]), float(q[3])
        self.gz.request(
            f"/world/{WORLD_NAME}/set_pose_vector", msg, Pose_V, Boolean, 200
        )

    def _publish_points(self):
        order = np.concatenate([self.shirt.landmarks, np.arange(len(self.shirt.x))])
        header = Header(frame_id="base_link", stamp=self.get_clock().now().to_msg())
        self.points_pub.publish(
            point_cloud2.create_cloud_xyz32(
                header, self.shirt.x[order] + [0.0, 0.0, TABLE_Z]
            )
        )


def main(args=None):
    rclpy.init(args=args)
    node = ClothSim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
