#!/usr/bin/env python3
"""Personal space for Nav2: turns the people seen by vision into a costmap layer.

PEOPLE_TOPIC -> remembered people in the map -> SOCIAL_GRID_TOPIC, read by a StaticLayer of the
global costmap (nav2_omni_social.yaml), plus a speed limit near them.
"""

import math
from collections import deque

import numpy as np
import rclpy
import tf2_ros
from frida_constants.navigation_constants import (
    FOLLOW_STATUS_IDLE,
    FOLLOW_STATUS_TOPIC,
    MAP_TOPIC,
    NAV_PEOPLE_TOPIC,
    SOCIAL_GRID_TOPIC,
    SPEED_LIMIT_TOPIC,
)
from frida_constants.vision_constants import CAMERA_FRAME, PEOPLE_TOPIC
from frida_interfaces.msg import PeopleState, PersonState
from map_msgs.msg import OccupancyGridUpdate
from nav2_msgs.msg import SpeedLimit
from nav_main import social_space as social
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def rotation(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


class TfReader:
    """Reads the queued TF only when a pose is asked for.

    A TransformListener wakes Python for every message, which costs more than the layer itself.
    """

    def __init__(self):
        self.buffer = tf2_ros.Buffer()
        # Never spun; without the launch arguments, which would give it the name of the main node
        self.node = rclpy.create_node("social_costmap_tf", use_global_arguments=False)
        static = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.subs = [
            (self.node.create_subscription(TFMessage, topic, lambda _: None, qos), add)
            for topic, qos, add in (
                ("/tf_static", static, self.buffer.set_transform_static),
                ("/tf", 200, self.buffer.set_transform))]

    def lookup(self, target, source, when):
        for sub, add in self.subs:
            with sub.handle:
                while (taken := sub.handle.take_message(sub.msg_type, sub.raw)) is not None:
                    for transform in taken[0].transforms:
                        add(transform, "social_costmap")
        return self.buffer.lookup_transform(target, source, when).transform


class SocialCostmap(Node):
    def __init__(self):
        super().__init__("social_costmap")
        self.camera_frame = self.declare_parameter("camera_frame", CAMERA_FRAME).value
        # Where the camera should see a person: a bit less than the ZED covers
        self.half_fov = math.radians(self.declare_parameter("half_fov_deg", 40.0).value)
        self.view_range = self.declare_parameter("view_range", 4.0).value
        self.memory = social.PeopleMemory()
        self.info = None
        self.drawn = []  # people of the last grid
        # Nav2 only redraws the last patch it got, so each one also covers the previous ones
        self.boxes = deque(maxlen=3)
        self.limit = None
        self.following = False
        self.tf = TfReader()
        self.grid_pub = self.create_publisher(OccupancyGrid, SOCIAL_GRID_TOPIC, LATCHED)
        self.patch_pub = self.create_publisher(
            OccupancyGridUpdate, SOCIAL_GRID_TOPIC + "_updates", 10)
        self.people_pub = self.create_publisher(PeopleState, NAV_PEOPLE_TOPIC, 10)
        self.speed_pub = self.create_publisher(SpeedLimit, SPEED_LIMIT_TOPIC, 10)
        self.create_subscription(OccupancyGrid, MAP_TOPIC, self._map_cb, LATCHED)
        self.create_subscription(PeopleState, PEOPLE_TOPIC, self._people_cb, 10)
        self.create_subscription(String, FOLLOW_STATUS_TOPIC, self._follow_cb, LATCHED)
        self.create_timer(0.5, self._tick)
        self.create_timer(0.2, self._limit_speed)

    def _now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def _pose(self, frame, stamp=None):
        """(rotation, translation) of a frame in the map, or None."""
        for when in ([Time.from_msg(stamp)] if stamp else []) + [Time()]:
            try:
                t = self.tf.lookup("map", frame, when)
                p = t.translation
                return rotation(t.rotation), np.array([p.x, p.y, p.z])
            except tf2_ros.TransformException:
                continue
        return None

    def _map_cb(self, msg):
        """A grid of another size would make Nav2 resize its whole costmap, so copy the map's."""
        self.info = msg.info
        self.boxes.clear()
        self.drawn = []
        grid = OccupancyGrid(info=msg.info)
        grid.header.frame_id = "map"
        grid.header.stamp = self.get_clock().now().to_msg()
        grid.data = [-1] * (msg.info.width * msg.info.height)
        self.grid_pub.publish(grid)

    def _follow_cb(self, msg):
        self.following = msg.data != FOLLOW_STATUS_IDLE

    def _people_cb(self, msg):
        if not msg.people and not self.memory.people:
            return
        frame = msg.header.frame_id or "map"
        pose = self._pose(frame, msg.header.stamp)
        if pose is None:
            self.get_logger().warn(f"No TF map <- {frame}", throttle_duration_sec=5.0)
            return
        R, t = pose
        seen = []
        for p in msg.people:
            x, y, _ = R @ (p.position.x, p.position.y, p.position.z) + t
            fx, fy, _ = R @ (p.facing.x, p.facing.y, p.facing.z)
            yaw = math.atan2(fy, fx) if math.hypot(fx, fy) > 0.1 else None
            seen.append(social.Person(p.id, float(x), float(y), yaw, p.seated))
        known = len(self.memory.people)
        self.memory.update(seen, self._now(), self._view(msg.header.stamp, seen))
        if len(self.memory.people) != known:
            self._tick()  # someone new may be in the way of the robot

    def _view(self, stamp, seen):
        """Tells whether the camera sees a place that nobody covers."""
        camera = self._pose(self.camera_frame, stamp)
        if camera is None:
            return lambda x, y: False
        R, t = camera
        ahead = 2 if "optical" in self.camera_frame else 0  # optical frames look along z
        heading = math.atan2(R[1, ahead], R[0, ahead])

        def polar(x, y):
            angle = math.atan2(y - t[1], x - t[0])
            return math.hypot(x - t[0], y - t[1]), social.wrap(angle - heading)

        shadows = [polar(p.x, p.y) for p in seen]

        def in_view(x, y):
            d, a = polar(x, y)
            covered = any(d > ds + 0.2 and abs(a - s) < 0.3 / max(ds, 0.3) for ds, s in shadows)
            return 0.8 < d < self.view_range and abs(a) < self.half_fov and not covered
        return in_view

    def _tick(self):
        self.memory.expire(self._now())
        people = [] if self.following else self.memory.people
        self._publish_people(people)
        if self.info is not None and self._moved(people):
            self._draw(people)

    def _moved(self, people):
        if len(people) != len(self.drawn):
            return True
        return any(
            math.dist(p[1:3], q[1:3]) > 0.1
            or (p.yaw is None) != (q.yaw is None)
            or (p.yaw is not None and abs(social.wrap(p.yaw - q.yaw)) > 0.3)
            for p, q in zip(people, self.drawn))

    def _draw(self, people):
        self.drawn = list(people)
        info, res = self.info, self.info.resolution
        ox, oy = info.origin.position.x, info.origin.position.y
        # A group ellipse never reaches farther than this from its members
        pad = social.PERSONAL + social.GROUP_MARGIN
        if people:
            xs, ys = [p.x for p in people], [p.y for p in people]
            self.boxes.append((min(xs) - pad, min(ys) - pad, max(xs) + pad, max(ys) + pad))
        elif self.boxes:
            self.boxes.append(self.boxes[-1])
        else:
            return
        b = np.array(self.boxes)
        x0 = max(0, int((b[:, 0].min() - ox) / res))
        y0 = max(0, int((b[:, 1].min() - oy) / res))
        x1 = min(info.width, int((b[:, 2].max() - ox) / res) + 1)
        y1 = min(info.height, int((b[:, 3].max() - oy) / res) + 1)
        if x1 <= x0 or y1 <= y0:
            return
        gx = ox + (np.arange(x0, x1) + 0.5) * res
        gy = oy + (np.arange(y0, y1) + 0.5) * res
        cost = social.social_cost(people, social.find_groups(people), gx[None, :], gy[:, None])
        # -1 leaves the other layers alone; a 0 would turn unknown cells into free ones
        cells = np.where(cost > 0, np.clip(np.rint(cost / 2.54), 1, 98), -1).astype(np.int8)
        patch = OccupancyGridUpdate(x=x0, y=y0, width=x1 - x0, height=y1 - y0)
        patch.header.frame_id = "map"
        patch.header.stamp = self.get_clock().now().to_msg()
        patch.data = cells.ravel().tolist()
        self.patch_pub.publish(patch)

    def _publish_people(self, people):
        out = PeopleState()
        out.header.frame_id = "map"
        out.header.stamp = self.get_clock().now().to_msg()
        for p in people:
            person = PersonState(id=p.id, seated=p.seated)
            person.position.x, person.position.y = p.x, p.y
            if p.yaw is not None:
                person.facing.x, person.facing.y = math.cos(p.yaw), math.sin(p.yaw)
            out.people.append(person)
        self.people_pub.publish(out)

    def _limit_speed(self):
        people = [] if self.following else self.memory.people
        base = self._pose("base_link") if people else None
        limit = None
        if base is not None:
            limit = social.speed_near(people, social.find_groups(people), *base[1][:2])
        if limit != self.limit:
            self.limit = limit
            self._send_limit(limit)

    def _send_limit(self, limit):
        # 0 = no limit
        self.speed_pub.publish(SpeedLimit(percentage=False, speed_limit=limit or 0.0))


def main():
    rclpy.init()
    node = SocialCostmap()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node._send_limit(None)
            rclpy.shutdown()


if __name__ == "__main__":
    main()
