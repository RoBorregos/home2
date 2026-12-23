#!/usr/bin/env python3
"""STM32 link faults while navigating, on a running `--nav --stm32` sim.

Each run sends the next goal of the route, injects one fault once the base is under
way, and grades the result against the ground truth of Gazebo:
  goal     true distance / heading error to the requested pose
  drift    how far the base got from the fault until the odometry release
  blind    how far the base moved between the replug and the odometry release, while
           odrive_dashboard was still holding the published pose
  loc      worst localization error (map -> base_link vs truth) from 3 s after the
           release until the goal

  ros2 run frida_gz_sim sim_reconnect_test.py area:reset:5 pose:reset:5 pose:long:3
"""

import json
import math
import sys
import threading
import time

import rclpy
import tf2_ros
import yaml
from action_msgs.msg import GoalStatus, GoalStatusArray
from ament_index_python.packages import get_package_share_directory
from frida_constants.navigation_constants import (
    AREAS_SERVICE,
    MOVE_LOCATION_SERVICE,
    RESUME_NAV_SERVICE,
)
from frida_gz_sim.ground_truth import clearance, map_obstacle_points
from frida_gz_sim.nav import MAP_NAME, NAV_ROUTE
from frida_interfaces.srv import MapAreas, MoveLocation
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Empty, String
from std_srvs.srv import Empty as EmptySrv

# Same tolerances as sim_nav_task_manager.py
POSITION_TOLERANCE = 0.45
HEADING_TOLERANCE = 25.0
GOAL_TIMEOUT = 240.0

# name -> (faults to publish, seconds the link is out)
FAULTS = {
    "none": ([], 0.0),
    # Short enough for Nav2 to keep the goal alive and command right after the replug
    "short": (["unplug 1"], 1.0),
    "reset": (["unplug 5"], 5.0),
    "mid": (["unplug 12"], 12.0),
    "long": (["unplug 30"], 30.0),
    "keep": (["unplug 1 keep"], 1.0),
    # Someone moves the base sideways, or turns it 30 deg, while the board is off
    "push": (["unplug 6", "push 0.0 {side} 0.0 2.0"], 6.0),
    "far": (["unplug 6", "push 0.0 {side} 0.0 2.0"], 6.0),
    "turn": (["unplug 6", "push 0.0 0.0 0.26 2.0"], 6.0),
    "mute": (["mute"], 0.0),
    "txstall": (["txstall"], 0.0),
    "cut": (["cut"], 0.0),
}


def planar(position, q):
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
    return position.x, position.y, yaw


PUSH_M = {"push": 0.4, "far": 1.0}


def push_side(walls, pose, dist):
    """Sideways speed that pushes the base `dist` m clear of the walls, or None.
    Gazebo has no collisions here, so a push could leave it inside one."""
    for d in (dist, -dist):
        dx, dy = -math.sin(pose[2]) * d, math.cos(pose[2]) * d
        if clearance(walls, (pose[0] + dx, pose[1] + dy, pose[2]))[0] > 0.35:
            return d / 2.0  # over the 2 s the push lasts
    return None


def error(a, b):
    """(metres, degrees) between two planar poses."""
    return (
        math.hypot(a[0] - b[0], a[1] - b[1]),
        abs(math.degrees(math.remainder(a[2] - b[2], math.tau))),
    )


class ReconnectTest(Node):
    def __init__(self):
        super().__init__("sim_reconnect_test")
        self.truth = None
        self.truth_time = 0.0
        self.state = {}
        self.releases = 0
        self.goal_status = {}
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.fault_pub = self.create_publisher(String, "/sim/stm32/fault", 10)
        self.goal_pub = self.create_publisher(PoseStamped, "/goal_pose", 10)
        self.create_subscription(Odometry, "/sim/gt_odom", self._on_truth, 10)
        self.create_subscription(String, "/sim/stm32/state", self._on_state, 10)
        self.create_subscription(Empty, "/odrive/odom_reanchored", self._on_release, 10)
        self.create_subscription(
            GoalStatusArray,
            "/navigate_to_pose/_action/status",
            self._on_status,
            # Latched, so the last goal of an earlier run is known before sending ours
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.move = self.create_client(MoveLocation, MOVE_LOCATION_SERVICE)
        self.areas_client = self.create_client(MapAreas, AREAS_SERVICE)
        self.resume = self.create_client(EmptySrv, RESUME_NAV_SERVICE)

    def _on_truth(self, msg):
        self.truth = planar(msg.pose.pose.position, msg.pose.pose.orientation)
        self.truth_time = time.monotonic()

    def _on_state(self, msg):
        self.state = json.loads(msg.data)

    def _on_release(self, _msg):
        self.releases += 1

    def _on_status(self, msg):
        if msg.status_list:
            latest = max(
                msg.status_list,
                key=lambda s: (s.goal_info.stamp.sec, s.goal_info.stamp.nanosec),
            )
            self.goal_status = (bytes(latest.goal_info.goal_id.uuid), latest.status)

    def call(self, client, request, timeout=30.0):
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f"{client.srv_name} not available")
        future = client.call_async(request)
        end = time.monotonic() + timeout
        while not future.done() and time.monotonic() < end:
            time.sleep(0.05)
        if not future.done():
            raise RuntimeError(f"{client.srv_name} timed out")
        return future.result()

    def localized(self):
        try:
            t = self.tf_buffer.lookup_transform("map", "base_link", rclpy.time.Time())
        except tf2_ros.TransformException:
            return None
        return planar(t.transform.translation, t.transform.rotation)

    def load_areas(self):
        self.areas = json.loads(self.call(self.areas_client, MapAreas.Request()).areas)
        path = f"{get_package_share_directory('map_context')}/maps/{MAP_NAME}"
        with open(path + ".yaml") as f:
            meta = yaml.safe_load(f)
        self.walls = map_obstacle_points(
            path + ".pgm", meta["resolution"], meta["origin"]
        )

    def run_one(self, mode, fault, location, sublocation):
        c = self.areas[location][sublocation]
        target = (c[0], c[1], 2.0 * math.atan2(c[5], c[6]))
        start = self.truth
        began = time.monotonic()

        future = None
        if mode == "area":
            future = self.move.call_async(
                MoveLocation.Request(location=location, sublocation=sublocation)
            )
        else:
            # nav_central leaves Nav2 paused after an area goal
            self.call(self.resume, EmptySrv.Request())
            time.sleep(2.0)
            msg = PoseStamped()
            msg.header.frame_id = "map"
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.pose.position.x, msg.pose.position.y = target[:2]
            msg.pose.orientation.z = math.sin(target[2] / 2)
            msg.pose.orientation.w = math.cos(target[2] / 2)
            previous = self.goal_status
            self.goal_pub.publish(msg)

        faults, outage = FAULTS[fault]
        injected = replug = released = None
        releases = self.releases
        injected_at, drift = None, 0.0
        blind_from, blind, loc, still_since = None, 0.0, 0.0, time.monotonic()
        last = self.truth
        outcome = "timeout"
        while time.monotonic() - began < GOAL_TIMEOUT:
            time.sleep(0.05)
            now = time.monotonic()
            side = 0.0
            if injected is None and error(self.truth, start)[0] > 1.0:
                if fault in PUSH_M:
                    side = push_side(self.walls, self.truth, PUSH_M[fault])
            if (
                injected is None
                and side is not None
                and error(self.truth, start)[0] > 1.0
            ):
                injected, injected_at = now, self.truth
                replug = now + outage
                for text in faults:
                    self.fault_pub.publish(String(data=text.format(side=side)))
            if injected and released is None:
                if fault != "cut":
                    drift = max(drift, error(self.truth, injected_at)[0])
                if outage and now > replug and self.state.get("plugged"):
                    blind_from = blind_from or self.truth
                    blind = max(blind, error(self.truth, blind_from)[0])
                if self.releases > releases:
                    released = now
            if released and now > released + 3.0:
                here = self.localized()
                if here:
                    loc = max(loc, error(here, self.truth)[0])
            if error(self.truth, last)[0] > 0.03 or error(self.truth, last)[1] > 2.0:
                last, still_since = self.truth, now
            if future is not None:
                if future.done():
                    outcome = "ok" if future.result().success else "failed"
                    break
            else:
                status = self.goal_status
                if status and status != previous:
                    if status[1] == GoalStatus.STATUS_SUCCEEDED and (
                        not previous or status[0] != previous[0]
                    ):
                        outcome = "ok"
                        break
                # Aborted and nobody sends it again
                if injected and now - still_since > outage + 45.0:
                    outcome = "stuck"
                    break
        time.sleep(1.0)
        distance, heading = error(self.truth, target)
        passed = (
            outcome == "ok"
            and distance < POSITION_TOLERANCE
            and heading < HEADING_TOLERANCE
            and (injected or not faults)
        )
        row = {
            "run": f"{mode}:{fault}",
            "goal": f"{location}/{sublocation}",
            "outcome": outcome if injected or not faults else outcome + " (no fault!)",
            "pass": bool(passed),
            "error_m": round(distance, 2),
            "error_deg": round(heading, 1),
            "drift_m": round(drift, 2),
            "blind_m": round(blind, 2) if outage else None,
            "loc_m": round(loc, 2) if released else None,
            "secs": round(time.monotonic() - began),
        }
        print("RESULT " + json.dumps(row), flush=True)
        return row


def main():
    specs = [a for a in sys.argv[1:] if ":" in a and not a.startswith("_")]
    if not specs:
        specs = ["area:reset:5", "pose:reset:5"]
    rclpy.init()
    node = ReconnectTest()
    executor = MultiThreadedExecutor(4)
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    rows = []
    try:
        node.load_areas()
        while node.truth is None:
            time.sleep(0.1)
        step = 0
        for spec in specs:
            mode, fault, count = spec.split(":")
            for _ in range(int(count)):
                # Skip a goal the base is already at
                while True:
                    location, sublocation = NAV_ROUTE[step % len(NAV_ROUTE)]
                    step += 1
                    c = node.areas[location][sublocation]
                    if math.hypot(node.truth[0] - c[0], node.truth[1] - c[1]) > 2.5:
                        break
                rows.append(node.run_one(mode, fault, location, sublocation))
                # nav_central never gives up on an area goal, so it is still busy
                if rows[-1]["outcome"] == "timeout" and mode == "area":
                    raise RuntimeError("area goal never finished, restart the sim")
    except (KeyboardInterrupt, RuntimeError) as e:
        print(f"Stopped: {e}", flush=True)
    print(f"===== {sum(r['pass'] for r in rows)}/{len(rows)} passed =====", flush=True)
    executor.shutdown()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
