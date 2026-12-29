#!/usr/bin/env python3
"""Socially aware approach in the navigation sim: people in the way of the one who asked for help.

Puts people in Gazebo, publishes them on PEOPLE_TOPIC as vision will do (only those in view of
the camera) and runs the real `approach_person`, with speech and arm mocked. Grades each run on
ground truth: distance to the others, groups crossed and where the robot stops.

Needs a running `--nav` sim; `use_social:=true` in sim_nav.launch.py turns the layer on.
Results land in /workspace/sim_logs/social_test_<tag>.json.

    ros2 run frida_gz_sim sim_social_test.py --ros-args -p use_sim_time:=true
        -p scenarios:="bystander,group" -p repeat:=10 -p tag:=global
"""

import json
import math
import os
import random
import time
from unittest.mock import MagicMock

import rclpy
from frida_constants.vision_constants import PEOPLE_TOPIC
from frida_gz_sim.nav import MAP_NAME
from frida_interfaces.msg import PeopleState, PersonState
from geometry_msgs.msg import PointStamped
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.entity_pb2 import Entity
from task_manager.subtask_managers.composite_tasks import CompositeTasks
from task_manager.utils.status import Status

from sim_follow_test import LOGS, SimFollowTest

N, S, E, W = math.pi / 2, -math.pi / 2, 0.0, math.pi
ASKER_COLOUR, OTHER_COLOUR = "0.1 0.65 0.2 1", "0.1 0.25 0.85 1"

# People are (x, y, yaw); the first one asked for help. `leave`: the others move when asked to
SCENARIOS = {
    # Someone standing right next to the straight way
    "bystander": {
        "start": (-2.0, -9.6, E),
        "people": [(0.6, -9.6, W), (-0.7, -9.4, S)],
    },
    # Two people talking across the straight way
    "group": {
        "start": (-2.0, -9.6, E),
        "people": [(0.9, -9.6, W), (-0.9, -8.8, S), (-0.9, -10.4, N)],
    },
    # The same, but they are noticed once the robot is already driving
    "group_late": {
        "start": (-2.0, -9.6, E),
        "people": [(0.9, -9.6, W), (-0.9, -8.8, S), (-0.9, -10.4, N)],
        "late": 1.0,
    },
    # Someone sitting who shows the side to the robot
    "seated": {
        "start": (-2.0, -9.6, E),
        "people": [(0.4, -8.7, S)],
        "seated": True,
    },
    # Two people talking in front of the only short way to the kitchen
    "blocked": {
        "start": (-1.05, -9.3, S),
        "people": [(-1.1, -13.4, N), (-1.7, -11.2, E), (-0.4, -11.2, W)],
        "crossing": True,
    },
    "blocked_leave": {
        "start": (-1.05, -9.3, S),
        "people": [(-1.1, -13.4, N), (-1.7, -11.2, E), (-0.4, -11.2, W)],
        "leave": [(-2.3, -10.3, E), (0.5, -10.0, W)],
    },
}
CLOSE, COMFORTABLE = 0.5, 0.8  # m from the robot's centre to the others
MAX_SIDE, MAX_HEADING = 60.0, 30.0  # deg
STANDOFF = 1.0
FOV, VIEW_RANGE = math.radians(45.0), 6.0
JITTER = 0.12


def person_sdf(name, x, y, yaw, seated, colour):
    """Same figure as frida_task_sim; seated, on a chair the lidar sees by its legs."""

    def part(tag, pose, shape, rgba):
        return (
            f"<visual name='{tag}'><pose>{pose} 0 0 0</pose><geometry>{shape}</geometry>"
            f"<material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material></visual>"
        )

    def box(*size):
        return "<box><size>{} {} {}</size></box>".format(*size)

    skin, wood = "0.9 0.72 0.6 1", "0.4 0.25 0.15 1"
    drop = 0.40 if seated else 0.0
    head = "<sphere><radius>0.11</radius></sphere>"
    parts = part("head", f"0 0 {1.55 - drop}", head, skin)
    parts += part(
        "nose", f"0.12 0 {1.55 - drop}", box(0.08, 0.05, 0.05), "0.8 0.2 0.2 1"
    )
    if seated:
        body = "<cylinder><radius>0.17</radius><length>0.6</length></cylinder>"
        parts += part("body", "0 0 0.75", body, colour)
        parts += part("lap", "0.22 0 0.50", box(0.45, 0.32, 0.14), colour)
        parts += part("shins", "0.40 0 0.22", box(0.12, 0.30, 0.44), colour)
        parts += part("seat", "0 0 0.42", box(0.45, 0.45, 0.04), wood)
        parts += part("back", "-0.22 0 0.70", box(0.04, 0.45, 0.55), wood)
        for i, (dx, dy) in enumerate(
            ((0.2, 0.2), (0.2, -0.2), (-0.2, 0.2), (-0.2, -0.2))
        ):
            parts += part(f"leg{i}", f"{dx} {dy} 0.21", box(0.04, 0.04, 0.42), wood)
    else:
        body = "<cylinder><radius>0.17</radius><length>1.4</length></cylinder>"
        parts += part("body", "0 0 0.7", body, colour)
    return (
        f"<sdf version='1.9'><model name='{name}'><static>true</static>"
        f"<pose>{x} {y} 0 0 0 {yaw}</pose><link name='l'>{parts}</link></model></sdf>"
    )


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def crosses(p, q, a, b):
    """True if the segments p-q and a-b cut each other."""

    def side(o, u, v):
        return (u[0] - o[0]) * (v[1] - o[1]) - (u[1] - o[1]) * (v[0] - o[0])

    return side(a, b, p) * side(a, b, q) < 0 and side(p, q, a) * side(p, q, b) < 0


class SimSocialTest(SimFollowTest):
    def __init__(self):
        super().__init__()
        names = self.get_parameter("scenarios").value or ",".join(SCENARIOS)
        self.names = [n.strip() for n in names.split(",") if n.strip() in SCENARIOS]
        self.random = random.Random(self.declare_parameter("seed", 1).value)
        self.people, self.seated, self.trail, self.said = [], False, [], []
        self.leave = None
        self.recording = False
        self.unseen_until = 0.0
        self.people_pub = self.create_publisher(PeopleState, PEOPLE_TOPIC, 10)
        self.create_timer(0.25, self._publish_people)
        self.create_timer(0.1, self._record)
        hri = MagicMock()
        hri.say.side_effect = self._say
        self.tasks = CompositeTasks(
            self, MagicMock(), self.navigation, MagicMock(), hri
        )

    # ── People ──

    def _world(self, service, kind, request):
        return self.gz.request(
            f"/world/arena_{MAP_NAME}/{service}", request, kind, Boolean, 5000
        )[0]

    def _spawn(self):
        self._remove()
        for i, (x, y, yaw) in enumerate(self.people):
            colour = OTHER_COLOUR if i else ASKER_COLOUR
            request = EntityFactory()
            request.sdf = person_sdf(
                f"social_{i}", x, y, yaw, self.seated and i == 0, colour
            )
            self._world("create", EntityFactory, request)

    def _remove(self):
        for i in range(4):
            entity = Entity()
            entity.name, entity.type = f"social_{i}", Entity.MODEL
            self._world("remove", Entity, entity)

    def _publish_people(self):
        """What a camera on the base would tell, with 3 cm of noise."""
        if self.robot is None or self.now_s() < self.unseen_until:
            return
        rx, ry, ryaw = self.robot
        msg = PeopleState()
        msg.header.frame_id = "base_link"
        msg.header.stamp = self.get_clock().now().to_msg()
        for i, (x, y, yaw) in enumerate(self.people):
            d, bearing = (
                math.dist((x, y), (rx, ry)),
                wrap(math.atan2(y - ry, x - rx) - ryaw),
            )
            if d > VIEW_RANGE or abs(bearing) > FOV or self._hidden(rx, ry, x, y):
                continue
            person = PersonState(id=i, seated=self.seated and i == 0)
            person.position.x = d * math.cos(bearing) + self.random.gauss(0, 0.03)
            person.position.y = d * math.sin(bearing) + self.random.gauss(0, 0.03)
            person.position.z = 1.0
            person.facing.x, person.facing.y = (
                math.cos(yaw - ryaw),
                math.sin(yaw - ryaw),
            )
            msg.people.append(person)
        self.people_pub.publish(msg)

    def _hidden(self, x0, y0, x1, y1):
        """True if a wall is between two points."""
        dx, dy = x1 - x0, y1 - y0
        length = math.hypot(dx, dy)
        rx, ry = self.walls[:, 0] - x0, self.walls[:, 1] - y0
        along = (rx * dx + ry * dy) / length
        off = abs(rx * dy - ry * dx) / length
        return bool(((along > 0) & (along < length - 0.2) & (off < 0.02)).any())

    def _say(self, text, **_):
        self.said.append(text)
        self.event("robot says", text)
        if self.leave:
            self.people[1:] = self.leave
            self.leave = None
            self._spawn()

    # ── Runs ──

    def _record(self):
        if self.recording and self.robot is not None:
            self.trail.append((*self.robot, *[list(p[:2]) for p in self.people[1:]]))

    def run_one(self, name):
        sc = SCENARIOS[name]
        ok, error = self.teleport(*sc["start"])
        if not ok:
            return {"name": name, "passed": False, "error": f"staging: {error}"}

        def moved(p):
            x, y, yaw = p
            dx, dy = (self.random.uniform(-JITTER, JITTER) for _ in "xy")
            return x + dx, y + dy, yaw + self.random.uniform(-0.25, 0.25)

        self.people = [moved(p) for p in sc["people"]]
        self.leave = [moved(p) for p in sc.get("leave", [])]
        self.seated = sc.get("seated", False)
        self.trail, self.said = [], []
        if "late" in sc:
            self.unseen_until = math.inf
        self._spawn()
        self.wait_sim(2.0)  # vision and the costmap notice them

        point = PointStamped()
        point.header.frame_id = "map"
        point.point.x, point.point.y = self.people[0][:2]
        point.point.z = 1.0
        start = self.now_s()
        self.unseen_until = start + sc.get("late", 0.0)
        self.recording = True
        status = self.tasks.approach_person(point, standoff=STANDOFF)
        self.wait(1.0)
        self.recording = False
        result = self._grade(name, sc, status, self.now_s() - start)
        self.event(
            name, f"{'PASS' if result['passed'] else 'FAIL'} {result['metrics']}"
        )
        self._remove()
        self.people = []
        self.wait_sim(2.0)
        return result

    def wait_sim(self, seconds):
        end = self.now_s() + seconds
        while self.now_s() < end:
            self.wait(0.1)

    def now_s(self):
        return self.get_clock().now().nanoseconds / 1e9

    def _grade(self, name, sc, status, seconds):
        others = [math.dist(s[:2], p) for s in self.trail for p in s[3:]]
        closest = min(others, default=9.0)
        crossings = sum(
            crosses(a[:2], b[:2], b[3], b[4])
            for a, b in zip(self.trail, self.trail[1:])
            if len(b) == 5 and math.dist(b[3], b[4]) < 2.0  # still talking
        )
        (px, py, pyaw), (rx, ry, ryaw) = self.people[0], self.robot
        side = abs(math.degrees(wrap(math.atan2(ry - py, rx - px) - pyaw)))
        heading = abs(math.degrees(wrap(math.atan2(py - ry, px - rx) - ryaw)))
        checks = {
            "arrived": status == Status.EXECUTION_SUCCESS,
            "distance_to_others": closest >= CLOSE,
            "in_front": side <= MAX_SIDE,
            "looks_at_person": heading <= MAX_HEADING,
            "asked_to_pass": bool(self.said) == ("crossing" in sc or "leave" in sc),
        }
        if "crossing" not in sc and "leave" not in sc:
            checks["no_group_crossed"] = crossings == 0
        metrics = {
            "seconds": round(seconds, 1),
            "closest": round(closest, 2),
            "comfortable": closest >= COMFORTABLE,
            "crossings": crossings,
            "side": round(side),
            "heading": round(heading),
            "gap": round(math.dist((px, py), (rx, ry)), 2),
            "path": round(
                sum(
                    math.dist(a[:2], b[:2]) for a, b in zip(self.trail, self.trail[1:])
                ),
                2,
            ),
        }
        return {
            "name": name,
            "passed": all(checks.values()),
            "checks": checks,
            "metrics": metrics,
            "people": self.people,
            "trail": self.trail[::3],
        }

    def save(self):
        os.makedirs(LOGS, exist_ok=True)
        with open(f"{LOGS}/social_test_{self.tag or 'last'}.json", "w") as f:
            json.dump({"time": time.time(), "results": self.results}, f)


def main():
    rclpy.init()
    node = SimSocialTest()
    ok = False
    try:
        ok = node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node._remove()
        node.save()
        node.destroy_node()
        rclpy.try_shutdown()
    raise SystemExit(0 if ok else 1)


if __name__ == "__main__":
    main()
