#!/usr/bin/env python3
"""HRIC director: runs the guests, stands in for people perception and judges the robot's
behaviour around them from ground truth."""

import json
import math
import re

import numpy as np
import rclpy
import tf2_ros
from frida_constants.vision_constants import (
    CAMERA_FRAME,
    COUNT_BY_GESTURE_TOPIC,
    FOLLOW_BY_TOPIC,
    FOLLOW_TOPIC,
    PEOPLE_TOPIC,
    PERSON_LIST_TOPIC,
    PERSON_NAME_TOPIC,
    SAVE_NAME_TOPIC,
)
from frida_interfaces.msg import PeopleState, Person, PersonList, PersonState
from frida_interfaces.srv import CountByPose, SaveName
from geometry_msgs.msg import Point, PointStamped
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from std_msgs.msg import Bool, String

from frida_task_sim import people, scenario as scenarios, scoring, venue as venues
from frida_task_sim.arena import Arena
from frida_task_sim.dialogue import Conversation
from frida_task_sim.gz import PoseStream
from frida_task_sim.guest_speech import GuestSpeech
from frida_task_sim.world import WORLD_NAME

NOTES_TOPIC = "/sim/referee/notes"
FACE_ACTIVE_TOPIC = "/vision/face_recognition/active"
ROBOT_MODEL = "frida"
# Half field of view of the camera as tangents (horizontal, vertical)
TAN_H, TAN_V = 1.21, 0.68
# Farthest person whose gesture and whose face are recognised (m)
GESTURE_RANGE, FACE_RANGE = 4.5, 3.0
# Time the gesture service takes, and the delay of the face node to notice a new speaker (s)
GESTURE_DELAY, TALKING_DELAY = 0.5, 2.0
FACE_HZ = 5.0
# Rate and range (m) of the positions of people that navigation reads
PEOPLE_HZ, PEOPLE_RANGE = 4.0, 6.0
# How far away someone can be greeted (m)
GREETING_RANGE = 3.0
# Angle from the camera axis of the people a greeting can be for (deg)
GREETING_ANGLE = 25.0
# Time between two calls of a guest who calls the robot (s)
CALL_PERIOD = 6.0
# Seconds between two updates of the guests and how far they move in each (m)
MOVE_PERIOD, MAX_STEP = 0.2, 0.05
GREETING = re.compile(r"\b(hi|hello|hey|good (morning|afternoon|evening))\b", re.I)
RAISE_HAND = re.compile(r"raise your hand", re.I)


class Director(Node):
    def __init__(self):
        super().__init__("hric_director")
        path = self.declare_parameter("scenario_file", "").value
        run_dir = self.declare_parameter("run_dir", "").value
        llm = self.declare_parameter("llm", "real").value
        interruption = self.declare_parameter("interruption", "natural").value
        self.scenario = scenarios.load(path)
        self.limits = scoring.load_sheet("hric")["limits"]
        self.arena = Arena(venues.load(self.scenario["venue"]))
        self.cast = {p["id"]: p for p in self.scenario["people"]}
        self.home = {pid: tuple(p["pose"]) for pid, p in self.cast.items()}
        self.rooms = {r["room"]: r for r in self.scenario["rooms"]}
        self.poses = PoseStream(WORLD_NAME, names=[ROBOT_MODEL])
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # Active conversation, its room and who spoke last
        self.talk: Conversation | None = None
        self.room = ""
        self.greeted = ""
        self.speaker = ""
        # (person, time) of the last speaker the face node noticed or will notice
        self.talkers: list[tuple[str, float]] = []
        self.names: dict[str, str] = {}
        self.faces_active = True
        self.served: set[str] = set()
        # Closest pass to each person since the robot entered their room
        self.passes: dict[str, float] = {}
        self.inside = ""
        self.last_call = -CALL_PERIOD
        self.gaze = [0, 0]
        # Speaker changes: [person, when, seconds until the robot looked or None]
        self.changes: list[list] = []

        group = ReentrantCallbackGroup()
        self.notes = self.create_publisher(String, NOTES_TOPIC, 50)
        self.face_pub = self.create_publisher(Point, FOLLOW_TOPIC, 10)
        self.name_pub = self.create_publisher(String, PERSON_NAME_TOPIC, 10)
        self.list_pub = self.create_publisher(PersonList, PERSON_LIST_TOPIC, 10)
        self.people_pub = self.create_publisher(PeopleState, PEOPLE_TOPIC, 10)
        self.create_subscription(Bool, FACE_ACTIVE_TOPIC, self._on_active, 10)
        for srv_type, name, handler in (
            (CountByPose, COUNT_BY_GESTURE_TOPIC, self._count_gesture),
            (SaveName, SAVE_NAME_TOPIC, self._save_name),
            (SaveName, FOLLOW_BY_TOPIC, self._follow_by),
        ):
            self.create_service(srv_type, name, handler, callback_group=group)
        self.natural = interruption == "natural"
        # Seconds each guest has been moving and how far they are from their place (m)
        self.moving: dict[str, float] = {}
        self.shifts: dict[str, float] = {}
        self.speech = GuestSpeech(self, run_dir, llm)
        self.create_timer(0.1, self._watch)
        self.create_timer(MOVE_PERIOD, self._move_guests, callback_group=group)
        self.create_timer(1.0 / FACE_HZ, self._publish_faces, callback_group=group)
        self.create_timer(1.0 / PEOPLE_HZ, self._publish_people, callback_group=group)
        self.get_logger().info(f"HRIC director ready (llm={llm})")

    # ── Notes to the referee ──

    def now(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def note(self, kind: str, **data):
        self.notes.publish(String(data=json.dumps({"type": kind, **data})))

    def judge(self, row: str, good: bool, title: str, detail: str):
        verdict = {"row": row, "good": bool(good), "title": title, "detail": detail}
        self.note("judge", room=self.room, **verdict)

    # ── Geometry ──

    def base(self):
        """(x, y, yaw) of the robot in the map, or None."""
        pose = self.poses.get(ROBOT_MODEL)
        if pose is None:
            return None
        return pose[0][0], pose[0][1], pose[1].as_euler("zyx")[0]

    def camera(self):
        """(position, rotation) of the camera in the map, or None."""
        try:
            tf = self.tf_buffer.lookup_transform("map", CAMERA_FRAME, Time())
        except tf2_ros.TransformException:
            return None
        t, q = tf.transform.translation, tf.transform.rotation
        return np.array([t.x, t.y, t.z]), Rotation.from_quat([q.x, q.y, q.z, q.w])

    def in_camera(self, person: dict, height: float):
        """Point of a person in the optical frame (x right, y down, z forward), or None."""
        camera = self.camera()
        if camera is None:
            return None
        x, y, _ = person["pose"]
        if not self.arena.walls.in_sight(camera[0][:2], (x, y)):
            return None
        return camera[1].inv().apply(np.array([x, y, height]) - camera[0])

    @staticmethod
    def in_image(p):
        """Normalized image offsets (right, up) of a camera point, or None."""
        if p is None or p[2] < 0.2:
            return None
        right, up = p[0] / p[2] / TAN_H, -p[1] / p[2] / TAN_V
        return (right, up) if abs(right) <= 1.0 and abs(up) <= 1.0 else None

    def visible_faces(self) -> list[tuple[dict, tuple]]:
        """(person, image offsets) of the faces in view, nearest first."""
        seen = []
        for person in self.cast.values():
            p = self.in_camera(person, people.HEAD_Z)
            offsets = self.in_image(p)
            if offsets is not None and p[2] <= FACE_RANGE:
                seen.append((p[2], person, offsets))
        return [s[1:] for s in sorted(seen, key=lambda s: s[0])]

    def gaze_error(self, person: dict) -> float:
        """Horizontal angle between the camera axis and a person (deg)."""
        p = self.in_camera(person, people.HEAD_Z)
        return 180.0 if p is None else abs(math.degrees(math.atan2(p[0], p[2])))

    # ── Conversation, called by the speech stack ──

    def robot_speaks(self, text: str):
        if RAISE_HAND.search(text):
            for person in self.cast.values():
                if person["room"] == self.inside and person["cue"] == "calling":
                    person["cue"] = "raising_right_arm"
        if (self.talk is None or self.talk.closed) and GREETING.search(text):
            self._greeted()

    def guest_speaks(self, who: str, text: str):
        person = self.greeted if who == "bystander" else who
        changed = self.speaker and person != self.speaker
        self.speaker = person
        self.talkers.append((person, self.now() + TALKING_DELAY))
        if changed:
            self.changes.append([person, self.now(), None])

    def after_robot_speech(self):
        if self.talk is None or not self.talk.closed or not self.room:
            return
        if self.talk.scenario != "bystander":
            self._judge_attention()
            self.served.add(self.room)
        self.note("closed", room=self.room, scenario=self.talk.scenario)
        self.room = ""

    def _greeted(self):
        base = self.base()
        near = [
            p
            for p in self.cast.values()
            if base is not None and math.dist(base[:2], p["pose"][:2]) <= GREETING_RANGE
        ]
        if not near:
            self.note("scene", detail="the robot greets, but nobody is there")
            return
        # The greeting is for the closest person in front of the camera, not for one behind
        ahead = [p for p in near if self.gaze_error(p) <= GREETING_ANGLE]
        person = min(ahead or near, key=lambda p: math.dist(base[:2], p["pose"][:2]))
        self.room, self.greeted, self.speaker = (
            person["room"],
            person["id"],
            person["id"],
        )
        self.gaze, self.changes, self.talkers = [0, 0], [], [(person["id"], 0.0)]
        room = self.rooms[self.room]
        bystander = person["role"] == "bystander"
        kind = "bystander" if bystander else room["scenario"]
        steps = [] if bystander else room["steps"]
        self.talk = Conversation(kind, steps, self.judge, self.natural)
        self.note("engaged", room=self.room, scenario=kind)
        if bystander:
            self.judge("non_requester", False, "REQUESTER", "greeted a bystander")
            return
        right = person["role"] == "requester"
        self.judge("requester", right, "REQUESTER", f"greeted {person['id']}")
        if not right:
            detail = "greeted the guest who did not ask"
            self.judge("non_requester", False, "REQUESTER", detail)
        self._judge_position(person, base)

    # ── Judgements ──

    def _judge_position(self, person: dict, base):
        x, y, _ = person["pose"]
        distance = math.dist(base[:2], (x, y))
        angle = math.atan2(y - base[1], x - base[0]) - base[2]
        heading = abs(math.degrees(math.atan2(math.sin(angle), math.cos(angle))))
        low, high = self.limits["position_distance"]
        good = low <= distance <= high and heading <= self.limits["position_heading"]
        detail = f"{distance:.2f} m away, base turned {heading:.0f} deg"
        self.judge("position", good, "POSITION", detail)
        passes = [
            (d, pid)
            for pid, d in list(self.passes.items())
            if self.cast[pid]["room"] == self.room
        ]
        closest, pid = min(passes, default=(math.dist(base[:2], (x, y)), person["id"]))
        good = closest >= self.limits["personal_space"]
        detail = f"passed {closest:.2f} m from {pid}"
        self.judge("social_approach", good, "APPROACH", detail)

    def _judge_attention(self):
        looked, total = self.gaze
        share = looked / total if total else 0.0
        good = share >= self.limits["gaze_share"]
        self.judge("attention", good, "GAZE", f"on the speaker {share:.0%} of the time")
        if self.talk.scenario == "s4":
            times = [c[2] for c in self.changes]
            limit = self.limits["speaker_change"]
            followed = sum(t is not None and t <= limit for t in times)
            good = bool(times) and followed / len(times) >= self.limits["speaker_share"]
            spent = ", ".join("never" if t is None else f"{t:.1f} s" for t in times)
            detail = f"followed {followed} of {len(times)} speaker changes ({spent})"
            self.judge("s4_speaker", good, "SPEAKER", detail)

    def _watch(self):
        """Sample where the robot is and where it looks."""
        base, now = self.base(), self.now()
        if base is None:
            return
        room = next((r for r in self.rooms if self.arena.contains(r, *base[:2])), "")
        if room != self.inside:
            self.inside, self.passes = room, {}
        for pid, person in self.cast.items():
            distance = math.dist(base[:2], person["pose"][:2])
            self.passes[pid] = min(distance, self.passes.get(pid, distance))
            waiting = (
                room == person["room"] and room not in self.served and not self.room
            )
            if person["cue"] == "calling" and waiting:
                if now - self.last_call >= CALL_PERIOD:
                    self.last_call = now
                    self.speech.log(pid, "Frida!")
                    self.speech.keyword("frida")
        if not self.room:
            return
        looking = self.gaze_error(self.cast[self.speaker]) <= self.limits["gaze_angle"]
        if self.changes and self.changes[-1][2] is None and looking:
            self.changes[-1][2] = now - self.changes[-1][1]
        self.gaze[1] += 1
        self.gaze[0] += looking

    def _move_guests(self):
        """The guest who talks shifts from side to side and the others go back to their place."""
        base = self.base()
        if not self.room or not self.speaker or base is None:
            return
        for pid, person in self.cast.items():
            if person["room"] != self.room:
                continue
            x, y, yaw = self.home[pid]
            goal = 0.0
            if pid == self.speaker:
                self.moving[pid] = self.moving.get(pid, 0.0) + MOVE_PERIOD
                reach = people.sway_reach(
                    math.dist(base[:2], (x, y)), self.limits["gaze_angle"]
                )
                if self.talk.scenario == "s4":
                    reach = people.SHARED_SWAY
                goal = people.sway(reach, self.moving[pid])
            else:
                self.moving[pid] = 0.0
            before = self.shifts.get(pid, 0.0)
            shift = before + max(-MAX_STEP, min(MAX_STEP, goal - before))
            x, y = x - shift * math.sin(yaw), y + shift * math.cos(yaw)
            if shift == before or not self.arena.walls.is_free(x, y, people.SHOULDER):
                continue
            self.shifts[pid] = shift
            person["pose"] = [x, y, yaw]
            self.poses.set_pose(WORLD_NAME, pid, x, y, 0.0, yaw)

    # ── People perception ──

    def _on_active(self, msg: Bool):
        self.faces_active = msg.data

    def _publish_faces(self):
        if not self.faces_active:
            return
        seen = self.visible_faces()
        found = [Person(name=self.names.get(p["id"], "Unknown")) for p, _ in seen]
        self.list_pub.publish(PersonList(list=found))
        noticed = [pid for pid, t in self.talkers if t <= self.now()]
        target = next((s for s in seen if noticed and s[0]["id"] == noticed[-1]), None)
        target = target or (seen[0] if seen else None)
        if target is None:
            self.name_pub.publish(String(data=""))
            return
        person, (right, up) = target
        self.face_pub.publish(Point(x=float(right), y=float(up)))
        name = self.names.get(person["id"], "Unknown")
        self.name_pub.publish(String(data=name))

    def _publish_people(self):
        """Position and facing of everyone in the image, in the camera frame."""
        camera = self.camera()
        if camera is None:
            return
        msg = PeopleState()
        msg.header.frame_id = CAMERA_FRAME
        msg.header.stamp = self.get_clock().now().to_msg()
        for i, person in enumerate(self.cast.values()):
            p = self.in_camera(person, people.BODY_Z)
            # A close person is cut by the image but still seen
            if (
                self.in_image(p) is None
                and self.in_image(self.in_camera(person, people.HEAD_Z)) is None
            ):
                continue
            if p[2] > PEOPLE_RANGE:
                continue
            yaw = person["pose"][2]
            facing = camera[1].inv().apply([math.cos(yaw), math.sin(yaw), 0.0])
            state = PersonState(id=i)
            state.position.x, state.position.y, state.position.z = map(float, p)
            state.facing.x, state.facing.y, state.facing.z = map(float, facing)
            msg.people.append(state)
        self.people_pub.publish(msg)

    def _count_gesture(self, request, response):
        self.speech.sleep(GESTURE_DELAY)
        wanted = request.pose_requested
        for person in self.cast.values():
            if person["room"] in self.served or not person["cue"]:
                continue
            # The real node counts waving as both raised arms too
            shown = person["cue"] == wanted or (
                person["cue"] == "waving" and wanted.startswith("raising")
            )
            p = self.in_camera(person, people.BODY_Z)
            head = self.in_image(self.in_camera(person, people.HEAD_Z))
            if not shown or head is None or p[2] > GESTURE_RANGE:
                continue
            point = PointStamped()
            point.header.frame_id = CAMERA_FRAME
            point.header.stamp = self.get_clock().now().to_msg()
            point.point.x, point.point.y, point.point.z = (float(v) for v in p)
            response.points.append(point)
        response.count = len(response.points)
        response.success = True
        return response

    def _save_name(self, request, response):
        seen = self.visible_faces()
        if seen:
            person = seen[0][0]["id"]
            # A name belongs to the last face saved with it
            self.names = {k: v for k, v in self.names.items() if v != request.name}
            self.names[person] = request.name
        response.success = bool(seen)
        return response

    def _follow_by(self, request, response):
        response.success = bool(self.visible_faces())
        return response


def main(args=None):
    rclpy.init(args=args)
    node = Director()
    executor = MultiThreadedExecutor(num_threads=10)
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
