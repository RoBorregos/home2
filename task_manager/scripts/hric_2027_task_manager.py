#!/usr/bin/env python3

"""
HRI Challenge 2027 (four conversation scenarios) as a behaviour tree driven by
task_manager/config/tasks/hric_2027.json. Vision must run with --gpsr (gesture services).
Debug: -p start_at:=rooms|retry -p state_file:=<snapshot.json>
-p mock_areas:=navigation,vision -p step:=true -p spec_file:=<hric_2027.json>
"""

import json
import math
import re
import time
from dataclasses import asdict, dataclass, field
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node

from task_manager.utils.bt import Action, ForEach, RunLog, TreeRunner, optional, sequence
from task_manager.utils.colored_logger import CLog
from task_manager.utils.status import Status
from task_manager.utils.subtask_manager import SubtaskManager
from task_manager.utils.task import Task

OK = Status.EXECUTION_SUCCESS
NOT_FOUND = Status.TARGET_NOT_FOUND
NOT_PLACES = ("safe_place", "polygon", "description")

RULES = """You are Frida, a friendly service robot talking with guests at home.
Reply to the last message using only the arena facts. Return only a JSON object:
{"intent": "answer" | "clarify" | "goodbye", "reply": "<what you say out loud>"}
- clarify: the message could refer to more than one thing in the arena, or does not say which
  object, furniture or room it is about. Say what is missing and ask for it, for example
  "There are two tables. Do you mean the one in the kitchen or the one in the living room?".
  Never guess, never list all the answers, never ask to repeat the whole question.
- answer: the message is clear, or the guest just gave the missing detail for an earlier question.
  Answer that earlier question without asking for it again.
- goodbye: the guest thanks you, says they need nothing else or says goodbye.
- Words like "it", "there" or "that room" refer to the conversation with the guest speaking now,
  never to the other guest. If that conversation does not say what they refer to, clarify.
- If you were interrupted, drop or change your answer according to the new message.
- If the facts do not have the answer, say you do not know.
- Use at most two short sentences and simple words."""


@dataclass
class Room:
    name: str
    status: str = "pending"  # pending | skipped | done | failed


@dataclass
class HRICState:
    """What the task remembers; dumped after every leaf and loadable with state_file."""

    started_at: float | None = None
    rooms: list = field(default_factory=list)
    room: str = ""
    room_deadline: float = 0.0
    requester: str = ""
    speaker: str = ""
    turns: list = field(default_factory=list)  # {"who", "text"} of the room, "clip_id" if heard
    heard: str = ""
    reply: str = ""
    intent: str = ""
    interrupted: bool = False
    unsaid: str = ""
    silences: int = 0
    finished: bool = False
    closed: bool = True

    @classmethod
    def from_dict(cls, d: dict) -> "HRICState":
        d = dict(d)
        d["rooms"] = [Room(**r) for r in d.get("rooms", [])]
        return cls(**d)


def load_spec(path: str = "") -> dict:
    """Task rules from the spec JSON (defaults to the installed one)."""
    if not path:
        share = Path(get_package_share_directory("task_manager"))
        path = share / "config" / "tasks" / "hric_2027.json"
    return json.loads(Path(path).read_text())


def spoken(name: str) -> str:
    return name.replace("_", " ")


def parse_reply(raw: str) -> tuple[str, str]:
    """(intent, reply) from the LLM; plain text counts as an answer."""
    match = re.search(r"\{.*\}", raw, re.DOTALL)
    if match is None:
        return "answer", raw.strip()
    try:
        data = json.loads(match.group())
        intent, reply = data.get("intent"), str(data.get("reply") or "").strip()
    except json.JSONDecodeError:
        return "answer", ""
    return (intent if intent in ("answer", "clarify", "goodbye") else "answer"), reply


def arena_facts(areas: dict, objects: dict, extra: list[str]) -> list[str]:
    """Rooms, furniture, what is next to what and where each category is kept."""
    facts, positions = [], {}
    for room, subs in areas.items():
        places = [s for s in subs if s not in NOT_PLACES]
        if not places:
            continue
        facts.append(f"The {spoken(room)} has: {', '.join(map(spoken, places))}.")
        positions.update({(room, p): subs[p][:2] for p in places})
    for (room, place), xy in positions.items():
        others = [
            (math.dist(xy, pos), p) for (r, p), pos in positions.items() if r == room and p != place
        ]
        if others:
            nearest = spoken(min(others)[1])
            facts.append(f"The {spoken(place)} in the {spoken(room)} is next to the {nearest}.")
    for category, (room, place) in objects.get("default_location", {}).items():
        names = ", ".join(map(spoken, objects["categories"].get(category, [])))
        where = f"the {spoken(place)} in the {spoken(room)}"
        facts.append(f"Category {spoken(category)} ({names}) is kept at {where}.")
    return facts + list(extra)


def shared_names(areas: dict) -> dict[str, list[str]]:
    """Nouns that name several places, e.g. table -> [dinner table in the kitchen, ...]."""
    places: dict[str, list[str]] = {}
    for room, subs in areas.items():
        for place in subs:
            if place not in NOT_PLACES:
                noun = spoken(place).split()[-1]
                places.setdefault(noun, []).append(f"the {spoken(place)} in the {spoken(room)}")
    return {noun: found for noun, found in places.items() if len(found) > 1}


def ambiguity_note(text: str, areas: dict, earlier: str = "") -> str:
    """Tells the LLM to clarify when text names a shared noun without saying which one, or
    "that room" or "the room" when no room was named earlier in the guest's conversation."""
    said = " ".join(re.findall(r"\w+", text.lower()))
    rooms = [spoken(r) for r in areas]
    vague = re.search(r"\b(that|the|the other) room\b", said)
    if vague and not any(r in said + earlier.lower() for r in rooms):
        return f'"{vague.group()}" is unknown, clarify. The guest did not say which room.'
    for noun, found in shared_names(areas).items():
        names = [f.removeprefix("the ").split(" in the ")[0] for f in found]
        specific = any(n in said for n in names if n != noun) or any(r in said for r in rooms)
        if re.search(rf"\b{noun}s?\b", said) and not specific:
            return f'"{noun}" is ambiguous, clarify. There are {len(found)}: {", ".join(found)}.'
    return ""


class HRIC:
    """Task tree: one conversation flow for the four scenarios."""

    PHASES = ("start", "rooms", "retry")

    def __init__(self, sm, spec: dict, state: HRICState, node, clock=time.time):
        self.sm = sm
        self.spec = spec
        self.state = state
        self.node = node
        self.clock = clock
        self.areas: dict = {}
        self.facts: list[str] = []
        self.requester_point = None
        if not state.rooms:
            state.rooms = [Room(r) for r in spec["rooms"]]

    def elapsed(self) -> float:
        return 0.0 if self.state.started_at is None else self.clock() - self.state.started_at

    def remaining(self) -> float:
        return self.spec["time_limit_s"] - self.elapsed()

    # ── Leaves ──

    def wait_door(self) -> Status:
        while self.sm.nav.check_door()[0] != OK:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        self.state.started_at = self.clock()
        return OK

    def load_arena(self) -> Status:
        status, areas = self.sm.nav.retrieve_areas()
        self.areas = areas if isinstance(areas, dict) else {}
        self.facts = arena_facts(self.areas, self.sm.hri.objects_data, self.spec["facts"])
        self.drop_unknown_rooms()
        return status

    def drop_unknown_rooms(self):
        """Report the rooms of the spec that the map does not have, instead of failing on the way."""
        if not self.areas:
            CLog.nav(self.node, "MAP", "No areas, the rooms were not checked.", level="warn")
            return
        missing = [r for r in self.state.rooms if "safe_place" not in self.areas.get(r.name, {})]
        for room in missing:
            room.status = "failed"
        if missing:
            names = ", ".join(spoken(r.name) for r in missing)
            CLog.nav(self.node, "MAP", f"Rooms not in the map: {names}.", level="error")
            self.sm.hri.say(f"Warning, these rooms are not in my map: {names}.")

    def go_to_room(self, room: Room) -> Status:
        s = self.state
        pending = sum(r.status in ("pending", "skipped") for r in s.rooms)
        s.room = room.name
        # The margin lets the last turn and the goodbye finish inside the room's share
        share = self.remaining() / max(1, pending) - self.spec["close_margin_s"]
        s.room_deadline = self.elapsed() + share
        s.requester = f"guest_{s.rooms.index(room) + 1}"
        s.speaker = s.requester
        s.turns, s.heard, s.reply, s.intent, s.unsaid = [], "", "", "", ""
        s.interrupted, s.finished, s.closed, s.silences = False, False, True, 0
        self.requester_point = None
        return self.sm.composite.navigate_and_dock("", dock=False, room=room.name)

    def find_requester(self) -> Status:
        status, self.requester_point = self.sm.composite.find_person_by_gesture(
            self.spec["gestures"],
            timeout=self.spec["search_s"],
            pans=self.spec["search_pans"],
            wake_keyword=self.spec["wake_keyword"],
            room=self.state.room,
        )
        return status

    def approach(self) -> Status:
        return self.sm.composite.approach_person(
            self.requester_point, standoff=self.spec["standoff_m"]
        )

    def greet(self) -> Status:
        s = self.state
        s.closed = False
        # A long drive must not cut the conversation short while there is time left
        last_call = self.spec["time_limit_s"] - self.spec["close_margin_s"]
        talk_until = min(self.elapsed() + self.spec["min_talk_s"], last_call)
        s.room_deadline = max(s.room_deadline, talk_until)
        text = "Hi, I'm Frida."
        if self.spec["announce_stop"]:
            text += " Say stop if you want to interrupt me."
        return self.sm.composite.start_conversation(
            self.state.requester, text + " How can I help you?"
        )

    def listen(self) -> Status:
        s = self.state
        _, s.heard, name = self.sm.composite.hear_speaker(
            timeout=self.spec["start_silence_s"],
            silence_time=self.spec["silence_s"],
            hotwords=self.sm.hri.location_hotwords(),
        )
        if s.heard.lower().strip(" .,!?") == self.spec["stop_keyword"]:
            s.heard = ""
        if s.heard:
            s.silences = 0
            if name:
                s.speaker = s.requester if name == s.requester else "other_guest"
            clip = getattr(self.sm.hri, "last_clip_id", "")  # audio in logs/hri_dataset
            s.turns.append({"who": s.speaker, "text": s.heard, "clip_id": clip})
        return OK

    def think(self) -> Status:
        s = self.state
        if not s.heard:
            s.intent, s.reply = self.reply_to_silence()
            return OK
        status, raw = self.sm.hri.answer_with_context(self.prompt(), "\n".join(self.facts))
        s.intent, s.reply = parse_reply(raw or "")
        if not s.reply:
            s.intent = "clarify"
            s.reply = "Sorry, I did not get that. Which room or object do you mean?"
        s.interrupted, s.unsaid = False, ""
        return status

    def reply_to_silence(self) -> tuple[str, str]:
        s = self.state
        if s.interrupted:
            s.interrupted = False
            return "clarify", "Go ahead, I'm listening."
        s.silences += 1
        if s.silences > 1:
            return "goodbye", ""
        if not s.turns:
            return "clarify", "I could not hear you. How can I help you?"
        return "clarify", "Is there anything else I can help you with?"

    def prompt(self) -> str:
        s = self.state
        lines = [RULES, "", f"You are in the {spoken(s.room)}."]
        lines += self.distances()
        own = [t for t in s.turns if t["who"].endswith(s.speaker)]
        others = [t for t in s.turns if t not in own]
        if others:
            lines += ["", "Conversation with the other guest:"]
            lines += [f"{t['who']}: {t['text']}" for t in others]
        lines += ["", f"Conversation with {s.speaker}, the guest speaking now:"]
        lines += [f"{t['who']}: {t['text']}" for t in own]
        if s.interrupted:
            lines.append(f'(You were interrupted while saying: "{s.unsaid}")')
            asked = [t["text"] for t in own if t["who"] == s.speaker][:-1]
            lines.append(
                f'The guest asked "{asked[-1] if asked else ""}" and now changes it with "{s.heard}" '
                "(it may have small transcription errors). Answer the changed question now."
            )
        note = ambiguity_note(s.heard, self.areas, " ".join(t["text"] for t in own))
        if note:
            lines.append(f"Note: {note}")
        lines.append(f"\nReply to the last message, from {s.speaker}.")
        return "\n".join(lines)

    def distances(self) -> list[str]:
        """Straight-line distance to every other room, for "is it far from here?"."""
        here = self.areas.get(self.state.room, {}).get("safe_place")
        if not here:
            return []
        return [
            f"The {spoken(r)} is about {math.dist(here[:2], subs['safe_place'][:2]):.0f} meters away."
            for r, subs in self.areas.items()
            if r != self.state.room and subs.get("safe_place") and "polygon" in subs
        ]

    def speak(self) -> Status:
        s = self.state
        if s.intent == "goodbye":
            s.finished = True
            return OK
        status, s.unsaid = self.sm.hri.say_interruptible(s.reply, (self.spec["stop_keyword"],))
        s.interrupted = status == NOT_FOUND
        said = s.reply.removesuffix(s.unsaid).strip()
        if said:
            s.turns.append({"who": f"Frida to {s.speaker}", "text": said})
        return OK

    def close(self) -> Status:
        farewell = "" if self.state.closed else "Happy to help. Have a nice day, goodbye!"
        self.state.closed = True
        return self.sm.composite.end_conversation(farewell)

    # ── Loops ──

    def next_with(self, status: str):
        if self.remaining() < self.spec["min_room_s"]:
            return None
        return next((r for r in self.state.rooms if r.status == status), None)

    def next_room(self):
        return self.next_with("pending")

    def next_retry(self):
        return self.next_with("skipped")

    @staticmethod
    def done(room: Room, ok: bool):
        room.status = "done" if ok else "skipped"

    @staticmethod
    def done_retry(room: Room, ok: bool):
        room.status = "done" if ok else "failed"

    def next_turn(self):
        s = self.state
        guest_turns = sum(not t["who"].startswith("Frida") for t in s.turns)
        if s.finished or guest_turns >= self.spec["max_turns"]:
            return None
        # After asking if they need anything else, wait for the answer
        late = self.elapsed() > s.room_deadline and s.silences != 1
        return None if late else guest_turns + 1

    def turn(self, _number: int):
        return sequence(
            "turn",
            Action("listen", self.listen),
            Action("think", self.think),
            Action("speak", self.speak),
        )

    def visit(self, room: Room):
        return sequence(
            f"room_{room.name}",
            Action("go_to_room", lambda: self.go_to_room(room)),
            Action("find_requester", self.find_requester),
            Action("approach_requester", self.approach),
            Action("greet", self.greet),
            ForEach("converse", self.next_turn, self.turn, lambda *_: None),
            Action("close", self.close),
        )

    def build_tree(self, start_at: str = "start"):
        phases = {
            "start": [Action("wait_door", self.wait_door)],
            "rooms": [ForEach("rooms", self.next_room, self.visit, self.done)],
            "retry": [ForEach("retry", self.next_retry, self.visit, self.done_retry)],
        }
        if start_at not in phases:
            raise ValueError(f"start_at must be one of {self.PHASES}")
        # The arena facts are not in the state, so every start needs them
        children = [optional(Action("load_arena", self.load_arena))]
        for phase in self.PHASES[self.PHASES.index(start_at) :]:
            children += phases[phase]
        return sequence("hric_2027", *children)

    def out_of_time(self) -> bool:
        return self.remaining() < 0


class HRIC2027TM(Node):
    """ROS entry: params, subtask manager and the tree runner."""

    def __init__(self):
        super().__init__("hric_2027_task_manager")
        mock = self.declare_parameter("mock_areas", "").value
        self.start_at = self.declare_parameter("start_at", "start").value
        state_file = self.declare_parameter("state_file", "").value
        spec_file = self.declare_parameter("spec_file", "").value
        self.step = self.declare_parameter("step", False).value
        self.log_dir = self.declare_parameter("log_dir", "~/.ros/hric_2027_runs").value

        mock_areas = [a.strip() for a in mock.split(",") if a.strip()]
        self.sm = SubtaskManager(self, task=Task.HRIC, mock_areas=mock_areas)
        state = HRICState()
        if state_file:
            state = HRICState.from_dict(json.loads(Path(state_file).read_text()))
        # Node clock so the time budget follows /clock under use_sim_time
        self.hric = HRIC(
            self.sm,
            load_spec(spec_file),
            state,
            self,
            clock=lambda: self.get_clock().now().nanoseconds / 1e9,
        )
        CLog.fsm(self, "STATE", f"HRIC 2027 ready (start_at={self.start_at}, mock={mock_areas}).")

    def run(self):
        hric = self.hric
        if self.start_at != "start":
            # A snapshot's stamp comes from another run's clock
            hric.state.started_at = hric.clock()
        log = RunLog(
            self.log_dir,
            snapshot=lambda: asdict(hric.state),
            on_leaf=self.sm.hri.publish_display_step,
            step=self.step,
        )
        self.sm.manipulation.move_to_position("nav_pose")
        runner = TreeRunner(hric.build_tree(self.start_at), log, hric.out_of_time)
        runner.run(spin=lambda: rclpy.spin_once(self, timeout_sec=0.0))
        # Leaving mid-conversation without a goodbye is penalised
        hric.close()
        self.sm.hri.publish_display_step("end")
        CLog.fsm(self, "TIMER", f"Total {hric.elapsed():.1f}s — log in {log.dir}")
        for name, seconds in log.report():
            CLog.fsm(self, "TIMER", f"{name}: {seconds:.1f}s")


def main(args=None):
    rclpy.init(args=args)
    node = HRIC2027TM()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
