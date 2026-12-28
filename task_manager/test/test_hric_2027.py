"""HRIC 2027 tree with ROS and the robot mocked."""

import importlib.util
import json
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

ROOT = Path(__file__).parents[1]
MOCKED = (
    "rclpy rclpy.node rclpy.duration geometry_msgs geometry_msgs.msg tf2_ros tf2_geometry_msgs "
    "frida_constants frida_constants.manipulation_constants frida_constants.vision_constants "
    "frida_constants.navigation_constants "
    "frida_interfaces frida_interfaces.msg ament_index_python ament_index_python.packages "
    "task_manager.utils.colored_logger "
    "task_manager.utils.subtask_manager"
).split()


@pytest.fixture
def tm(monkeypatch):
    for name in MOCKED:
        monkeypatch.setitem(sys.modules, name, MagicMock())
    sys.modules["rclpy.node"].Node = object
    monkeypatch.syspath_prepend(str(ROOT))
    composite = ROOT / "task_manager" / "subtask_managers" / "composite_tasks.py"
    module = load(monkeypatch, "hric_2027", ROOT / "scripts" / "hric_2027_task_manager.py")
    module.CompositeTasks = load(monkeypatch, "composite_tasks", composite).CompositeTasks
    return module


def load(monkeypatch, name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    monkeypatch.setitem(sys.modules, name, module)
    spec.loader.exec_module(module)
    return module


AREAS = {
    "kitchen": {"safe_place": [0, 0], "polygon": [], "dinner_table": [1, 0], "sink": [2, 0]},
    "living_room": {"safe_place": [3, 4], "polygon": [], "sofa": [3, 5], "side_table": [3, 6]},
}
OBJECTS = {
    "categories": {"snack": ["pringles"]},
    "default_location": {"snack": ["living_room", "side_table"]},
}


class World:
    """Scripted guest: what is heard on each turn, what the LLM returns and a fake clock."""

    def __init__(self, tm, heard, llm, rooms=("kitchen",), **spec):
        self.tm, self.heard, self.llm = tm, list(heard), list(llm)
        self.now, self.said, self.prompts, self.cut_at = 0.0, [], [], ""
        point = SimpleNamespace(point=SimpleNamespace(x=0, y=0, z=1))
        ok = tm.OK
        self.sm = MagicMock()
        self.sm.nav.check_door.return_value = (ok, "")
        self.sm.nav.retrieve_areas.return_value = (ok, AREAS)
        self.sm.nav.move_to_location.return_value = (ok, "")
        self.sm.nav.approach_point.return_value = (ok, "")
        self.sm.nav.to_map_point.side_effect = lambda p: p
        self.sm.nav.get_area_for_point.return_value = (ok, {"area": ""})
        self.sm.nav.mock_data = False
        self.sm.vision.mock_data = False
        self.sm.vision.last_person_points = [point]
        self.sm.vision.count_by_gesture.side_effect = self.gesture
        self.sm.vision.get_person_name.return_value = (ok, "guest_1")
        self.sm.hri.objects_data = OBJECTS
        self.sm.hri.say.side_effect = self.say
        self.sm.hri.say_interruptible.side_effect = self.say_interruptible
        self.sm.hri.keywords_heard = set()
        self.sm.hri.last_clip_id = "clip1"
        self.sm.hri.hear.side_effect = self.hear
        self.sm.hri.answer_with_context.side_effect = self.answer
        node = MagicMock()
        node.get_clock().now = lambda: SimpleNamespace(nanoseconds=self.now * 1e9)
        sys.modules["rclpy"].spin_once.side_effect = self.spin
        self.sm.composite = tm.CompositeTasks(
            node, self.sm.vision, self.sm.nav, self.sm.manipulation, self.sm.hri
        )
        rules = json.loads((ROOT / "config/tasks/hric_2027.json").read_text())
        rules.update(rooms=list(rooms), **spec)
        self.hric = tm.HRIC(self.sm, rules, tm.HRICState(), None, clock=lambda: self.now)

    def spin(self, _node, timeout_sec):
        self.now += timeout_sec

    def gesture(self, _gesture):
        self.now += 2
        return self.tm.OK, 1

    def say(self, text, **_):
        self.now += len(text) / 15
        self.said.append(text)

    def say_interruptible(self, text, _keywords):
        """The guest says stop while Frida says the sentence with cut_at."""
        if self.cut_at and self.cut_at in text:
            start = text.rfind(". ", 0, text.index(self.cut_at)) + 1
            self.say(text[:start].strip())
            return self.tm.NOT_FOUND, text[start:].strip()
        self.say(text)
        return self.tm.OK, ""

    def hear(self, **_):
        self.now += 4
        text = self.heard.pop(0) if self.heard else ""
        return self.tm.OK, text, {}

    def answer(self, question, context):
        self.now += 1
        self.prompts.append((question, context))
        intent, reply = self.llm.pop(0)
        return self.tm.OK, json.dumps({"intent": intent, "reply": reply})

    def run(self, tmp_path):
        log = self.tm.RunLog(str(tmp_path), snapshot=lambda: {})
        runner = self.tm.TreeRunner(self.hric.build_tree(), log, self.hric.out_of_time)
        return runner.run()


def test_answers_checks_and_closes(tm, tmp_path):
    w = World(tm, ["Where are the snacks?"], [("answer", "At the side table.")])
    w.run(tmp_path)
    assert "At the side table." in w.said
    assert "Is there anything else I can help you with?" in w.said
    assert w.said[-1].startswith("Happy to help")
    assert w.hric.state.rooms[0].status == "done"
    assert [t.get("clip_id") for t in w.hric.state.turns[:2]] == ["clip1", None]
    assert "side table in the living room is next to the sofa" in w.prompts[0][1]
    assert "living room is about 5 meters away" in w.prompts[0][0]


def test_interruption_reaches_the_llm_once_and_keeps_context(tm, tmp_path):
    w = World(
        tm,
        ["What drinks are there?", "Tell me the food instead", "no thanks"],
        [
            ("answer", "We have coke. There is also orange juice."),
            ("answer", "We have noodles."),
            ("goodbye", ""),
        ],
    )
    w.cut_at = "orange juice"
    w.run(tmp_path)
    second, third = w.prompts[1][0], w.prompts[2][0]
    assert 'interrupted while saying: "There is also orange juice."' in second
    assert "What drinks are there?" in second
    assert "Frida to guest_1: We have coke." in second
    assert "interrupted while saying" not in third


def test_stop_alone_makes_frida_wait_for_the_guest(tm, tmp_path):
    w = World(
        tm,
        ["What drinks are there?", "stop", "The food instead"],
        [("answer", "We have coke."), ("answer", "We have noodles.")],
    )
    w.cut_at = "coke"
    w.run(tmp_path)
    assert "Go ahead, I'm listening." in w.said
    assert "We have noodles." in w.said


def test_listens_again_when_a_hear_ends_early(tm):
    w = World(tm, ["", "Where is the sofa?"], [])
    w.hric.state.requester = "guest_1"
    w.hric.state.started_at = 0.0
    w.hric.listen()
    assert w.hric.state.heard == "Where is the sofa?"


def test_two_guests_are_told_apart(tm, tmp_path):
    w = World(
        tm,
        ["Where can I get a drink?", "Where is the TV?", "Is it far?", "bye"],
        [("answer", "Kitchen."), ("answer", "Living room."), ("answer", "No."), ("goodbye", "")],
    )
    names = iter(["guest_1", "Unknown", "guest_1", "guest_1"])
    w.sm.vision.get_person_name.side_effect = lambda: (tm.OK, next(names))
    w.run(tmp_path)
    last = w.prompts[2][0]
    other, own = last.split("Conversation with guest_1, the guest speaking now:")
    assert "Where can I get a drink?" in own and "Where can I get a drink?" not in other
    assert "Where is the TV?" in other and "Where is the TV?" not in own
    assert last.endswith("from guest_1.")


def test_room_without_requester_is_retried_last(tm, tmp_path):
    w = World(tm, [], [], rooms=("kitchen", "living_room"))
    visited = []

    def go(room, _sub):
        visited.append(room)
        return tm.OK, ""

    w.sm.nav.move_to_location.side_effect = go

    def gesture(_gesture):
        w.now += 2
        return (tm.OK if len(visited) > 1 else tm.NOT_FOUND), 1

    w.sm.vision.count_by_gesture.side_effect = gesture
    w.run(tmp_path)
    assert visited == ["kitchen", "living_room", "kitchen"]
    assert [r.status for r in w.hric.state.rooms] == ["done", "done"]


def test_snapshot_continues_in_the_retry_phase(tm, tmp_path):
    w = World(tm, [], [], rooms=("kitchen", "living_room"))
    w.hric.state.rooms[0].status, w.hric.state.rooms[1].status = "done", "skipped"
    state = tm.HRICState.from_dict(json.loads(json.dumps(tm.asdict(w.hric.state))))
    hric = tm.HRIC(w.sm, w.hric.spec, state, None, clock=lambda: w.now)
    state.started_at = 0.0
    log = tm.RunLog(str(tmp_path), snapshot=lambda: {})
    tm.TreeRunner(hric.build_tree("retry"), log, hric.out_of_time).run()
    w.sm.nav.move_to_location.assert_called_once_with("living_room", "")
    assert [r.status for r in state.rooms] == ["done", "done"]


def test_silent_room_asks_for_a_raised_hand_and_fails(tm):
    w = World(tm, [], [])
    w.sm.vision.count_by_gesture.side_effect = lambda g: (w.gesture(g)[0] and tm.NOT_FOUND, 0)
    assert w.hric.find_requester() == tm.NOT_FOUND
    assert w.said == ["If you need help, please raise your hand."]


def test_approach_uses_the_nearest_person(tm):
    w = World(tm, [], [])
    far, near = (SimpleNamespace(point=SimpleNamespace(x=0, y=0, z=z)) for z in (3, 1))
    w.sm.vision.last_person_points = [far, near]
    assert w.hric.find_requester() == tm.OK
    w.hric.approach()
    w.sm.nav.approach_point.assert_called_once_with(near, standoff=1.0)


def test_ignores_people_seen_in_another_room(tm):
    w = World(tm, [], [])
    w.hric.state.room = "kitchen"
    other, here = (SimpleNamespace(point=SimpleNamespace(x=0, y=0, z=z)) for z in (1, 3))
    w.sm.vision.last_person_points = [other, here]
    rooms = {id(other): "living_room", id(here): "kitchen"}
    w.sm.nav.get_area_for_point.side_effect = lambda p: (tm.OK, {"area": rooms[id(p)]})
    assert w.hric.find_requester() == tm.OK
    assert w.hric.requester_point is here


@pytest.mark.parametrize("failures, status", [(1, "done"), (2, "done"), (4, "failed")])
def test_never_greets_without_reaching_the_guest(tm, tmp_path, failures, status):
    w = World(tm, [], [])
    results = iter([tm.NOT_FOUND] * failures)
    w.sm.nav.approach_point.side_effect = lambda *_, **__: (next(results, tm.OK), "")
    w.run(tmp_path)
    assert w.hric.state.rooms[0].status == status
    assert any("I'm Frida" in s for s in w.said) == (status == "done")
    # Two tries per visit; the second visit is the retry phase
    assert w.sm.nav.move_to_location.call_count == (1 if failures == 1 else 2)


@pytest.mark.parametrize(
    "answers, crossings, status",
    [
        (["blocked", "ok"], [False, False], "done"),  # they moved
        (["blocked", "blocked", "ok"], [False, False, True], "done"),  # they stayed
    ],
)
def test_asks_a_group_to_pass_before_going_through(tm, tmp_path, answers, crossings, status):
    w = World(tm, [], [])
    blocked = sys.modules["composite_tasks"].BLOCKED_BY_PEOPLE
    results = iter(answers)
    w.sm.nav.approach_point.side_effect = lambda *_, **__: (
        (tm.OK, "") if next(results, "ok") == "ok" else (tm.NOT_FOUND, blocked)
    )
    w.run(tmp_path)
    calls = w.sm.nav.approach_point.call_args_list[: len(answers)]
    assert [c.kwargs.get("allow_crossing", False) for c in calls] == crossings
    assert sum("may I pass" in s for s in w.said) == 1
    assert w.hric.state.rooms[0].status == status


def test_rooms_missing_in_the_map_are_reported_and_skipped(tm, tmp_path):
    w = World(tm, [], [], rooms=("laundry", "kitchen"))
    w.run(tmp_path)
    assert w.said[0] == "Warning, these rooms are not in my map: laundry."
    assert [r.status for r in w.hric.state.rooms] == ["failed", "done"]
    w.sm.nav.move_to_location.assert_called_once_with("kitchen", "")


def test_rooms_are_kept_if_the_map_does_not_answer(tm, tmp_path):
    w = World(tm, [], [])
    w.sm.nav.retrieve_areas.return_value = (tm.NOT_FOUND, "")
    w.run(tmp_path)
    assert w.hric.state.rooms[0].status == "done"


def test_talkative_guest_still_leaves_time_for_the_next_room(tm, tmp_path):
    w = World(
        tm,
        ["And another question?"] * 100,
        [("answer", "Yes.")] * 100,
        rooms=("kitchen", "living_room"),
        max_turns=100,
    )
    w.run(tmp_path)
    assert [r.status for r in w.hric.state.rooms] == ["done", "done"]
    assert w.said[-1].startswith("Happy to help")


def test_a_long_drive_does_not_cut_the_conversation(tm, tmp_path):
    w = World(
        tm,
        ["Where are the snacks?", "And the sofa?"],
        [("answer", "At the side table."), ("answer", "In the living room.")],
        rooms=("kitchen", "living_room"),
    )

    def drive(*_):
        w.now += 200 if w.now < 100 else 0
        return tm.OK, ""

    w.sm.nav.move_to_location.side_effect = drive
    w.run(tmp_path)
    first = w.said[: w.said.index("Happy to help. Have a nice day, goodbye!")]
    assert "In the living room." in first
    assert "Is there anything else I can help you with?" in first


def test_waits_for_the_answer_to_the_closing_check(tm):
    w = World(tm, [], [])
    state = w.hric.state
    state.started_at, state.room_deadline, w.now = 0.0, 10.0, 20.0
    assert w.hric.next_turn() is None
    state.silences = 1
    assert w.hric.next_turn() is not None


@pytest.mark.parametrize(
    "text, ambiguous",
    [
        ("What is on the table?", True),
        ("Where are the tables?", True),
        ("What is on the dinner table?", False),
        ("What is on the table in the kitchen?", False),
        ("Is the sofa comfortable?", False),
    ],
)
def test_ambiguity_note(tm, text, ambiguous):
    assert bool(tm.ambiguity_note(text, AREAS)) == ambiguous


@pytest.mark.parametrize("room", ["that room", "the room", "the other room"])
def test_that_room_is_ambiguous_until_a_room_is_named(tm, room):
    question = f"What furniture is in {room}?"
    assert room in tm.ambiguity_note(question, AREAS)
    assert not tm.ambiguity_note("What is in the living room?", AREAS)
    assert not tm.ambiguity_note(question, AREAS, "The snacks are in the living room.")


@pytest.mark.parametrize(
    "raw, expected",
    [
        (
            '```json\n{"intent": "clarify", "reply": "Which table?"}\n```',
            ("clarify", "Which table?"),
        ),
        ("The kitchen.", ("answer", "The kitchen.")),
        ('{"intent": broken}', ("answer", "")),
        ("", ("answer", "")),
    ],
)
def test_parse_reply(tm, raw, expected):
    assert tm.parse_reply(raw) == expected
