"""PPC help requests with ROS and the robot mocked."""

import importlib.util
import json
import sys
from pathlib import Path
from unittest.mock import MagicMock

import pytest

ROOT = Path(__file__).parents[1]
MOCKED = (
    "rclpy rclpy.node std_msgs std_msgs.msg ament_index_python ament_index_python.packages "
    "task_manager.utils.colored_logger task_manager.utils.subtask_manager task_manager.utils.task"
).split()
SPEC = json.loads((ROOT / "config/tasks/ppc.json").read_text())


@pytest.fixture
def tm(monkeypatch):
    for name in MOCKED:
        monkeypatch.setitem(sys.modules, name, MagicMock())
    sys.modules["rclpy.node"].Node = object
    monkeypatch.syspath_prepend(str(ROOT))
    path = ROOT / "scripts" / "pickandplace_task_manager.py"
    spec = importlib.util.spec_from_file_location("ppc_tm", path)
    module = importlib.util.module_from_spec(spec)
    monkeypatch.setitem(sys.modules, "ppc_tm", module)
    spec.loader.exec_module(module)
    return module


class World:
    """Records what the robot does in order; answers holds what the person says."""

    def __init__(self, tm, answers=(), spec=SPEC):
        self.tm, self.answers = tm, list(answers)
        self.did, self.now = [], 0.0
        self.sm = MagicMock()
        self.sm.hri.say.side_effect = self.say
        self.sm.hri.interpret_keyword.side_effect = self.listen
        self.sm.hri.deterministic_categorization.return_value = "dish"
        self.sm.composite.navigate_and_dock.side_effect = lambda p, **_: self.do(f"go {p}")
        self.sm.composite.pick_confirmed.side_effect = lambda n: self.do(f"pick {n}")
        self.sm.composite.pick_from_shelf.side_effect = lambda n: self.do(f"pick {n}")
        self.sm.manipulation.pour.side_effect = lambda n, *_, **__: self.do(f"pour {n}")
        self.sm.manipulation.place.side_effect = lambda **_: self.do("place")
        self.state = tm.PPCState(started_at=0.0)
        self.ppc = tm.PickAndPlace(self.sm, spec, self.state, None, clock=lambda: self.now)

    def do(self, what):
        self.did.append(what)
        return self.tm.OK

    def say(self, text, **_):
        if text in self.tm.HELP_REQUESTS.values():
            self.did.append("ask milk" if "milk" in text else "ask dishwasher")

    def listen(self, keywords, timeout, play_chime):
        answer = self.answers.pop(0) if self.answers else ""
        self.now += 1 if answer else timeout
        return (self.tm.OK if answer in keywords else self.tm.Status.TARGET_NOT_FOUND), answer

    def run(self, tmp_path, subtree):
        log = self.tm.RunLog(str(tmp_path), snapshot=lambda: {})
        return self.tm.TreeRunner(subtree, log).run()

    def clean(self, tmp_path, *names):
        for name in names:
            self.run(tmp_path, self.ppc.clean(self.tm.Item(name)))

    def serve_milk(self, tmp_path, bowl="placed"):
        self.ppc.find(self.state.breakfast, "bowl").status = bowl
        milk = self.ppc.find(self.state.breakfast, "milk")
        self.run(tmp_path, self.ppc.serve(milk))
        return milk


def test_dishwasher_help_is_asked_once_before_driving_there(tm, tmp_path):
    world = World(tm, ["yes"])
    world.clean(tmp_path, "plate", "cup")
    assert world.did == (
        ["go dinner_table", "pick plate", "ask dishwasher", "go dishwasher", "place"]
        + ["go dinner_table", "pick cup", "go dishwasher", "place"]
    )


def test_no_dishwasher_help_for_other_destinations(tm, tmp_path):
    world = World(tm)
    world.sm.hri.deterministic_categorization.return_value = "fruit"
    world.clean(tmp_path, "apple")
    assert "go trashbin" in world.did and "ask dishwasher" not in world.did


def test_milk_help_is_asked_at_the_table_before_pouring(tm, tmp_path):
    world = World(tm, ["yes"])
    assert world.serve_milk(tmp_path).status == "placed"
    assert world.did == (
        ["go cabinet", "pick milk", "go dinner_table", "ask milk", "pour milk", "place"]
    )


def test_no_milk_help_without_a_bowl_to_pour_into(tm, tmp_path):
    world = World(tm)
    world.serve_milk(tmp_path, bowl="skipped")
    assert "ask milk" not in world.did and "pour milk" not in world.did


@pytest.mark.parametrize("answers", [[], ["no"], ["", "no", "", "no"]])
def test_without_a_yes_it_asks_once_and_continues_at_the_timeout(tm, tmp_path, answers):
    world = World(tm, answers)
    world.clean(tmp_path, "plate")
    assert world.did[-3:] == ["ask dishwasher", "go dishwasher", "place"]
    assert world.did.count("ask dishwasher") == 1
    silence = SPEC["help_timeout_s"]["dishwasher"]
    assert world.now == silence + (SPEC["help_extra_after_no_s"] if answers else 0)


@pytest.mark.parametrize("answer", ["no", ""])
def test_a_later_yes_ends_the_wait_early(tm, tmp_path, answer):
    world = World(tm, [answer, "yes"])
    world.serve_milk(tmp_path)
    assert world.did[-3:] == ["ask milk", "pour milk", "place"]
    assert world.now < SPEC["help_timeout_s"]["milk"]


def test_a_failing_speech_stack_does_not_stop_the_task(tm, tmp_path):
    world = World(tm)
    world.sm.hri.interpret_keyword.side_effect = RuntimeError("no speech")
    assert world.serve_milk(tmp_path).status == "placed"
    assert "pour milk" in world.did


def test_a_spec_without_help_asks_nothing(tm, tmp_path):
    world = World(tm, spec={k: v for k, v in SPEC.items() if k != "help_timeout_s"})
    world.clean(tmp_path, "plate")
    world.serve_milk(tmp_path)
    assert not [d for d in world.did if d.startswith("ask")]
