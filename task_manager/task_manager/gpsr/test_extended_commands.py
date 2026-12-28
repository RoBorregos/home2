"""Run with: cd task_manager && python3 -m pytest task_manager/gpsr/test_extended_commands.py"""

import importlib
import sys
from types import ModuleType, SimpleNamespace
from unittest.mock import MagicMock

import pytest

from task_manager.gpsr.command_change import replan
from task_manager.gpsr.extended_commands import complete_plan, needs_extended
from task_manager.gpsr.merger import merge
from task_manager.utils.status import Status

OK = Status.EXECUTION_SUCCESS


def act(kind, **fields):
    return SimpleNamespace(action=kind, **fields)


def go(place):
    return act("go_to", location_to_go=place)


def pick(obj):
    return act("pick_object", object_to_pick=obj)


PLACE, TRASH, GIVE = act("place_object"), act("place_in_trash"), act("give_object")
RELEASE = act("release_chair")
COUNT = [go("bedroom"), act("count", target_to_count="drinks")]
CHAIR = [go("dining table"), act("grab_chair", chair="chair"), go("sofa"), RELEASE]
POUR = act("pour_into", object_to_pour="juice", container="cup")
DOOR = [go("entrance"), act("operate_door", door="entrance door", operation="open")]


def kinds(actions):
    return [getattr(a, "action", a) for a in actions]


def plan_of(commands, **kwargs):
    plan = merge([SimpleNamespace(commands=c) for c in commands], **kwargs)
    return [(a.source_cmd, a.action.action) for a in plan.actions]


@pytest.mark.parametrize(
    "text",
    [
        "Open the entrance door",
        "Close the washing-machine door",
        "Pick up the milk from the floor in the kitchen and put it in the trash bin",
        "throw away the can that is in the office",
        "Pour the orange juice into the cup on the dining table",
        "Move one of the dining table chairs next to the sofa",
    ],
)
def test_new_categories_use_the_general_llm(text):
    assert needs_extended(text)


@pytest.mark.parametrize(
    "text",
    [
        "Find the person in the living room and tell them what day it is",
        "Tell me how many drinks are on the kitchen table",
        "Find Alex in the kitchen and guide them to the entrance",
        "Bring the cereal box from the kitchen counter to the dining table",
        "tell me what gesture the person near the waste basket is making",
    ],
)
def test_known_categories_stay_in_the_fine_tuned_interpreter(text):
    assert not needs_extended(text)


def test_place_at_the_bin_becomes_place_in_trash():
    plan = complete_plan([go("kitchen"), pick("can"), go("trash bin"), PLACE], PLACE, TRASH)
    assert kinds(plan)[-1] == "place_in_trash"
    plan = complete_plan([go("kitchen"), pick("can"), go("cabinet"), PLACE], PLACE, TRASH)
    assert kinds(plan)[-1] == "place_object"


def test_pour_does_not_leave_the_object_in_the_gripper():
    start = [go("kitchen"), pick("juice"), go("table"), POUR]
    assert kinds(complete_plan(start, PLACE, TRASH))[-2:] == ["pour_into", "place_object"]
    assert complete_plan([*start, PLACE], PLACE, TRASH) == [*start, PLACE]
    assert complete_plan([*start, GIVE], PLACE, TRASH) == [*start, GIVE]


def test_no_detours_while_a_chair_is_moved():
    spots = {"dining table": (0, 0), "bedroom": (1, 0), "sofa": (2, 0)}
    plan = plan_of([CHAIR, COUNT], locator=spots.get, origin=(0, 0))
    moving = [cmd for cmd, _ in plan]
    assert moving in ([0] * 4 + [1] * 2, [1] * 2 + [0] * 4)


def test_travel_after_a_chair_starts_at_its_destination():
    spots = {"dining table": (0, 0), "sofa": (10, 0), "near": (1, 0), "far": (11, 0)}
    near, far = [go("near"), COUNT[1]], [go("far"), COUNT[1]]
    plan = plan_of([CHAIR, far, near], locator=spots.get, origin=(1, 0))
    assert [cmd for cmd, kind in plan if kind != "go_to"] == [2, 0, 0, 1]


def test_a_door_waits_until_the_gripper_is_free():
    spots = {"kitchen": (0, 0), "entrance": (1, 0), "bedroom": (2, 0)}
    bring = [go("kitchen"), pick("coke"), go("bedroom"), PLACE]
    plan = [k for _, k in plan_of([bring, DOOR], locator=spots.get, origin=(0, 0))]
    assert plan.index("operate_door") > plan.index("place_object")


def test_new_chair_destination_mid_run_keeps_the_chair():
    new = [*CHAIR[:2], go("window"), RELEASE]
    _, _, plan = replan([CHAIR], {(0, 0), (0, 1)}, (0, 1), 0, new, PLACE)
    assert [a.action.action for a in plan.actions] == ["go_to", "release_chair"]
    assert plan.actions[0].action.location_to_go == "window"


def test_new_trash_item_mid_run_puts_the_first_one_back():
    can, cup = (act("pick_from_floor", object_to_pick=o) for o in ("can", "cup"))
    old, new = ([go("kitchen"), item, go("trash bin"), TRASH] for item in (can, cup))
    _, _, plan = replan([old], {(0, 0), (0, 1)}, (0, 1), 0, new, PLACE)
    assert [a.action.action for a in plan.actions] == [
        "place_object",
        "pick_from_floor",
        "go_to",
        "place_in_trash",
    ]


@pytest.fixture
def tasks(monkeypatch):
    """The real GPSRSingleTask, with ROS and the generated BAML client replaced."""
    for name in (
        "frida_constants",
        "frida_constants.hri_constants",
        "frida_constants.vision_constants",
        "task_manager.utils.baml_client",
        "task_manager.utils.baml_client.types",
        "task_manager.utils.grasp_confirmation",
        "task_manager.utils.shelf_pick_logic",
    ):
        monkeypatch.setitem(sys.modules, name, MagicMock())
    generic = ModuleType("generic_tasks")
    generic.GenericTask = type(
        "GenericTask", (), {"__init__": lambda self, sm: setattr(self, "subtask_manager", sm)}
    )
    monkeypatch.setitem(sys.modules, "task_manager.subtask_managers.generic_tasks", generic)
    module_name = "task_manager.subtask_managers.gpsr_single_tasks"
    monkeypatch.delitem(sys.modules, module_name, raising=False)
    module = importlib.import_module(module_name)
    monkeypatch.delitem(sys.modules, module_name)
    sm = MagicMock()
    sm.hri.confirm.return_value = (OK, "yes")
    sm.hri.find_closest.return_value = (OK, SimpleNamespace(results=["mug"]))
    sm.vision.detect_objects.return_value = (OK, ["a detection"])
    sm.manipulation.pour.return_value = OK
    sm.manipulation.place.return_value = OK
    return module.GPSRSingleTask(sm)


@pytest.mark.parametrize(
    "seen, answers, expected",
    [
        ((OK, "Open."), ["yes"], OK),
        ((OK, "Closed"), ["yes", "yes"], OK),
        ((OK, "Closed"), ["yes", "no"], Status.EXECUTION_ERROR),
        (Status.EXECUTION_ERROR, ["yes"], OK),  # vision is down: the person decides
        ((OK, "Open."), [""], Status.EXECUTION_ERROR),
    ],
)
def test_help_with_a_door_is_checked(tasks, seen, answers, expected):
    sm = tasks.subtask_manager
    sm.vision.moondream_query.return_value = seen
    sm.hri.confirm.side_effect = [(OK, a) for a in answers]
    assert tasks.operate_door(DOOR[1])[0] == expected
    assert sm.hri.confirm.call_count == len(answers)


def test_pour_uses_the_detected_container_and_the_held_object(tasks):
    assert tasks.pour_into(POUR)[0] == OK
    tasks.subtask_manager.manipulation.pour.assert_called_once_with(
        "juice", "mug", object_already_grasped=True
    )
    tasks.subtask_manager.vision.detect_objects.return_value = (OK, [])
    assert tasks.pour_into(POUR)[0] == Status.TARGET_NOT_FOUND


def test_trash_uses_the_bin_place(tasks):
    assert tasks.place_in_trash(TRASH)[0] == OK
    tasks.subtask_manager.manipulation.place.assert_called_once_with(is_trash=True)


def test_putting_a_chair_back_does_not_move_the_arm(tasks):
    assert tasks.grab_chair(CHAIR[1])[0] == OK
    assert tasks.place_object(PLACE)[0] == OK
    tasks.subtask_manager.manipulation.place.assert_not_called()
    tasks.place_object(PLACE)
    tasks.subtask_manager.manipulation.place.assert_called_once()
