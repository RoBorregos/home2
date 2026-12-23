"""Run with: cd task_manager && python3 -m pytest task_manager/gpsr/test_command_change.py"""

from types import SimpleNamespace

import pytest

pytest.importorskip("py_trees")

from task_manager.gpsr.bt_builder import build_tree  # noqa: E402
from task_manager.gpsr.command_change import parse_change, replan  # noqa: E402
from task_manager.gpsr.merger import merge  # noqa: E402
from task_manager.utils.status import Status  # noqa: E402


def go(place):
    return SimpleNamespace(action="go_to", location_to_go=place)


def pick(obj):
    return SimpleNamespace(action="pick_object", object_to_pick=obj)


def count(target):
    return SimpleNamespace(action="count", target_to_count=target)


def find(name):
    return SimpleNamespace(action="find_person_by_name", name=name)


def info(kind):
    return SimpleNamespace(action="get_person_info", info_type=kind)


GIVE = SimpleNamespace(action="give_object")
PLACE = SimpleNamespace(action="place_object")
BRING = [go("kitchen"), pick("coke"), go("start_location"), GIVE]
COUNT = [go("bedroom"), count("drinks")]


def show(actions):
    return [" ".join(str(v) for v in vars(a.action).values()) for a in actions]


def change(commands, done, last, changed, new, **kwargs):
    commands, new_done, plan = replan(commands, set(done), last, changed, new, PLACE, **kwargs)
    # Every step must point to its action in the updated commands
    for step in plan.actions:
        assert commands[step.source_cmd][step.source_idx] is step.action
        assert (step.source_cmd, step.source_idx) not in new_done or step.action.action == "go_to"
    return show(plan.actions)


def test_change_before_the_pick_does_not_drive_again():
    new = [go("Kitchen"), pick("milk"), go("start_location"), GIVE]
    assert change([BRING], [(0, 0)], (0, 0), 0, new) == [
        "pick_object milk",
        "go_to start_location",
        "give_object",
    ]


def test_wrong_object_in_hand_is_put_back_first():
    new = [go("kitchen"), pick("milk"), go("start_location"), GIVE]
    assert change([BRING], [(0, 0), (0, 1)], (0, 1), 0, new) == [
        "place_object",
        "pick_object milk",
        "go_to start_location",
        "give_object",
    ]


def test_wrong_object_is_taken_back_if_the_robot_already_left():
    new = [go("bedroom"), pick("milk"), go("start_location"), GIVE]
    assert change([BRING], [(0, 0), (0, 1), (0, 2)], (0, 2), 0, new) == [
        "go_to kitchen",
        "place_object",
        "go_to bedroom",
        "pick_object milk",
        "go_to start_location",
        "give_object",
    ]


def test_new_destination_keeps_the_object():
    new = [go("kitchen"), pick("coke"), go("living room"), find("Alex"), GIVE]
    assert change([BRING], [(0, 0), (0, 1)], (0, 1), 0, new) == [
        "go_to living room",
        "find_person_by_name Alex",
        "give_object",
    ]


def test_other_commands_do_not_pick_while_holding():
    other = [go("office"), pick("apple"), go("sofa"), PLACE]
    new = [go("kitchen"), pick("coke"), go("bedroom"), PLACE]
    places = {"office": (1, 0), "sofa": (2, 0), "bedroom": (9, 0), "kitchen": (0, 0)}
    plan = change(
        [other, BRING], [(1, 0), (1, 1)], (1, 1), 1, new, locator=places.get, origin=(0, 0)
    )
    assert plan[:2] == ["go_to bedroom", "place_object"]
    assert plan[2:] == ["go_to office", "pick_object apple", "go_to sofa", "place_object"]


def test_unfinished_step_with_a_person_goes_first():
    ask = [go("sofa"), find("Alex"), info("pose"), go("start_location"), count("x")]
    new = [go("kitchen"), count("fruits")]
    plan = change([COUNT, ask], [(1, 0), (1, 1)], (1, 1), 0, new)
    assert plan[0] == "get_person_info pose"
    assert plan.count("find_person_by_name Alex") == 0
    assert "count fruits" in plan and "count drinks" not in plan


def test_finished_commands_do_not_run_again():
    new = [go("kitchen"), pick("milk"), go("start_location"), GIVE]
    plan = change([COUNT, BRING], [(0, 0), (0, 1)], (0, 1), 1, new)
    assert show(merge([SimpleNamespace(commands=new)]).actions) == plan


def test_go_to_dropped_by_the_plan_counts_as_done():
    # The plan went from one command to the other without leaving the kitchen
    counting = [go("kitchen"), count("drinks"), go("start_location"), count("x")]
    new = [go("kitchen"), pick("milk"), go("start_location"), GIVE]
    plan = change([BRING, counting], [(1, 0), (1, 1)], (1, 1), 0, new)
    assert plan.count("count drinks") == 0
    assert plan.index("pick_object milk") < plan.index("give_object")


def test_two_changes_in_a_row_stay_consistent():
    milk = [go("kitchen"), pick("milk"), go("start_location"), GIVE]
    commands, done, _ = replan([BRING], {(0, 0), (0, 1)}, (0, 1), 0, milk, PLACE)
    assert show([SimpleNamespace(action=a) for a in commands[0]])[1:3] == [
        "go_to kitchen",
        "place_object",
    ]
    assert done == {(0, 0)}


@pytest.mark.parametrize("fallback", [False, True])
def test_paused_tree_starts_nothing_and_then_goes_on(fallback):
    ran, paused = [], []

    class Handlers:
        def go_to(self, a):
            ran.append(a.location_to_go)
            if a.location_to_go == "kitchen":
                paused.append(True)
            return Status.EXECUTION_SUCCESS, ""

        def pick_object(self, a):
            ran.append(a.object_to_pick)
            return Status.EXECUTION_SUCCESS, ""

        def give_object(self, a):
            ran.append("give")
            return Status.EXECUTION_SUCCESS, ""

    plan = merge([SimpleNamespace(commands=BRING)])
    if fallback:
        plan.actions = [plan.actions[1]]
        plan.actions[0].action = SimpleNamespace(action="unknown")
        plan.fallback = merge([SimpleNamespace(commands=BRING)]).fallback
    root = build_tree(plan, [Handlers()], should_pause=lambda: bool(paused))
    for _ in range(6):
        root.tick_once()
    assert ran == ["kitchen"] and root.status.name == "RUNNING"
    paused.clear()
    root.tick_once()
    assert ran == ["kitchen", "coke", "start_location", "give"]
    assert root.status.name == "SUCCESS"


TEXTS = ["bring me the coke", "count the drinks"]


@pytest.mark.parametrize(
    "raw, heard, expected",
    [
        ('{"command": 1, "new_command": "bring me the milk"}', "milk", (0, "bring me the milk")),
        (
            '{"command": 1, "new_command": "bring me the milk"}',
            "the milks",
            (0, "bring me the milk"),
        ),
        (
            '```json\n{"command": "2", "new_command": "count the fruits"}```',
            "I meant fruits",
            (1, "count the fruits"),
        ),
        ('{"command": 1, "new_command": "bring me the water"}', "I want to change it", None),
        ('{"command": 0, "new_command": ""}', "never mind", None),
        ('{"command": 3, "new_command": "dance"}', "dance", None),
        ('{"command": 1, "new_command": "Bring me the coke."}', "the coke", None),
        ('{"command": null}', "milk", None),
        ("I do not know", "milk", None),
        ("", "milk", None),
    ],
)
def test_parse_change(raw, heard, expected):
    assert parse_change(raw, TEXTS, heard) == expected
