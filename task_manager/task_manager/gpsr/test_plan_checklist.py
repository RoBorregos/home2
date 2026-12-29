"""Self-check for PlanChecklist: python3 -m pytest task_manager/gpsr/test_plan_checklist.py"""

import json
from types import SimpleNamespace

from task_manager.gpsr.merger import PlanAction
from task_manager.gpsr.plan_checklist import (
    CURRENT,
    DONE,
    FAILED,
    PENDING,
    SKIPPED,
    PlanChecklist,
)


def _pa(cmd, idx, action):
    return PlanAction(SimpleNamespace(action=action), cmd, idx, None, False, False)


def _statuses(c):
    return [(i["cmd"], i["step"], i["status"]) for i in json.loads(c.to_json())]


def test_interleaved_then_fallback():
    go0, pick0, go1, say1 = (
        _pa(0, 0, "go_to"),
        _pa(0, 1, "pick_object"),
        _pa(1, 0, "go_to"),
        _pa(1, 1, "say_with_context"),
    )
    c = PlanChecklist(lambda a: a.action.replace("_", " "))
    c.reset([go0, go1, say1, pick0])  # interleaved order
    c.start(go0)
    c.finish(go0, True)
    c.start(go1)
    c.finish(go1, True)
    c.start(say1)  # global timeout interrupts it: never finishes
    assert _statuses(c)[2] == (2, "say_with_context", CURRENT)

    c.reset([go0, pick0, go1, say1])  # sequential fallback re-lists by command
    assert _statuses(c) == [
        (1, "go_to", DONE),
        (1, "pick_object", PENDING),
        (2, "go_to", DONE),
        (2, "say_with_context", FAILED),
    ]
    c.start(say1)  # pick0 was skipped over
    assert [s for *_, s in _statuses(c)] == [DONE, SKIPPED, DONE, CURRENT]
    c.finish(say1, False)
    assert _statuses(c)[3][2] == FAILED


def test_raised_handler_and_batch_end():
    a, b, c = _pa(0, 0, "go_to"), _pa(0, 1, "pick_object"), _pa(1, 0, "count")
    cl = PlanChecklist(lambda x: "", first_cmd=3)  # second batch starts at command 3
    cl.reset([a, b, c])
    cl.start(a)  # handler raises: no finish()
    cl.start(c)  # b never ran
    assert [s for *_, s in _statuses(cl)] == [FAILED, SKIPPED, CURRENT]
    cl.close()
    assert _statuses(cl) == [
        (3, "go_to", FAILED),
        (3, "pick_object", SKIPPED),
        (4, "count", FAILED),
    ]
