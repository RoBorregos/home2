"""GPSR plan checklist for the robot's display.

What it does
    Keeps one entry per step of the GPSR plan (e.g. "C1 pick the apple") with
    its status, and turns the whole list into JSON for the display. The task
    manager calls start()/finish() as the behaviour tree runs each step, and
    reset() when the plan is (re)built: the merged plan, or the sequential
    fallback after it gives up.

Why it is needed
    The display used to receive only "executing:<action>", so someone who did
    not hear the commands could not tell what the robot is doing, for which
    command, or what comes next. The whole list is re-sent on every change, so
    a display started mid-run still gets the full plan.

Extending it
    - New status: add a constant below and use it in a method; give it an icon
      and color in GPSR_PLAN_STATUS (hri/packages/display/scripts/display_ui.py).
    - New field per step: add it to the entry built in reset(); the display
      reads entries by key and ignores keys it does not know.
"""

import json
from collections.abc import Callable, Sequence
from typing import Any

from task_manager.gpsr.merger import PlanAction

# Step statuses, as sent to the display.
PENDING = "pending"  # not started yet
CURRENT = "current"  # running now
DONE = "done"  # finished successfully
FAILED = "failed"  # finished with an error, or never reported back
SKIPPED = "skipped"  # never ran: passed over, or the batch ended first


def _key(pa: PlanAction) -> tuple[int, int]:
    """Identifies a step across the merged plan and the sequential fallback."""
    return (pa.source_cmd, pa.source_idx)


def _settle(item: dict) -> None:
    """A step that can no longer run: pending -> skipped, current -> failed."""
    if item["status"] in (PENDING, CURRENT):
        item["status"] = SKIPPED if item["status"] == PENDING else FAILED


class PlanChecklist:
    def __init__(self, describe: Callable[[Any], str], first_cmd: int = 1):
        self._describe = describe  # action -> short human text, e.g. "pick the apple"
        self._first_cmd = first_cmd  # display number of source_cmd 0 (later batches)
        self._items: dict[tuple[int, int], dict] = {}

    def reset(self, actions: Sequence[PlanAction]) -> None:
        """Show ``actions`` in this order, keeping the status of steps already seen
        (the sequential fallback re-lists steps the interleaved branch finished)."""
        old = self._items
        self._items = {}
        for pa in actions:
            key = _key(pa)
            status = old[key]["status"] if key in old else PENDING
            if status == CURRENT:  # interrupted when the interleaved branch gave up
                status = FAILED
            self._items[key] = {
                "step": getattr(pa.action, "action", "?"),
                "target": self._describe(pa.action),
                "cmd": pa.source_cmd + self._first_cmd,
                "status": status,
            }

    def start(self, pa: PlanAction) -> None:
        """Mark ``pa`` as running. Steps before it can no longer run: never ran ->
        skipped (fallback resume); still current -> its handler raised."""
        key = _key(pa)
        if key not in self._items:
            return
        for k, item in self._items.items():
            if k == key:
                break
            _settle(item)
        self._items[key]["status"] = CURRENT

    def finish(self, pa: PlanAction, success: bool) -> None:
        """Record the outcome of ``pa``."""
        item = self._items.get(_key(pa))
        if item is not None:
            item["status"] = DONE if success else FAILED

    def close(self) -> None:
        """Batch over: nothing is running and nothing left will run."""
        for item in self._items.values():
            _settle(item)

    def to_json(self) -> str:
        """The list the display shows, in plan order."""
        return json.dumps(list(self._items.values()))
