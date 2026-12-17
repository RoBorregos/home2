"""GPSR plan as an on-screen checklist: one item per step with its status.

Published as a JSON list on GPSR_PLAN_TOPIC; the whole list is re-sent on
every change so a display started late still gets the full plan.
"""

import json
from collections.abc import Callable, Sequence
from typing import Any

from task_manager.gpsr.merger import PlanAction

PENDING, CURRENT, DONE, FAILED, SKIPPED = "pending", "current", "done", "failed", "skipped"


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
            key = (pa.source_cmd, pa.source_idx)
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
        key = (pa.source_cmd, pa.source_idx)
        if key not in self._items:
            return
        # Steps before this one: never ran -> skipped (fallback resume); still
        # current -> its handler raised, so it never reported back.
        for k, item in self._items.items():
            if k == key:
                break
            if item["status"] in (PENDING, CURRENT):
                item["status"] = SKIPPED if item["status"] == PENDING else FAILED
        self._items[key]["status"] = CURRENT

    def finish(self, pa: PlanAction, success: bool) -> None:
        item = self._items.get((pa.source_cmd, pa.source_idx))
        if item is not None:
            item["status"] = DONE if success else FAILED

    def close(self) -> None:
        """Batch over: nothing is running and nothing left will run."""
        for item in self._items.values():
            if item["status"] in (PENDING, CURRENT):
                item["status"] = SKIPPED if item["status"] == PENDING else FAILED

    def to_json(self) -> str:
        return json.dumps(list(self._items.values()))
