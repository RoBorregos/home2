"""Dynamic Command Adaptation: change one element of a command while the plan runs.

The LLM rewrites the spoken command with the requested change, the normal interpreter turns it
into actions, and replan() keeps what is already done and merges what is left. An object that
was picked and is no longer needed is put back where it was taken from.

Framework-free like merger.py, so it can be tested with simple stand-ins.
"""

import json
import re
from collections.abc import Sequence
from difflib import get_close_matches
from types import SimpleNamespace
from typing import Any

from task_manager.gpsr.merger import (
    _GRIPPER_ACQUIRES,
    _GRIPPER_RELEASES,
    InterleavedPlan,
    Locator,
    PlanAction,
    _kind,
    _to_plan_action,
    merge,
)

Key = tuple[int, int]  # (source_cmd, source_idx)

CHANGE_INSTRUCTION = """A robot is executing the numbered commands of the context. The operator just \
interrupted it to change one element of one command, such as the object, person, place or furniture.
Reply only with a JSON object: {"command": <number>, "new_command": "<the whole command, rewritten>"}
- Pick the command that has the element being changed. If several do, pick the one being executed.
- Rewrite that command with only the requested change. Keep the rest of its words and all its steps.
- The place of a person, the place of an object and the destination are different elements.
- The request may have small transcription errors.
- If the request does not say what to change it to, reply {"command": 0, "new_command": ""}.
The operator said: """


def describe_commands(texts: Sequence[str], active: int) -> str:
    """Numbered commands for the LLM context."""
    lines = [f"{i + 1}. {text}" for i, text in enumerate(texts)]
    return "\n".join([*lines, f"The robot is now executing command {active + 1}."])


def parse_change(raw: str, texts: Sequence[str], heard: str) -> tuple[int, str] | None:
    """(command index, new command) from the LLM reply, or None if there is no usable change."""
    match = re.search(r"\{.*\}", raw or "", re.DOTALL)
    try:
        data = json.loads(match.group()) if match else {}
        cmd, text = int(data.get("command") or 0) - 1, str(data.get("new_command") or "").strip()
    except (ValueError, TypeError):
        return None
    if not 0 <= cmd < len(texts) or not text or _words(text) == _words(texts[cmd]):
        return None
    added = set(_words(text)) - set(_words(texts[cmd]))
    if added and not any(get_close_matches(w, _words(heard), cutoff=0.7) for w in added):
        # Nothing new comes from the operator: the LLM made it up
        return None
    return cmd, text


def _words(text: Any) -> list[str]:
    return re.findall(r"\w+", str(text).lower().replace("_", " "))


def _same(a: Any, b: Any) -> bool:
    va, vb = vars(a), vars(b)
    return va.keys() == vb.keys() and all(_words(va[k]) == _words(vb[k]) for k in va)


def _segments(actions: Sequence[Any]) -> list[list[int]]:
    """Indices grouped in runs that start at each go_to."""
    out: list[list[int]] = []
    for i, action in enumerate(actions):
        if not out or _kind(action) == "go_to":
            out.append([])
        out[-1].append(i)
    return out


def _is_go_to(actions: Sequence[Any], i: int) -> bool:
    return _kind(actions[i]) == "go_to"


def _done_indices(actions: Sequence[Any], done: set[int]) -> set[int]:
    """The plan drops a go_to to the place where the robot already is, so it never reports back:
    it counts as done once a step after it is."""
    out = set(done)
    for seg in _segments(actions):
        if any(i in done for i in seg):
            out.add(seg[0])
    return out


def _held_pick(actions: Sequence[Any], done: set[int]) -> int | None:
    """Index of the pick whose object is still in the gripper."""
    held = None
    for i in sorted(done):
        if _kind(actions[i]) in _GRIPPER_ACQUIRES:
            held = i
        elif _kind(actions[i]) in _GRIPPER_RELEASES:
            held = None
    return held


def _apply_change(
    old: Sequence[Any], new: Sequence[Any], done: set[int], last: int | None, place: Any
) -> tuple[list[Any], set[int], int | None, bool]:
    """(actions, done, last, whether it starts by putting an object back) after the change."""
    kept = 0
    while kept < min(len(old), len(new)) and kept in done and _same(old[kept], new[kept]):
        kept += 1
    held = _held_pick(old, done)
    if held is None or held < kept:
        last = last if last is not None and last < kept else None
        return list(new), set(range(kept)), last, False
    source = next(seg for seg in _segments(old) if held in seg)
    return_to = [old[source[0]]] if _is_go_to(old, source[0]) else []
    actions = [*new[:kept], *return_to, place, *new[kept:]]
    # Still in front of the place it was picked from
    last = kept if last in source else None
    return actions, set(range(kept)), last, True


def replan(
    commands: Sequence[Sequence[Any]],
    done: set[Key],
    last: Key | None,
    changed: int,
    new_actions: Sequence[Any],
    place: Any,
    locator: Locator | None = None,
    origin: tuple[float, float] | None = None,
) -> tuple[list[list[Any]], set[Key], InterleavedPlan]:
    """Plan for what is left once command ``changed`` becomes ``new_actions``.

    ``commands`` are the action lists of the batch, ``done`` the steps that will not run again,
    ``last`` the last step that ran (where the robot is) and ``place`` a place_object action.
    Returns the updated commands and done steps, which are the input of a later replan, and the plan.
    """
    commands = [list(c) for c in commands]
    done_by_cmd = [
        _done_indices(actions, {i for cmd, i in done if cmd == c})
        for c, actions in enumerate(commands)
    ]
    here = [last[1] if last and last[0] == c else None for c in range(len(commands))]
    commands[changed], done_by_cmd[changed], here[changed], put_back = _apply_change(
        commands[changed], new_actions, done_by_cmd[changed], here[changed], place
    )
    held = [_held_pick(a, d) is not None for a, d in zip(commands, done_by_cmd)]
    held[changed] = held[changed] or put_back
    holder = held.index(True) if True in held else None

    head: list[PlanAction] = []
    rest: list[list[int]] = []
    for c, actions in enumerate(commands):
        left: list[int] = []
        for seg in _segments(actions):
            pending = [i for i in seg if i not in done_by_cmd[c]]
            steps = [i for i in pending if not _is_go_to(actions, i)]
            if not pending:
                continue
            grips = {_kind(actions[i]) for i in steps} & (_GRIPPER_ACQUIRES | _GRIPPER_RELEASES)
            if here[c] in seg and steps and (holder in (None, c) or not grips):
                # The robot is already there, maybe in front of a person: finish this first
                head = [_to_plan_action(actions[i], c, i) for i in steps]
            elif steps and _is_go_to(actions, seg[0]):
                left += [seg[0], *steps]
            else:
                left += pending
        rest.append(left)

    for step in head:
        if step.requires_gripper:
            holder = step.source_cmd
        elif step.releases_gripper:
            holder = None

    plan = merge(
        [SimpleNamespace(commands=[commands[c][i] for i in left]) for c, left in enumerate(rest)],
        locator=locator,
        origin=origin,
        holder=holder,
    )
    for step in [*plan.actions, *(s for per_cmd in plan.fallback for s in per_cmd)]:
        step.source_idx = rest[step.source_cmd][step.source_idx]
    if head:
        plan.actions[:0] = head
        plan.fallback[head[0].source_cmd][:0] = head
    new_done = {(c, i) for c, indices in enumerate(done_by_cmd) for i in indices}
    return commands, new_done, plan
