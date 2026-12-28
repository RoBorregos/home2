"""GPSR command categories that the fine-tuned interpreter (rbrgs) was not trained on: doors,
furniture and appliances, trash, pouring and chairs.

needs_extended() picks the commands that go to the general LLM, with EXTENDED_INSTRUCTION, and
complete_plan() fixes what the gripper needs whatever the LLM answered.

Framework-free like merger.py, so it can be tested with simple stand-ins.
"""

import re
from collections.abc import Sequence
from typing import Any

from task_manager.gpsr.merger import _GRIPPER_ACQUIRES, _GRIPPER_RELEASES, _kind

_TRASH = r"(?:trash|garbage|rubbish|waste|dust ?bin|bin\b)"
_EXTENDED = re.compile(
    r"\b(?:open|close|shut)\b"
    r"|\bpour"
    r"|\b(?:floor|ground)\b"
    r"|\b(?:throw|toss|discard|dispose)\b"
    rf"|\b(?:in|into|inside)\s+(?:the\s+)?(?:\w+\s+)?{_TRASH}"
    r"|\b(?:move|bring|take|push|pull|drag|slide|carry|put|place|get|relocate)\b.*\b(?:chair|stool)s?\b",
    re.IGNORECASE,
)

EXTENDED_CONTEXT = "The robot is at the start location, in front of the operator."

EXTENDED_INSTRUCTION = """Convert the command of a home robot into the list of actions it has to run. \
Reply only with a JSON object: {"commands": [<actions in order>]}

Actions:
{"action": "go_to", "location_to_go": "<room or furniture, or start_location for the operator>"}
{"action": "pick_object", "object_to_pick": "<object>"}
{"action": "pick_from_floor", "object_to_pick": "<object>"}
{"action": "place_object"}
{"action": "place_in_trash"}
{"action": "give_object"}
{"action": "pour_into", "object_to_pour": "<drink or food>", "container": "<cup, bowl, ...>"}
{"action": "operate_door", "door": "<which door>", "operation": "open" or "close"}
{"action": "operate_furniture", "furniture": "<furniture or appliance part>", "operation": "open" or "close"}
{"action": "grab_chair", "chair": "<which chair>"}
{"action": "release_chair"}
{"action": "find_person", "attribute_value": "<pose, gesture or clothes, or empty>"}
{"action": "find_person_by_name", "name": "<name>"}
{"action": "guide_person_to", "destination_room": "<place>"}
{"action": "follow_person_until", "destination": "<place, or cancelled>"}
{"action": "get_person_info", "info_type": "<pose, gesture, name, ...>"}
{"action": "count", "target_to_count": "<objects or persons>"}
{"action": "get_visual_info", "measure": "<biggest, thinnest, ...>", "object_category": "<category>"}
{"action": "answer_question"}
{"action": "say_with_context", "user_instruction": "<what to say>", "previous_command_info": ["<action that got the information>"]}

Rules:
- Use only names that are in the command. Do not add objects, places or people.
- Start with go_to the place of the first action, then go_to again each time the place changes.
- go_to only takes rooms and furniture, never an object: for "the plate on the shelf" go_to the shelf.
- operate_door is for doors between rooms, entrances and exits. Doors, drawers and lids of furniture \
and appliances use operate_furniture.
- An object that is on the floor uses pick_from_floor. Any other object uses pick_object.
- Something thrown away or put in a trash bin ends with go_to the bin and place_in_trash.
- To pour, pick the drink or food first, go_to the furniture where the container is, pour_into, and \
then place_object. If the command does not say where the drink or food is, go_to the container's \
furniture first and pick it there.
- To move a chair, go_to where it is now, grab_chair, go_to the destination, release_chair. \
"One of the desk chairs" is now at the desk. "Next to", "to" and "by" give the destination.

Examples:
Command: Open the entrance door
{"commands": [{"action": "go_to", "location_to_go": "entrance"}, \
{"action": "operate_door", "door": "entrance door", "operation": "open"}]}
Command: Close the washing machine
{"commands": [{"action": "go_to", "location_to_go": "washing machine"}, \
{"action": "operate_furniture", "furniture": "washing machine door", "operation": "close"}]}
Command: There is a can on the bedroom floor, throw it away
{"commands": [{"action": "go_to", "location_to_go": "bedroom"}, \
{"action": "pick_from_floor", "object_to_pick": "can"}, \
{"action": "go_to", "location_to_go": "trash bin"}, {"action": "place_in_trash"}]}
Command: Take the milk from the shelf and pour it into the bowl on the desk
{"commands": [{"action": "go_to", "location_to_go": "shelf"}, \
{"action": "pick_object", "object_to_pick": "milk"}, {"action": "go_to", "location_to_go": "desk"}, \
{"action": "pour_into", "object_to_pour": "milk", "container": "bowl"}, {"action": "place_object"}]}
Command: Pour the tea into the mug on the shelf
{"commands": [{"action": "go_to", "location_to_go": "shelf"}, \
{"action": "pick_object", "object_to_pick": "tea"}, \
{"action": "pour_into", "object_to_pour": "tea", "container": "mug"}, {"action": "place_object"}]}
Command: Put one of the desk chairs by the window
{"commands": [{"action": "go_to", "location_to_go": "desk"}, {"action": "grab_chair", "chair": "desk chair"}, \
{"action": "go_to", "location_to_go": "window"}, {"action": "release_chair"}]}

Command: """


def needs_extended(text: str) -> bool:
    """Whether ``text`` may be from a category that the fine-tuned interpreter does not know."""
    return bool(_EXTENDED.search(text))


def complete_plan(actions: Sequence[Any], place: Any, place_in_trash: Any) -> list[Any]:
    """``actions`` with the drop at a bin turned into place_in_trash, and a place_object after a
    pour that would leave the robot holding the container it poured from."""
    out: list[Any] = []
    location = ""
    for i, action in enumerate(actions):
        kind = _kind(action)
        if kind == "go_to":
            location = action.location_to_go or ""
        if kind == "place_object" and re.search(rf"\b{_TRASH}", location, re.IGNORECASE):
            action = place_in_trash
        out.append(action)
        if kind == "pour_into":
            grips = _GRIPPER_ACQUIRES | _GRIPPER_RELEASES | {"pour_into"}
            following = next((_kind(a) for a in actions[i + 1 :] if _kind(a) in grips), None)
            if following not in _GRIPPER_RELEASES | {"pour_into"}:
                out.append(place)
    return out
