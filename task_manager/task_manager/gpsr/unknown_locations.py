"""Ask the operator again for the places of a command that do not match any place in the map."""

from typing import Any, Sequence

from task_manager.utils.status import Status

LOCATION_FIELDS = ("location_to_go", "destination_room", "destination")
NOT_PLACES = ("", "start_location", "cancelled", "canceled")


def resolve_unknown_locations(commands: Sequence[Any], hri) -> None:
    """Replace each unknown place with the operator's answer, asking once per place."""
    answers = {}
    for command in commands:
        for field in LOCATION_FIELDS:
            name = getattr(command, field, None)
            if not isinstance(name, str) or name.lower() in NOT_PLACES:
                continue
            if name not in answers:
                answers[name] = _ask(name, hri) if hri.is_location_unknown(name) else name
            setattr(command, field, answers[name])


def _ask(name: str, hri) -> str:
    status, place = hri.ask_and_confirm(
        question=f"I do not know where the {name} is. Which place do you mean?",
        query="location",
        context="The user was asked which place they mean. We want to infer the location from the response",
        retries=2,
    )
    if status == Status.EXECUTION_SUCCESS and place and not hri.is_location_unknown(place):
        return place
    hri.say("I am sorry, I do not know that place, so I will skip it.")
    return name
