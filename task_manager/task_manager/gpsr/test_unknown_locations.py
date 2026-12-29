"""Run: python3 -m pytest task_manager/gpsr/test_unknown_locations.py"""

from types import SimpleNamespace
from unittest.mock import MagicMock

from task_manager.gpsr.unknown_locations import resolve_unknown_locations
from task_manager.utils.status import Status


def _hri(known, answer=(Status.EXECUTION_SUCCESS, "kitchen")):
    hri = MagicMock()
    hri.is_location_unknown.side_effect = lambda name: name not in known
    hri.ask_and_confirm.return_value = answer
    return hri


def test_known_places_are_not_asked():
    hri = _hri({"kitchen", "sofa"})
    commands = [
        SimpleNamespace(action="go_to", location_to_go="kitchen"),
        SimpleNamespace(action="guide_person_to", destination_room="sofa"),
        SimpleNamespace(action="pick_object", object_to_pick="milk"),
        SimpleNamespace(action="go_to", location_to_go="start_location"),
        SimpleNamespace(action="follow_person_until", destination="cancelled"),
    ]
    resolve_unknown_locations(commands, hri)
    hri.ask_and_confirm.assert_not_called()
    hri.say.assert_not_called()
    assert commands[0].location_to_go == "kitchen"


def test_unknown_place_is_asked_once_and_replaced():
    hri = _hri({"kitchen"})
    commands = [SimpleNamespace(location_to_go="kitt"), SimpleNamespace(destination_room="kitt")]
    resolve_unknown_locations(commands, hri)
    assert hri.ask_and_confirm.call_count == 1
    assert commands[0].location_to_go == commands[1].destination_room == "kitchen"


def test_unknown_or_missing_answer_keeps_the_name():
    for answer in [(Status.EXECUTION_SUCCESS, "garage"), (Status.TIMEOUT, "")]:
        hri = _hri({"kitchen"}, answer)
        command = SimpleNamespace(location_to_go="kitt")
        resolve_unknown_locations([command], hri)
        assert command.location_to_go == "kitt"
        hri.say.assert_called_once()
