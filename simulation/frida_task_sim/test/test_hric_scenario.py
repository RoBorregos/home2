"""HRIC scenarios, guest dialogues and scoring, with no simulator."""

import math

import pytest

from frida_task_sim import (
    report,
    scenario as scenarios,
    scoring,
    venue as venues,
    world,
)
from frida_task_sim.arena import Arena
from frida_task_sim.dialogue import Conversation, correct

SEEDS = range(40)
VENUE = venues.load("robocup2026_1")
ARENA = Arena(VENUE)
CORE = ("requester", "social_approach", "position", "attention")


def talk_to(kind, steps, replies=None, stop=True, check=True):
    """Hold a whole conversation; replies overrides the known-good reply of a step."""
    verdicts = {}

    def judge(row, good, title, detail):
        verdicts[row] = good

    talk = Conversation(kind, steps, judge)
    talk.robot_said("Hi, I'm Frida. How can I help you?")
    for _ in range(12):
        heard = talk.listen()
        if talk.declined:
            break
        if heard is None:
            if check:
                talk.robot_said("Is there anything else I can help you with?")
                continue
            break
        text = (replies or {}).get(talk.index, talk.expected()["reply"])
        cut = talk.onset(text) is not None
        talk.robot_said(text, stop if cut else None)
    talk.robot_said("Happy to help. Have a nice day, goodbye!")
    return verdicts


def conversation(kind, seed):
    rooms = scenarios.generate("hric", seed)["rooms"]
    return next(r["steps"] for r in rooms if r["scenario"] == kind)


def test_same_seed_same_scenario():
    assert scenarios.generate("hric", 4) == scenarios.generate("hric", 4)
    assert scenarios.generate("hric", 4) != scenarios.generate("hric", 5)


def test_every_room_has_one_scenario_and_one_requester():
    for seed in SEEDS:
        scenario = scenarios.generate("hric", seed)
        assert {r["scenario"] for r in scenario["rooms"]} == {"s1", "s2", "s3", "s4"}
        for room in scenario["rooms"]:
            cast = [p for p in scenario["people"] if p["room"] == room["room"]]
            assert [p["role"] for p in cast].count("requester") == 1
            assert all(bool(p["cue"]) == (p["role"] == "requester") for p in cast)
            speakers = {s["who"] for s in room["steps"]}
            assert speakers <= {p["id"] for p in cast}
            assert len(speakers) == (2 if room["scenario"] == "s4" else 1)


def test_people_stand_on_free_floor_in_sight_of_the_safe_place():
    for seed in SEEDS:
        for person in scenarios.generate("hric", seed)["people"]:
            x, y, _ = person["pose"]
            start = ARENA.safe_place(person["room"])
            assert ARENA.contains(person["room"], x, y), person
            assert ARENA.walls.is_free(x, y, 0.3), person
            assert ARENA.walls.in_sight(start, (x, y)), person
            assert math.dist(start, (x, y)) < 4.0, person


def test_the_robot_starts_outside_behind_the_door():
    setup = venues.setup(VENUE, "hric")
    x, y = setup["spawn"][:2]
    assert not any(ARENA.contains(r, x, y) for r in ARENA.rooms())
    assert ARENA.walls.is_free(x, y, 0.35)
    assert setup["door"]["center"][1] < y
    assert venues.setup(VENUE, "ppc")["spawn"] == VENUE["spawn"]


def test_the_world_has_the_people_and_the_door():
    scenario = scenarios.generate("hric", 2)
    built, _ = world.build(scenario, 1.0)
    assert "<real_time_factor>1</real_time_factor>" in built
    assert all(f'name="{p["id"]}"' in built for p in scenario["people"])
    assert f'name="{venues.DOOR_MODEL}"' in built
    assert 'name="dinner_table"' not in built


@pytest.mark.parametrize("kind", ["s1", "s2", "s3", "s4"])
def test_known_good_replies_earn_every_row(kind):
    for seed in SEEDS:
        verdicts = talk_to(kind, conversation(kind, seed))
        verdicts.pop("", None)
        assert all(verdicts.values()), (seed, verdicts)
        rows = {r["id"] for r in scoring.load_sheet("hric")["rows"]}
        expected = {r for r in rows if r.startswith(kind)} - {"s4_speaker"}
        assert set(verdicts) == expected | {"closing_check", "conclude"}


@pytest.mark.parametrize("kind", ["s1", "s2", "s3", "s4"])
def test_wrong_replies_earn_no_answer_row(kind):
    for seed in SEEDS:
        steps = conversation(kind, seed)
        nonsense = dict.fromkeys(range(len(steps)), "I like turtles very much indeed.")
        verdicts = talk_to(kind, steps, nonsense)
        for row in ("s1_answer", "s2_detect", "s2_clarify", "s3_initial", "s3_adapt"):
            assert not verdicts.get(row, False)
        for row in ("s3_updated", "s3_context", "s4_initial", "s4_followups"):
            assert not verdicts.get(row, False)


def test_guessing_an_ambiguous_question_scores_nothing():
    for seed in SEEDS:
        steps = conversation("s2", seed)
        guess = "Which one? " + steps[1]["reply"]
        verdicts = talk_to("s2", steps, {0: guess})
        assert not verdicts["s2_detect"] and not verdicts["s2_clarify"]
        assert "s2_answer" not in verdicts


def test_asking_to_repeat_is_not_a_clarification():
    steps = conversation("s2", 1)
    verdicts = talk_to("s2", steps, {0: "Sorry, could you repeat which question?"})
    assert not verdicts["s2_clarify"]
    verdicts = talk_to("s2", steps, {0: "You are in the bedroom, which has a bed."})
    assert not verdicts["s2_detect"] and not verdicts["s2_clarify"]


def test_talking_over_the_guest_loses_only_the_stop_row():
    verdicts = talk_to("s3", conversation("s3", 1), stop=False)
    assert not verdicts["s3_stop"] and verdicts["s3_updated"]


def test_mixing_up_the_guests_is_penalised():
    steps = conversation("s4", 1)
    verdicts = talk_to("s4", steps, {2: steps[1]["reply"]})
    assert verdicts["wrong_association"] is False
    assert not verdicts["s4_asking"] and not verdicts["s4_followups"]


def test_leaving_without_checking_or_too_early():
    verdicts = talk_to("s1", conversation("s1", 1), check=False)
    assert not verdicts["closing_check"] and verdicts["conclude"]
    seen = {}
    talk = Conversation(
        "s4", conversation("s4", 1), lambda row, good, *_: seen.update({row: good})
    )
    talk.robot_said("Hi!")
    talk.listen()
    talk.robot_said("Goodbye!")
    assert not seen["conclude"] and not seen["s4_include"]


def test_a_bystander_does_not_ask_anything():
    talk = Conversation("bystander", [], lambda *_: None)
    talk.robot_said("Hi, I'm Frida. How can I help you?")
    assert talk.listen()[0] == "bystander"
    assert talk.listen() is None


def test_facts_accept_other_wordings():
    assert correct("It's about five meters away.", {"metres": 5.2})
    assert not correct("It's about 9 meters away.", {"metres": 5.2})
    assert correct("In the dining table.", {"all": [["dinner table", "dining table"]]})
    assert not correct("", {"all": []})


def judged(row, room, good=True):
    return {
        "t": 1.0,
        "type": "judge",
        "row": row,
        "good": good,
        "room": room,
        "detail": "",
    }


def test_a_perfect_run_scores_the_rulebook_maximum():
    scenario = scenarios.generate("hric", 3)
    events = []
    for room in scenario["rooms"]:
        name, kind = room["room"], room["scenario"]
        events.append({"t": 0.0, "type": "engaged", "room": name, "scenario": kind})
        extra = CORE + (("s4_speaker",) if kind == "s4" else ())
        verdicts = {**talk_to(kind, room["steps"]), **dict.fromkeys(extra, True)}
        events += [judged(row, name, good) for row, good in verdicts.items()]
        events.append({"t": 9.0, "type": "closed", "room": name, "scenario": kind})
    events.append({"t": 10.0, "type": "finish"})
    score = scoring.score(scenario, events, {})
    assert score["total"] == score["max_in_sim"] == score["max_rulebook"] == 2450


def test_penalties_and_repeated_rows():
    scenario = scenarios.keep_only(scenarios.generate("hric", 3), ["s1"])
    room = scenario["rooms"][0]["room"]
    events = [
        {"t": 0.0, "type": "engaged", "room": room, "scenario": "s1"},
        judged("requester", room),
        judged("requester", room),
        judged("non_requester", room, False),
    ]
    assert scoring.score(scenario, events, {})["total"] == 50 - 50
    events.append({"t": 5.0, "type": "finish"})
    score = scoring.score(scenario, events, {})
    assert score["total"] == 50 - 50 - 25
    assert score["max_in_sim"] == 200 + 200


def test_the_report_covers_a_room_where_nobody_asks(tmp_path):
    scenario = scenarios.keep_only(scenarios.generate("hric", 3), ["s1"])
    for person in scenario["people"]:
        person["cue"] = ""
    score = scoring.score(scenario, [], {})
    report.write(str(tmp_path), scenario, score, [], "completed")
    assert "| none | not started |" in (tmp_path / "report.md").read_text()
