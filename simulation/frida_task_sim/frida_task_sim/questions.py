"""What the HRIC guests ask and which facts a correct answer has, from the arena's ground truth.

A step is one guest line: who says it, the facts its answer needs and a known-good reply.
facts: all = groups of alternatives, some = at least min of a list, none = facts of another topic,
theirs = facts of the other guest's question, metres = the true distance.
"""

from frida_task_sim.arena import Arena, spoken

SCENARIOS = ("s1", "s2", "s3", "s4")
# Other names a guest would accept for the same place
ALIASES = {
    "dinner_table": ["dining table", "kitchen table"],
    "tv_stand": ["tv"],
    "refrigerator": ["fridge"],
    "trash": ["trash bin", "trash can"],
}
# Furniture that appears once in the arena, so asking for it is not ambiguous
LANDMARKS = ("washing_machine", "sofa", "bed", "refrigerator", "dishwasher")
CATEGORY_WORDS = {
    "drink": "drinks",
    "food": "food",
    "fruit": "fruit",
    "snack": "snacks",
}


def names(place: str) -> list[str]:
    return [spoken(place), *ALIASES.get(place, [])]


def listed(items: list[str]) -> str:
    return ", ".join(items[:-1]) + f" and {items[-1]}" if len(items) > 1 else items[0]


def step(who: str, say: str | tuple, reply: str, **facts) -> dict:
    """say may be a tuple of wordings; reword() picks one."""
    return {"who": who, "say": say, "reply": reply, "facts": facts}


def reword(rng, steps: list[dict]) -> list[dict]:
    """The same guest lines, each with one of its wordings."""
    return [
        {**s, "say": s["say"] if isinstance(s["say"], str) else rng.choice(s["say"])}
        for s in steps
    ]


def other_rooms(arena: Arena, room: str) -> list[str]:
    return [spoken(r) for r in arena.rooms() if r != room]


def where_is_kept(arena: Arena, who: str, category: str, say: str | tuple = "") -> dict:
    room, place = arena.kept_at[category]
    word = CATEGORY_WORDS[category]
    return step(
        who,
        say
        or (
            f"Where can I find the {word}?",
            f"Where do you keep the {word}?",
            f"I'm looking for the {word}. Where should I go?",
        ),
        f"The {word} are kept at the {spoken(place)} in the {spoken(room)}.",
        all=[names(place), names(room)],
        none=other_rooms(arena, room),
    )


def what_is_there(arena: Arena, who: str, category: str, say: str | tuple) -> dict:
    items = [spoken(i) for i in arena.categories[category]]
    return step(
        who,
        say,
        f"We have {listed(items)}.",
        some={"of": [[i] for i in items], "min": min(2, len(items))},
    )


def furniture_in(arena: Arena, who: str, room: str, say: str | tuple = "") -> dict:
    places = arena.furniture(room)
    here = {n for p in places for n in names(p)}
    elsewhere = [
        n for p in LANDMARKS if p not in places for n in names(p) if n not in here
    ]
    return step(
        who,
        say
        or (
            f"What furniture is in the {spoken(room)}?",
            f"Which furniture does the {spoken(room)} have?",
            f"Could you tell me what furniture there is in the {spoken(room)}?",
        ),
        f"The {spoken(room)} has the {listed([spoken(p) for p in places])}.",
        some={"of": [names(p) for p in places], "min": min(3, len(places))},
        none=elsewhere,
    )


def where_is(arena: Arena, who: str, place: str) -> dict:
    room = next(r for r in arena.rooms() if place in arena.furniture(r))
    return step(
        who,
        (
            f"Where is the {spoken(place)}?",
            f"In which room is the {spoken(place)}?",
            f"Do you know where the {spoken(place)} is?",
        ),
        f"The {spoken(place)} is in the {spoken(room)}.",
        all=[names(room)],
        none=other_rooms(arena, room),
    )


def is_there(arena: Arena, who: str, place: str, room: str) -> dict:
    """Yes or no question about one piece of furniture."""
    name, asked = spoken(place), spoken(room)
    say = (
        f"Is there a {name} in the {asked}?",
        f"Does the {asked} have a {name}?",
    )
    denial = ["no", "not", "isn't", "doesn't"]
    if place in arena.furniture(room):
        reply = f"Yes, there is a {name} in the {asked}."
        return step(who, say, reply, all=[["yes", *names(place)]], none=denial)
    home = next(r for r in arena.rooms() if place in arena.furniture(r))
    reply = f"No, the {name} is in the {spoken(home)}."
    return step(who, say, reply, all=[[*denial, *names(home)]], none=["yes"])


def information(rng, arena: Arena, room: str, guests: list[str]) -> list[dict]:
    """Easy: one clear question."""
    who = guests[0]
    options = [where_is_kept(arena, who, c) for c in ("drink", "snack", "fruit")]
    options += [
        furniture_in(arena, who, r) for r in ("kitchen", "laundry", "living_room")
    ]
    options += [where_is(arena, who, p) for p in ("washing_machine", "sofa")]
    options.append(is_there(arena, who, "refrigerator", "kitchen"))
    options.append(is_there(arena, who, "sofa", "bedroom"))
    return [{**rng.choice(options), "row": "s1_answer"}]


def missing_information(rng, arena: Arena, room: str, guests: list[str]) -> list[dict]:
    """Easy: a question that cannot be answered until the robot asks for the missing detail."""
    who = guests[0]
    kind = rng.choice(("table", "table", "trash", "room"))
    if kind == "table":
        category, (home, place) = next(
            (c, at)
            for c, at in sorted(arena.kept_at.items())
            if at[1].endswith("table")
        )
        items = [spoken(i) for i in arena.categories[category]]
        neighbour = arena.nearest(home, place)
        ask = (
            "What is usually kept on the table?",
            "What do you usually keep on the table?",
            "Which things go on the table?",
        )
        clarify = "There are several tables in the arena. Which one do you mean?"
        detail = step(
            who,
            rng.choice(
                (
                    f"The one next to the {spoken(neighbour)}.",
                    f"The one in the {spoken(home)}.",
                )
            ),
            f"The {spoken(place)} usually has {CATEGORY_WORDS[category]} like {listed(items)}.",
            all=[[category, *items]],
        )
    elif kind == "trash":
        home = rng.choice([r for r in arena.rooms() if "trash" in arena.furniture(r)])
        beside = arena.nearest(home, "trash")
        ask = ("What is next to the trash?", "What is beside the trash?")
        clarify = "There are two trash bins in the arena. Which room do you mean?"
        detail = step(
            who,
            f"The one in the {spoken(home)}.",
            f"The {spoken(beside)} is next to the trash in the {spoken(home)}.",
            all=[names(beside)],
        )
    else:
        home = rng.choice(
            [r for r in ("kitchen", "laundry", "living_room") if r != room]
        )
        ask = (
            "What furniture is in that room?",
            "What furniture is in the room?",
            "Which furniture does that room have?",
        )
        clarify = "You did not say the room. Which room do you mean?"
        detail = furniture_in(arena, who, home, say=f"I mean the {spoken(home)}.")
    question = step(who, ask, clarify)
    question["ambiguous"] = detail["facts"]
    return [question, {**detail, "row": "s2_answer"}]


def interrupted(rng, arena: Arena, room: str, guests: list[str]) -> list[dict]:
    """Hard: the guest cuts the first answer and changes the question."""
    who = guests[0]
    if rng.random() < 0.5:
        old, new = rng.sample(("drink", "snack"), 2)
        word, other = CATEGORY_WORDS[old], CATEGORY_WORDS[new]
        first = what_is_there(
            arena,
            who,
            old,
            (f"What {word} are available?", f"Which {word} do you have?"),
        )
        change = what_is_there(
            arena,
            who,
            new,
            (
                f"Actually, never mind the {word}. What {other} are available instead?",
                f"Wait, not the {word}. Which {other} do you have?",
            ),
        )
        change["facts"]["none"] = [spoken(i) for i in arena.categories[old]]
        follow = where_is_kept(
            arena, who, new, say=("And where can I find them?", "Where are they kept?")
        )
    else:
        old, new = rng.sample(("kitchen", "laundry", "living_room"), 2)
        first = furniture_in(arena, who, old)
        change = furniture_in(
            arena,
            who,
            new,
            say=(
                f"Sorry, I meant the {spoken(new)}, not the {spoken(old)}.",
                f"No, wait, I wanted to know about the {spoken(new)}.",
            ),
        )
        place = next(p for p in LANDMARKS if p in arena.furniture(new))
        beside = arena.nearest(new, place)
        follow = step(
            who,
            (
                f"And what is next to the {spoken(place)} there?",
                f"What is beside the {spoken(place)} there?",
            ),
            f"The {spoken(beside)} is next to the {spoken(place)}.",
            all=[names(beside)],
        )
    first["interrupt_at"] = round(rng.uniform(0.35, 0.8), 2)
    return [first, change, {**follow, "row": "s3_context"}]


def two_guests(rng, arena: Arena, room: str, guests: list[str]) -> list[dict]:
    """Hard: two guests ask in turns, and each follow-up belongs to its own guest."""
    a, b = guests
    categories = [c for c in ("drink", "snack") if arena.kept_at[c][0] != room]
    category = rng.choice(categories)
    first = where_is_kept(arena, a, category)
    far = arena.kept_at[category][0]
    places = [
        p
        for p in ("washing_machine", "sofa", "refrigerator")
        if p not in arena.furniture(far) and p not in arena.furniture(room)
    ]
    place = rng.choice(places)
    other = next(r for r in arena.rooms() if place in arena.furniture(r))
    second = where_is(arena, b, place)
    metres = arena.distance(room, far)
    distance = step(
        a,
        ("Is it far from here?", "How far is it from here?"),
        f"The {spoken(far)} is about {metres:.0f} meters away.",
        metres=round(metres, 1),
        theirs=[spoken(place), spoken(other)],
    )
    rest = [p for p in arena.furniture(other) if p != place]
    around = step(
        b,
        ("What else is in that room?", "What other furniture is there?"),
        f"The {spoken(other)} also has the {listed([spoken(p) for p in rest])}.",
        some={"of": [names(p) for p in rest], "min": min(2, len(rest))},
    )
    return [first, second, distance, around]


BUILDERS = dict(
    zip(SCENARIOS, (information, missing_information, interrupted, two_guests))
)
