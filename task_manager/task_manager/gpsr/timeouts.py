"""Timeout budgets (seconds) for the GPSR interleaved executor."""

NAVIGATE_TIMEOUT_S = 45.0
PICK_TIMEOUT_S = 30.0
FIND_TIMEOUT_S = 60.0
SAY_TIMEOUT_S = 10.0
DEFAULT_TIMEOUT_S = 30.0
# Follow-person budget: FOLLOW_MAX_DURATION (120 s, gpsr_tasks) + lock-on
# retries and speech. Leaves are synchronous so this only fires between ticks;
# it must sit ABOVE the handler's own cap or the Retry decorator would restart
# a follow that ended normally.
FOLLOW_TIMEOUT_S = 160.0

# Two questions to the person who helps, with the time to do it.
ASSISTED_TIMEOUT_S = 90.0

GLOBAL_BUDGET_S = 300.0

# Shared wait for the coherence + interpretation started during confirmation;
# past it GPSR interprets synchronously (BAML direct, not through llm_utils).
PARALLEL_INTERPRET_TIMEOUT_S = 30.0

ACTION_TIMEOUTS = {
    "go_to": NAVIGATE_TIMEOUT_S,
    "pick_object": PICK_TIMEOUT_S,
    "place_object": PICK_TIMEOUT_S,
    "give_object": PICK_TIMEOUT_S,
    "find_person": FIND_TIMEOUT_S,
    "find_person_by_name": FIND_TIMEOUT_S,
    "get_person_info": FIND_TIMEOUT_S,
    "follow_person_until": FOLLOW_TIMEOUT_S,
    "guide_person_to": NAVIGATE_TIMEOUT_S,
    "count": FIND_TIMEOUT_S,
    "get_visual_info": FIND_TIMEOUT_S,
    "answer_question": FIND_TIMEOUT_S,
    "say_with_context": SAY_TIMEOUT_S,
    "pick_from_floor": PICK_TIMEOUT_S,
    "place_in_trash": PICK_TIMEOUT_S,
    "pour_into": PICK_TIMEOUT_S,
    "operate_door": ASSISTED_TIMEOUT_S,
    "operate_furniture": ASSISTED_TIMEOUT_S,
    "grab_chair": ASSISTED_TIMEOUT_S,
    "release_chair": ASSISTED_TIMEOUT_S,
}


def timeout_for(action: str) -> float:
    return ACTION_TIMEOUTS.get(action, DEFAULT_TIMEOUT_S)
