"""Match misheard names: embedding similarity plus how the name is written and how it sounds."""

import re
from difflib import SequenceMatcher

# Consonants that speech recognition mixes up share a symbol (b/p, d/t, g/k, v/f, s/z).
_SOUNDS = (
    (r"tch|ch|sh|dge|j", "X"),
    (r"ph|gh(?=t)", "f"),
    (r"kn", "n"),
    (r"wr", "r"),
    (r"th", "T"),
    (r"c(?=[eiy])|z", "s"),
    (r"ck|c|q|g", "k"),
    (r"x", "ks"),
    (r"[dt]", "T"),
    (r"b", "p"),
    (r"v", "f"),
)


LEXICAL_WEIGHT = 0.3
# Unrelated phrases share this much by chance ("person wearing a red jacket", "raising_right_arm").
LEXICAL_FLOOR = 0.4
# Below this no place in the map is close enough to the query.
MIN_LOCATION_SCORE = 0.4


def normalize(text: str) -> str:
    return " ".join(re.sub(r"[^a-z0-9]+", " ", text.lower()).split())


def phonetic_key(text: str) -> str:
    """Consonant skeleton of the text, e.g. "kitchen" -> "kXn"."""
    key = normalize(text).replace(" ", "")
    for pattern, sound in _SOUNDS:
        key = re.sub(pattern, sound, key)
    key = key[:1] + re.sub(r"[aeiouyhw]", "", key[1:])
    return re.sub(r"(.)\1+", r"\1", key)


def _ratio(a: str, b: str) -> float:
    return SequenceMatcher(None, a, b, autojunk=False).ratio() if a and b else 0.0


def lexical_similarity(query: str, name: str) -> float:
    """0 to 1: how alike the spelling and the sound are, ignoring spaces."""
    a, b = normalize(query).replace(" ", ""), normalize(name).replace(" ", "")
    ratio = (_ratio(a, b) + _ratio(phonetic_key(query), phonetic_key(name))) / 2
    return max(0.0, (ratio - LEXICAL_FLOOR) / (1 - LEXICAL_FLOOR))


def asr_score(query: str, name: str, similarity: float) -> float:
    return (1 - LEXICAL_WEIGHT) * similarity + LEXICAL_WEIGHT * lexical_similarity(
        query, name
    )
