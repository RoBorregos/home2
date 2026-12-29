"""Run: PYTHONPATH=hri/packages/embeddings python3 -m pytest hri/packages/embeddings/test"""

import pytest
from embeddings.asr_match import (
    MIN_LOCATION_SCORE,
    asr_score,
    lexical_similarity,
    phonetic_key,
)


@pytest.mark.parametrize(
    "heard, name",
    [
        ("pair", "pear"),
        ("corn flakes", "cornflakes"),
        ("beach", "peach"),
        ("Yellow bell pepper", "yellow_bellpepper"),
    ],
)
def test_same_sound_same_key(heard, name):
    assert phonetic_key(heard) == phonetic_key(name)


@pytest.mark.parametrize(
    "heard, name, other",
    [
        ("pair", "pear", "baseball"),
        ("manga stain", "mangostane", "peach"),
        ("waist ask", "waste_basket", "corridor"),
        ("kitchen", "kitchen", "cabinet"),
    ],
)
def test_misheard_name_is_closest(heard, name, other):
    assert lexical_similarity(heard, name) > lexical_similarity(heard, other)


def test_exact_name_scores_one():
    assert lexical_similarity("washing machine", "washing_machine") == 1.0
    assert asr_score("sofa", "sofa", 1.0) == pytest.approx(1.0)


def test_synonym_is_not_rejected():
    # Embedding similarity of "couch" and "sofa" is about 0.75
    assert asr_score("couch", "sofa", 0.75) >= MIN_LOCATION_SCORE


def test_description_is_not_matched_by_spelling():
    phrase = "person wearing a red jacket"
    assert lexical_similarity(phrase, "raising_right_arm") < 0.2


def test_empty_text():
    assert lexical_similarity("", "sofa") == 0.0
    assert lexical_similarity("?", "sofa") == 0.0
