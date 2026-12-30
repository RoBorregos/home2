#!/usr/bin/env python3

"""Unit tests for the ask_and_confirm confidence policy (#1384). No ROS needed:

python -m pytest task_manager/test/test_confidence_policy.py
"""

import json
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "task_manager", "utils"))

import confidence_policy as cp  # noqa: E402

THRESHOLDS = {"accept": 0.85, "repeat": 0.3}
SHIPPED = cp.CalibratedModel.load(
    os.path.join(
        os.path.dirname(__file__), "..", "..", "frida_constants", "data", "confidence_model.json"
    )
)


def features(target, transcription, confidences=None, **kwargs):
    words = transcription.split()
    confidences = confidences if confidences is not None else [0.9] * len(words)
    return cp.compute_features(target, transcription, words, confidences, **kwargs)


# --- Normalization bug ---


def test_normalized_value_no_longer_has_zero_confidence():
    f = features("Coca-Cola", "I would like a coke please", [0.9, 0.9, 0.95, 0.9, 0.92, 0.9])
    assert f["match_type"] == "alias"
    assert f["conf_mean"] == 0.92  # the confidence of "coke"
    assert f["normalized_flag"]
    assert cp.decide(f, "legacy")[0] == cp.ACCEPT


@pytest.mark.parametrize("policy", cp.POLICIES)
def test_value_that_was_not_said_is_always_confirmed(policy):
    f = features("Mohammed", "My name is Charlie", [0.99] * 4, stt_meta={"avg_logprob": -0.05})
    assert f["match_type"] == "whole"
    assert cp.decide(f, policy, THRESHOLDS, SHIPPED)[0] == cp.CONFIRM


def test_fuzzy_match_uses_closest_span():
    matched, match_type = cp.match_confidences(
        "Coca Cola", ["I", "want", "coca-cola", "now"], [0.99, 0.99, 0.4, 0.99]
    )
    assert match_type == "fuzzy"
    assert matched == [0.4]


def test_whole_transcription_fallback():
    matched, match_type = cp.match_confidences(
        "Mohammed", ["my", "name", "is", "Joe"], [0.9, 0.8, 0.7, 0.6]
    )
    assert match_type == "whole"
    assert matched == [0.9, 0.8, 0.7, 0.6]


def test_exact_match_and_punctuation():
    matched, match_type = cp.match_confidences(
        "John Smith", ["I'm", "John,", "Smith."], [0.5, 0.8, 0.6]
    )
    assert match_type == "exact"
    assert matched == [0.8, 0.6]


def test_empty_transcription():
    f = features("John", "", [])
    assert f["match_type"] == "none"
    assert f["conf_mean"] == 0
    assert cp.decide(f, "legacy")[0] == cp.CONFIRM


def test_min_and_product_are_conservative():
    f = features("Anna Maria", "Anna Maria", [0.95, 0.3])
    assert f["conf_min"] == 0.3
    assert f["conf_prod"] == pytest.approx(0.285)
    assert f["conf_mean"] == pytest.approx(0.625)


# --- Legacy rule ---


@pytest.mark.parametrize(
    "target,transcription,confs,similarity,exact,expected",
    [
        ("John", "my name is John", [0.9, 0.9, 0.9, 0.95], 1.0, False, cp.ACCEPT),
        ("John", "my name is John", [0.9, 0.9, 0.9, 0.5], 1.0, False, cp.CONFIRM),
        ("water", "water please", [0.8, 0.9], 0.6, False, cp.CONFIRM),
        ("water", "water please", [0.8, 0.9], 0.8, False, cp.ACCEPT),
        ("kitchen", "the kitchen", [0.2, 0.3], 1.0, True, cp.ACCEPT),
    ],
)
def test_legacy_rule(target, transcription, confs, similarity, exact, expected):
    f = features(target, transcription, confs, similarity=similarity, exact_match=exact)
    assert cp.decide(f, "legacy") == (expected, None)


# --- Calibrated policies ---

MODEL = cp.CalibratedModel(
    {"features": ["conf_min"], "coef": [8.0], "intercept": 0.0, "mean": [0.5], "scale": [1.0]}
)


def test_logistic_model():
    model = cp.CalibratedModel(
        {
            "features": ["conf_min", "exact_match"],
            "coef": [2.0, 1.0],
            "intercept": 0.0,
            "mean": [0.5, 0.0],
            "scale": [1.0, 1.0],
        }
    )
    assert model.predict({"conf_min": 0.5, "exact_match": False}) == pytest.approx(0.5)
    assert model.predict({"conf_min": 1.0, "exact_match": True}) > 0.85


def test_missing_feature_is_neutral():
    model = cp.CalibratedModel(
        {
            "features": ["conf_min", "avg_logprob"],
            "coef": [2.0, 1.0],
            "intercept": 0.0,
            "mean": [0.5, -0.3],
            "scale": [1.0, 1.0],
        }
    )
    assert model.predict({"conf_min": 0.5}) == pytest.approx(0.5)


def test_shipped_model_ranks():
    good = features("Coca-Cola", "I want a coke", [0.95] * 4, stt_meta={"avg_logprob": -0.1})
    bad = features("gold", "my favorite drink is gold", [0.9, 0.9, 0.9, 0.9, 0.2])
    assert SHIPPED.predict(good) > SHIPPED.predict(bad)


@pytest.mark.parametrize("stt_meta", [{"avg_logprob": -0.15}, {"avg_logprob": math.nan}, None])
@pytest.mark.parametrize(
    "transcription", ["Charlie.", "Hi Frida, nice to meet you, my name is Charlie."]
)
def test_clear_answer_is_accepted_whatever_its_length(transcription, stt_meta):
    words = transcription.split()
    f = features("Charlie", transcription, [0.97] * len(words), stt_meta=stt_meta)
    assert cp.decide(f, "three_way", THRESHOLDS, SHIPPED)[0] == cp.ACCEPT


@pytest.mark.parametrize("conf,expected", [(0.99, cp.ACCEPT), (0.6, cp.CONFIRM), (0.1, cp.REPEAT)])
def test_three_way_thresholds(conf, expected):
    assert (
        cp.decide(features("John", "John", [conf]), "three_way", THRESHOLDS, MODEL)[0] == expected
    )


def test_calibrated_without_model_falls_back_to_legacy():
    f = features("John", "John", [0.1])
    assert cp.decide(f, "three_way", THRESHOLDS, None) == (cp.CONFIRM, None)


def test_unknown_policy():
    with pytest.raises(ValueError):
        cp.decide(features("John", "John"), "always")


# --- Decision log ---


def test_decision_logger(tmp_path):
    logger = cp.DecisionLogger("hric", root=tmp_path)
    logger.log({"decision": cp.ACCEPT, "features": features("John", "John")})
    logger.log({"decision": cp.CONFIRM})
    lines = logger.path.read_text().splitlines()
    assert len(lines) == 2
    first = json.loads(lines[0])
    assert first["features"]["match_type"] == "exact"


def test_model_load(tmp_path):
    path = tmp_path / "model.json"
    path.write_text(json.dumps(MODEL.spec))
    assert cp.CalibratedModel.load(str(path)).predict({"conf_min": 0.5}) == 0.5
    assert cp.CalibratedModel.load(str(tmp_path / "missing.json")) is None
