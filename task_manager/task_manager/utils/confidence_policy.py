#!/usr/bin/env python3

"""
Confidence-calibrated clarification policy for HRITasks.ask_and_confirm (issue #1384).

Pure python (no rclpy) so it can be unit tested outside the containers.

Decisions:
    ACCEPT  -> return the extracted value without asking.
    REPEAT  -> "Sorry, I couldn't hear you, could you repeat?" (not a non-essential question in HRIC).
    CONFIRM -> "Did you say X?" (non-essential question in HRIC).
"""

import difflib
import json
import math
import os
import re
from datetime import datetime
from pathlib import Path
from typing import Optional

ACCEPT = "accept"
REPEAT = "repeat"
CONFIRM = "confirm"

POLICIES = ("legacy", "three_way")

# Said word -> value the extraction LLM returns for it (normalized, without spaces)
ALIASES = {"coke": "cocacola", "sidral": "sidralmundet", "oj": "orangejuice"}

# Same layout as the display evidence folder (display_ui.evidence_root)
_WORKSPACE_SRC = Path("/workspace/src")


def _normalize(text: str) -> str:
    return re.sub(r"[^\w\s]", "", text or "").strip().lower()


def decisions_root() -> Path:
    if _WORKSPACE_SRC.is_dir():
        return _WORKSPACE_SRC / "logs" / "hri_decisions"
    return Path.home() / ".frida" / "hri_decisions"


def match_confidences(
    target: str, words: list[str], confidences: list[float], fuzzy_cutoff: float = 0.75
) -> tuple[list[float], str]:
    """
    Find the STT confidences of the words that make up the extracted value.

    Returns (matched_confidences, match_type) where match_type is:
        exact -> every target word appears in the transcription
        alias -> the known alias of the value was said (e.g. "coke" for "Coca-Cola")
        fuzzy -> the closest span of the transcription
        whole -> nothing matched, fall back to the whole transcription
        none  -> there is no transcription confidence at all
    """
    norm_words = [_normalize(w) for w in words]
    pairs = [(w, c) for w, c in zip(norm_words, confidences) if w]
    if not pairs:
        return [], "none"

    target_words = _normalize(target).split()
    lookup = {}
    for w, c in pairs:
        # Keep the lowest confidence when a word is repeated
        lookup[w] = min(c, lookup.get(w, c))

    if target_words and all(w in lookup for w in target_words):
        return [lookup[w] for w in target_words], "exact"

    for alias, value in ALIASES.items():
        if alias in lookup and value == "".join(target_words):
            return [lookup[alias]], "alias"

    # Partial or normalized value: best contiguous span of the transcription
    target_str = " ".join(target_words)
    best_score, best_span = 0.0, None
    if target_str:
        max_len = min(len(pairs), len(target_words) + 2)
        for size in range(1, max_len + 1):
            for start in range(len(pairs) - size + 1):
                span = pairs[start : start + size]
                score = difflib.SequenceMatcher(
                    None, target_str, " ".join(w for w, _ in span)
                ).ratio()
                if score > best_score:
                    best_score, best_span = score, span
    if best_span is not None and best_score >= fuzzy_cutoff:
        return [c for _, c in best_span], "fuzzy"

    return [c for _, c in pairs], "whole"


def compute_features(
    target: str,
    transcription: str,
    words: list[str],
    confidences: list[float],
    similarity: float = 1.0,
    exact_match: bool = False,
    options_used: bool = False,
    stt_meta: Optional[dict] = None,
) -> dict:
    matched, match_type = match_confidences(target, words, confidences)
    whole = [c for w, c in zip(words, confidences) if _normalize(w)]

    def mean(xs):
        return sum(xs) / len(xs) if xs else 0.0

    features = {
        "match_type": match_type,
        "matched_confidences": matched,
        "conf_mean": mean(matched),
        "conf_min": min(matched) if matched else 0.0,
        "conf_prod": math.prod(matched) if matched else 0.0,
        "conf_whole_mean": mean(whole),
        "conf_whole_min": min(whole) if whole else 0.0,
        "similarity": float(similarity),
        "exact_match": bool(exact_match),
        "options_used": bool(options_used),
        "normalized_flag": _normalize(target) not in _normalize(transcription),
        "n_words": len(whole),
        "n_target_words": len(_normalize(target).split()),
    }
    for key in ("avg_logprob", "no_speech_prob"):
        if stt_meta and not math.isnan(stt_meta.get(key, math.nan)):
            features[key] = float(stt_meta[key])
    return features


class CalibratedModel:
    """
    p(correct | features), a logistic regression stored in frida_constants/data/confidence_model.json:
    {"features": [...], "coef": [...], "intercept": b, "mean": [...], "scale": [...]}
    """

    def __init__(self, spec: dict):
        self.spec = spec

    @classmethod
    def load(cls, path: str) -> Optional["CalibratedModel"]:
        if not path or not os.path.isfile(path):
            return None
        with open(path) as f:
            return cls(json.load(f))

    def predict(self, features: dict) -> float:
        spec = self.spec
        z = spec["intercept"]
        for name, c, m, s in zip(spec["features"], spec["coef"], spec["mean"], spec["scale"]):
            # A missing feature (e.g. STT scores from an old server) adds nothing
            if name in features:
                z += c * (float(features[name]) - m) / s
        return 1.0 / (1.0 + math.exp(-z))


def decide(
    features: dict,
    policy: str = "legacy",
    thresholds: Optional[dict] = None,
    model: Optional[CalibratedModel] = None,
    legacy_similarity: float = 0.7,
    legacy_confidence: float = 0.7,
) -> tuple[str, Optional[float]]:
    """
    Returns (decision, p_correct). p_correct is None for the legacy policy.

    legacy: accept on an exact option match or if similarity and average confidence are > 0.7.
    three_way: accept if p >= accept, repeat if p < repeat, else confirm.
    Both confirm a value that was not said (match_type "whole"), however clear the audio was.
    """
    if policy not in POLICIES:
        raise ValueError(f"Unknown policy: {policy}")

    not_said = features["match_type"] == "whole"
    if policy == "legacy" or model is None:
        if features["exact_match"]:
            return ACCEPT, None
        if (
            not not_said
            and features["similarity"] > legacy_similarity
            and features["conf_mean"] > legacy_confidence
        ):
            return ACCEPT, None
        return CONFIRM, None

    thresholds = thresholds or {}
    p = model.predict(features)
    if not_said:
        return CONFIRM, p
    if p >= thresholds.get("accept", 0.9):
        return ACCEPT, p
    if p < thresholds.get("repeat", 0.3):
        return REPEAT, p
    return CONFIRM, p


class DecisionLogger:
    """One JSONL record per ask_and_confirm attempt."""

    def __init__(self, task: str = "default", root: Optional[Path] = None, enabled: bool = True):
        self.enabled = enabled
        self.path = None
        if not enabled:
            return
        root = Path(root) if root else decisions_root()
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.path = root / f"{task}_{stamp}.jsonl"

    def log(self, record: dict) -> None:
        if not self.enabled:
            return
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            entry = {"timestamp": datetime.now().isoformat(), **record}
            with open(self.path, "a") as f:
                f.write(json.dumps(entry, ensure_ascii=False) + "\n")
        except OSError as e:
            print("Failed writing decision log:", e)
