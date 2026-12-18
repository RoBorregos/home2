"""Stage 2 (hri-stt container): degrade, transcribe with the robot's Whisper and compare policies."""

import json
import math
import os
import re
import sys
import time
from difflib import SequenceMatcher

import numpy as np
import wave

from faster_whisper import WhisperModel

import confidence_policy as cp

AUDIO, MODEL_JSON, THRESHOLDS_JSON, NAMES_JSON, OUT = sys.argv[1:6]
SR = 16000
HOT_DRINKS = "fanta, water, lipton, coca-cola, soda, lemonade, pepsi, orange juice, milk, sidral mundet, iced tea, coke, red bull, soju"
RT60 = {0.5: 0.25, 1.5: 0.5, 3.0: 0.8}
LLM_NORMALIZATION = {
    "coke": "Coca-Cola",
    "sidral": "Sidral Mundet",
    "oj": "orange juice",
}
ALIASES = {
    "coke": "cocacola",
    "cocacola": "cocacola",
    "sidral": "sidralmundet",
    "oj": "orangejuice",
    "icetea": "icedtea",
}
NAME_CARRIERS = re.compile(
    r"^(hi|hello|hey)?\s*(my name is|my name's|i am|i'm|im|call me|it's|it is|this is)?\s*"
)
DRINK_CARRIERS = re.compile(
    r"^(i'd like|i would like|i really like|i like|i want|can i have|could i have|my favorite drink is|my favourite drink is|i'll have)\s*"
)
ARTICLES = re.compile(r"^(a glass of|a can of|a|an|some)\s+")
TRAILERS = re.compile(r"\b(please|thanks|thank you|nice to meet you)\b.*$")


def decode_audio(path, sampling_rate=SR):
    with wave.open(path) as w:
        sr = w.getframerate()
        x = (
            np.frombuffer(w.readframes(w.getnframes()), np.int16).astype(np.float32)
            / 32768
        )
    n = int(len(x) * sampling_rate / sr)
    spec = np.fft.rfft(x)[: n // 2 + 1]  # band-limited FFT resampling
    return (np.fft.irfft(spec, n) * n / len(x)).astype(np.float32)


def music(rng, n):
    t = np.arange(n) / SR
    out = np.zeros(n)
    chords = [[220, 277, 330], [196, 247, 294], [175, 220, 262], [165, 208, 247]]
    for i, start in enumerate(np.arange(0, n / SR, 2.0)):
        mask = (t >= start) & (t < start + 2.0)
        for f in chords[i % 4]:
            for h, a in ((1, 1.0), (2, 0.4), (3, 0.2)):
                out[mask] += a * np.sin(2 * np.pi * f * h * t[mask] + rng.uniform(0, 6))
    return out + 2 * np.exp(-((t % 0.5) * 30)) * np.sin(2 * np.pi * 60 * t)


def degrade(rng, speech, it, babble):
    n = int(RT60[it["distance"]] * SR)
    rir = (
        rng.standard_normal(n)
        * np.exp(-6.9 * np.arange(n) / n)
        * 0.4
        * (it["distance"] / 3.0)
    )
    rir[0] = 1.0
    speech = np.convolve(speech, rir)
    speech /= np.abs(speech).max() + 1e-9
    pad = np.zeros(int(0.6 * SR))
    speech = np.concatenate([pad, speech, pad])
    n = len(speech)
    snr = it["snr"] - 10 * math.log10(it["distance"] / 0.5) + rng.normal(0, 2)
    if it["noise"] == "quiet":
        noise, snr = rng.standard_normal(n), snr + 15
    elif it["noise"] == "music":
        noise = music(rng, n)
    elif it["noise"] == "crowd":
        noise = np.zeros(n)
        for _ in range(6):
            clip = babble[rng.integers(len(babble))]
            off = rng.integers(len(clip))
            noise += np.tile(clip, n // len(clip) + 2)[off : off + n] * rng.uniform(
                0.5, 1
            )
    else:
        noise = np.convolve(rng.standard_normal(n), np.ones(8) / 8, mode="same")
    noise *= math.sqrt(
        (np.mean(speech**2) + 1e-12) / ((np.mean(noise**2) + 1e-12) * 10 ** (snr / 10))
    )
    mix = speech + noise
    return (0.5 * mix / (np.abs(mix).max() + 1e-9)).astype(np.float32), round(snr, 1)


def extract(slot, text):
    text = TRAILERS.sub("", re.sub(r"[^a-z0-9' -]", " ", text.lower()).strip()).strip()
    if slot == "name":
        return " ".join(NAME_CARRIERS.sub("", text).strip().split()[:2]).title() or None
    value = ARTICLES.sub("", DRINK_CARRIERS.sub("", text)).strip()
    return LLM_NORMALIZATION.get(value.replace(" ", "").replace("-", ""), value) or None


def canon(text):
    key = re.sub(r"[^a-z0-9]", "", (text or "").lower())
    return ALIASES.get(key, key)


def same_value(a, b, slot):
    a, b = canon(a), canon(b)
    if not a or not b:
        return False
    return a == b or (
        len(a) > 4
        and SequenceMatcher(None, a, b).ratio() >= (0.9 if slot == "drink" else 0.85)
    )


def auroc(scores, labels):
    scores, labels = np.asarray(scores, float), np.asarray(labels, bool)
    pos, neg = scores[labels], scores[~labels]
    if not len(pos) or not len(neg):
        return float("nan")
    return float(
        ((pos[:, None] > neg[None]).sum() + 0.5 * (pos[:, None] == neg[None]).sum())
        / (len(pos) * len(neg))
    )


items = json.load(open(os.path.join(AUDIO, "items.json")))
names = json.load(open(NAMES_JSON))["names"]
model = cp.CalibratedModel.load(MODEL_JSON)
tau = json.load(open(THRESHOLDS_JSON))["hric"]["three_way"]
rng = np.random.default_rng(1384)
babble = [
    decode_audio(os.path.join(AUDIO, it["file"]), sampling_rate=SR)
    for it in items[::17][:8]
]

t0 = time.time()
whisper = WhisperModel(
    "distil-large-v3",
    device="cuda",
    compute_type="float16",
    download_root="/models",
    local_files_only=True,
)
load_s = time.time() - t0
whisper.transcribe(np.zeros(SR, np.float32), language="en")  # warmup

rows = []
for it in items:
    audio, snr = degrade(
        rng, decode_audio(os.path.join(AUDIO, it["file"]), sampling_rate=SR), it, babble
    )
    question = (
        "What is your name?" if it["slot"] == "name" else "What is your favorite drink?"
    )
    t = time.time()
    segments, _ = whisper.transcribe(
        audio,
        language="en",
        hotwords=", ".join(names) if it["slot"] == "name" else HOT_DRINKS,
        initial_prompt=f"The question '{question}' was asked",
        condition_on_previous_text=False,
        vad_filter=True,
        word_timestamps=True,
        hallucination_silence_threshold=0.3,
    )
    segments = list(segments)
    stt_s = time.time() - t
    words = [w.word.strip() for s in segments for w in (s.words or [])]
    confs = [float(w.probability) for s in segments for w in (s.words or [])]
    meta = {}
    if segments:
        meta = {
            "avg_logprob": sum(s.avg_logprob for s in segments) / len(segments),
            "no_speech_prob": sum(s.no_speech_prob for s in segments) / len(segments),
        }
    transcription = " ".join(words)
    value = extract(it["slot"], transcription) if transcription else None
    row = {
        **it,
        "snr_db": snr,
        "transcription": transcription,
        "extracted": value,
        "stt_s": stt_s,
        "stt_meta": meta,
        "correct": bool(value) and same_value(value, it["intended"], it["slot"]),
    }
    if value:
        f = cp.compute_features(value, transcription, words, confs, stt_meta=meta)
        row["features"] = f
        row["p"] = model.predict(f)
        row["decisions"] = {
            "always_confirm": cp.CONFIRM,
            "legacy_0.7 (main)": cp.decide(f, "legacy", fix_matching=False)[0],
            "legacy_0.7 + fix": cp.decide(f, "legacy")[0],
            f"three_way tau={tau['accept']}/{tau['repeat']}": cp.decide(
                f, "three_way", tau, model
            )[0],
            "three_way tau=0.9/0.3 (default)": cp.decide(
                f, "three_way", {"accept": 0.9, "repeat": 0.3}, model
            )[0],
        }
    rows.append(row)
    print(
        f"[{len(rows):3d}/{len(items)}] {it['voice']:10s} {it['noise']:5s} {it['distance']}m "
        f"'{it['text']}' -> '{transcription}' -> {value} ok={row['correct']} p={row.get('p', 0):.2f}",
        flush=True,
    )

decided = [r for r in rows if r.get("extracted")]
summary = {
    "n_utterances": len(rows),
    "n_extracted": len(decided),
    "extraction_error_rate": 1 - sum(r["correct"] for r in decided) / len(decided),
    "whisper_load_s": load_s,
    "stt_latency_mean_s": float(np.mean([r["stt_s"] for r in rows])),
    "stt_latency_p95_s": float(np.percentile([r["stt_s"] for r in rows], 95)),
    "auroc": {
        k: auroc(
            [r["features"][k] if k != "p" else r["p"] for r in decided],
            [r["correct"] for r in decided],
        )
        for k in ("legacy_conf", "conf_mean", "conf_min", "p")
    },
    "policies": {},
}
for name in decided[0]["decisions"]:
    d = [r["decisions"][name] for r in decided]
    ok = [r["correct"] for r in decided]
    acc = [o for x, o in zip(d, ok) if x == cp.ACCEPT]
    summary["policies"][name] = {
        "accept": d.count(cp.ACCEPT) / len(d),
        "confirm": d.count(cp.CONFIRM) / len(d),
        "repeat": d.count(cp.REPEAT) / len(d),
        "wrong_accepted": sum(not o for o in acc) / len(d),
        "accept_precision": (sum(acc) / len(acc)) if acc else float("nan"),
        # HRIC per attempt: +15 accepting a right value without asking, -40 storing a wrong one
        "points_per_attempt": (15 * sum(acc) - 40 * sum(not o for o in acc)) / len(d),
    }
json.dump({"summary": summary, "rows": rows}, open(OUT, "w"), indent=1, default=str)
print(json.dumps(summary, indent=1))
