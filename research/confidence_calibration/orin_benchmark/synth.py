"""Stage 1 (hri-tts container): render HRIC name/drink answers with Kokoro voices."""

import json
import os
import random
import sys
import wave

import numpy as np
from kokoro import KPipeline

OUT = sys.argv[1]
NAMES = json.load(open(sys.argv[2]))["names"]
TRIALS = int(sys.argv[3]) if len(sys.argv) > 3 else 9

# American/British voices plus non-English voices reading English (accent proxy)
VOICES = [
    ("af_heart", "a", True),
    ("am_michael", "a", True),
    ("af_bella", "a", True),
    ("bf_emma", "b", True),
    ("bm_george", "b", True),
    ("am_adam", "a", True),
    ("ef_dora", "a", False),
    ("em_alex", "a", False),
    ("hf_alpha", "a", False),
    ("if_sara", "a", False),
    ("pf_dora", "a", False),
    ("ff_siwis", "a", False),
]
DRINKS = [
    "fanta",
    "water",
    "lipton",
    "coca-cola",
    "soda",
    "lemonade",
    "pepsi",
    "orange juice",
    "milk",
    "sidral mundet",
    "iced tea",
    "red bull",
    "soju",
]
OUT_NAMES = ["Mohammed", "Ximena", "Siddharth", "Guadalupe", "Oluwaseun", "Bjorn"]
OUT_DRINKS = ["kombucha", "horchata", "sparkling water", "ginger ale"]
ALIASES = {"coca-cola": "coke", "sidral mundet": "sidral", "orange juice": "OJ"}
TEMPLATES = {
    "name": [
        "My name is {}.",
        "I'm {}.",
        "{}.",
        "Hi, I am {}.",
        "Call me {}.",
        "Hello, my name is {}, nice to meet you.",
    ],
    "drink": [
        "I'd like a {}.",
        "My favorite drink is {}.",
        "{}, please.",
        "{}.",
        "I really like {}.",
        "Can I have some {}?",
    ],
}
NOISE = ["quiet", "music", "crowd", "fan"]

rng = random.Random(1384)
os.makedirs(OUT, exist_ok=True)
pipes = {c: KPipeline(lang_code=c, device="cuda") for c in "ab"}
items = []
for i, (voice, code, native) in enumerate(VOICES):
    cond = {
        "noise": NOISE[i % 4],
        "snr": rng.choice([20, 10, 5]),
        "distance": rng.choice([0.5, 1.5, 3.0]),
    }
    for trial in range(TRIALS):
        for slot in ("name", "drink"):
            out = rng.random() < 0.25
            if slot == "name":
                intended = spoken = rng.choice(OUT_NAMES if out else NAMES)
            else:
                intended = spoken = rng.choice(OUT_DRINKS if out else DRINKS)
                if intended in ALIASES and rng.random() < 0.6:
                    spoken = ALIASES[intended]
            text = rng.choice(TEMPLATES[slot]).format(spoken)
            speed = rng.choice([0.9, 1.0, 1.0, 1.15])
            audio = np.concatenate(
                [
                    r.audio.cpu().numpy()
                    for r in pipes[code](text, voice=voice, speed=speed)
                ]
            )
            path = f"spk{i:02d}_{trial}_{slot}.wav"
            with wave.open(os.path.join(OUT, path), "wb") as w:
                w.setnchannels(1), w.setsampwidth(2), w.setframerate(24000)
                w.writeframes(
                    (np.clip(audio, -1, 1) * 32767).astype(np.int16).tobytes()
                )
            items.append(
                {
                    "file": path,
                    "speaker": f"spk{i:02d}",
                    "voice": voice,
                    "native": native,
                    **cond,
                    "slot": slot,
                    "intended": intended,
                    "spoken": spoken,
                    "text": text,
                    "out_of_list": out,
                }
            )
    print(f"{voice}: done", flush=True)
json.dump(items, open(os.path.join(OUT, "items.json"), "w"), indent=1)
print(f"{len(items)} utterances from {len(VOICES)} voices")
