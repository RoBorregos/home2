# ask_and_confirm confidence policy (#1384)

## What it does
After hearing an answer, `HRITasks.ask_and_confirm` picks one of three actions:

| Decision | Robot | HRIC |
|---|---|---|
| accept | keeps the value without asking | +15 if right, −40 if wrong |
| repeat | "Sorry, I couldn't hear you, could you repeat?", then listens again without re-asking | free (not a non-essential question) |
| confirm | "Did you say X?" (the user can say yes, no, or correct it) | non-essential question |

A logistic model (`frida_constants/data/confidence_model.json`) estimates `p(correct)` from the product of the
Whisper word confidences of the extracted value, the lowest word confidence of the whole transcription, and the
segment `avg_logprob` that the STT now returns. Sentence length is not used: it made the robot confirm long answers
that were heard perfectly.

- `p >= accept`: accept. `p < repeat`: repeat. Otherwise confirm.
- It asks to repeat once per question (`CONFIDENCE_MAX_REPEATS`) and only if there is another attempt and time left
  in the budget; otherwise it confirms.
- A value that does not appear in what was said is always confirmed, in every policy. Known aliases ("coke" →
  "Coca-Cola", `ALIASES` in `confidence_policy.py`) use the confidence of the alias.
- `always_confirm=True` (GPSR) and the time budget (`priority`) work as before.

The previous rule (`legacy`) accepted when the average word confidence and the option similarity were both above
0.7 (`SKIP_CONFIRMATION_*_THRESHOLD`), and confirmed otherwise. It also had a bug: a value normalized by the LLM
("coke" → "Coca-Cola") had no matching words, so its confidence was 0 and it was always confirmed. That is fixed
for every policy (known aliases, then the closest span).

## Configuration (`frida_constants/hri_constants.py`)
| Constant | Value | Meaning |
|---|---|---|
| `CONFIDENCE_POLICY` | `{"hric": "three_way", "default": "legacy"}` | Per task: `legacy` or `three_way` |
| `CONFIDENCE_THRESHOLDS` | `{"default": {"accept": 0.85, "repeat": 0.3}}` | τ per task |
| `CONFIDENCE_MAX_REPEATS` | `1` | "Could you repeat?" per question |
| `CONFIDENCE_LOG_ENABLED` | `True` | Decision log |
| `CONFIDENCE_MODEL_PATH` | `confidence_model.json` | Model in `frida_constants/data/` |

To go back to the old behavior in HRIC, set `CONFIDENCE_POLICY = {"default": "legacy"}`. If the model file is
missing, the calibrated policies fall back to `legacy` with a warning.

## Decision log
Every attempt is written to `logs/hri_decisions/<task>_<date>.jsonl`: question, transcription, extracted value,
words and confidences, STT scores, features, decision, `p_correct`, the confirmation answer and, if the user
corrected the value, `corrected_to`. These logs are the data to recalibrate the model and τ with real people.

## Why 0.85 / 0.30
Benchmark on the Jetson AGX Orin (2026-12-17): 216 HRIC name/drink answers synthesized with 12 Kokoro voices (6
accented), with noise, reverb and distance, transcribed by the robot's `distil-large-v3` (extraction emulated).
The rows below use those same transcriptions; the current model was evaluated on them offline.

| Policy | Wrong values stored | "Did you say X?" | Repeat | HRIC pts / attempt |
|---|---|---|---|---|
| legacy 0.7/0.7 (before) | 13.6% | 31% | 0% | +2.9 |
| legacy now (aliases fixed) | 9.8% | 33% | 0% | +4.7 |
| first model, with sentence length, 0.90 / 0.30 | 1.4% | 44% | 22% | +4.3 |
| **three_way 0.85 / 0.30** | **0.9%** | 43% | 24% | +4.5 |

- Correct answers of 8+ words accepted directly: 11 of 14 (0 of 14 with the first model).
- It still asks more than `legacy` when the audio is clean: it accepts 65% of the correct answers without noise,
  `legacy` accepts all of them. That is the price of storing ~10x fewer wrong values (a wrong one costs -40).
- If the STT does not send `avg_logprob`, the wrong values stay at 0.9% and it confirms more (50%).
- The model was fitted on synthetic speech (771 edge-tts answers, 41 voices). Before RoboCup, recalibrate with real
  speakers using the decision log. The analysis pipeline lives in the branch
  `1384-confidence-calibrated-clarification` (`research/confidence_calibration/`).

## Deploy
The STT now returns `avg_logprob` and `no_speech_prob` (`speech.proto`, `SpeechStream.action`):
- Rebuild the `hri-stt` image: `proto_interfaces` is installed inside it. With an old image the robot still hears,
  but without the scores.
- Rebuild `frida_interfaces` in the hri and task_manager containers.

A missing score reaches the policy as NaN (not 0.0) and the model ignores it.
