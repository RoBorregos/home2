# ask_and_confirm confidence policy (#1384)

## What it does
After hearing an answer, `HRITasks.ask_and_confirm` picks one of three actions:

| Decision | Robot | HRIC |
|---|---|---|
| accept | keeps the value without asking | +15 if right, −40 if wrong |
| repeat | "Sorry, I couldn't hear you, could you repeat?", then listens again without re-asking | free (not a non-essential question) |
| confirm | "Did you say X?" (the user can say yes, no, or correct it) | non-essential question |

A logistic model (`frida_constants/data/confidence_model.json`) estimates `p(correct)` from the Whisper word
confidences of the extracted value and of the whole transcription, the option similarity, exact match, whether the
LLM normalized the value, length, and the segment `avg_logprob` / `no_speech_prob` that the STT now returns.

- `p >= accept`: accept. `p < repeat`: repeat. Otherwise confirm.
- On the last attempt the robot confirms instead of asking to repeat.
- `always_confirm=True` (GPSR) and the time budget (`priority`) work as before.

The previous rule (`legacy`) accepted when the average word confidence and the option similarity were both above
0.7 (`SKIP_CONFIRMATION_*_THRESHOLD`), and confirmed otherwise. It also had a bug: a value normalized by the LLM
("coke" → "Coca-Cola") had no matching words, so its confidence was 0 and it was always confirmed. That is fixed
for every policy (fuzzy span, then whole-transcription fallback; `CONFIDENCE_FIX_MATCHING`).

## Configuration (`frida_constants/hri_constants.py`)
| Constant | Value | Meaning |
|---|---|---|
| `CONFIDENCE_POLICY` | `{"hric": "three_way", "default": "legacy"}` | Per task: `legacy`, `binary` (accept/confirm), `three_way` |
| `CONFIDENCE_THRESHOLDS` | `{"default": {"accept": 0.9, "repeat": 0.3}}` | τ per task |
| `CONFIDENCE_FIX_MATCHING` | `True` | Normalization-bug fix |
| `CONFIDENCE_LOG_ENABLED` | `True` | Decision log |
| `CONFIDENCE_MODEL_PATH` | `confidence_model.json` | Model in `frida_constants/data/` |

To go back to the old behavior in HRIC, set `CONFIDENCE_POLICY = {"default": "legacy"}`. If the model file is
missing, the calibrated policies fall back to `legacy` with a warning.

## Decision log
Every attempt is written to `logs/hri_decisions/<task>_<date>.jsonl`: question, transcription, extracted value,
words and confidences, STT scores, features, decision, `p_correct`, the confirmation answer and, if the user
corrected the value, `corrected_to`. `outcome` is the value returned to the task (null if the attempt failed) and
`clip_id` links to the audio (see `hri_dataset.md`). These logs are the data to recalibrate the model and τ with real people.

## Why 0.90 / 0.30
Benchmark on the Jetson AGX Orin (2026-12-17): 216 HRIC name/drink answers synthesized with 12 Kokoro voices (6
accented), with noise, reverb and distance, transcribed by the robot's `distil-large-v3` (extraction emulated).

| Policy | Wrong values stored | "Did you say X?" | Repeat | HRIC pts / attempt |
|---|---|---|---|---|
| legacy 0.7/0.7 (before) | 13.6% | 31% | 0% | +2.9 |
| legacy + normalization fix | 9.8% | 32% | 0% | +4.8 |
| three_way 0.52 / 0.50 | 7.5% | 0% | 36% | +5.6 |
| **three_way 0.90 / 0.30** | **1.4%** | 44% | 22% | +4.3 |

- The model predicts a correct value much better than the old average confidence (AUROC 0.93 vs 0.81).
- 0.90 / 0.30 is the production choice: wrong guest info costs −40, and it stores ~10× fewer wrong values than
  the old rule. 0.52 / 0.50 scores more on paper but stores 5× more wrong values.
- The model was fitted on synthetic speech (edge-tts). Before RoboCup, recalibrate with real speakers using the
  decision log. The analysis pipeline lives in the branch `1384-confidence-calibrated-clarification`
  (`research/confidence_calibration/`).

## Deploy
The STT now returns `avg_logprob` and `no_speech_prob` (`SpeechStream.action`, `speech.proto`): rebuild
`frida_interfaces` and the speech proto in the hri containers. If they are missing, the model ignores those two
features instead of reading them as 0.
