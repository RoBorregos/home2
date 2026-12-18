# HRI dataset (#1557)

Every run records what the robot heard and what it decided, to fine-tune or evaluate the HRI pipeline later.
Everything stays on the robot: `logs/hri_dataset/` and `logs/hri_decisions/` are gitignored. The clips are
people's voices, so don't upload them anywhere without their consent.

## What is saved
| File | Written by | Content |
|---|---|---|
| `logs/hri_dataset/<day>/<clip_id>.flac` | `hear_streaming` (HRI Orin) | Audio sent to the STT, 16 kHz mono, lossless |
| `logs/hri_dataset/<day>/hears.jsonl` | `hear_streaming` (HRI Orin) | One line per listen: transcription, word confidences, STT scores, DOA, hotwords, prompt, stop reason |
| `logs/hri_decisions/<task>_<date>.jsonl` | `task_manager` (main Orin) | One line per `ask_and_confirm` attempt: extracted value, decision, confirmation answer, `outcome` |

Join both with `clip_id`. `hears.jsonl` covers every listen, also `confirm()`, keywords and direct `hear()` calls,
which have no line in `hri_decisions`.

- `doa`: raw ReSpeaker angles (0-359°, moving average, one every 0.5 s) during the listen. Empty without a ReSpeaker.
- `outcome`: the value returned to the task, null if the attempt failed. It is not ground truth: a wrong value
  accepted without confirming is only found by listening to the clip.
- The audio is what the VAD let through, so speech the VAD missed is not in the dataset.

## Cost
Measured on the HRI Orin with the 5 s clips of `hri/benchmarks/stt/recordings`, one core:

| Format | Size | CPU per clip |
|---|---|---|
| WAV | 32 KB/s | 0.2 ms |
| **FLAC** | **12 KB/s** | **1.8 ms** |
| Vorbis | 3.5 KB/s | 16 ms |
| Opus | 2.5 KB/s | 68 ms |

FLAC is used because it is lossless. Clips are written in a background thread after each listen.

## Configuration (`frida_constants/hri_constants.py`)
| Constant | Value | Meaning |
|---|---|---|
| `HRI_DATASET_ENABLED` | `True` | Record clips and `hears.jsonl` |
| `HRI_DATASET_MAX_MB` | `1000` | Limit for the clips (~23 h of speech) |
| `HRI_DATASET_MIN_FREE_GB` | `5` | No clips with less free disk than this |

At either limit the node warns once and saves only the text. Nothing is deleted: move the old days off the robot
to make room.

## Deploy
`SpeechStream.action` has a new `clip_id`: rebuild `frida_interfaces` in the hri and integration containers.
