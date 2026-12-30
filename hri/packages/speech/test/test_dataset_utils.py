"""Run outside the containers with: python -m pytest hri/packages/speech/test/"""

import json
import os
import sys
from unittest.mock import MagicMock

import numpy as np
import soundfile as sf

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from speech.dataset_utils import DatasetRecorder  # noqa: E402

SAMPLE_RATE = 16000
CHUNK_SIZE = 512
NUM_CHUNKS = 10
SAMPLES = np.arange(NUM_CHUNKS * CHUNK_SIZE, dtype=np.int16)
CHUNKS = np.split(SAMPLES, NUM_CHUNKS)

TRANSCRIPTION = "café"  # non-ASCII, to check that it is saved readable
DOA = [90, 91]

MAX_MB = 10  # far above the size of the test clips
NO_MIN_FREE_GB = 0
MORE_FREE_GB_THAN_ANY_DISK = 1e9


def record(tmp_path, chunks, min_free_gb=NO_MIN_FREE_GB):
    """Save one listen with TRANSCRIPTION and DOA, and wait until it is written.

    Returns its clip_id, the raw line of hears.jsonl and the folder of the day.
    """
    recorder = DatasetRecorder(
        MagicMock(), MAX_MB, min_free_gb, root=tmp_path, sample_rate=SAMPLE_RATE
    )
    clip_id = recorder.save(chunks, {"transcription": TRANSCRIPTION, "doa": DOA})
    recorder.close()
    (path,) = tmp_path.glob("*/hears.jsonl")
    return clip_id, path.read_text(encoding="utf-8"), path.parent


def test_clip_is_lossless_and_linked_to_its_record(tmp_path):
    clip_id, line, day_dir = record(tmp_path, CHUNKS)
    assert TRANSCRIPTION in line
    rec = json.loads(line)
    assert rec["clip_id"] == clip_id
    assert rec["transcription"] == TRANSCRIPTION
    assert rec["doa"] == DOA
    assert rec["duration"] == len(SAMPLES) / SAMPLE_RATE
    audio, rate = sf.read(day_dir / rec["audio"], dtype="int16")
    assert rate == SAMPLE_RATE
    np.testing.assert_array_equal(audio, SAMPLES)


def test_silence_has_no_clip(tmp_path):
    _, line, day_dir = record(tmp_path, [])
    assert json.loads(line)["audio"] is None
    assert not list(day_dir.glob("*.flac"))


def test_size_limit_counts_previous_runs_and_keeps_the_text(tmp_path):
    record(tmp_path / "a", CHUNKS)
    (clip,) = (tmp_path / "a").glob("*/*.flac")
    limit = clip.stat().st_size / 1e6
    recorder = DatasetRecorder(MagicMock(), limit, NO_MIN_FREE_GB, root=tmp_path / "a")
    recorder.save(CHUNKS, {})
    recorder.close()
    records = (clip.parent / "hears.jsonl").read_text(encoding="utf-8").splitlines()
    assert json.loads(records[-1])["audio"] is None
    assert list((tmp_path / "a").glob("*/*.flac")) == [clip]
    recorder.logger.warn.assert_called_once()


def test_low_disk_saves_only_the_text(tmp_path):
    _, line, _ = record(tmp_path, CHUNKS, min_free_gb=MORE_FREE_GB_THAN_ANY_DISK)
    assert json.loads(line)["audio"] is None


def test_write_errors_never_reach_the_caller(tmp_path):
    (tmp_path / "file").write_text("")
    recorder = DatasetRecorder(
        MagicMock(), MAX_MB, NO_MIN_FREE_GB, root=tmp_path / "file"
    )
    assert recorder.save(CHUNKS, {})
    recorder.close()
    recorder.logger.error.assert_called_once()
