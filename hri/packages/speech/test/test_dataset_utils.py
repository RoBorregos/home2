"""Run outside the containers with: python -m pytest hri/packages/speech/test/"""

import json
import os
import sys
from unittest.mock import MagicMock

import numpy as np
import soundfile as sf

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from speech.dataset_utils import DatasetRecorder  # noqa: E402

CHUNKS = [np.arange(i * 512, (i + 1) * 512, dtype=np.int16) for i in range(10)]


def record(tmp_path, chunks, max_mb=10, min_free_gb=0):
    recorder = DatasetRecorder(MagicMock(), max_mb, min_free_gb, root=tmp_path)
    clip_id = recorder.save(chunks, {"transcription": "café", "doa": [90, 91]})
    recorder.close()
    (path,) = tmp_path.glob("*/hears.jsonl")
    return recorder, clip_id, json.loads(path.read_text()), path.parent


def test_clip_is_lossless_and_linked_to_its_record(tmp_path):
    _, clip_id, rec, day_dir = record(tmp_path, CHUNKS)
    assert rec["clip_id"] == clip_id
    assert rec["transcription"] == "café"
    assert rec["doa"] == [90, 91]
    assert rec["duration"] == 5120 / 16000
    audio, rate = sf.read(day_dir / rec["audio"], dtype="int16")
    assert rate == 16000
    np.testing.assert_array_equal(audio, np.concatenate(CHUNKS))


def test_silence_has_no_clip(tmp_path):
    _, _, rec, day_dir = record(tmp_path, [])
    assert rec["audio"] is None
    assert not list(day_dir.glob("*.flac"))


def test_size_limit_counts_previous_runs_and_keeps_the_text(tmp_path):
    record(tmp_path / "a", CHUNKS)
    (clip,) = (tmp_path / "a").glob("*/*.flac")
    limit = clip.stat().st_size / 1e6
    recorder = DatasetRecorder(MagicMock(), limit, 0, root=tmp_path / "a")
    recorder.save(CHUNKS, {})
    recorder.close()
    records = (clip.parent / "hears.jsonl").read_text().splitlines()
    assert json.loads(records[-1])["audio"] is None
    assert list((tmp_path / "a").glob("*/*.flac")) == [clip]
    recorder.logger.warn.assert_called_once()


def test_low_disk_saves_only_the_text(tmp_path):
    _, _, rec, _ = record(tmp_path, CHUNKS, min_free_gb=1e9)
    assert rec["audio"] is None


def test_write_errors_never_reach_the_caller(tmp_path):
    (tmp_path / "file").write_text("")
    recorder = DatasetRecorder(MagicMock(), 10, 0, root=tmp_path / "file")
    assert recorder.save(CHUNKS, {})
    recorder.close()
    recorder.logger.error.assert_called_once()
