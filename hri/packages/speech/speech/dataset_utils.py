"""Local dataset of everything the robot hears (#1557), see docs/ai/hri_dataset.md."""

import json
import shutil
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
from pathlib import Path

import numpy as np
import soundfile as sf

_WORKSPACE_SRC = Path("/workspace/src")


def dataset_root() -> Path:
    if _WORKSPACE_SRC.is_dir():
        return _WORKSPACE_SRC / "logs" / "hri_dataset"
    return Path.home() / ".frida" / "hri_dataset"


class DatasetRecorder:
    """Writes one FLAC clip and one JSONL record per listen, from a background thread.

    Once the clips reach max_mb, or the disk has less than min_free_gb left, only the
    JSONL record is written. Nothing is ever deleted.
    """

    def __init__(self, logger, max_mb, min_free_gb, root=None, sample_rate=16000):
        self.logger = logger
        self.max_bytes = max_mb * 1e6
        self.min_free_bytes = min_free_gb * 1e9
        self.root = Path(root) if root else dataset_root()
        self.sample_rate = sample_rate
        self.used_bytes = sum(f.stat().st_size for f in self.root.glob("*/*.flac"))
        self._full_warned = False
        self._writer = ThreadPoolExecutor(max_workers=1)

    def save(self, chunks: list[np.ndarray], record: dict) -> str:
        """Queue a listen to be written. Returns its clip_id."""
        now = datetime.now()
        clip_id = now.strftime("%Y%m%d_%H%M%S_%f")[:-3]
        record = {"clip_id": clip_id, "timestamp": now.isoformat(), **record}
        self._writer.submit(self._write, self.root / clip_id[:8], chunks, record)
        return clip_id

    def close(self):
        self._writer.shutdown(wait=True)

    def _has_space(self) -> bool:
        if (
            self.used_bytes < self.max_bytes
            and shutil.disk_usage(self.root).free > self.min_free_bytes
        ):
            return True
        if not self._full_warned:
            self._full_warned = True
            self.logger.warn(
                f"HRI dataset is out of space, saving no more audio: {self.root}"
            )
        return False

    def _write(self, day_dir: Path, chunks: list[np.ndarray], record: dict) -> None:
        try:
            day_dir.mkdir(parents=True, exist_ok=True)
            record["audio"] = None
            record["duration"] = sum(map(len, chunks)) / self.sample_rate
            if chunks and self._has_space():
                path = day_dir / f"{record['clip_id']}.flac"
                sf.write(
                    path, np.concatenate(chunks), self.sample_rate, subtype="PCM_16"
                )
                self.used_bytes += path.stat().st_size
                record["audio"] = path.name
            with open(day_dir / "hears.jsonl", "a", encoding="utf-8") as f:
                f.write(json.dumps(record, ensure_ascii=False) + "\n")
        except Exception as e:
            self.logger.error(f"Failed writing the HRI dataset: {e}")
