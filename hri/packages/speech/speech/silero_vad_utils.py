"""Streaming Silero VAD v5."""

from __future__ import annotations

import os

import numpy as np
import onnxruntime as ort
from ament_index_python.packages import get_package_share_directory

FRAME_SAMPLES = 512
CONTEXT_SAMPLES = 64
SRC_SPEECH_DIR = "/workspace/src/hri/packages/speech"
MODEL_FILE = os.path.join("assets", "downloads", "silero_vad.onnx")


def default_silero_path() -> str:
    # Downloaded by docker/hri/scripts/download-model.sh
    path = os.path.join(SRC_SPEECH_DIR, MODEL_FILE)
    if os.path.isfile(path):
        return path
    return os.path.join(get_package_share_directory("speech"), MODEL_FILE)


class SileroVAD:
    def __init__(self, model_path: str, sample_rate: int = 16000) -> None:
        opts = ort.SessionOptions()
        opts.intra_op_num_threads = 1
        opts.inter_op_num_threads = 1
        opts.log_severity_level = 3
        self.session = ort.InferenceSession(
            model_path, sess_options=opts, providers=["CPUExecutionProvider"]
        )
        self._sr = np.array(sample_rate, dtype=np.int64)
        self.reset()

    def reset(self) -> None:
        self._state = np.zeros((2, 1, 128), dtype=np.float32)
        self._context = np.zeros(CONTEXT_SAMPLES, dtype=np.float32)

    def __call__(self, frame: np.ndarray) -> float:
        frame = np.asarray(frame, dtype=np.float32)
        if frame.shape[0] != FRAME_SAMPLES:
            raise ValueError(f"Silero expects {FRAME_SAMPLES} samples per frame")
        x = np.concatenate([self._context, frame])[None, :]
        out, self._state = self.session.run(
            None, {"input": x, "state": self._state, "sr": self._sr}
        )
        self._context = x[0, -CONTEXT_SAMPLES:]
        return float(np.asarray(out).reshape(-1)[0])
