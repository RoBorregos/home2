"""Synthetic check of the ReSpeaker sound direction (SRP-PHAT).

Delays a voice-like signal to each mic for a known direction and checks the
estimate. Run: python3 -m pytest hri/benchmarks/sound_direction
"""

import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "packages" / "speech"))
from speech.mic_array_utils import (  # noqa: E402
    SPEED_OF_SOUND,
    ArrayGeometry,
    DoaConfig,
    SrpPhat,
    circ_diff,
)

SR = 16000
CHUNK = 1024
MAX_ERROR_DEG = 10.0


def voice_like(seconds: float, rng: np.random.Generator) -> np.ndarray:
    """Harmonics of a gliding pitch plus noise, under a syllable envelope."""
    t = np.arange(int(seconds * SR)) / SR
    f0 = 140 + 30 * np.sin(2 * np.pi * 0.7 * t)
    phase = 2 * np.pi * np.cumsum(f0) / SR
    s = sum(np.sin(k * phase) / k for k in range(1, 20))
    s = s + 0.3 * rng.standard_normal(t.size)
    envelope = 0.5 + 0.5 * np.abs(np.sin(2 * np.pi * 2.5 * t))
    return s * envelope


def at_direction(s: np.ndarray, azimuth_deg: float, geo: ArrayGeometry) -> np.ndarray:
    """(n, 4) mic signals of a far-field source, with fractional delays."""
    u = np.array([np.cos(np.radians(azimuth_deg)), np.sin(np.radians(azimuth_deg))])
    tau = -(geo.positions @ u) / SPEED_OF_SOUND
    n = 2 * s.size
    spec = np.fft.rfft(s, n)
    f = np.fft.rfftfreq(n, 1.0 / SR)
    return np.stack(
        [np.fft.irfft(spec * np.exp(-2j * np.pi * f * d), n)[: s.size] for d in tau],
        axis=1,
    )


def run(srp: SrpPhat, mics: np.ndarray, speech: bool) -> None:
    srp.set_speech(speech)
    for i in range(0, mics.shape[0], CHUNK):
        srp.push(mics[i : i + CHUNK])


def make(seed: int = 0):
    cfg = DoaConfig(geometry=ArrayGeometry(offset_deg=0.0))
    return SrpPhat(cfg), cfg.geometry, np.random.default_rng(seed)


def noise(seconds: float, rng: np.random.Generator, level: float) -> np.ndarray:
    return level * rng.standard_normal((int(seconds * SR), 4))


@pytest.mark.parametrize("azimuth", [0.0, 90.0, -90.0, 180.0])
def test_direction_of_a_voice(azimuth):
    srp, geo, rng = make()
    voice = at_direction(voice_like(1.5, rng), azimuth, geo)
    voice *= 0.1 / np.std(voice)
    level = 0.1 / 10 ** (10 / 20)  # 10 dB SNR, uncorrelated per mic
    run(srp, noise(1.0, rng, level), speech=False)
    run(srp, voice + noise(1.5, rng, level), speech=True)
    est = srp.localize()
    assert est is not None
    assert abs(circ_diff(est.azimuth_deg, azimuth)) <= MAX_ERROR_DEG


def test_offset_rotates_the_estimate():
    cfg = DoaConfig(geometry=ArrayGeometry(offset_deg=-15.0))
    srp, rng = SrpPhat(cfg), np.random.default_rng(1)
    voice = at_direction(voice_like(1.5, rng), 90.0, cfg.geometry)
    run(srp, noise(1.0, rng, 1e-3), speech=False)
    run(srp, voice / np.std(voice) * 0.1, speech=True)
    est = srp.localize()
    assert est is not None
    assert abs(circ_diff(est.azimuth_deg, 75.0)) <= MAX_ERROR_DEG


def test_no_voice_gives_no_estimate():
    srp, _, rng = make()
    run(srp, noise(3.0, rng, 0.01), speech=False)
    assert srp.localize() is None


def test_robot_speech_dropped_by_reset_gives_no_estimate():
    srp, geo, rng = make()
    run(srp, noise(1.0, rng, 1e-3), speech=False)
    run(srp, at_direction(voice_like(1.0, rng), 45.0, geo) * 0.1, speech=True)
    srp.reset()
    assert srp.localize() is None
