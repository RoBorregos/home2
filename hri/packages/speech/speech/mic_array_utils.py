"""ReSpeaker 4-mic array: sound direction (SRP-PHAT)."""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

SPEED_OF_SOUND = 343.0
RESPEAKER_V2_RADIUS = 0.032
RESPEAKER_V2_MIC_ANGLES_DEG = (0.0, 90.0, 180.0, 270.0)


def wrap180(deg):
    """Wrap degrees to (-180, 180]."""
    out = (np.asarray(deg, dtype=np.float64) + 180.0) % 360.0 - 180.0
    out = np.where(out == -180.0, 180.0, out)
    return float(out) if np.ndim(out) == 0 else out


def circ_diff(a, b):
    """Signed angular difference a - b in degrees, wrapped to (-180, 180]."""
    return wrap180(np.asarray(a) - np.asarray(b))


@dataclass
class ArrayGeometry:
    """Mic positions in the array frame and its yaw offset to the robot."""

    radius: float = RESPEAKER_V2_RADIUS
    mic_angles_deg: tuple = RESPEAKER_V2_MIC_ANGLES_DEG
    offset_deg: float = 0.0

    @property
    def positions(self) -> np.ndarray:
        a = np.radians(np.asarray(self.mic_angles_deg, dtype=np.float64))
        return np.stack([self.radius * np.cos(a), self.radius * np.sin(a)], axis=1)

    def to_robot(self, array_deg):
        return wrap180(np.asarray(array_deg, dtype=np.float64) + self.offset_deg)


@dataclass
class DoaConfig:
    """SRP-PHAT settings and when the node localizes."""

    sample_rate: int = 16000
    n_fft: int = 512
    hop: int = 256
    f_min: float = 250.0
    f_max: float = 3800.0
    grid_step_deg: float = 2.0
    noise_tau_sec: float = 4.0
    noise_sub: float = 1.0
    min_frame_snr_db: float = 3.0
    # Localize the last window_sec of audio every update_sec.
    window_sec: float = 1.0
    update_sec: float = 0.25
    # Fewer useful frames than this in the window gives no estimate.
    min_frames: int = 15
    # Audio is dropped while the robot speaks and this long after.
    tts_tail_sec: float = 0.3
    geometry: ArrayGeometry = field(default_factory=ArrayGeometry)


@dataclass
class DoaEstimate:
    azimuth_deg: float
    confidence: float
    frames: int


class SrpPhat:
    """SRP-PHAT direction of arrival over a sliding window of STFT frames.

    Frames outside speech (``set_speech(False)``) update the noise estimate;
    ``localize`` uses the frames above the noise floor.
    """

    def __init__(self, cfg: DoaConfig | None = None):
        self.cfg = c = cfg or DoaConfig()
        self.window = np.sqrt(np.hanning(c.n_fft + 1)[:-1]).astype(np.float32)
        freqs = np.fft.rfftfreq(c.n_fft, 1.0 / c.sample_rate)
        self.bins = np.where((freqs >= c.f_min) & (freqs <= c.f_max))[0]
        self.grid = np.arange(0.0, 360.0, c.grid_step_deg)
        pos = c.geometry.positions
        n_mics = pos.shape[0]
        self.pairs = [(i, j) for i in range(n_mics) for j in range(i + 1, n_mics)]
        th = np.radians(self.grid)
        u = np.stack([np.cos(th), np.sin(th)], axis=1)
        tau = -(u @ pos.T) / SPEED_OF_SOUND
        dtau = np.stack([tau[:, i] - tau[:, j] for i, j in self.pairs], axis=1)
        w = 2 * np.pi * freqs[self.bins]
        self.steer = np.exp(1j * w[None, :, None] * dtau[:, None, :]).astype(
            np.complex64
        )
        self.max_frames = int(np.ceil(c.window_sec * c.sample_rate / c.hop))
        self._buf = np.zeros((0, n_mics), dtype=np.float32)
        self._frames = []
        self.noise_cov = None
        self.noise_floor_db = None
        self._alpha = 1.0 - np.exp(-c.hop / (c.noise_tau_sec * c.sample_rate))
        self.speech = False

    def set_speech(self, active: bool) -> None:
        self.speech = bool(active)

    def reset(self) -> None:
        """Drop buffered audio, keeping the noise estimate."""
        self._buf = self._buf[:0]
        self._frames.clear()

    def push(self, mics: np.ndarray) -> None:
        """Add float samples in [-1, 1], shape (n, n_mics)."""
        c = self.cfg
        self._buf = np.concatenate([self._buf, mics.astype(np.float32)], axis=0)
        while self._buf.shape[0] >= c.n_fft:
            seg = self._buf[: c.n_fft] * self.window[:, None]
            self._buf = self._buf[c.hop :]
            spec = np.fft.rfft(seg, axis=0)[self.bins].astype(np.complex64)
            db = 10 * np.log10(float(np.mean(np.abs(spec) ** 2)) + 1e-12)
            if self.noise_floor_db is None:
                self.noise_floor_db = db
            if self.speech:
                self.noise_floor_db = min(self.noise_floor_db, db + 20.0)
            else:
                cov = np.einsum("km,kn->kmn", spec, spec.conj())
                if self.noise_cov is None:
                    self.noise_cov = cov
                else:
                    self.noise_cov += self._alpha * (cov - self.noise_cov)
                self.noise_floor_db += self._alpha * (db - self.noise_floor_db)
            self._frames.append((spec, db))
            if len(self._frames) > self.max_frames:
                self._frames.pop(0)

    def localize(self) -> DoaEstimate | None:
        """Direction over the window, or None without enough useful frames."""
        c = self.cfg
        floor = self.noise_floor_db if self.noise_floor_db is not None else -120.0
        sel = [s for s, db in self._frames if db >= floor + c.min_frame_snr_db]
        if len(sel) < c.min_frames:
            return None
        X = np.stack(sel, axis=0)
        R = np.einsum("fkm,fkn->kmn", X, X.conj()) / X.shape[0]
        if self.noise_cov is not None and c.noise_sub > 0:
            R = R - c.noise_sub * self.noise_cov
        srp = self._srp_map(R)
        best = max(_circular_peaks(srp), key=lambda i: srp[i])
        spread = float(np.std(srp)) + 1e-9
        conf = float(np.clip((srp[best] - np.median(srp)) / (4.0 * spread), 0, 1))
        return DoaEstimate(
            azimuth_deg=float(c.geometry.to_robot(self.grid[best])),
            confidence=conf,
            frames=len(sel),
        )

    def _srp_map(self, R: np.ndarray) -> np.ndarray:
        G = np.stack([R[:, i, j] for i, j in self.pairs], axis=1)
        G = G / (np.abs(G) + 1e-12)
        return np.real(np.einsum("gkp,kp->g", self.steer, G)) / G.size


def _circular_peaks(x: np.ndarray) -> list[int]:
    left = np.roll(x, 1)
    right = np.roll(x, -1)
    idx = np.where((x >= left) & (x > right))[0]
    return list(idx) if idx.size else [int(np.argmax(x))]
