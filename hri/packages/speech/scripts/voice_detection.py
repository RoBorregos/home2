#!/usr/bin/env python3

import collections
import os
import time
import wave

import numpy as np
import rclpy
from frida_interfaces.msg import AudioData
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from speech.silero_vad_utils import FRAME_SAMPLES, SileroVAD, default_silero_path
from std_msgs.msg import Bool

INT16_SCALE = 32768.0


class VoiceDetection(Node):
    """Forwards speech to the STT: Silero VAD with pre-roll and a silence tail."""

    def __init__(self):
        super().__init__("voice_detection")

        self.declare_parameter("RAW_AUDIO_TOPIC", "/hri/rawAudioChunk")
        self.declare_parameter("VAD_AUDIO_TOPIC", "/hri/vadAudioChunk")
        self.declare_parameter("VOICE_ACTIVITY_TOPIC", "/hri/voice_activity")
        self.declare_parameter("SAYING_TOPIC", "/saying")
        self.declare_parameter("ENABLE_VAD", True)
        self.declare_parameter("SILERO_MODEL", "")
        self.declare_parameter("START_THRESHOLD", 0.5)
        self.declare_parameter("END_THRESHOLD", 0.35)
        self.declare_parameter("PRE_ROLL", 0.5)
        self.declare_parameter("VAD_SILENCE_LIMIT", 1.5)
        self.declare_parameter("TTS_TAIL", 0.3)
        self.declare_parameter("STATE_RESET", 3.0)
        self.declare_parameter("SAMPLE_RATE", 16000)
        self.declare_parameter("DEBUG", False)

        audio_topic = self.get_parameter("RAW_AUDIO_TOPIC").value
        vad_topic = self.get_parameter("VAD_AUDIO_TOPIC").value
        activity_topic = self.get_parameter("VOICE_ACTIVITY_TOPIC").value
        self.enable_vad = self.get_parameter("ENABLE_VAD").value
        self.start_threshold = self.get_parameter("START_THRESHOLD").value
        self.end_threshold = self.get_parameter("END_THRESHOLD").value
        self.silence_limit = self.get_parameter("VAD_SILENCE_LIMIT").value
        self.tts_tail = self.get_parameter("TTS_TAIL").value
        self.state_reset = self.get_parameter("STATE_RESET").value
        self.sample_rate = self.get_parameter("SAMPLE_RATE").value
        self.debug = self.get_parameter("DEBUG").value
        self.pre_roll_samples = int(
            self.get_parameter("PRE_ROLL").value * self.sample_rate
        )
        silero_path = self.get_parameter("SILERO_MODEL").value or default_silero_path()

        self.vad = SileroVAD(silero_path, self.sample_rate)
        self._pending = np.zeros(0, dtype=np.float32)
        self._pre_roll: collections.deque[bytes] = collections.deque()
        self._pre_roll_samples_held = 0
        self._speech_active = False
        self._silence = 0.0
        self._idle = 0.0
        self._saying = False
        self._muted_until = 0.0

        if self.debug:
            self._debug_dir = "/tmp/vad_debug"
            os.makedirs(self._debug_dir, exist_ok=True)
            self._segment_count = 0
            self._debug_buffer: list[bytes] = []

        self._audio_pub = self.create_publisher(AudioData, vad_topic, 10)
        self._activity_pub = self.create_publisher(Bool, activity_topic, 10)
        self.create_subscription(AudioData, audio_topic, self._audio_cb, 10)
        self.create_subscription(
            Bool, self.get_parameter("SAYING_TOPIC").value, self._saying_cb, 10
        )

        if not self.enable_vad:
            self._activity_pub.publish(Bool(data=True))
            self.get_logger().info(
                "ENABLE_VAD=False. Passing all audio through without filtering."
            )

        self.get_logger().info(
            f"VoiceDetection ready (Silero {'v5' if self.vad.is_v5 else 'v4'})"
        )
        self.get_logger().debug(
            f"VoiceDetection | in: {audio_topic} | out: {vad_topic}"
        )

    def _saying_cb(self, msg: Bool) -> None:
        """Mute while the robot talks so its own voice never opens or ends an utterance."""
        self._saying = msg.data
        if not msg.data:
            self._muted_until = time.monotonic() + self.tts_tail

    def _speech_prob(self, audio: np.ndarray) -> float:
        """Highest Silero probability over the whole frames available in this chunk."""
        samples = np.concatenate(
            [self._pending, audio.astype(np.float32) / INT16_SCALE]
        )
        n = len(samples) // FRAME_SAMPLES * FRAME_SAMPLES
        self._pending = samples[n:]
        probs = [
            self.vad(samples[i : i + FRAME_SAMPLES]) for i in range(0, n, FRAME_SAMPLES)
        ]
        return max(probs, default=0.0)

    def _mute(self) -> None:
        if self._speech_active:
            self._end_speech()
        if self._pending.size or self._pre_roll:
            self.vad.reset()
            self._pending = np.zeros(0, dtype=np.float32)
            self._pre_roll.clear()
            self._pre_roll_samples_held = 0

    def _publish(self, data: bytes) -> None:
        self._audio_pub.publish(AudioData(data=data))
        if self.debug:
            self._debug_buffer.append(data)

    def _hold_pre_roll(self, data: bytes) -> None:
        """Keep the last PRE_ROLL seconds so the first word is not lost."""
        self._pre_roll.append(data)
        self._pre_roll_samples_held += len(data) // 2
        while (
            self._pre_roll_samples_held - len(self._pre_roll[0]) // 2
            >= self.pre_roll_samples
        ):
            self._pre_roll_samples_held -= len(self._pre_roll.popleft()) // 2

    def _start_speech(self) -> None:
        self._speech_active = True
        self._silence = 0.0
        self._activity_pub.publish(Bool(data=True))
        while self._pre_roll:
            self._publish(self._pre_roll.popleft())
        self._pre_roll_samples_held = 0

    def _end_speech(self) -> None:
        self._speech_active = False
        self._silence = 0.0
        self._activity_pub.publish(Bool(data=False))
        if self.debug:
            self._save_debug_segment()

    def _save_debug_segment(self) -> None:
        """Save the forwarded utterance as a WAV in /tmp/vad_debug/."""
        if not self._debug_buffer:
            return
        self._segment_count += 1
        name = f"segment_{self._segment_count:03d}_{time.strftime('%Y%m%d_%H%M%S')}.wav"
        with wave.open(os.path.join(self._debug_dir, name), "wb") as wf:
            wf.setnchannels(1)
            wf.setsampwidth(2)
            wf.setframerate(self.sample_rate)
            wf.writeframes(b"".join(self._debug_buffer))
        self.get_logger().info(f"[VAD DEBUG] Saved segment: {name}")
        self._debug_buffer = []

    def _audio_cb(self, msg: AudioData) -> None:
        if not self.enable_vad:
            self._audio_pub.publish(msg)
            return

        if self._saying or time.monotonic() < self._muted_until:
            self._mute()
            return

        data = bytes(msg.data)
        duration = len(data) / 2 / self.sample_rate
        prob = self._speech_prob(np.frombuffer(data, dtype=np.int16))

        if not self._speech_active:
            self._hold_pre_roll(data)
            if prob >= self.start_threshold:
                self._idle = 0.0
                self._start_speech()
                return
            # Silero adapts to long background sound and then misses quiet speech
            self._idle += duration
            if self._idle >= self.state_reset:
                self._idle = 0.0
                self.vad.reset()
            return

        self._publish(data)
        if prob >= self.end_threshold:
            self._silence = 0.0
            return
        self._silence += duration
        if self._silence >= self.silence_limit:
            self._end_speech()


def main(args=None):
    rclpy.init(args=args)
    node = VoiceDetection()
    try:
        rclpy.spin(node)
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
