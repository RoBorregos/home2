#!/usr/bin/env python3
"""ReSpeaker 4-mic array node: direction of the voice in base_link."""

import math
import os

# Stop OpenBLAS threads spinning (~50 % of an Orin core); set before numpy
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")

import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from frida_interfaces.msg import AudioData  # noqa: E402
from geometry_msgs.msg import Vector3Stamped  # noqa: E402
from rclpy.duration import Duration  # noqa: E402
from rclpy.executors import ExternalShutdownException  # noqa: E402
from rclpy.node import Node  # noqa: E402
from speech.mic_array_utils import ArrayGeometry, DoaConfig, SrpPhat  # noqa: E402
from std_msgs.msg import Bool  # noqa: E402

RESPEAKER_CHANNELS = 6
# Channels 1-4 are the raw mics; 0 is the on-board processed mix, 5 the playback.
RAW_MIC_CHANNELS = slice(1, 5)


class MicArray(Node):
    def __init__(self):
        super().__init__("mic_array")
        self.declare_parameter("MULTICHANNEL_AUDIO_TOPIC", "/hri/rawAudioMultichannel")
        self.declare_parameter("VOICE_ACTIVITY_TOPIC", "/hri/voice_activity")
        self.declare_parameter("SOUND_DIRECTION_TOPIC", "/hri/speech/sound_direction")
        self.declare_parameter("SAYING_TOPIC", "/saying")
        self.declare_parameter("DOA_OFFSET_DEG", 0.0)

        def param(name):
            return self.get_parameter(name).value

        geometry = ArrayGeometry(offset_deg=float(param("DOA_OFFSET_DEG")))
        self.cfg = DoaConfig(geometry=geometry)
        self.srp = SrpPhat(self.cfg)
        self.update_samples = int(self.cfg.update_sec * self.cfg.sample_rate)
        self.half_window = Duration(seconds=self.cfg.window_sec / 2)
        self._since_update = 0
        self._saying = False
        self._muted_until = self.get_clock().now()

        self.direction_pub = self.create_publisher(
            Vector3Stamped, param("SOUND_DIRECTION_TOPIC"), 10
        )
        self.create_subscription(
            AudioData, param("MULTICHANNEL_AUDIO_TOPIC"), self._audio_cb, 50
        )
        self.create_subscription(
            Bool, param("VOICE_ACTIVITY_TOPIC"), self._voice_activity_cb, 10
        )
        self.create_subscription(Bool, param("SAYING_TOPIC"), self._saying_cb, 10)
        self.get_logger().info(f"MicArray ready | DOA offset {geometry.offset_deg}")

    def _voice_activity_cb(self, msg: Bool) -> None:
        self.srp.set_speech(msg.data)

    def _saying_cb(self, msg: Bool) -> None:
        self._saying = bool(msg.data)
        if self._saying:
            self.srp.reset()
        else:
            self._muted_until = self.get_clock().now() + Duration(
                seconds=self.cfg.tts_tail_sec
            )

    def _audio_cb(self, msg: AudioData) -> None:
        now = self.get_clock().now()
        if self._saying or now < self._muted_until:
            return
        x = np.frombuffer(bytes(msg.data), dtype=np.int16)
        x = x[: x.size - x.size % RESPEAKER_CHANNELS].reshape(-1, RESPEAKER_CHANNELS)
        self.srp.push(x[:, RAW_MIC_CHANNELS].astype(np.float32) / 32768.0)
        self._since_update += x.shape[0]
        if self._since_update >= self.update_samples:
            self._since_update = 0
            self._publish_direction(now)

    def _publish_direction(self, now) -> None:
        if not self.srp.speech:
            return
        est = self.srp.localize()
        if est is None:
            return
        az = math.radians(est.azimuth_deg)
        msg = Vector3Stamped()
        msg.header.frame_id = "base_link"
        msg.header.stamp = (now - self.half_window).to_msg()
        msg.vector.x = math.cos(az)
        msg.vector.y = math.sin(az)
        self.direction_pub.publish(msg)
        self.get_logger().debug(
            f"Voice at {est.azimuth_deg:+.0f} deg "
            f"(conf {est.confidence:.2f}, {est.frames} frames)"
        )


def main(args=None):
    rclpy.init(args=args)
    node = MicArray()
    try:
        rclpy.spin(node)
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
