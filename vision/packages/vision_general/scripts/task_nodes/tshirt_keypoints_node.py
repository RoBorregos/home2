#!/usr/bin/env python3
"""Draws the T-shirt keypoints seen by the fixed RealSense on TSHIRT_KEYPOINTS_IMAGE_TOPIC, only while someone is viewing it."""

import cv2
import rclpy
from frida_constants.vision_constants import (
    REALSENSE_CAMERA_TOPIC,
    TSHIRT_KEYPOINTS_IMAGE_TOPIC,
    TSHIRT_KEYPOINTS_MODEL,
)
from models.tshirt_keypoints import TshirtKeypointDetector
from utils.models.image_embedder import tensorrt_cache_dir
from vision_runtime import VisionRuntime, spin

PERIOD = 0.25  # seconds between checks


class TshirtKeypointsNode(VisionRuntime):
    def __init__(self):
        super().__init__(
            "tshirt_keypoints",
            image_topic=REALSENSE_CAMERA_TOPIC,
            debug_topic=TSHIRT_KEYPOINTS_IMAGE_TOPIC,
        )
        weights = self.declare_parameter("weights", TSHIRT_KEYPOINTS_MODEL).value
        self.detector = TshirtKeypointDetector(str(tensorrt_cache_dir() / weights))
        self.create_timer(PERIOD, self.run)
        self.get_logger().info(
            f"T-shirt keypoints ready ({weights} on {self.detector.device})"
        )

    def run(self):
        if not self.debug_publisher.has_subscribers():
            return
        if self.image is None:
            self.get_logger().warn(
                f"No image on {REALSENSE_CAMERA_TOPIC} yet", throttle_duration_sec=5.0
            )
            return
        frame = self.image.copy()
        points = self.detector.detect(frame)
        for name, u, v, conf in points:
            center = (int(u), int(v))
            text = f"{name} {conf:.2f}"
            cv2.circle(frame, center, 4, (0, 0, 255), -1)
            # Black outline under the text so it reads on any shirt color
            for color, thickness in (((0, 0, 0), 3), ((0, 255, 255), 1)):
                cv2.putText(
                    frame,
                    text,
                    (center[0] + 6, center[1] - 6),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.4,
                    color,
                    thickness,
                    cv2.LINE_AA,
                )
        self.publish_debug(frame)
        self.get_logger().info(
            f"{len(points)}/{len(self.detector.names)} keypoints",
            throttle_duration_sec=2.0,
        )


def main(args=None):
    rclpy.init(args=args)
    spin(TshirtKeypointsNode())


if __name__ == "__main__":
    main()
