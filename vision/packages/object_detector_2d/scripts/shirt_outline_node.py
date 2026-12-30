#!/usr/bin/env python3
"""Service that returns the outline of the T-shirt on the table, in camera pixels.

YOLOE names a shirt "towel" or "blanket", so the shirt is chosen by its real size, not its label.
"""

import cv2
import detectors  # noqa: F401
import numpy as np
import rclpy
from cv_bridge import CvBridge
from detectors.registry import ModelRegistry
from frida_constants.vision_constants import (
    CAMERA_INFO_TOPIC,
    CAMERA_TOPIC,
    DEPTH_IMAGE_TOPIC,
    SHIRT_OUTLINE_SERVICE,
)
from frida_interfaces.msg import Point2D
from frida_interfaces.srv import ObjectPoints
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

# Real area of a shirt, from folded four times to flat (m2); a table is larger
MIN_AREA, MAX_AREA = 0.03, 0.65
# Low, because a folded shirt looks like nothing YOLOE knows; the size does the filtering
MIN_CONFIDENCE = 0.05


def real_area(pixels: np.ndarray, depth: np.ndarray, k: np.ndarray) -> float:
    """Area enclosed by a flat outline seen at any angle (m2)."""
    u, v = np.round(pixels).astype(int).T
    z = depth[v.clip(0, depth.shape[0] - 1), u.clip(0, depth.shape[1] - 1)]
    seen = np.isfinite(z) & (z > 0)
    if np.count_nonzero(seen) < 0.5 * len(z):
        return 0.0
    rays = np.column_stack([pixels, np.ones(len(pixels))]) @ np.linalg.inv(k).T
    points = (rays * z[:, None])[seen]
    points -= points.mean(axis=0)
    crosses = np.cross(points, np.roll(points, -1, axis=0))
    return float(np.linalg.norm(crosses.sum(axis=0)) / 2)


class ShirtOutlineNode(Node):
    def __init__(self):
        super().__init__("shirt_outline")
        self.bridge = CvBridge()
        self.image = self.depth = self.info = None
        for kind, topic, name in (
            (Image, CAMERA_TOPIC, "image"),
            (Image, DEPTH_IMAGE_TOPIC, "depth"),
            (CameraInfo, CAMERA_INFO_TOPIC, "info"),
        ):
            self.create_subscription(
                kind,
                topic,
                lambda msg, name=name: setattr(self, name, msg),
                qos_profile_sensor_data,
            )
        self.create_service(ObjectPoints, SHIRT_OUTLINE_SERVICE, self._on_request)
        self.get_logger().info("Shirt outline ready")

    def _on_request(self, _, response):
        if self.image is None or self.depth is None or self.info is None:
            self.get_logger().error("No camera image, depth or camera info yet")
            return response
        # Loaded on the first request, so the node costs no GPU memory until then
        model = ModelRegistry.get("embedding_box_proposer")
        model.conf = MIN_CONFIDENCE
        image = self.bridge.imgmsg_to_cv2(self.image, "bgr8")
        depth = self.bridge.imgmsg_to_cv2(self.depth, "32FC1")
        k = np.array(self.info.k).reshape(3, 3)
        thin = np.ones((image.shape[1] // 200 | 1,) * 2, np.uint8)
        shirts = []
        for found in model.detect(image):
            if len(found.mask) < 3:
                continue
            mask = np.zeros(image.shape[:2], np.uint8)
            cv2.fillPoly(mask, [np.int32(found.mask)], 1)
            # YOLOE joins separate pieces of a mask with thin lines; keep the main one
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, thin)
            pieces, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
            if not pieces:
                continue
            pixels = max(pieces, key=cv2.contourArea)[:, 0].astype(float)
            area = real_area(pixels, depth, k)
            self.get_logger().info(
                f"{found.label_} {found.confidence_:.2f}: {area:.3f} m2"
            )
            if MIN_AREA < area < MAX_AREA:
                shirts.append((found.confidence_, pixels))
        if shirts:
            pixels = max(shirts, key=lambda shirt: shirt[0])[1]
            response.points = [Point2D(x=float(x), y=float(y)) for x, y in pixels]
            response.success = True
        return response


def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(ShirtOutlineNode())
    rclpy.shutdown()


if __name__ == "__main__":
    main()
