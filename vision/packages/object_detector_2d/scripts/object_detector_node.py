#! /usr/bin/env python3
"""Runs multiple YOLO models continuously, publishes detections, and exposes trash/detection/yolo/pose services."""

import copy
import json
import os

import cv2 as cv
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.time import Time
from frida_constants.vision_constants import (
    DETECTION_HANDLER_TOPIC_SRV,
    DETECTIONS_3D_TOPIC,
    DETECTIONS_ACTIVE_TOPIC,
    DETECTIONS_IMAGE_TOPIC,
    DETECTIONS_POSES_TOPIC,
    DETECTIONS_TOPIC,
    GALLERY_DETECTIONS_TOPIC,
    OBJECT_AXIS_SERVICE,
    POSE_DETECTION_SERVICE,
    TRASH_SERVICE_CATEGORY,
    YOLO_DETECTION_TOPIC,
    YOLO_DETECTIONS_PUBLISHER_TOPIC,
)
from frida_interfaces.msg import (
    Detection,
    ObjectDetectionArray,
    PersonPose,
    Point2D,
)
from frida_interfaces.srv import (
    DetectionHandler,
    DetectPose,
    ObjectAxis,
    SetTrashCategory,
    YoloDetect,
)
from sensor_msgs.msg import Image
from std_msgs.msg import Header
from detectors.registry import ModelRegistry
from detectors.utils import iou_deduplicate, iou_msg
from utils.trt_utils import load_yolo_trt
from base_detector_node import BaseDetectorNode


class ObjectDetectorNode(BaseDetectorNode):
    def __init__(self):
        super().__init__(
            "object_detector_2D_node",
            default_det_topic=DETECTIONS_TOPIC,
            default_det_img_topic=DETECTIONS_IMAGE_TOPIC,
            default_det_poses_topic=DETECTIONS_POSES_TOPIC,
            default_det_3d_topic=DETECTIONS_3D_TOPIC,
            default_active_topic=DETECTIONS_ACTIVE_TOPIC,
            fixed_active_topic="/vision/object_detector/active",
        )

        # models: [""] runs no model here (gallery only)
        model_names = self.declare_param(
            "models", ["yolo_finetuned"]
        ).string_array_value

        self.models = [ModelRegistry.get(n) for n in model_names if n]
        self.get_logger().info(f"Loaded models: {[m.name for m in self.models]}")
        self.yolo_service_model = ModelRegistry.get("yolo_generic")
        # Shared by all nodes via DetectPose
        self.pose_model = load_yolo_trt("yolo11m-pose.pt", task="pose")

        # Optional: without its weights only ObjectAxis fails
        try:
            self.utensil_model = ModelRegistry.get("utensil_parts")
        except Exception as e:
            self.utensil_model = None
            self.get_logger().warn(f"Utensil model not loaded: {e}")
        self.axis_source = None  # (frame, header, detections) of the same image

        # Latest GalleryDetect2D output, merged into our detections while fresh
        self.gallery_max_age = self.declare_param("GALLERY_MAX_AGE", 3.5).double_value
        self.gallery = []
        self.create_subscription(
            ObjectDetectionArray, GALLERY_DETECTIONS_TOPIC, self.gallery_cb, 5
        )

        self.category = None
        try:
            objects_path = os.path.join(
                get_package_share_directory("frida_constants"), "data/objects.json"
            )
            with open(objects_path) as f:
                self.object_to_category = json.load(f).get("object_to_category", {})
        except Exception as e:
            self.get_logger().error(f"Failed to load objects.json: {e}")
            self.object_to_category = {}

        self.pub_yolo_image = self.create_publisher(
            Image, YOLO_DETECTIONS_PUBLISHER_TOPIC, 5
        )

        self.create_service(
            SetTrashCategory, TRASH_SERVICE_CATEGORY, self.set_trash_category
        )
        self.create_service(
            DetectionHandler, DETECTION_HANDLER_TOPIC_SRV, self.detection_handler
        )
        self.create_service(YoloDetect, YOLO_DETECTION_TOPIC, self.yolo_detect)
        self.create_service(DetectPose, POSE_DETECTION_SERVICE, self.detect_pose)
        self.create_service(ObjectAxis, OBJECT_AXIS_SERVICE, self.object_axis)

    def box_color(self, det):
        return (0, 0, 255) if det.label_text.startswith("trash/") else (0, 255, 0)

    def gallery_cb(self, msg):
        self.gallery = msg.detections

    def fresh_gallery(self, detections, stamp):
        """Gallery detections younger than GALLERY_MAX_AGE that don't overlap ours."""
        now = Time.from_msg(stamp)
        fresh = []
        for g in self.gallery:
            age = (now - Time.from_msg(g.point3d.header.stamp)).nanoseconds / 1e9
            if age > self.gallery_max_age:
                continue
            if not any(iou_msg(g, d) > 0.6 for d in detections):
                fresh.append(g)
        return fresh

    # ------------------------------------------------------------------ services

    def set_trash_category(self, req, res):
        if not req.category:
            res.success = False
            self.get_logger().warn("No category in SetTrashCategory request")
            return res
        self.category = req.category.lower()
        res.success = True
        self.get_logger().info(f"Trash category set to: {self.category}")
        return res

    def detection_handler(self, request, response):
        detections = list(self.latest_detections)
        if request.label and request.label != "all":
            detections = [d for d in detections if d.label_text == request.label]
        elif request.labels:
            labels_set = set(request.labels)
            detections = [d for d in detections if d.label_text in labels_set]
        if request.closest_object and detections:
            detections = [
                min(
                    detections,
                    key=lambda d: d.point3d.point.x**2
                    + d.point3d.point.y**2
                    + d.point3d.point.z**2,
                )
            ]
        response.detection_array.detections = detections
        response.success = len(detections) > 0
        self.get_logger().info(
            f"DetectionHandler: label='{request.label}' returned={len(detections)}"
        )
        return response

    def yolo_detect(self, request, response):
        if self.latest_frame is None:
            self.get_logger().warn("YoloDetect called but no frame received yet")
            response.success = False
            response.detections = []
            return response

        classes = list(request.classes) if request.classes else None
        raw = self.yolo_service_model.detect(self.latest_frame)
        if classes is not None:
            raw = [d for d in raw if d.class_id_ in classes]

        h, w = self.latest_frame.shape[:2]
        annotated = self.latest_frame.copy()
        ros_dets = []
        for d in raw:
            det = Detection()
            det.x1 = int(d.bbox_.x1 * w)
            det.y1 = int(d.bbox_.y1 * h)
            det.x2 = int(d.bbox_.x2 * w)
            det.y2 = int(d.bbox_.y2 * h)
            det.confidence = d.confidence_
            det.class_id = d.class_id_
            ros_dets.append(det)
            cv.rectangle(annotated, (det.x1, det.y1), (det.x2, det.y2), (0, 255, 0), 2)
            cv.putText(
                annotated,
                f"{d.label_}: {d.confidence_:.2f}",
                (det.x1, det.y1 - 10),
                cv.FONT_HERSHEY_SIMPLEX,
                0.6,
                (0, 255, 0),
                2,
            )

        self.pub_yolo_image.publish(self.bridge.cv2_to_imgmsg(annotated, "bgr8"))
        response.success = True
        response.detections = ros_dets
        return response

    def detect_pose(self, request, response):
        try:
            frame = self.bridge.imgmsg_to_cv2(request.image, "bgr8")
        except Exception as e:
            self.get_logger().error(f"Invalid image in DetectPose request: {e}")
            response.success = False
            return response

        results = self.pose_model(frame, verbose=False, conf=request.conf or 0.25)
        response.people = self._pose_to_msgs(results[0] if results else None)
        response.success = True
        return response

    def object_axis(self, request, response):
        """Grasp point and ends of the best detection of request.label."""
        frame, response.header, detections = self.axis_source or (None, Header(), [])
        matches = [d for d in detections if d.label_text == request.label]
        axis = None
        if self.utensil_model and matches:
            h, w = frame.shape[:2]
            d = max(matches, key=lambda d: d.score)
            box = (d.xmin * w, d.ymin * h, d.xmax * w, d.ymax * h)
            axis = self.utensil_model.find_axis(frame, box)
        if axis is not None:
            response.grasp, response.handle_end, response.head_end = (
                Point2D(x=float(x), y=float(y)) for x, y in axis
            )
        response.success = axis is not None
        self.get_logger().info(
            f"ObjectAxis: label='{request.label}' detected={len(matches)} "
            f"success={response.success}"
        )
        return response

    @staticmethod
    def _pose_to_msgs(result) -> list:
        if result is None or result.boxes is None or result.keypoints is None:
            return []
        boxes = result.boxes.xyxy.int().tolist()
        points = result.keypoints.xyn.tolist()
        confs = result.keypoints.conf
        confs = confs.tolist() if confs is not None else [[1.0] * 17] * len(boxes)
        return [
            PersonPose(
                x1=b[0],
                y1=b[1],
                x2=b[2],
                y2=b[3],
                keypoints=[v for p in pts for v in p],
                keypoints_conf=c,
            )
            for b, pts, c in zip(boxes, points, confs)
        ]

    # ------------------------------------------------------------------ inference

    def run(self, frame, depth_image, stamp):
        source = frame
        if self.flip_image:
            frame = cv.rotate(frame, cv.ROTATE_180)
        visual = copy.deepcopy(frame)

        all_2d = []
        for model in self.models:
            all_2d.extend(model.detect(frame))
        merged = iou_deduplicate(all_2d, threshold=0.6)

        if self.flip_image:
            for det in merged:
                det.bbox_.y2, det.bbox_.x2, det.bbox_.y1, det.bbox_.x1 = (
                    1 - det.bbox_.y1,
                    1 - det.bbox_.x1,
                    1 - det.bbox_.y2,
                    1 - det.bbox_.x2,
                )

        all_detections = self.extract_3d(merged, depth_image)
        all_detections = self.filter_by_distance(all_detections)

        self.publish_3d_markers(all_detections)
        self.publish_poses(all_detections)

        ros_detections = self.to_ros(all_detections)
        for det in ros_detections:
            det.point3d.header.stamp = stamp
        ros_detections += self.fresh_gallery(ros_detections, stamp)

        self.latest_detections = ros_detections
        self.axis_source = (source, self.run_header, ros_detections)

        published = []
        for det in ros_detections:
            d = copy.deepcopy(det)
            cat = self.object_to_category.get(d.label_text.strip().lower())
            if self.category and cat and cat == self.category:
                d.label_text = f"trash/{d.label_text}"
            published.append(d)

        self.pub_detections.publish(
            ObjectDetectionArray(header=self.run_header, detections=published)
        )
        self.detections_frame = self.visualize(visual, published)

        if self.verbose:
            for i, d in enumerate(published):
                self.get_logger().info(
                    f"Detection #{i}: {d.label_text} ({d.score:.2f})"
                )


def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(ObjectDetectorNode())
    rclpy.shutdown()


if __name__ == "__main__":
    main()
