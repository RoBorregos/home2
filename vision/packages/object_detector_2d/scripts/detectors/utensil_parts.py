"""Utensil handle/head segmentation and the grasp axis computed from its masks."""

from itertools import product

import numpy as np

from utils.trt_utils import load_yolo_trt

from .base import Detection, DetectorModel
from .registry import MODELS_PATH, ModelRegistry

# Crop side / utensil size used in training
CROP_MARGIN = 1.5


@ModelRegistry.register("utensil_parts")
class UtensilPartsModel(DetectorModel):
    """YOLO-seg model with two classes: handle and head."""

    def load(self, config: dict):
        self.conf = config["conf"]
        self.imgsz = config["imgsz"]
        self.model = load_yolo_trt(
            MODELS_PATH + config["filename"], task="segment", imgsz=self.imgsz
        )

    def detect(self, image) -> list[Detection]:
        result = self.model.predict(
            image, imgsz=self.imgsz, conf=self.conf, retina_masks=True, verbose=False
        )[0]
        detections = []
        for i, box in enumerate(result.boxes):
            class_id = int(box.cls)
            det = Detection(self.model.names[class_id], class_id, float(box.conf))
            det.mask = result.masks.data[i].cpu().numpy() > 0.5
            detections.append(det)
        return detections

    def find_axis(self, image, box) -> np.ndarray | None:
        """Pixels of [grasp, handle end, head end] for the utensil in box (x1, y1, x2, y2)."""
        low, high = np.reshape(box, (2, 2))
        center, half = (low + high) / 2, (high - low).max() * CROP_MARGIN / 2
        x1, y1 = np.maximum(center - half, 0).round().astype(int)
        x2, y2 = (center + half).round().astype(int)

        parts = {"handle": [], "head": []}
        for det in self.detect(image[y1:y2, x1:x2]):
            if det.mask.any():
                parts[det.label_].append(np.argwhere(det.mask)[:, ::-1] + [x1, y1])
        if not parts["handle"] or not parts["head"]:
            return None

        # Other utensils may be in the crop: keep the pair centered in the box
        handle, head = min(
            product(parts["handle"], parts["head"]),
            key=lambda pair: np.linalg.norm(_middle(np.vstack(pair)) - center),
        )
        return _axis(handle, head)


def _middle(points) -> np.ndarray:
    return (points.min(0) + points.max(0)) / 2


def _axis(handle, head) -> np.ndarray:
    """Longest direction of the utensil through the middle of its handle."""
    points = np.vstack((handle, head))
    grasp = handle.mean(0)
    direction = np.linalg.eigh(np.cov(points.T))[1][:, -1]
    if direction @ (grasp - head.mean(0)) < 0:
        direction = -direction
    along = (points - grasp) @ direction
    return np.array(
        [grasp, grasp + along.max() * direction, grasp + along.min() * direction]
    )
