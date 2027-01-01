#!/usr/bin/env python3
"""Click the 12 T-shirt keypoints on your laptop, on live RealSense images, a folder of photos or a rosbag.

train_tshirt.sh runs this and then the training. To only label:

  /usr/bin/python3 vision/scripts/label_tshirt_keypoints.py <orin@host | folder | rosbag> [--split val]

Live: fit your shirt to the 12 marks of the see-through benchmark one; SPACE takes the snapshot with its points on the marks.
Folder or rosbag (one image per second, needs ROS sourced): click the points of each image that is not labelled yet,
in the order asked; the red ring is where the benchmark shirt in the corner has the next one.
Once there are 12: drag a point to fix it, right click = hidden (best guess), ENTER = save, c = clear and click all by hand.
Other keys: u = undo, SPACE = snapshot / live / skip, v = save as val (use different shirts, they score the training),
n [ ] + - = other benchmark shirt, its size, its opacity, q = quit.

Needs tshirts-all-splits-512x256.zip (inside aRTFClothes-resized-paper-splits.zip, https://zenodo.org/records/10875542)
unzipped in DATA/benchmark. Live also needs the realsense and vision containers running on the Orin.
"""

import argparse
import base64
import json
import math
import random
import shlex
import struct
import subprocess
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "frida_constants"))
from frida_constants.vision_constants import REALSENSE_CAMERA_TOPIC  # noqa: E402

DATA = REPO_ROOT / "vision" / "datasets" / "tshirt_keypoints"
MAX_W, MAX_H = (
    1280,
    720,
)  # images are shown this big, and bigger photos are shrunk to it
# Click order: around the shirt's outline
NAMES = [
    "neck_left",
    "shoulder_left",
    "sleeve_left_top",
    "sleeve_left_bottom",
    "armpit_left",
    "waist_left",
    "waist_right",
    "armpit_right",
    "sleeve_right_bottom",
    "sleeve_right_top",
    "shoulder_right",
    "neck_right",
]

# Runs in home2-vision: sends 5 images/s as <4-byte length><jpeg>, and exits when ssh closes its stdin
STREAMER = """
import os, struct, sys, threading, time
import cv2, rclpy
from cv_bridge import CvBridge
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

threading.Thread(target=lambda: (os.read(0, 1), os._exit(0)), daemon=True).start()
last = 0.0

def send(msg):
    global last
    if time.monotonic() - last < 0.2:
        return
    last = time.monotonic()
    frame = CvBridge().imgmsg_to_cv2(msg, "bgr8")
    jpeg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 95])[1].tobytes()
    sys.stdout.buffer.write(struct.pack(">I", len(jpeg)) + jpeg)
    sys.stdout.buffer.flush()

rclpy.init()
node = rclpy.create_node("tshirt_label_stream")
qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
node.create_subscription(Image, sys.argv[1], send, qos)
rclpy.spin(node)
"""


class Camera:
    """Keeps the latest RealSense image, streamed over ssh, in .frame."""

    def __init__(self, host: str):
        code = base64.b64encode(STREAMER.encode()).decode()
        remote = (
            "source /opt/ros/*/setup.bash; source /usr/local/bin/cyclonedds_setup.sh >&2; "
            f'exec python3 -c "$(echo {code} | base64 -d)" {REALSENSE_CAMERA_TOPIC}'
        )
        self.frame = None
        self.process = subprocess.Popen(
            [
                "ssh",
                "-oControlPath=~/.ssh/tshirt-%C",  # reuses train_tshirt.sh's login
                host,
                f"docker exec -i home2-vision bash -c {shlex.quote(remote)}",
            ],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
        )
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        while len(header := self.process.stdout.read(4)) == 4:
            jpeg = self.process.stdout.read(struct.unpack(">I", header)[0])
            self.frame = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)


def read_photos(path: Path, done: set):
    """Yield (source, image) for each photo of a folder, or one per second of a rosbag, skipping those in done."""
    if not (path / "metadata.yaml").exists():
        for file in sorted(path.rglob("*")):
            if (
                file.suffix.lower() in (".jpg", ".jpeg", ".png")
                and str(file) not in done
            ):
                yield str(file), cv2.imread(str(file))
        return
    import rosbag2_py
    from cv_bridge import CvBridge
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Image

    reader = rosbag2_py.SequentialReader()
    reader.open_uri(str(path))
    topics = [
        t.name
        for t in reader.get_all_topics_and_types()
        if t.type == "sensor_msgs/msg/Image" and "color" in t.name
    ]
    if not topics:
        sys.exit(f"No color image topic in {path}")
    topic = REALSENSE_CAMERA_TOPIC if REALSENSE_CAMERA_TOPIC in topics else topics[0]
    reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    last = 0
    while reader.has_next():
        _, data, stamp = reader.read_next()
        if stamp - last < 1e9:
            continue
        last = stamp
        if f"{path}@{stamp}" not in done:
            msg = deserialize_message(data, Image)
            yield f"{path}@{stamp}", CvBridge().imgmsg_to_cv2(msg, "bgr8")


def labelled() -> set:
    """Sources of the photos already saved."""
    files = (DATA / "own").glob("*.json")
    return {i["source"] for f in files for i in json.loads(f.read_text())["images"]}


def match_sides(points: list) -> list:
    """Benchmark rule: "left" is the side whose waist corner is nearest the bottom-left of the shirt's box."""
    corner = min(p[0] for p in points), max(p[1] for p in points)
    by_name = dict(zip(NAMES, points))
    left, right = by_name["waist_left"][:2], by_name["waist_right"][:2]
    if math.dist(left, corner) <= math.dist(right, corner):
        return points
    swap = {"left": "right", "right": "left"}
    return [by_name["_".join(swap.get(w, w) for w in n.split("_"))] for n in NAMES]


def load_benchmark() -> list[tuple[Path, list, np.ndarray]]:
    """(photo, shirt outline, 12 points as x, y in NAMES order) of the benchmark photos with every point visible."""
    path = DATA / "benchmark/tshirts-train_resized_512x256/tshirts-train.json"
    data = json.loads(path.read_text())
    files = {i["id"]: path.parent / i["file_name"] for i in data["images"]}
    order = {c["id"]: c["keypoints"] for c in data["categories"]}
    shirts = []
    for a in data["annotations"]:
        by_name = dict(zip(order[a["category_id"]], zip(*[iter(a["keypoints"])] * 3)))
        points = [by_name[n] for n in NAMES]
        # Also skips the few whose sides do not follow the rule that save() applies
        if all(p[2] == 2 for p in points) and match_sides(points) == points:
            outline = [np.array(p).reshape(-1, 2) for p in a["segmentation"]]
            shirts.append((files[a["image_id"]], outline, np.array(points)[:, :2]))
    return shirts


def save(frame: np.ndarray, source: str, points: list, split: str) -> int:
    """Append the photo to DATA/own/<split>.json in the benchmark's COCO format; returns how many it has."""
    path = DATA / "own" / f"{split}.json"
    category = {"id": 0, "supercategory": "cloth", "name": "tshirt", "keypoints": NAMES}
    data = {"images": [], "annotations": [], "categories": [category]}
    if path.exists():
        data = json.loads(path.read_text())
    index = len(data["images"])
    name = f"{split}/{time.strftime('%Y%m%d_%H%M%S')}.png"
    (path.parent / split).mkdir(parents=True, exist_ok=True)
    if not cv2.imwrite(str(path.parent / name), frame):
        sys.exit(f"Could not write {path.parent / name}")
    h, w = frame.shape[:2]
    data["images"].append(
        {"id": index, "file_name": name, "width": w, "height": h, "source": source}
    )
    data["annotations"].append(
        {
            "id": index,
            "image_id": index,
            "category_id": 0,
            "keypoints": sum(match_sides(points), []),
            "num_keypoints": len(NAMES),
        }
    )
    # Written aside first, so a crash never leaves a half-written file
    path.with_suffix(".tmp").write_text(json.dumps(data))
    path.with_suffix(".tmp").replace(path)
    return index + 1


def write(image: np.ndarray, text: str, x: float, y: float, color: tuple):
    # Black outline so it reads on any shirt color
    for c, thickness in (((0, 0, 0), 4), (color, 1)):
        cv2.putText(image, text, (int(x), int(y)), 0, 0.55, c, thickness, cv2.LINE_AA)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("source", help="user@host of the Orin, a folder or a rosbag")
    parser.add_argument("--split", choices=("train", "val"), default="train")
    args = parser.parse_args()

    benchmark = load_benchmark()
    photo, outline, guide = random.choice(benchmark)
    source, split, frozen, points, zoom = args.source, args.split, None, [], 1.0
    held = None  # point being dragged
    live = "@" in source
    if live:
        camera = Camera(source)
        size, opacity = 1.0, 0.4
    else:
        path = Path(source).expanduser().resolve()
        if not path.is_dir():
            parser.error(f"{path} is not a folder")
        photos = read_photos(path, labelled())
        size, opacity = 0.25, 1.0  # a small guide in the corner

    def on_mouse(event, x, y, *_):
        nonlocal held
        if event == cv2.EVENT_LBUTTONUP:
            held = None
        x, y = x / zoom, y / zoom
        if frozen is None or x >= frozen.shape[1] or y >= frozen.shape[0]:
            return
        clicked = {cv2.EVENT_LBUTTONDOWN: 2, cv2.EVENT_RBUTTONDOWN: 1}.get(event)
        if clicked and len(points) < len(NAMES):
            points.append([x, y, clicked])
        elif clicked:
            near = min(points, key=lambda p: math.dist(p[:2], (x, y)))
            if math.dist(near[:2], (x, y)) * zoom > 30:
                return
            if clicked == 2:
                held = near
            else:
                near[2] = 3 - near[2]  # visible 2 <-> hidden 1
        elif event == cv2.EVENT_MOUSEMOVE and held is not None:
            held[:2] = x, y

    window = "T-shirt keypoints"
    cv2.namedWindow(window, cv2.WINDOW_AUTOSIZE | cv2.WINDOW_GUI_NORMAL)
    cv2.setMouseCallback(window, on_mouse)
    while True:
        if live and frozen is None and camera.process.poll() is not None:
            sys.exit("The stream stopped: is home2-vision running on the Orin?")
        if not live and frozen is None:
            source, frozen = next(photos, (None, None))
            if source is None:
                print(f"No photos left to label in {path}")
                break
            if frozen is None:
                print(f"Could not read {source}")
                continue
            shrink = min(1, MAX_W / frozen.shape[1], MAX_H / frozen.shape[0])
            frozen = cv2.resize(
                frozen, None, fx=shrink, fy=shrink, interpolation=cv2.INTER_AREA
            )
        frame = camera.frame if frozen is None else frozen
        if frame is None:
            view = np.zeros((MAX_H, MAX_W, 3), np.uint8)
            write(view, f"Waiting for {REALSENSE_CAMERA_TOPIC}", 20, 40, (0, 255, 255))
        else:
            zoom = min(MAX_W / frame.shape[1], MAX_H / frame.shape[0])
            view = cv2.resize(frame, None, fx=zoom, fy=zoom)
            if not live:  # narrow photos get a margin, for the guide and the text
                margin = MAX_W - view.shape[1]
                view = cv2.copyMakeBorder(view, 0, 0, 0, margin, cv2.BORDER_CONSTANT)
            h, w = view.shape[:2]
            shirt = cv2.imread(str(photo))
            # Live: same place and size as the model sees it in the benchmark. Photos: bottom right corner
            bh, bw = shirt.shape[:2]
            scale = size / min(bw / w, bh / h)
            shift = np.array([w - bw * scale, h - bh * scale]) * (0.5 if live else 1)
            marks = guide * scale + shift
            if not live or len(points) < len(NAMES):
                shirt = cv2.warpAffine(
                    shirt,
                    np.array([[scale, 0, shift[0]], [0, scale, shift[1]]]),
                    (w, h),
                )
                mask = np.zeros((h, w), np.uint8)
                cv2.fillPoly(mask, [np.int32(p * scale + shift) for p in outline], 1)
                blend = cv2.addWeighted(view, 1 - opacity, shirt, opacity, 0)
                view[mask > 0] = blend[mask > 0]
            # Live shows every mark to fit, clicking shows only the next one
            rings = marks if frozen is None else marks[len(points) :][:1]
            for ring in rings:
                cv2.circle(view, tuple(np.int32(ring).tolist()), 12, (0, 0, 255), 2)

            for name, (x, y, flag) in zip(NAMES, points):
                color = (0, 255, 0) if flag == 2 else (0, 165, 255)
                cv2.circle(view, (int(x * zoom), int(y * zoom)), 4, color, -1)
                write(view, name, x * zoom + 8, y * zoom - 8, color)
            if frozen is None:
                text = f"{split}: fit your shirt to the marks, SPACE = snapshot, n = other shirt, [ ] = size, + - = opacity"
            elif len(points) < len(NAMES):
                back = "live" if live else "skip"
                text = f"{len(points) + 1}/12 click {NAMES[len(points)]} (right click = hidden, u = undo, SPACE = {back})"
            else:
                text = f"ENTER = save to {split}, drag = fix a point, right click = hidden, c = clear, v = train / val"
            write(view, text, 10, 24, (0, 255, 255))
        cv2.imshow(window, view)

        key = chr(cv2.waitKey(30) & 0xFF)
        if key == "q" or cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
            break
        elif key == " " and frame is not None:
            points.clear()
            if frozen is None:
                # Marks outside the image stay on its edge, where they can be seen and dragged
                edge = [frame.shape[1] - 1, frame.shape[0] - 1]
                points += [[*p, 2] for p in np.clip(marks / zoom, 0, edge).tolist()]
            frozen = frame if frozen is None else None
        elif key == "v":
            split = "val" if split == "train" else "train"
        elif key == "n" and not points:
            photo, outline, guide = random.choice(benchmark)
        elif key in "[]":
            size *= 0.95 if key == "[" else 1.05
        elif key in "+=-":
            opacity = min(1.0, max(0.0, opacity + (-0.1 if key == "-" else 0.1)))
        elif key == "u" and points:
            points.pop()
        elif key == "c":
            points.clear()
        elif key in "\r\n" and len(points) == len(NAMES):
            print(f"{save(frozen, source, points, split)} photos in {split}")
            frozen = None
            points.clear()
            photo, outline, guide = random.choice(benchmark)


if __name__ == "__main__":
    main()
