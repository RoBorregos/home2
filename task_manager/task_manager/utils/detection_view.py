"""Frozen-frame views for the display: one detection box at a time, drawn with PIL (no cv2)."""

import math

import numpy as np
from PIL import Image as PILImage
from PIL import ImageDraw, ImageFont
from sensor_msgs.msg import Image

FONT_PATH = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
BOX_COLOR = (0, 200, 80)
SPOT_COLOR = (255, 200, 0)
CHANNELS = {"rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4, "mono8": 1}
# Plural or uncountable names: "some cornflakes", not "a cornflakes"
SOME = {"cornflakes", "instant noodles", "milk", "pringles", "seaweed", "soju", "toothpaste"}


def to_rgb(msg: Image) -> np.ndarray | None:
    """sensor_msgs/Image to an HxWx3 RGB array; None for unsupported encodings."""
    ch = CHANNELS.get(msg.encoding)
    if ch is None:
        return None
    rows = np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.step)
    px = rows[:, : msg.width * ch].reshape(msg.height, msg.width, ch)
    if ch == 1:
        return np.repeat(px, 3, axis=2)
    rgb = px[:, :, :3]
    return rgb[:, :, ::-1].copy() if msg.encoding.startswith("bgr") else rgb.copy()


def to_msg(rgb: np.ndarray, header=None) -> Image:
    msg = Image()
    if header is not None:
        msg.header = header
    msg.height, msg.width = rgb.shape[:2]
    msg.encoding = "rgb8"
    msg.step = msg.width * 3
    msg.data = np.ascontiguousarray(rgb, dtype=np.uint8).tobytes()
    return msg


def _font(size: int):
    try:
        return ImageFont.truetype(FONT_PATH, size)
    except OSError:
        return ImageFont.load_default()


def draw_boxes(rgb: np.ndarray, boxes: list, caption: str = "", spot=None) -> np.ndarray:
    """Copy of the frame with only `boxes` [(x1, y1, x2, y2 normalized, label)] and a caption.
    `spot` (same tuple) is shaded as the target area."""
    img = PILImage.fromarray(rgb)
    w, h = img.size
    thick = max(3, w // 200)
    # The PPC display shows the frame at about half size, next to the messages
    font = _font(max(24, h // 16))
    if spot is not None:
        x1, y1, x2, y2, label = spot
        box = (int(x1 * w), int(y1 * h), int(x2 * w), int(y2 * h))
        shade = PILImage.new("RGBA", img.size, (0, 0, 0, 0))
        ImageDraw.Draw(shade).rectangle(box, fill=(*SPOT_COLOR, 70))
        img = PILImage.alpha_composite(img.convert("RGBA"), shade).convert("RGB")
        draw = ImageDraw.Draw(img)
        draw.rectangle(box, outline=SPOT_COLOR, width=thick)
        if label:
            # Bottom of the area: neighbor labels sit above their boxes
            tx, ty = box[0] + thick + 4, max(box[1], box[3] - font.size - thick - 8)
            draw.rectangle(draw.textbbox((tx, ty), label, font=font), fill=SPOT_COLOR)
            draw.text((tx, ty), label, fill=(0, 0, 0), font=font)
    draw = ImageDraw.Draw(img)
    for x1, y1, x2, y2, label in boxes:
        box = (int(x1 * w), int(y1 * h), int(x2 * w), int(y2 * h))
        draw.rectangle(box, outline=BOX_COLOR, width=thick)
        if label:
            tx, ty = box[0], max(0, box[1] - font.size - 8)
            draw.rectangle(draw.textbbox((tx, ty), label, font=font), fill=BOX_COLOR)
            draw.text((tx, ty), label, fill=(0, 0, 0), font=font)
    if caption:
        cap_font = _font(max(28, h // 12))
        draw.rectangle((0, h - cap_font.size - 20, w, h), fill=(0, 0, 0))
        draw.text((12, h - cap_font.size - 12), caption, fill=(255, 255, 255), font=cap_font)
    return np.asarray(img)


def spoken(name: str) -> str:
    return name.replace("_", " ")


def a(name: str) -> str:
    """Spoken name with its article: "an apple", "a cup", "some milk"."""
    text = spoken(name)
    if text.lower() in SOME:
        return f"some {text}"
    return f"{'an' if text[:1].lower() in 'aeiou' else 'a'} {text}"


def project_box(points_cam: list, k: list, info_size: tuple, margin: float = 0.0):
    """Normalized (x1, y1, x2, y2) around optical-frame points, given the 3x3 K row-major.
    None when every point is behind the camera or the box is off the image."""
    iw, ih = info_size
    uv = [
        ((k[0] * x / z + k[2]) / iw, (k[4] * y / z + k[5]) / ih)
        for x, y, z in points_cam
        if z > 0.05
    ]
    if not uv:
        return None
    us, vs = zip(*uv)
    x1, x2 = max(0.0, min(us) - margin), min(1.0, max(us) + margin)
    y1, y2 = max(0.0, min(vs) - margin), min(1.0, max(vs) + margin)
    return (x1, y1, x2, y2) if x2 - x1 > 0.01 and y2 - y1 > 0.01 else None


def unique_detections(detections: list, min_dist: float = 0.05) -> list:
    """Drop unknowns and repeats of the same object (same class closer than `min_dist` m)."""
    kept = []
    for d in detections:
        if not d.classname or d.classname == "unknown":
            continue
        same = (
            k
            for k in kept
            if k.classname == d.classname
            and math.dist((k.px, k.py, k.pz), (d.px, d.py, d.pz)) < min_dist
        )
        if next(same, None) is None:
            kept.append(d)
    return kept
