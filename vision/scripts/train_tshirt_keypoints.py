#!/usr/bin/env python3
"""Fine-tune the T-shirt keypoint model on the benchmark photos plus those from label_tshirt_keypoints.py.

Same recipe as the benchmark (https://github.com/tlpss/keypoint-detection): one heatmap per point (sigma 1 px),
BCE loss, Adam at 1e-4, batch 16 and its augmentations. From the laptop use train_tshirt.sh; in the vision container:

  python3 /workspace/src/vision/scripts/train_tshirt_keypoints.py --name mine
  ros2 run vision_general tshirt_keypoints_node.py --ros-args -p weights:=tshirt_keypoints_mine.pt
"""

import argparse
import json
import random
import sys
from pathlib import Path

import cv2
import torch
import torchvision.transforms as T
from torchvision.transforms.functional import resized_crop

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "vision/packages/vision_general/scripts"))
from models.tshirt_keypoints import (  # noqa: E402
    INPUT_H,
    INPUT_W,
    TshirtKeypointDetector,
    letterbox,
)

WEIGHTS = REPO_ROOT / "docker" / "vision" / "trt_cache"
MAX_ERROR = 8  # pixels of the 512x256 input, the benchmark's loosest threshold
COLORS = T.Compose(
    [
        T.RandomApply([T.ColorJitter(0.2, 0.2, 0.2, 0.2)], 0.8),
        T.RandomApply([T.ColorJitter(0.2, 0.2)], 0.8),
        T.RandomApply([T.GaussianBlur(3)], 0.2),
        T.RandomAdjustSharpness(2, 0.2),
    ]
)


def load(path: Path, names: list[str]) -> list[tuple[torch.Tensor, torch.Tensor]]:
    """(3xHxW uint8 image, 12x3 points as x, y, visible) per photo, both in model input pixels."""
    if not path.exists():
        return []
    data = json.loads(path.read_text())
    files = {i["id"]: path.parent / i["file_name"] for i in data["images"]}
    order = {c["id"]: c["keypoints"] for c in data["categories"]}
    samples = []
    for a in data["annotations"]:
        image = cv2.cvtColor(cv2.imread(str(files[a["image_id"]])), cv2.COLOR_BGR2RGB)
        image, scale, ox, oy = letterbox(image)
        points = torch.tensor(a["keypoints"]).float().reshape(-1, 3)
        points = points[[order[a["category_id"]].index(n) for n in names]]
        points[:, :2] = points[:, :2] * scale + torch.tensor([ox, oy])
        points[:, 2] = (
            points[:, 2] == 2
        )  # hidden points are not trained, as in the benchmark
        samples.append((torch.from_numpy(image).permute(2, 0, 1), points))
    return samples


def augment(image: torch.Tensor, points: torch.Tensor):
    """The benchmark's random crop, colors, blur, sharpening and noise."""
    ratio = INPUT_W / INPUT_H
    top, left, h, w = T.RandomResizedCrop.get_params(
        image, scale=(0.8, 1.0), ratio=(0.9 * ratio, 1.1 * ratio)
    )
    image = resized_crop(image, top, left, h, w, (INPUT_H, INPUT_W), antialias=True)
    image = COLORS(image)
    if random.random() < 0.5:
        image = image + torch.randn_like(image) * random.uniform(10, 50) ** 0.5 / 255
    points = points.clone()
    points[:, 0] = (points[:, 0] - left) * INPUT_W / w
    points[:, 1] = (points[:, 1] - top) * INPUT_H / h
    return image.clamp(0, 1), points


def heatmaps(points: torch.Tensor) -> torch.Tensor:
    """Bx12xHxW targets: a 1 px gaussian on each visible point, all zeros for the rest."""
    x, y, visible = points.unbind(-1)
    inside = (x >= 0) & (x < INPUT_W) & (y >= 0) & (y < INPUT_H) & (visible > 0)
    columns = torch.arange(INPUT_W, device=points.device)
    rows = torch.arange(INPUT_H, device=points.device)
    gx = torch.exp(-0.5 * (columns - x.floor()[..., None]) ** 2)
    gy = torch.exp(-0.5 * (rows - y.floor()[..., None]) ** 2)
    return gy[..., None] * gx[..., None, :] * inside[..., None, None]


@torch.inference_mode()
def score(detector: TshirtKeypointDetector, samples: list) -> float:
    """% of the visible points found within MAX_ERROR pixels."""
    detector.net.eval()
    good = total = 0
    for image, points in samples:
        logits = detector.net(image[None].to(detector.device) / 255)[0]
        confs, peaks = torch.sigmoid(logits).flatten(1).max(dim=1)
        found = torch.stack([peaks % INPUT_W, peaks // INPUT_W], dim=1).cpu()
        near = (found - points[:, :2].floor()).norm(dim=1) <= MAX_ERROR
        visible = points[:, 2] > 0
        good += int((near & visible & (confs.cpu() >= detector.min_conf)).sum())
        total += int(visible.sum())
    return 100 * good / total


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--name", required=True, help="tshirt_keypoints_<name>.pt")
    parser.add_argument("--start", default="tshirt_keypoints_7tb7b4bv.pt")
    parser.add_argument("--epochs", type=int, default=20)
    parser.add_argument("--batch", type=int, default=16, help="lower if out of memory")
    parser.add_argument(
        "--data", type=Path, default=REPO_ROOT / "vision/datasets/tshirt_keypoints"
    )
    parser.add_argument(
        "--photos", default="own", help="labelled folder, in --data or a full path"
    )
    args = parser.parse_args()
    out = WEIGHTS / f"tshirt_keypoints_{args.name}.pt"
    if out.exists():
        parser.error(f"{out} already exists, pick another --name")

    torch.manual_seed(2022)
    random.seed(2022)
    detector = TshirtKeypointDetector(str(WEIGHTS / args.start))
    net, device = detector.net, detector.device
    benchmark = {
        s: load(
            args.data / f"benchmark/tshirts-{s}_resized_512x256/tshirts-{s}.json",
            detector.names,
        )
        for s in ("train", "val", "test")
    }
    own = {
        s: load(args.data / args.photos / f"{s}.json", detector.names)
        for s in ("train", "val")
    }
    train = benchmark["train"] + own["train"]
    # Each set counts the same, so a few own photos are not drowned by the benchmark
    val = [s for s in (benchmark["val"], own["val"]) if s]
    tests = {"benchmark test": benchmark["test"], "your val": own["val"]}
    print(f"Training on {len(train)} photos, {len(own['train'])} of them yours")
    if not train or not val:
        parser.error(f"no photos in {args.data}, see label_tshirt_keypoints.py")

    before = {n: score(detector, s) for n, s in tests.items() if s}
    best = sum(score(detector, s) for s in val) / len(val)
    print(f"start: {best:.1f}% of val points within {MAX_ERROR} px")
    optimizer = torch.optim.Adam(net.parameters(), 1e-4)
    for epoch in range(1, args.epochs + 1):
        net.train()
        total = 0.0
        for batch in torch.randperm(len(train)).split(args.batch):
            pairs = [
                augment(train[i][0].to(device) / 255, train[i][1].to(device))
                for i in batch.tolist()
            ]
            images, points = map(torch.stack, zip(*pairs))
            with torch.autocast(device, torch.bfloat16, enabled=device == "cuda"):
                logits = net(images)
            # The benchmark adds up the mean loss of each of the 12 heatmaps
            loss = len(
                detector.names
            ) * torch.nn.functional.binary_cross_entropy_with_logits(
                logits.float(), heatmaps(points)
            )
            optimizer.zero_grad()
            loss.backward()
            optimizer.step()
            total += loss.item() * len(batch)
        current = sum(score(detector, s) for s in val) / len(val)
        print(f"epoch {epoch}: loss {total / len(train):.4f}, val {current:.1f}%")
        if current > best:
            best = current
            channels = [[n] for n in detector.names]
            torch.save(
                {
                    "state_dict": net.state_dict(),
                    "hyper_parameters": {"keypoint_channel_configuration": channels},
                },
                out,
            )

    if not out.exists():
        return print("No epoch beat the starting weights, nothing saved")
    after = TshirtKeypointDetector(str(out))
    for name, old in before.items():
        print(f"{name}: {old:.1f}% -> {score(after, tests[name]):.1f}%")
    print(f"Saved the best epoch to {out}")


if __name__ == "__main__":
    main()
