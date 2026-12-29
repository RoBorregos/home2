#!/usr/bin/env python3
"""T-shirt keypoint model: MaxViT-UNet from https://github.com/tlpss/keypoint-detection (MIT, Copyright (c) 2022 Thomas Lips)."""

import cv2
import numpy as np
import timm
import torch
from torch import nn

# The model was trained on 512x256 images
INPUT_W, INPUT_H = 512, 256


def letterbox(image: np.ndarray) -> tuple[np.ndarray, float, int, int]:
    """Fit an image into the model input with grey bars; also returns the scale and the x, y offsets."""
    h, w = image.shape[:2]
    scale = min(INPUT_W / w, INPUT_H / h)
    rw, rh = round(w * scale), round(h * scale)
    ox, oy = (INPUT_W - rw) // 2, (INPUT_H - rh) // 2
    canvas = np.full((INPUT_H, INPUT_W, 3), 114, np.uint8)
    canvas[oy : oy + rh, ox : ox + rw] = cv2.resize(
        image, (rw, rh), interpolation=cv2.INTER_AREA
    )
    return canvas, scale, ox, oy


class UpSamplingBlock(nn.Module):
    """Upsamples x2, concatenates the skip connection and fuses both."""

    def __init__(self, n_in: int, n_skip: int, n_out: int):
        super().__init__()
        self.conv1 = nn.Conv2d(n_in + n_skip, n_out, 3, padding="same", bias=False)
        self.norm1 = nn.BatchNorm2d(n_out)

    def forward(self, x, skip):
        x = torch.cat([nn.functional.interpolate(x, scale_factor=2.0), skip], dim=1)
        return torch.relu(self.norm1(self.conv1(x)))


class MaxVitUnet(nn.Module):
    """timm MaxViT encoder with a UNet decoder; attribute names match the checkpoint."""

    CHANNELS = [64, 64, 128, 256, 512]  # stem + 4 stages

    def __init__(self):
        super().__init__()
        self.encoder = timm.create_model("maxvit_nano_rw_256", num_classes=0)
        self.decoder_blocks = nn.ModuleList(
            UpSamplingBlock(n_in, n_skip, n_skip)
            for n_skip, n_in in zip(self.CHANNELS, self.CHANNELS[1:])
        )
        self.final_upsampling_block = UpSamplingBlock(64, 3, 64)

    def forward(self, image):
        x = self.encoder.stem(image)
        skips = []
        for stage in self.encoder.stages:
            skips.append(x)
            x = stage(x)
        for block in reversed(self.decoder_blocks):
            x = block(x, skips.pop())
        return self.final_upsampling_block(x, image)


class TshirtKeypointDetector:
    """Finds the 12 T-shirt keypoints; "left" is the shirt side nearest the image's bottom-left, not the wearer's left."""

    def __init__(self, weights: str, min_conf: float = 0.1):
        checkpoint = torch.load(weights, map_location="cpu", weights_only=True)
        channels = checkpoint["hyper_parameters"]["keypoint_channel_configuration"]
        self.names = [channel[0] for channel in channels]
        self.min_conf = min_conf
        self.device = "cuda" if torch.cuda.is_available() else "cpu"

        self.net = nn.Sequential(
            MaxVitUnet(), nn.Conv2d(64, len(self.names), 3, padding="same")
        )
        state = {
            k.removeprefix("unnormalized_model."): v
            for k, v in checkpoint["state_dict"].items()
        }
        # The trained batch-norm statistics are only in the feature_extractor copy; the encoder ones are stale
        state |= {
            k.replace("feature_extractor", "encoder"): v
            for k, v in state.items()
            if "feature_extractor" in k
        }
        wanted = self.net.state_dict()
        self.net.load_state_dict({k: v for k, v in state.items() if k in wanted})
        self.net.to(self.device).eval()

    @torch.inference_mode()
    def detect(self, frame_bgr: np.ndarray) -> list[tuple[str, float, float, float]]:
        """Return (name, u, v, confidence) for each keypoint found, in pixels of frame_bgr."""
        canvas, scale, ox, oy = letterbox(cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB))
        x = torch.from_numpy(canvas).to(self.device).permute(2, 0, 1)[None] / 255
        # Best peak of each keypoint's heatmap
        confs, peaks = torch.sigmoid(self.net(x))[0].flatten(1).max(dim=1)
        return [
            (
                name,
                (peak % INPUT_W + 0.5 - ox) / scale,
                (peak // INPUT_W + 0.5 - oy) / scale,
                conf,
            )
            for name, peak, conf in zip(self.names, peaks.tolist(), confs.tolist())
            if conf >= self.min_conf
        ]
