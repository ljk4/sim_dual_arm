"""Weighted source sampling, language diversity and camera noise for Pi05."""

from __future__ import annotations

import io
import random
from typing import Any

import numpy as np
from pydantic import Field

from ..config import VisualAugmentationSpec
from .support import TrainingError, augment_visual_batch


class Pi05Augmentation(VisualAugmentationSpec):
    enabled: bool = True
    white_balance: float = Field(default=0.12, ge=0.0, le=0.5, strict=True)
    jpeg_prob: float = Field(default=0.3, ge=0.0, le=1.0, strict=True)
    jpeg_quality_min: int = Field(default=60, ge=1, le=100, strict=True)
    jpeg_quality_max: int = Field(default=95, ge=1, le=100, strict=True)
    occlusion_prob: float = Field(default=0.2, ge=0.0, le=1.0, strict=True)
    occlusion_fraction: float = Field(default=0.08, gt=0.0, le=0.25, strict=True)


def valid_anchors(episode_indices: Any, chunk_size: int) -> np.ndarray:
    """Return starts whose complete future chunk belongs to one episode."""
    episodes = np.asarray(episode_indices, dtype=np.int64)
    boundaries = np.r_[0, np.flatnonzero(np.diff(episodes)) + 1, len(episodes)]
    starts = [
        np.arange(start, stop - chunk_size + 1, dtype=np.int64)
        for start, stop in zip(boundaries[:-1], boundaries[1:], strict=True)
        if stop - start >= chunk_size
    ]
    if not starts:
        raise TrainingError(f"source contains no complete {chunk_size}-step chunks")
    return np.concatenate(starts)


class MixedSources:
    """A map dataset of valid anchors, with source identity retained for metrics."""

    def __init__(self, sources: list[tuple[str, Any, np.ndarray, float, tuple[str, ...]]]):
        self.sources = sources
        self.ends = np.cumsum([len(anchors) for _, _, anchors, _, _ in sources])
        total_weight = sum(weight for _, _, _, weight, _ in sources)
        self.weights = np.concatenate(
            [
                np.full(len(anchors), weight / total_weight / len(anchors), dtype=np.float64)
                for _, _, anchors, weight, _ in sources
            ]
        )

    def __len__(self) -> int:
        return int(self.ends[-1])

    def __getitem__(self, index: int) -> dict[str, Any]:
        source_index = int(np.searchsorted(self.ends, index, side="right"))
        offset = 0 if source_index == 0 else int(self.ends[source_index - 1])
        name, dataset, anchors, _weight, texts = self.sources[source_index]
        sample = dataset[int(anchors[index - offset])]
        if sample["action_is_pad"].any():
            raise TrainingError("Pi05 sampler selected an incomplete action chunk")
        result = {
            key: value
            for key, value in sample.items()
            if key in {"observation.state", "action", "task"}
            or key.startswith("observation.images.")
        }
        if texts:
            result["task"] = random.choice(texts)
        result["source_name"] = name
        return result


def augment_pi05(batch: dict[str, Any], spec: Pi05Augmentation) -> dict[str, Any]:
    """Apply camera perturbations on RGB tensors without changing geometry."""
    if not spec.enabled:
        return batch
    import torch
    from PIL import Image

    result = augment_visual_batch(batch, spec)
    for key, images in result.items():
        if not key.startswith("observation.images."):
            continue
        for index in range(len(images)):
            image = images[index]
            if spec.white_balance:
                temperature = random.uniform(-spec.white_balance, spec.white_balance)
                gains = image.new_tensor([1.0 + temperature, 1.0, 1.0 - temperature])
                image = (image * gains[:, None, None]).clamp(0.0, 1.0)
            if random.random() < spec.jpeg_prob:
                pixels = (
                    (image.detach().cpu().permute(1, 2, 0).numpy() * 255).round().astype("uint8")
                )
                buffer = io.BytesIO()
                Image.fromarray(pixels).save(
                    buffer,
                    format="JPEG",
                    quality=random.randint(spec.jpeg_quality_min, spec.jpeg_quality_max),
                )
                with Image.open(io.BytesIO(buffer.getvalue())) as decoded:
                    pixels = np.asarray(decoded).copy()
                image = torch.from_numpy(pixels).permute(2, 0, 1).to(image.device).float() / 255.0
            if random.random() < spec.occlusion_prob:
                height, width = image.shape[-2:]
                side = spec.occlusion_fraction**0.5
                h, w = max(1, round(height * side)), max(1, round(width * side))
                y, x = random.randrange(height - h + 1), random.randrange(width - w + 1)
                image[:, y : y + h, x : x + w] = torch.rand((3, 1, 1), device=image.device)
            images[index] = image
    return result
