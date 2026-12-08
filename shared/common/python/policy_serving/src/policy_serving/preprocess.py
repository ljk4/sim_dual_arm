"""Inference-only camera masks on decoded CHW RGB8 frames."""

from __future__ import annotations

from hashlib import sha256
from typing import TYPE_CHECKING

import numpy as np

if TYPE_CHECKING:
    from policy_serving.config import CameraMask


def mask_rgb8_cameras(
    rgb_images: dict[str, np.ndarray],
    *,
    observation_id: int,
    settings: tuple[CameraMask, ...],
) -> dict[str, np.ndarray]:
    """Replace selected camera pixels without changing camera order, shape, or inputs.

    Mean preserves the frame's spatial mean separately for each RGB channel.
    Noise is uniform over byte values; an observation's seeded replacement is
    independent of camera/request order and does not advance any shared RNG.
    """
    if not settings:
        return rgb_images

    masked = rgb_images.copy()
    for setting in settings:
        camera_name = setting.camera_name
        frame = rgb_images[camera_name]
        if setting.mode == "zero":
            replacement = np.zeros_like(frame)
        elif setting.mode == "mean":
            means = np.rint(frame.mean(axis=(1, 2))).astype(np.uint8)
            replacement = np.empty_like(frame)
            replacement[:] = means[:, None, None]
        else:  # noise; strict CameraMask validation requires an explicit seed.
            key = f"{setting.seed}:{observation_id}:{camera_name}".encode("utf-8")
            entropy = int.from_bytes(sha256(key).digest(), byteorder="big")
            rng = np.random.Generator(np.random.PCG64(entropy))
            replacement = rng.integers(0, 256, size=frame.shape, dtype=np.uint8)
        masked[camera_name] = replacement
    return masked
