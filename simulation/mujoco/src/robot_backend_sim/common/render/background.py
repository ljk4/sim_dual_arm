"""Compose or export the background selected by MuJoCo segmentation."""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from pathlib import Path
from typing import Annotated, Literal

import mujoco
import numpy as np
from PIL import Image, ImageOps
from pydantic import BeforeValidator, Field
from robot_contracts.validation import NonEmptyStr, StrictFloat, StrictMappingModel, as_tuple


class BackgroundViewConfig(StrictMappingModel):
    """One camera image and its framing in the rendered view."""

    image: NonEmptyStr
    image_pool: Annotated[tuple[NonEmptyStr, ...], BeforeValidator(as_tuple)] = ()
    fit: Literal["aligned", "crop"] = "aligned"
    scale: Annotated[StrictFloat, Field(ge=1.0, le=2.0)] = 1.0
    center_x: Annotated[StrictFloat, Field(ge=0.0, le=1.0)] = 0.5
    center_y: Annotated[StrictFloat, Field(ge=0.0, le=1.0)] = 0.5
    center_jitter: Annotated[StrictFloat, Field(ge=0.0, le=0.5)] = 0.0
    scale_jitter: Annotated[StrictFloat, Field(ge=0.0, le=0.5)] = 0.0


class BackgroundConfig(StrictMappingModel):
    """Optional camera backgrounds and a directory for lossless masks."""

    views: dict[str, BackgroundViewConfig] = Field(default_factory=dict)
    mask_directory: NonEmptyStr | None = None


class SceneBackground:
    """The background layers and inputs bound to one compiled scene."""

    def __init__(
        self,
        config: BackgroundConfig,
        *,
        source: Path,
        geom_ids: Sequence[int],
        camera_names: Sequence[str],
    ) -> None:
        unknown = set(config.views) - set(camera_names)
        if unknown:
            raise ValueError(f"background views refer to unknown cameras: {sorted(unknown)}")
        self._views = config.views
        self._base = source.parent
        self._geom_ids = tuple(geom_ids)
        self.mask_directory = (
            None if config.mask_directory is None else self._base / config.mask_directory
        )

    def load_images(
        self, width: int, height: int, *, seed: int | None = None
    ) -> dict[str, np.ndarray]:
        """Decode each backdrop once, then frame it at the camera resolution."""
        result: dict[str, np.ndarray] = {}
        rng = None if seed is None else np.random.default_rng(seed)
        for name, config in self._views.items():
            image_path = config.image
            center_x, center_y, scale = config.center_x, config.center_y, config.scale
            if rng is not None:
                if config.image_pool:
                    image_path = str(rng.choice((image_path, *config.image_pool)))
                center_x, center_y = np.clip(
                    np.array([center_x, center_y])
                    + rng.uniform(-config.center_jitter, config.center_jitter, size=2),
                    0.0, 1.0,
                )
                scale = max(1.0, scale + float(rng.uniform(-config.scale_jitter, config.scale_jitter)))
            with Image.open(self._base / image_path) as source:
                image = source.convert("RGB")
            if config.fit == "aligned" and image.width * height != image.height * width:
                raise ValueError(f"aligned background for {name} must match the camera aspect ratio")
            size = (round(width / scale), round(height / scale))
            framed = ImageOps.fit(
                image,
                (width, height),
                method=Image.Resampling.BILINEAR,
                centering=(center_x, center_y),
            )
            if size != (width, height):
                x = round((width - size[0]) * center_x)
                y = round((height - size[1]) * center_y)
                framed = framed.resize(
                    (width, height), Image.Resampling.BILINEAR, box=(x, y, x + size[0], y + size[1])
                )
            result[name] = np.asarray(framed)
        return result

    def mask(self, segmentation: np.ndarray) -> np.ndarray:
        """Select the void and explicit background geoms, excluding task geometry."""
        ids, types = segmentation[..., 0], segmentation[..., 1]
        return (ids == -1) | ((types == mujoco.mjtObj.mjOBJ_GEOM) & np.isin(ids, self._geom_ids))

    def mask_from_ids(self, scene: mujoco.MjvScene, ids: np.ndarray) -> np.ndarray:
        """Select background pixels directly from the renderer's one-based segment IDs."""
        lookup = np.zeros(scene.ngeom + 1, dtype=bool)
        lookup[0] = True
        for geom in scene.geoms[:scene.ngeom]:
            if geom.segid >= 0 and geom.objtype == mujoco.mjtObj.mjOBJ_GEOM:
                lookup[geom.segid + 1] = geom.objid in self._geom_ids
        return lookup[ids]

    def composite(
        self,
        frames: Mapping[str, np.ndarray],
        masks: Mapping[str, np.ndarray],
        images: Mapping[str, np.ndarray],
    ) -> dict[str, np.ndarray]:
        """Replace only pixels in the background mask."""
        result = dict(frames)
        for name, image in images.items():
            frame = frames[name].copy()
            # The mask selects whole RGB pixels, which occupy three adjacent bytes.
            np.copyto(frame.view("V3")[..., 0], image.view("V3")[..., 0], where=masks[name])
            frame.flags.writeable = False
            result[name] = frame
        return result

    def write_masks(
        self, masks: Mapping[str, np.ndarray], *, identity: tuple[str, ...]
    ) -> None:
        """Write PNG masks keyed by the capture identity used in the RGB stream."""
        if self.mask_directory is None:
            return
        directory = self.mask_directory.joinpath(*identity)
        directory.mkdir(parents=True, exist_ok=True)
        for name, mask in masks.items():
            pixels = mask.astype(np.uint8) * 255
            Image.fromarray(pixels).save(directory / f"{name}.png", compress_level=1)
