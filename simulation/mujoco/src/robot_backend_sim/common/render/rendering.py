"""Private EGL rendering data and immutable scene snapshots.

The renderer owns one MjData that is never the physics Scene.data.  A snapshot
is an independent copy of MuJoCo's native ``mjSTATE_FULLPHYSICS`` vector plus
the simulation time.  Applying a snapshot uses ``mj_setState``/``mj_forward``
on that private data, so later physics changes cannot alter earlier images and
rendering cannot write the physics data.
"""

from __future__ import annotations

from collections import deque
from collections.abc import Mapping, Sequence
from concurrent.futures import Future, ThreadPoolExecutor
from copy import copy
from dataclasses import dataclass
from types import MappingProxyType

import mujoco
import numpy as np

from robot_backend_sim.common.render.background import SceneBackground

__all__ = [
    "GLInfo",
    "SceneRenderer",
    "SceneRenderError",
    "Snapshot",
    "apply_snapshot",
    "capture_snapshot",
    "read_gl_info",
]

STATE_SIGNATURE = mujoco.mjtState.mjSTATE_FULLPHYSICS
_MAX_PENDING_MASK_WRITES = 4
_RANDOMIZED_RENDER_FIELDS = (
    "cam_pos", "cam_quat", "body_pos", "geom_pos", "geom_rgba",
    "light_diffuse", "light_dir", "light_castshadow", "mat_texid", "mat_specular", "mat_shininess",
)


class SceneRenderError(RuntimeError):
    """Rendering failed with a stable reason and no partially usable output."""

    def __init__(self, reason: str, message: str = "") -> None:
        super().__init__(message or reason)
        self.reason = reason
        self.message = message or reason


@dataclass(frozen=True, slots=True)
class GLInfo:
    vendor: str
    renderer: str
    version: str
    nvidia: bool


@dataclass(frozen=True, slots=True)
class Snapshot:
    """One independent, read-only full-physics snapshot."""

    state: np.ndarray
    sim_time: float
    background_seed: int | None = None
    model_state: tuple[np.ndarray, ...] = ()

    def __post_init__(self) -> None:
        state = np.array(self.state, dtype=np.float64, copy=True)
        if state.ndim != 1 or state.size == 0:
            raise ValueError("snapshot state must be a non-empty one-dimensional array")
        if not np.isfinite(state).all():
            raise ValueError("snapshot state must contain only finite values")
        state.flags.writeable = False
        object.__setattr__(self, "state", state)
        sim_time = float(self.sim_time)
        if not np.isfinite(sim_time):
            raise ValueError("snapshot sim_time must be finite")
        reported_time = float(state[0])
        if sim_time != reported_time:
            raise ValueError(
                "snapshot sim_time does not match the native mjSTATE_FULLPHYSICS "
                f"TIME element: {sim_time!r} != {reported_time!r}"
            )
        object.__setattr__(self, "sim_time", sim_time)


def _state_size(model: mujoco.MjModel) -> int:
    return int(mujoco.mj_stateSize(model, STATE_SIGNATURE))


def capture_snapshot(
    model: mujoco.MjModel, data: mujoco.MjData, *, background_seed: int | None = None
) -> Snapshot:
    """Copy the full physics state out of one MjData without retaining it."""
    size = _state_size(model)
    state = np.empty(size, dtype=np.float64)
    mujoco.mj_getState(model, data, state, STATE_SIGNATURE)
    model_state = ()
    if background_seed is not None:
        model_state = tuple(getattr(model, field).copy() for field in _RANDOMIZED_RENDER_FIELDS)
        for array in model_state:
            array.flags.writeable = False
    return Snapshot(state=state, sim_time=float(data.time), background_seed=background_seed, model_state=model_state)


def _check_snapshot(model: mujoco.MjModel, snapshot: Snapshot) -> None:
    if not isinstance(snapshot, Snapshot):
        raise SceneRenderError("snapshot_invalid", "snapshot must be a Snapshot")
    expected = _state_size(model)
    if snapshot.state.size != expected:
        raise SceneRenderError(
            "snapshot_size_mismatch",
            f"snapshot has {snapshot.state.size} values, model expects {expected}",
        )


def _restore(model: mujoco.MjModel, data: mujoco.MjData, snapshot: Snapshot) -> None:
    _check_snapshot(model, snapshot)
    try:
        mujoco.mj_setState(model, data, snapshot.state, STATE_SIGNATURE)
    except Exception as error:
        raise SceneRenderError(
            "snapshot_apply_failed", f"{type(error).__name__}: {error}"
        ) from error


def apply_snapshot(model: mujoco.MjModel, data: mujoco.MjData, snapshot: Snapshot) -> None:
    """Restore a snapshot into caller-owned data and recompute derived state."""
    _restore(model, data, snapshot)
    try:
        mujoco.mj_forward(model, data)
    except Exception as error:
        raise SceneRenderError(
            "snapshot_forward_failed", f"{type(error).__name__}: {error}"
        ) from error


def _gl_string(name: int) -> str | None:
    from OpenGL import GL

    value = GL.glGetString(name)
    if value is None:
        return None
    if isinstance(value, bytes):
        return value.decode("utf-8", "replace")
    return str(value)


def read_gl_info() -> GLInfo:
    """Query the current EGL context and require the local NVIDIA driver."""
    try:
        vendor = _gl_string(0x1F00)
        renderer = _gl_string(0x1F01)
        version = _gl_string(0x1F02)
    except Exception as error:
        raise SceneRenderError("opengl_query_failed", f"{type(error).__name__}: {error}") from error
    if not vendor or not renderer or not version:
        raise SceneRenderError(
            "opengl_query_failed",
            "OpenGL did not return vendor/renderer/version strings",
        )
    lowered = f"{vendor} {renderer}".lower()
    software = any(token in lowered for token in ("llvmpipe", "softpipe", "swrast"))
    nvidia = "nvidia" in vendor.lower() and not software
    info = GLInfo(vendor=vendor, renderer=renderer, version=version, nvidia=nvidia)
    if not nvidia:
        raise SceneRenderError(
            "opengl_not_nvidia",
            f"OpenGL is not the local NVIDIA driver: vendor={vendor!r}, renderer={renderer!r}",
        )
    return info


def _freeze_rgb(image: object, camera: str, width: int, height: int) -> np.ndarray:
    array = np.asarray(image)
    if array.dtype != np.uint8 or array.shape != (height, width, 3):
        raise SceneRenderError(
            "render_frame_invalid",
            f"camera {camera!r} RGB frame is {array.dtype} {array.shape}, "
            f"expected uint8 {(height, width, 3)}",
        )
    frozen = array if array.flags.owndata else array.copy()
    frozen.flags.writeable = False
    return frozen


def _freeze_segmentation(image: object, camera: str, width: int, height: int) -> np.ndarray:
    array = np.asarray(image)
    if array.dtype.kind not in ("i", "u"):
        raise SceneRenderError(
            "segmentation_frame_invalid",
            f"camera {camera!r} segmentation dtype is {array.dtype}, expected integer",
        )
    if array.shape != (height, width, 2):
        raise SceneRenderError(
            "segmentation_frame_invalid",
            f"camera {camera!r} segmentation is {array.shape}, expected {(height, width, 2)}",
        )
    frozen = np.array(array, copy=True)
    frozen.flags.writeable = False
    return frozen


class SceneRenderer:
    """One EGL renderer and its private MjData for named camera views."""

    def __init__(
        self,
        model: mujoco.MjModel,
        camera_names: Sequence[str],
        *,
        width: int,
        height: int,
        background: SceneBackground | None = None,
        copy_model: bool = False,
    ) -> None:
        if isinstance(width, bool) or not isinstance(width, int) or width <= 0:
            raise SceneRenderError("render_size_invalid", "width must be a positive integer")
        if isinstance(height, bool) or not isinstance(height, int) or height <= 0:
            raise SceneRenderError("render_size_invalid", "height must be a positive integer")
        names = tuple(camera_names)
        if not names or len(set(names)) != len(names):
            raise SceneRenderError(
                "camera_names_invalid", "camera names must be non-empty and unique"
            )
        camera_ids: dict[str, int] = {}
        for name in names:
            try:
                camera_ids[name] = int(model.camera(name).id)
            except KeyError as error:
                raise SceneRenderError(
                    "camera_missing", f"camera {name!r} is not in the compiled model"
                ) from error
        offwidth = int(model.vis.global_.offwidth)
        offheight = int(model.vis.global_.offheight)
        if offwidth < width or offheight < height:
            raise SceneRenderError(
                "offscreen_too_small",
                f"offscreen {offwidth}x{offheight} is smaller than configured {width}x{height}",
            )
        for name, camera_id in camera_ids.items():
            resolution = tuple(int(value) for value in model.cam_resolution[camera_id])
            if resolution != (width, height):
                raise SceneRenderError(
                    "camera_resolution_mismatch",
                    f"camera {name!r} resolution is {resolution}, expected {(width, height)}",
                )
        self._model = copy(model) if copy_model else model
        self._owns_model = copy_model
        self._camera_ids = MappingProxyType(camera_ids)
        self._width = width
        self._height = height
        self._background = background
        self._background_seed: int | None = None
        self._background_images = {} if background is None else background.load_images(width, height)
        self._mask_writer = (
            ThreadPoolExecutor(max_workers=1, thread_name_prefix="background-masks")
            if background is not None and background.mask_directory is not None else None
        )
        self._mask_writes: deque[Future[None]] = deque()
        self._data = mujoco.MjData(self._model)
        self._renderer: mujoco.Renderer | None = None
        self._closed = False
        try:
            self._renderer = mujoco.Renderer(self._model, height=height, width=width)
            # Bind the EGL context and exercise the real render path once so
            # the GL vendor query is not a context-free guess.  The frame is
            # discarded; snapshot rendering below still owns every reported
            # view.
            mujoco.mj_forward(self._model, self._data)
            self._renderer.update_scene(self._data, camera=next(iter(camera_ids.values())))
            self._renderer.render()
            self._gl = read_gl_info()
        except BaseException:
            self._closed = True
            renderer = self._renderer
            self._renderer = None
            if renderer is not None:
                try:
                    renderer.close()
                except Exception:
                    pass
            raise

    @property
    def camera_names(self) -> tuple[str, ...]:
        return tuple(self._camera_ids)

    @property
    def width(self) -> int:
        return self._width

    @property
    def height(self) -> int:
        return self._height

    @property
    def gl_info(self) -> GLInfo:
        return self._gl

    def capture(self, data: mujoco.MjData) -> Snapshot:
        return capture_snapshot(self._model, data)

    def render_rgb(self, snapshot: Snapshot) -> Mapping[str, np.ndarray]:
        frames, _ = self.render_capture(snapshot)
        return frames

    def _refresh_background(self, snapshot: Snapshot) -> None:
        if self._background is not None and self._background_seed != snapshot.background_seed:
            self._background_images = self._background.load_images(
                self._width, self._height, seed=snapshot.background_seed
            )
            self._background_seed = snapshot.background_seed

    def render_segmentation(self, snapshot: Snapshot) -> Mapping[str, np.ndarray]:
        _, segmentations = self._render(snapshot, rgb=False, segmentation=True)
        return segmentations

    def render_capture(
        self,
        snapshot: Snapshot,
        targets: Mapping[str, tuple[int, int]] | None = None,
        *,
        mask_identity: tuple[str, ...] | None = None,
    ) -> tuple[Mapping[str, np.ndarray], dict[str, dict[str, int]]]:
        """Render a capture using one segmentation-ID read for masks and visibility."""
        self._refresh_background(snapshot)
        background = self._background
        export_masks = self._mask_writer is not None and mask_identity is not None
        masks: dict[str, np.ndarray] = {}
        counts: dict[str, dict[str, int]] = {}
        frames, _ = self._render(
            snapshot,
            rgb=True,
            segmentation=False,
            visibility=(targets, counts) if targets else None,
            background_masks=(masks, export_masks) if background is not None else None,
        )
        if background is not None:
            if self._background_images:
                frames = background.composite(frames, masks, self._background_images)
            if self._mask_writer is not None and mask_identity is not None:
                # Propagate writer errors and bound queued frames without losing masks.
                while self._mask_writes and self._mask_writes[0].done():
                    self._mask_writes.popleft().result()
                if len(self._mask_writes) >= _MAX_PENDING_MASK_WRITES:
                    self._mask_writes.popleft().result()
                self._mask_writes.append(
                    self._mask_writer.submit(background.write_masks, masks, identity=mask_identity)
                )
        return frames, counts

    @staticmethod
    def _render_segment_ids(renderer: mujoco.Renderer) -> np.ndarray:
        scene = renderer.scene
        flags = scene.flags.copy()
        try:
            scene.flags[mujoco.mjtRndFlag.mjRND_SEGMENT] = True
            scene.flags[mujoco.mjtRndFlag.mjRND_IDCOLOR] = True
            encoded = renderer.render()
        finally:
            scene.flags[:] = flags
        # MuJoCo writes the one-based segmentation ID as three little-endian bytes.
        ids = encoded[..., 0]
        if scene.ngeom >= 256:
            ids = ids.astype(np.uint32)
            ids |= encoded[..., 1].astype(np.uint32) << 8
            ids |= encoded[..., 2].astype(np.uint32) << 16
        return ids

    @staticmethod
    def _count_visibility(
        scene: mujoco.MjvScene, ids: np.ndarray, targets: Mapping[str, tuple[int, int]]
    ) -> dict[str, int]:
        counts = np.bincount(ids.ravel(), minlength=scene.ngeom + 1)
        by_object = dict.fromkeys(targets.values(), 0)
        for geom in scene.geoms[:scene.ngeom]:
            key = (geom.objid, geom.objtype)
            if geom.segid >= 0 and key in by_object:
                by_object[key] += int(counts[geom.segid + 1])
        return {name: by_object[key] for name, key in targets.items()}

    def _render(
        self,
        snapshot: Snapshot,
        *,
        rgb: bool,
        segmentation: bool,
        visibility: tuple[Mapping[str, tuple[int, int]], dict[str, dict[str, int]]] | None = None,
        background_masks: tuple[dict[str, np.ndarray], bool] | None = None,
    ) -> tuple[Mapping[str, np.ndarray], Mapping[str, np.ndarray]]:
        if self._closed or self._renderer is None:
            raise SceneRenderError("renderer_closed", "render called after close")
        if self._owns_model and snapshot.model_state:
            for field, values in zip(_RANDOMIZED_RENDER_FIELDS, snapshot.model_state, strict=True):
                getattr(self._model, field)[:] = values
        apply_snapshot(self._model, self._data, snapshot)
        frames: dict[str, np.ndarray] = {}
        masks: dict[str, np.ndarray] = {}
        for name, camera_id in self._camera_ids.items():
            try:
                self._renderer.update_scene(self._data, camera=camera_id)
                if rgb:
                    raw = self._renderer.render()
                    frames[name] = _freeze_rgb(raw, name, self._width, self._height)
                if segmentation:
                    self._renderer.enable_segmentation_rendering()
                    try:
                        raw = self._renderer.render()
                    finally:
                        self._renderer.disable_segmentation_rendering()
                    masks[name] = _freeze_segmentation(raw, name, self._width, self._height)
                needs_mask = background_masks is not None and (
                    background_masks[1] or name in self._background_images
                )
                if visibility is None and not needs_mask:
                    continue
                ids = self._render_segment_ids(self._renderer)
                scene = self._renderer.scene
                if visibility is not None:
                    targets, counts = visibility
                    counts[name] = self._count_visibility(scene, ids, targets)
                if needs_mask and background_masks is not None and self._background is not None:
                    background_masks[0][name] = self._background.mask_from_ids(scene, ids)
            except SceneRenderError:
                raise
            except Exception as error:
                raise SceneRenderError(
                    "render_failed",
                    f"camera {name!r}: {type(error).__name__}: {error}",
                ) from error
        return MappingProxyType(frames), MappingProxyType(masks)

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        renderer = self._renderer
        self._renderer = None
        if renderer is not None:
            try:
                renderer.close()
            except Exception as error:
                raise SceneRenderError(
                    "renderer_close_failed", f"{type(error).__name__}: {error}"
                ) from error
            finally:
                if self._mask_writer is not None:
                    self._mask_writer.shutdown(wait=True)
                    while self._mask_writes:
                        self._mask_writes.popleft().result()
