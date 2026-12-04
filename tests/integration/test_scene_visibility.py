from __future__ import annotations

import sys
from pathlib import Path

import pytest
from PIL import Image

mujoco = pytest.importorskip("mujoco")
np = pytest.importorskip("numpy")

ROOT = Path(__file__).resolve().parents[2]
SIM_SRC = ROOT / "simulation/mujoco/src"
if str(SIM_SRC) not in sys.path:
    sys.path.insert(0, str(SIM_SRC))

from robot_backend_sim.common.render import rendering, visibility  # noqa: E402
from robot_backend_sim.common.render.background import BackgroundConfig  # noqa: E402
from robot_backend_sim.common.render.rendering import SceneRenderer, SceneRenderError  # noqa: E402
from robot_backend_sim.marvin.stack.scene import build_marvin_stack_scene  # noqa: E402
from robot_backend_sim.marvin.stack.scene_config import load_marvin_stack_scene_config  # noqa: E402

CONFIG_PATH = ROOT / "shared/scenarios/marvin/mujoco/stack/configs/simulation/scene/marvin_stack.yaml"


@pytest.fixture(scope="module")
def scene_config():
    return load_marvin_stack_scene_config(CONFIG_PATH)


@pytest.fixture(scope="module")
def scene(scene_config):
    return build_marvin_stack_scene(
        scene_config,
    )


@pytest.fixture(scope="module")
def renderer(scene, scene_config):
    first = scene_config.cameras[0]
    renderer = SceneRenderer(
        scene.model,
        [camera.name for camera in scene_config.cameras],
        width=first.width,
        height=first.height,
    )
    yield renderer
    renderer.close()


def test_rgb_and_segmentation_come_from_one_immutable_snapshot(scene, renderer):
    scene.reset(11)
    snapshot = renderer.capture(scene.data)
    original_state = snapshot.state.copy()
    scene_state = {
        "qpos": scene.data.qpos.copy(),
        "qvel": scene.data.qvel.copy(),
        "time": float(scene.data.time),
    }

    rgb_before = renderer.render_rgb(snapshot)
    segmentation = renderer.render_segmentation(snapshot)
    rgb_after = renderer.render_rgb(snapshot)

    assert snapshot.state.flags.writeable is False
    assert set(rgb_before) == {"cam_high", "cam_left_wrist", "cam_right_wrist"}
    assert set(segmentation) == set(rgb_before)
    for camera, image in rgb_before.items():
        assert image.dtype == np.uint8
        assert image.shape == (480, 640, 3)
        assert image.flags.writeable is False
        assert segmentation[camera].shape == (480, 640, 2)
        assert segmentation[camera].dtype.kind in ("i", "u")
        # EGL can round a channel by one 8-bit level after switching render modes.
        np.testing.assert_allclose(image, rgb_after[camera], rtol=0, atol=1)

    # Rendering only touched the renderer's private data.
    np.testing.assert_array_equal(scene.data.qpos, scene_state["qpos"])
    np.testing.assert_array_equal(scene.data.qvel, scene_state["qvel"])
    assert scene.data.time == scene_state["time"]

    # The old snapshot is independent of later changes to the physics data.
    scene.data.joint("source_free").qpos[0] += 0.01
    mujoco.mj_forward(scene.model, scene.data)
    assert not np.array_equal(renderer.capture(scene.data).state, original_state)
    scene.reset(23)
    np.testing.assert_array_equal(snapshot.state, original_state)

    geom_ids = {obj.name: scene.model.geom(f"{obj.name}_geom").id for obj in scene.config.objects}
    counts = {
        camera: {
            obj: visibility.count_visible_pixels(segmentation[camera], geom_id)
            for obj, geom_id in geom_ids.items()
        }
        for camera in segmentation
    }
    assert counts["cam_high"]["source"] >= 32
    assert counts["cam_high"]["target"] >= 64
    fast_rgb, fast_counts = renderer.render_capture(
        snapshot, {name: (geom_id, visibility.GEOM_OBJECT_TYPE) for name, geom_id in geom_ids.items()}
    )
    assert fast_counts == counts
    for name, image in fast_rgb.items():
        np.testing.assert_allclose(image, rgb_before[name], rtol=0, atol=1)


def test_snapshot_time_matches_reported_state_and_mismatch_is_rejected(scene, renderer):
    scene.reset(11)
    scene.data.time = 3.5
    mujoco.mj_forward(scene.model, scene.data)
    snapshot = renderer.capture(scene.data)

    assert snapshot.state[0] == pytest.approx(3.5)
    assert snapshot.sim_time == snapshot.state[0]

    tampered = snapshot.state.copy()
    tampered[0] = 0.0
    with pytest.raises(ValueError, match="TIME"):
        rendering.Snapshot(state=tampered, sim_time=3.5)
    accepted = rendering.Snapshot(state=tampered, sim_time=0.0)
    assert accepted.sim_time == accepted.state[0] == 0.0
    scene.reset(11)


def test_close_is_idempotent_and_render_after_close_is_clear(scene, scene_config):
    first = scene_config.cameras[0]
    renderer = SceneRenderer(
        scene.model,
        [camera.name for camera in scene_config.cameras],
        width=first.width,
        height=first.height,
    )
    scene.reset(11)
    snapshot = renderer.capture(scene.data)
    renderer.close()
    renderer.close()
    with pytest.raises(SceneRenderError, match="render called after close"):
        renderer.render_rgb(snapshot)


def test_background_compositing_and_mask_export_preserve_foreground(scene_config, tmp_path):
    camera = scene_config.cameras[0]
    color = (25, 102, 153)
    Image.new("RGB", (camera.width, camera.height), color).save(tmp_path / "backdrop.png")
    config = scene_config.model_copy(update={
        "source": str(tmp_path / "scene.yaml"),
        "background": BackgroundConfig(
            views={camera.name: {"image": "backdrop.png"}}, mask_directory="debug"
        ),
    })
    scene = build_marvin_stack_scene(config)
    scene.reset(11)
    dimensions = {"width": camera.width, "height": camera.height}
    with_background = SceneRenderer(
        scene.model, [camera.name], **dimensions, background=scene.render_background
    )
    try:
        snapshot = with_background.capture(scene.data)
        target_id = scene.model.geom("source_geom").id
        capture, counts = with_background.render_capture(
            snapshot, {"source": (target_id, visibility.GEOM_OBJECT_TYPE)},
            mask_identity=("test", "3", "17"),
        )
    finally:
        with_background.close()
    raw_renderer = SceneRenderer(scene.model, [camera.name], **dimensions)
    try:
        source = raw_renderer.render_rgb(snapshot)[camera.name]
        segmentation = raw_renderer.render_segmentation(snapshot)[camera.name]
    finally:
        raw_renderer.close()

    assert scene.render_background is not None
    mask = scene.render_background.mask(segmentation)
    assert mask.any()
    for name in ("table_top", "source_geom", "target_geom"):
        geom_pixels = segmentation[..., 0] == scene.model.geom(name).id
        assert geom_pixels.any()
        assert not mask[geom_pixels].any()
    np.testing.assert_allclose(capture[camera.name][~mask], source[~mask], rtol=0, atol=1)
    assert (capture[camera.name][mask] == color).all()
    assert counts[camera.name]["source"] == visibility.count_visible_pixels(segmentation, target_id)
    with Image.open(tmp_path / "debug" / "test" / "3" / "17" / f"{camera.name}.png") as saved:
        np.testing.assert_array_equal(np.asarray(saved), mask.astype(np.uint8) * 255)
