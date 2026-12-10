"""Unit and integration tests for external LeRobot v3.0 dataset importing."""

from __future__ import annotations

import io
import json
from pathlib import Path

import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq
import pytest
import yaml
from PIL import Image
from pydantic import ValidationError

from dual_arm_learning.config import (
    load_dataset_config,
    normalize_dataset_recipe,
    parse_dataset_config,
)
from dual_arm_learning.dataset.external_lerobot import (
    _validate_mapping_axes,
    import_external_lerobot,
    load_mapping,
)
from dual_arm_learning.dataset.transforms import transform_configs
from robot_contracts.binding import load_binding, resolve_binding_path
from robot_contracts.recipe_variants import load_variant_recipe
from robot_dataset_io.errors import ExportError
from robot_dataset_io.writer import _EpisodeVideoReader

ROOT = Path(__file__).resolve().parents[3]
SCENARIO = ROOT / "shared/scenarios/marvin/tianji/paixian"
DATASET_RECIPE = SCENARIO / "configs/learning/act_dataset.yaml"
MAPPING_PATH = SCENARIO / "configs/learning/external_mapping.yaml"
WIDTH = 640
HEIGHT = 480
CAM_KEYS = {
    "cam_high": "observation.images.cam_high",
    "cam_left_wrist": "observation.images.cam_left_wrist",
    "cam_right_wrist": "observation.images.cam_right_wrist",
}
DEG_TO_RAD = 0.017453292519943295
GRIPPER_SCALE = 0.00009


def _write_lossless_video(path: Path, frames: list[np.ndarray], fps: int = 30) -> None:
    av = pytest.importorskip("av")
    path.parent.mkdir(parents=True, exist_ok=True)
    with av.open(str(path), mode="w") as container:
        stream = container.add_stream("png", rate=fps)
        stream.width = frames[0].shape[1]
        stream.height = frames[0].shape[0]
        stream.pix_fmt = "rgb24"
        for array in frames:
            video_frame = av.VideoFrame.from_ndarray(array, format="rgb24")
            for packet in stream.encode(video_frame):
                container.mux(packet)
        for packet in stream.encode():
            container.mux(packet)


def _make_solid_frame(r: int, g: int, b: int, *, width: int = WIDTH, height: int = HEIGHT) -> np.ndarray:
    frame = np.empty((height, width, 3), dtype=np.uint8)
    frame[..., 0] = r
    frame[..., 1] = g
    frame[..., 2] = b
    return frame


def _write_synthetic_lerobot_v3(
    source_dir: Path,
    *,
    fps: int = 30,
    robot_type: str = "deeptouch_dualarm",
    invalid_gripper_frame: bool = False,
) -> None:
    sparse_files = (0, 2, 5, 9)
    frames_per_ep = 4
    data_template = "data/chunk-{chunk_index:03d}/file-{file_index:03d}.parquet"
    video_template = "videos/{video_key}/chunk-{chunk_index:03d}/file-{file_index:03d}.mov"

    (source_dir / "meta/episodes/chunk-000").mkdir(parents=True, exist_ok=True)
    (source_dir / "meta/info.json").write_text(
        json.dumps(
            {
                "codebase_version": "v3.0",
                "robot_type": robot_type,
                "fps": fps,
                "data_path": data_template,
                "video_path": video_template,
            }
        ),
        encoding="utf-8",
    )
    pq.write_table(
        pa.table({"task_index": [0], "task": ["synthetic_paixian"]}),
        source_dir / "meta/tasks.parquet",
    )

    meta_rows: list[dict[str, object]] = []
    for ep_idx, file_idx in enumerate(sparse_files):
        base_t = 1700000000.0 + ep_idx * 10.0
        timestamps = [base_t + i / fps for i in range(frames_per_ep)]
        left_arm = [[float(ep_idx + i + j) for j in range(7)] for i in range(frames_per_ep)]
        right_arm = [[float(10 * ep_idx + 2 * i - j) for j in range(7)] for i in range(frames_per_ep)]
        left_grip = [1000.0 - 10.0 * i for i in range(frames_per_ep)]
        right_grip = [800.0 + 25.0 * i for i in range(frames_per_ep)]
        left_valid = [1.0] * frames_per_ep
        right_valid = [1.0] * frames_per_ep
        if invalid_gripper_frame and ep_idx == 1:
            right_valid[2] = 0.0

        data_path = source_dir / data_template.format(chunk_index=0, file_index=file_idx)
        data_path.parent.mkdir(parents=True, exist_ok=True)
        pq.write_table(
            pa.table(
                {
                    "episode_index": pa.array([ep_idx] * frames_per_ep, type=pa.int64()),
                    "task_index": pa.array([0] * frames_per_ep, type=pa.int64()),
                    "observation.timestamp_utc": pa.array(timestamps, type=pa.float64()),
                    "observation.state.left_arm_joint": left_arm,
                    "observation.state.left_gripper_pos": pa.array(left_grip, type=pa.float64()),
                    "observation.state.left_gripper_valid": pa.array(left_valid, type=pa.float64()),
                    "observation.state.right_arm_joint": right_arm,
                    "observation.state.right_gripper_pos": pa.array(right_grip, type=pa.float64()),
                    "observation.state.right_gripper_valid": pa.array(right_valid, type=pa.float64()),
                }
            ),
            data_path,
        )

        meta_entry: dict[str, object] = {
            "episode_index": ep_idx,
            "length": frames_per_ep,
            "data/chunk_index": 0,
            "data/file_index": file_idx,
        }
        for cam_offset, video_key in enumerate(CAM_KEYS.values()):
            vid_path = source_dir / video_template.format(
                video_key=video_key, chunk_index=0, file_index=file_idx
            )
            frames = [
                _make_solid_frame(20 * ep_idx + 10, 40 * cam_offset + 5, 50 * i + 1)
                for i in range(frames_per_ep)
            ]
            _write_lossless_video(vid_path, frames, fps=fps)
            meta_entry[f"videos/{video_key}/chunk_index"] = 0
            meta_entry[f"videos/{video_key}/file_index"] = file_idx
            meta_entry[f"videos/{video_key}/from_timestamp"] = 0.0
        meta_rows.append(meta_entry)

    pq.write_table(
        pa.Table.from_pylist(meta_rows),
        source_dir / "meta/episodes/chunk-000/file-000.parquet",
    )


def _decode_parquet_rgb(cell: dict[str, object]) -> np.ndarray:
    payload = cell["bytes"]
    assert isinstance(payload, (bytes, bytearray))
    with Image.open(io.BytesIO(payload)) as image:
        return np.asarray(image.convert("RGB"), dtype=np.uint8)


def test_paixian_binding_variant_and_mapping_contract() -> None:
    shared = ROOT / "shared"
    binding = load_binding(resolve_binding_path(shared, "marvin", "tianji", "paixian"), shared_root=shared)
    for stage in ("teleop", "learning", "inference"):
        binding.validate_stage(stage, policy_family="act")

    mapping = load_mapping(MAPPING_PATH)
    assert mapping.format == "lerobot_v3"
    assert mapping.source_domain == "real"
    assert mapping.expected_robot_type == "deeptouch_dualarm"
    assert set(mapping.cameras) == set(CAM_KEYS)

    doc, _variant = load_variant_recipe(
        DATASET_RECIPE,
        "cam2",
        project_root=ROOT,
        source_roots=(shared,),
        debug_recipes=ROOT / "output/marvin/tianji/paixian/debug/recipes",
        normalize=lambda raw, directory: normalize_dataset_recipe(raw, directory, ROOT),
    )
    cfg = parse_dataset_config(doc, ROOT)
    assert cfg.dataset_name == "paixian1126_cam2"
    assert len(cfg.transforms) == 1
    assert cfg.transforms[0].cameras == ("cam_high", "cam_right_wrist")


def test_mapping_rejects_unknown_keys_and_axis_or_camera_gaps(tmp_path: Path) -> None:
    raw = yaml.safe_load(MAPPING_PATH.read_text(encoding="utf-8"))
    raw["unexpected"] = 1
    bad_path = tmp_path / "bad_mapping.yaml"
    bad_path.write_text(yaml.safe_dump(raw), encoding="utf-8")
    with pytest.raises(ValidationError):
        load_mapping(bad_path)

    mapping = load_mapping(MAPPING_PATH)
    full_joints = tuple(axis for group in mapping.state_groups for axis in group.axes)
    with pytest.raises(ExportError, match="must cover profile joint_names"):
        _validate_mapping_axes(mapping, full_joints[:-1], tuple(CAM_KEYS))
    with pytest.raises(ExportError, match="missing required recipe cameras"):
        _validate_mapping_axes(mapping, full_joints, (*CAM_KEYS, "cam_extra"))


def test_episode_video_reader_sequential_rewind_and_eof(tmp_path: Path) -> None:
    frames = [_make_solid_frame(i * 60, 10, 200 - i * 40, width=16, height=12) for i in range(4)]
    video = tmp_path / "sample.mov"
    _write_lossless_video(video, frames, fps=30)

    reader = _EpisodeVideoReader()
    try:
        np.testing.assert_array_equal(reader.read(str(video), 0), frames[0])
        np.testing.assert_array_equal(reader.read(str(video), 2), frames[2])
        np.testing.assert_array_equal(reader.read(str(video), 1), frames[1])
        with pytest.raises(ExportError, match="missing frame_index 4"):
            reader.read(str(video), 4)
    finally:
        reader.close()


def test_import_external_lerobot_scaling_next_state_and_sibling_cam2(tmp_path: Path) -> None:
    pytest.importorskip("lerobot")
    pytest.importorskip("av")

    source = tmp_path / "ext_source"
    _write_synthetic_lerobot_v3(source)
    mapping = load_mapping(MAPPING_PATH)
    datasets_dir = tmp_path / "lerobot"
    base_cfg = load_dataset_config(DATASET_RECIPE, ROOT).model_copy(
        update={
            "dataset_name": "synth_cam3",
            "output_root": datasets_dir / "synth_cam3",
            "cache_root": tmp_path / "cache",
            "validation_percent": 25.0,
            "split_seed": 0,
            "image_writer_threads": 2,
        }
    )
    manifest_3, summary_3 = import_external_lerobot(
        source_dir=source,
        mapping=mapping,
        config=base_cfg,
        config_path=DATASET_RECIPE,
    )
    assert manifest_3["status"] == "complete"
    assert manifest_3["synthetic"] is False
    assert manifest_3["cameras"] == ["cam_high", "cam_left_wrist", "cam_right_wrist"]
    assert summary_3["episode_count"] == 4
    assert summary_3["raw_frames"] == 16
    assert summary_3["transition_frames"] == 12
    assert (datasets_dir / "synth_cam3/processors/policy_preprocessor.json").is_file()
    assert (datasets_dir / "synth_cam3/processors/policy_postprocessor.json").is_file()

    # Verify unit scaling, next_state shift, terminal reward/done, and exact RGB pixels.
    val_parquet = sorted((datasets_dir / "synth_cam3/validation/data").rglob("*.parquet"))[0]
    all_val_rows = pq.read_table(val_parquet).to_pylist()
    assert len(all_val_rows) == 3 * manifest_3["splits"]["validation"]["episode_count"]
    ep_idx = int(
        all_val_rows[0]["source.episode_index"][0]
        if isinstance(all_val_rows[0]["source.episode_index"], list)
        else all_val_rows[0]["source.episode_index"]
    )
    rows = [
        r
        for r in all_val_rows
        if int(r["source.episode_index"][0] if isinstance(r["source.episode_index"], list) else r["source.episode_index"]) == ep_idx
    ]
    assert len(rows) == 3
    expected_s0 = np.array(
        [
            *[(ep_idx + j) * DEG_TO_RAD for j in range(7)],
            1000.0 * GRIPPER_SCALE,
            *[(10 * ep_idx - j) * DEG_TO_RAD for j in range(7)],
            800.0 * GRIPPER_SCALE,
        ],
        dtype=np.float32,
    )
    expected_s1 = np.array(
        [
            *[(ep_idx + 1 + j) * DEG_TO_RAD for j in range(7)],
            990.0 * GRIPPER_SCALE,
            *[(10 * ep_idx + 2 - j) * DEG_TO_RAD for j in range(7)],
            825.0 * GRIPPER_SCALE,
        ],
        dtype=np.float32,
    )
    np.testing.assert_allclose(rows[0]["observation.state"], expected_s0, rtol=1e-5, atol=1e-6)
    np.testing.assert_allclose(rows[0]["action"], expected_s1, rtol=1e-5, atol=1e-6)
    rewards = [float(r["reward"][0] if isinstance(r["reward"], list) else r["reward"]) for r in rows]
    dones = [bool(r["done"][0] if isinstance(r["done"], list) else r["done"]) for r in rows]
    assert rewards == [0.0, 0.0, 1.0]
    assert dones == [False, False, True]
    rgb = _decode_parquet_rgb(rows[1]["observation.images.cam_right_wrist"])
    assert tuple(int(c) for c in rgb[0, 0]) == (20 * ep_idx + 10, 85, 51)

    # Sibling 2-camera slot must match the exact train/validation partition.
    cam2_cfg = base_cfg.model_copy(
        update={
            "dataset_name": "synth_cam2",
            "output_root": datasets_dir / "synth_cam2",
            "transforms": tuple(
                transform_configs([{"type": "camera_subset", "cameras": ["cam_high", "cam_right_wrist"]}])
            ),
        }
    )
    manifest_2, _summary_2 = import_external_lerobot(
        source_dir=source,
        mapping=mapping,
        config=cam2_cfg,
        config_path=DATASET_RECIPE,
    )
    assert manifest_2["cameras"] == ["cam_high", "cam_right_wrist"]
    assert manifest_2["derived"] is True
    for split in ("training", "validation"):
        ids_3 = [e["global_success_index"] for e in manifest_3["splits"][split]["episodes"]]
        ids_2 = [e["global_success_index"] for e in manifest_2["splits"][split]["episodes"]]
        assert ids_2 == ids_3


def test_import_external_lerobot_rejects_invalid_flag_fps_and_robot_type(tmp_path: Path) -> None:
    pytest.importorskip("av")
    mapping = load_mapping(MAPPING_PATH)
    base_cfg = load_dataset_config(DATASET_RECIPE, ROOT).model_copy(
        update={
            "cache_root": tmp_path / "cache",
            "validation_percent": 25.0,
            "image_writer_threads": 1,
        }
    )

    bad_valid = tmp_path / "bad_valid"
    _write_synthetic_lerobot_v3(bad_valid, invalid_gripper_frame=True)
    with pytest.raises(ExportError, match="right_gripper_valid invalid"):
        import_external_lerobot(
            source_dir=bad_valid,
            mapping=mapping,
            config=base_cfg.model_copy(update={"dataset_name": "b1", "output_root": tmp_path / "out/b1"}),
        )

    bad_fps = tmp_path / "bad_fps"
    _write_synthetic_lerobot_v3(bad_fps, fps=15)
    with pytest.raises(ExportError, match="source fps"):
        import_external_lerobot(
            source_dir=bad_fps,
            mapping=mapping,
            config=base_cfg.model_copy(update={"dataset_name": "b2", "output_root": tmp_path / "out/b2"}),
        )

    bad_robot = tmp_path / "bad_robot"
    _write_synthetic_lerobot_v3(bad_robot, robot_type="other_robot")
    with pytest.raises(ExportError, match="robot_type"):
        import_external_lerobot(
            source_dir=bad_robot,
            mapping=mapping,
            config=base_cfg.model_copy(update={"dataset_name": "b3", "output_root": tmp_path / "out/b3"}),
        )
