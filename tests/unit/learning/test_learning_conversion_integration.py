"""Heavy synthetic conversion check; run with DSH035_HEAVY=1.

It creates the scenario's 50 accepted exports and verifies the materialized
LeRobot datasets. It is skipped by default to keep the unit suite fast.
"""

import json
import os
import subprocess
from pathlib import Path

import pytest
from dual_arm_learning.config import load_dataset_config, load_training_config
from dual_arm_learning.dataset import convert
from robot_dataset_io.errors import ExportError
from dual_arm_learning.training.manifest import verify_dataset_manifest
from learning_fixtures import make_select
from dual_arm_learning.dataset.common import canonical_hash, file_sha256
from dual_arm_learning.training.manifest import verify_source_identity
from model_helpers import replace

ROOT = Path(__file__).resolve().parents[3]
SCENARIO = ROOT / "shared/scenarios/marvin/mujoco/stack"
@pytest.mark.skipif(
    os.environ.get("DSH035_HEAVY") != "1",
    reason="set DSH035_HEAVY=1 for the 50-episode synthetic conversion",
)
def test_two_independent_datasets_train_only_processors_and_padding(tmp_path):
    pytest.importorskip("lerobot")
    import torch

    config = load_dataset_config(SCENARIO / "configs/learning/act_dataset.yaml", ROOT)
    config = replace(config, output_root=tmp_path / "data", cache_root=tmp_path / "cache")
    select = make_select(tmp_path, config, first_frames=61)
    log = tmp_path / "convert.log"
    result = subprocess.run(
        [
            "bash",
            str(ROOT / "learning/lerobot/scripts/convert.sh"),
            "--config",
            str(SCENARIO / "configs/learning/act_dataset.yaml"),
            "--select",
            str(select),
            "--output-root",
            str(config.output_root),
            "--synthetic",
            "--log-file",
            str(log),
        ],
        capture_output=True,
        text=True,
        timeout=180,
        env=os.environ | {"LEARNING_CACHE_ROOT": str(config.cache_root)},
    )
    assert result.returncode == 0, result.stdout + "\n" + result.stderr + log.read_text()
    assert "验证哈希阈值 10.0%；种子 0；固定验证 0 条" in result.stderr
    assert "转换完成：训练 45 条 / 149 帧；验证 5 条 / 10 帧" in result.stdout
    assert "50/50 条 100.0%" in result.stderr
    assert "libx264" not in result.stdout + result.stderr
    assert len(result.stderr.splitlines()) < 25
    assert "Traceback" not in log.read_text()
    manifest = json.loads((config.output_root / "manifest.json").read_text())
    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    assert manifest["synthetic"] is True
    assert "diagnostic" not in manifest
    for split in ("train", "validation"):
        info_path = config.output_root / split / "meta" / "info.json"
        info = json.loads(info_path.read_text())
        assert info["data_files_size_in_mb"] == 256
        assert not (config.output_root / split / "videos").exists()
        for camera in config.camera_names:
            assert info["features"][f"observation.images.{camera}"]["dtype"] == "image"
    assert manifest["splits"]["training"]["episode_count"] == 45
    assert manifest["splits"]["validation"]["episode_count"] == 5
    assert manifest["splits"]["training"]["frame_count"] == 149
    assert manifest["splits"]["validation"]["frame_count"] == 10
    assert manifest["expected"] == {
        "formal_episodes": 50,
        "training_episodes": 45,
        "validation_episodes": 5,
        "validation_percent": 10,
    }
    assert manifest["dataset_name"] == "base"
    assert manifest["cameras"] == list(config.camera_names)
    assert manifest["transforms"] == []
    assert manifest["apply_transforms_to_validation"] is False
    assert manifest["sources"][0]["select"] == str(select)
    assert manifest["split_seed"] == 0
    assert len(manifest["config_sha256"]) == 64
    validation_positions = [11, 26, 27, 40, 49]
    assert [
        episode["global_success_index"] for episode in manifest["splits"]["validation"]["episodes"]
    ] == validation_positions
    assert manifest["processors"]["training_stats_only"] is True
    with pytest.raises(ExportError, match="already exists"):
        convert(select_path=select, config=config, synthetic=True)

    delta_timestamps = {"action": [index / config.fps for index in range(config.chunk_size)]}
    train = LeRobotDataset(
        repo_id="local/conversion-train",
        root=tmp_path / "data/train",
        delta_timestamps=delta_timestamps,
    )
    validation = LeRobotDataset(
        repo_id="local/conversion-validation",
        root=tmp_path / "data/validation",
        delta_timestamps=delta_timestamps,
    )
    first = train[0]
    assert tuple(first["action"].shape) == (config.chunk_size, config.state_dim)
    assert not bool(first["action_is_pad"].any())
    last = train[60]
    assert int((~last["action_is_pad"]).sum()) == 1
    assert torch.allclose(last["action"][-1], last["action"][0])
    for camera in config.camera_names:
        image = first[f"observation.images.{camera}"]
        assert tuple(image.shape) == (3, config.camera_height, config.camera_width)
    pixels = first[f"observation.images.{config.camera_names[0]}"]
    expected_pixels = torch.tensor([10, 20, 30], dtype=torch.uint8).view(3, 1, 1)
    assert torch.equal((pixels * 255).round().to(torch.uint8), expected_pixels.expand_as(pixels))
    stats = manifest["processors"]
    assert stats is not None
    assert not (tmp_path / "data/processors/train_stats_summary.json").exists()
    assert abs(float(train.meta.stats["action"]["mean"][0]) - 0.01) < 1e-6
    assert abs(float(validation.meta.stats["action"]["mean"][0]) - 1.01) < 1e-6

    training = load_training_config(SCENARIO / "configs/learning/act_training.yaml", ROOT)
    training = replace(training, data_root=tmp_path / "data", mode="smoke")
    audit = verify_dataset_manifest(training, allow_synthetic=True, require_full=False)
    assert audit.synthetic is True
    assert audit.validation_global_indices == tuple(validation_positions)


def test_named_two_episode_pilot_converts_and_both_trainers_admit_without_training(tmp_path):
    cfg = load_dataset_config(SCENARIO / "configs/learning/act_dataset.yaml", ROOT)
    dataset = tmp_path / "debug/datasets/lerobot/pilot"
    cfg = replace(
        cfg, dataset_name="pilot", output_root=dataset, cache_root=tmp_path / "debug/cache",
        pinned_validation_ids=("synthetic-001",),
    )
    select = make_select(tmp_path / "debug", cfg, first_frames=2, episodes=2)
    manifest = convert(select_path=select, config=cfg, synthetic=True)
    on_disk = json.loads((dataset / "manifest.json").read_text())
    assert manifest == on_disk
    assert manifest["dataset_name"] == "pilot"
    assert manifest["config_sha256"] == canonical_hash(
        cfg.model_copy(update={
            "sources": (cfg.sources[0].model_copy(update={"select": select}),)
        }).model_dump(mode="json")
    )
    assert manifest["sources"][0]["sha256"] == file_sha256(select)
    assert manifest["pinned_validation_ids"] == ["synthetic-001"]
    assert manifest["splits"]["training"]["episodes"][0]["source_facts"]["episode_id"] == "synthetic-000"
    assert manifest["splits"]["validation"]["episodes"][0]["source_facts"]["episode_id"] == "synthetic-001"
    assert verify_source_identity(cfg, dataset, expected_name="pilot") == manifest
    training = replace(
        load_training_config(SCENARIO / "configs/learning/act_training.yaml", ROOT),
        data_root=dataset, selected_dataset_name="pilot", mode="smoke",
    )
    audit = verify_dataset_manifest(training, allow_synthetic=True)
    assert (audit.train_frames, audit.validation_frames) == (2, 2)
