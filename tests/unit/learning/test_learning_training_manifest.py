import copy
import hashlib
import json
from pathlib import Path

import pytest
import yaml
from dual_arm_learning.config import TrainingConfig, load_training_config
from dual_arm_learning.dataset.split import recording_split
from dual_arm_learning.training.manifest import verify_dataset_manifest
from dual_arm_learning.training.support import TrainingError, masked_l1
from model_helpers import replace

ROOT = Path(__file__).resolve().parents[3]
SCENARIO = ROOT / "shared/scenarios/marvin/mujoco/stack"


def _write(path: Path, value: object) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, indent=2) + "\n", encoding="utf-8")


def _manifest(config: TrainingConfig, root: Path, *, episodes: int = 50) -> dict:
    profile = json.loads(config.dataset.profile_path.read_text())
    semantic = hashlib.sha256(
        json.dumps(profile, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()
    ).hexdigest()
    features = {
        "action": {"dtype": "float32", "shape": [16]},
        "observation.state": {"dtype": "float32", "shape": [16]},
    }
    for camera in config.dataset.camera_names:
        features[f"observation.images.{camera}"] = {
            "dtype": "image",
            "shape": [config.dataset.camera_height, config.dataset.camera_width, 3],
        }

    def episode(index: int) -> dict:
        facts = {
            "episode_id": f"ep-{index}",
            "task": {"outcome": "succeeded", "reason": "TASK_SUCCEEDED"},
            "runtime": {"outcome": "stopped", "reason": "TASK_SUCCEEDED"},
            "recording": {"complete": True, "failure_reason": ""},
            "quality_qualified": True,
        }
        return {
            "global_success_index": index,
            "attempt_id": f"attempt-{index}",
            "seed": 10000 + index,
            "frame_count": 60,
            "source_facts": facts,
        }

    pins = ["ep-0"] if episodes == 2 else []
    held = recording_split(
        [f"ep-{i}" for i in range(episodes)], split_seed=0,
        validation_percent=config.dataset.validation_percent, pinned_validation_ids=pins,
    )
    validation_positions = [i for i in range(episodes) if f"ep-{i}" in held]
    training_episodes = [
        episode(index) for index in range(episodes) if index not in validation_positions
    ]
    validation_episodes = [episode(index) for index in validation_positions]
    for split, split_episodes in (
        ("train", training_episodes),
        ("validation", validation_episodes),
    ):
        split_root = root / split
        _write(
            split_root / "meta/info.json",
            {
                "total_episodes": len(split_episodes),
                "total_frames": len(split_episodes) * 60,
                "features": features,
            },
        )
        _write(split_root / "meta/stats.json", {"action": {"mean": [0.0] * 16, "count": [1]}})
    return {
        "status": "complete",
        "synthetic": False,
        "dataset_name": "base",
        "sources": [{"select": "fixture.json", "sha256": "0" * 64}],
        "transforms": [],
        "apply_transforms_to_validation": False,
        "cameras": list(config.dataset.camera_names),
        "fps": config.dataset.fps,
        "action_lead_ns": config.dataset.action_lead_ns,
        "split_seed": 0,
        "config_sha256": "1" * 64,
        "pinned_validation_ids": pins,
        "expected": {
            "formal_episodes": episodes,
            "training_episodes": len(training_episodes),
            "validation_episodes": len(validation_episodes),
            "validation_percent": config.dataset.validation_percent,
        },
        "profile": {"semantic_sha256": semantic, "profile_id": profile.get("profile_id")},
        "lerobot": {
            "source_revision": config.dataset.lerobot_source_revision,
            "source_archive_sha256": config.dataset.lerobot_source_archive_sha256,
        },
        "processors": {"training_stats_only": True},
        "splits": {
            "training": {
                "root": "train",
                "episode_count": len(training_episodes),
                "frame_count": len(training_episodes) * 60,
                "episodes": training_episodes,
            },
            "validation": {
                "root": "validation",
                "episode_count": len(validation_episodes),
                "frame_count": len(validation_episodes) * 60,
                "episodes": validation_episodes,
            },
        },
    }


def test_manifest_validates_actual_episode_partitions(tmp_path):
    config = load_training_config(SCENARIO / "configs/learning/act_training.yaml", ROOT)
    config = replace(config, data_root=tmp_path, mode="full")
    manifest = _manifest(config, tmp_path)
    _write(tmp_path / "manifest.json", manifest)
    audit = verify_dataset_manifest(config, allow_synthetic=False, require_full=True)
    assert len(audit.train_episodes) == 46
    assert audit.validation_global_indices == (0, 8, 28, 49)

    bad = copy.deepcopy(manifest)
    train = bad["splits"]["training"]["episodes"]
    validation = bad["splits"]["validation"]["episodes"]
    train[0], validation[0] = validation[0], train[0]
    _write(tmp_path / "manifest.json", bad)
    with pytest.raises(TrainingError, match="assignments conflict"):
        verify_dataset_manifest(config)

    bad = copy.deepcopy(manifest)
    bad["splits"]["validation"]["episodes"][0]["source_facts"]["episode_id"] = "ep-1"
    _write(tmp_path / "manifest.json", bad)
    with pytest.raises(TrainingError, match="overlap"):
        verify_dataset_manifest(config)

    bad = copy.deepcopy(manifest)
    bad["expected"]["training_episodes"] -= 1
    _write(tmp_path / "manifest.json", bad)
    with pytest.raises(TrainingError, match="episode count disagrees"):
        verify_dataset_manifest(config)

    bad = copy.deepcopy(manifest)
    bad["pinned_validation_ids"] = ["ep-1"]
    _write(tmp_path / "manifest.json", bad)
    with pytest.raises(TrainingError, match="assignments conflict"):
        verify_dataset_manifest(config)


def test_full_refuses_short_episode_and_synthetic_data(tmp_path):
    config = load_training_config(SCENARIO / "configs/learning/act_training.yaml", ROOT)
    config = replace(config, data_root=tmp_path, mode="full")
    manifest = _manifest(config, tmp_path)
    manifest["splits"]["training"]["episodes"][0]["frame_count"] = 1
    _write(tmp_path / "manifest.json", manifest)
    with pytest.raises(TrainingError, match="shorter than one action chunk"):
        verify_dataset_manifest(config, allow_synthetic=False, require_full=True)

    manifest = _manifest(config, tmp_path)
    manifest["synthetic"] = True
    _write(tmp_path / "manifest.json", manifest)
    with pytest.raises(TrainingError, match="synthetic"):
        verify_dataset_manifest(config, allow_synthetic=True, require_full=True)


def test_manifest_admits_variant_threshold_and_pinned_two_episode_split(tmp_path):
    dataset_document = yaml.safe_load((SCENARIO / "configs/learning/act_dataset.yaml").read_text())
    dataset_document["validation_percent"] = 20
    dataset_path = tmp_path / "variant_split_dataset.yaml"
    dataset_path.write_text(yaml.safe_dump(dataset_document))

    training_document = yaml.safe_load(
        (SCENARIO / "configs/learning/act_training.yaml").read_text()
    )
    training_document["data"]["config"] = str(dataset_path)
    training_document["mode"] = "smoke"
    training_path = tmp_path / "variant_split_training.yaml"
    training_path.write_text(yaml.safe_dump(training_document))

    config = load_training_config(training_path, ROOT)
    config = replace(config, data_root=tmp_path)
    _write(tmp_path / "manifest.json", _manifest(config, tmp_path, episodes=2))
    audit = verify_dataset_manifest(config, allow_synthetic=False, require_full=False)
    assert audit.training_global_indices == (1,)
    assert audit.validation_global_indices == (0,)
    assert audit.train_frames == 60
    assert audit.validation_frames == 60

    standard = load_training_config(SCENARIO / "configs/learning/act_training.yaml", ROOT)
    standard = replace(standard, data_root=tmp_path, mode="smoke")
    # A bound baseline is still a valid consumer of a variant's recorded assignment.
    assert verify_dataset_manifest(standard).validation_global_indices == (0,)

    manifest = _manifest(config, tmp_path, episodes=2)
    manifest["splits"]["validation"]["episodes"] = []
    manifest["splits"]["validation"]["episode_count"] = 0
    _write(tmp_path / "manifest.json", manifest)
    with pytest.raises(TrainingError, match="split is empty"):
        verify_dataset_manifest(config, allow_synthetic=False, require_full=False)


def test_masked_l1_ignores_padded_future_actions():
    torch = pytest.importorskip("torch")
    prediction = torch.zeros((2, 3, 2), dtype=torch.float32)
    target = torch.tensor(
        [
            [[1.0, 2.0], [3.0, 4.0], [100.0, 100.0]],
            [[2.0, 2.0], [100.0, 100.0], [100.0, 100.0]],
        ]
    )
    mask = torch.tensor([[False, False, True], [False, True, True]])
    loss, count = masked_l1(prediction, target, mask)
    assert count == 6
    assert torch.isclose(loss, torch.tensor(14.0 / 6.0))
