"""Pi05 source probabilities, language diversity, camera augmentation and recipes."""

from __future__ import annotations

import random
from collections import Counter
from pathlib import Path
from typing import Any

import numpy as np
import pytest
import yaml

torch = pytest.importorskip("torch")

from dual_arm_learning.pi05_training import (  # noqa: E402
    Pi05TrainingConfig,
    load_pi05_training_config,
)
from dual_arm_learning.training.pi05_data import (  # noqa: E402
    MixedSources,
    Pi05Augmentation,
    augment_pi05,
    valid_anchors,
)
from dual_arm_learning.training.support import TrainingError  # noqa: E402


@pytest.fixture(autouse=True)
def seeded_random_sources():
    previous = random.getstate()
    with torch.random.fork_rng(devices=[]):
        random.seed(20261205)
        torch.manual_seed(20261205)
        try:
            yield
        finally:
            random.setstate(previous)


class _SourceDataset:
    def __init__(self, frames: int, *, padded: bool = False) -> None:
        self.frames = frames
        state = torch.linspace(-0.7, 0.7, 16)
        state[[7, 15]] = 0.05
        actions = state.repeat(50, 1)
        actions[:, 0] += torch.linspace(0.0, 0.2, 50)
        mask = torch.zeros(50, dtype=torch.bool)
        mask[-1] = padded
        self.sample = {
            "observation.state": state,
            "action": actions,
            "action_is_pad": mask,
            "task": "recorded source task",
        }

    def __len__(self) -> int:
        return self.frames

    def __getitem__(self, _index: int) -> dict[str, Any]:
        return self.sample


def test_valid_anchors_keep_complete_chunks_inside_each_episode():
    episodes = np.asarray([0] * 55 + [1] * 49 + [2] * 60, dtype=np.int64)
    anchors = valid_anchors(episodes, 50)
    np.testing.assert_array_equal(anchors, np.r_[np.arange(6), np.arange(104, 115)])
    for anchor in anchors:
        window = episodes[anchor : anchor + 50]
        assert len(window) == 50
        assert np.all(window == window[0])

    np.testing.assert_array_equal(valid_anchors([3] * 50 + [4] * 50, 50), [0, 50])
    with pytest.raises(TrainingError, match="no complete 50-step chunks"):
        valid_anchors([0] * 49 + [1] * 49, 50)


def test_weighted_sampler_measures_75_25_despite_1000_to_10_source_lengths():
    from torch.utils.data import WeightedRandomSampler

    mixed = MixedSources(
        [
            ("sim", _SourceDataset(1000), np.arange(1000), 0.75, ()),
            ("real", _SourceDataset(10), np.arange(10), 0.25, ()),
        ]
    )
    sampler = WeightedRandomSampler(
        mixed.weights,
        num_samples=10000,
        replacement=True,
        generator=torch.Generator().manual_seed(20261205),
    )
    sampled = list(sampler)
    counts = Counter(mixed[index]["source_name"] for index in sampled)
    assert counts["sim"] + counts["real"] == 10000
    assert counts["real"] / 10000 == pytest.approx(0.25, abs=0.02)
    assert counts["sim"] / 10000 == pytest.approx(0.75, abs=0.02)

    real_repetitions = Counter(index for index in sampled if index >= 1000)
    assert len(real_repetitions) == 10
    assert min(real_repetitions.values()) > 100


def test_mixed_sources_draw_language_pool_without_rewriting_source_labels():
    dataset = _SourceDataset(1)
    instructions = ("Place the cube on the block.", "Stack the cube onto the block.")
    mixed = MixedSources([("sim", dataset, np.asarray([0]), 1.0, instructions)])
    samples = [mixed[0] for _ in range(64)]
    assert {sample["task"] for sample in samples} == set(instructions)
    assert {sample["source_name"] for sample in samples} == {"sim"}
    assert dataset.sample["task"] == "recorded source task"
    for sample in samples:
        assert torch.equal(sample["observation.state"], dataset.sample["observation.state"])
        assert torch.equal(sample["action"], dataset.sample["action"])


def test_mixed_sources_reject_a_padded_chunk_even_if_given_an_invalid_anchor():
    mixed = MixedSources([("sim", _SourceDataset(1, padded=True), np.asarray([0]), 1.0, ())])
    with pytest.raises(TrainingError, match="incomplete action chunk"):
        mixed[0]


def _batch() -> dict[str, Any]:
    state = torch.linspace(-0.7, 0.7, 32).reshape(2, 16)
    state[:, [7, 15]] = 0.05
    actions = state[:, None, :].repeat(1, 50, 1)
    actions[:, :, 1] += torch.linspace(0.0, 0.1, 50)
    batch: dict[str, Any] = {
        "observation.state": state,
        "action": actions,
        "task": ["Place the cube.", "Stack the block."],
    }
    for camera in ("cam_high", "cam_left_wrist", "cam_right_wrist"):
        batch[f"observation.images.{camera}"] = torch.rand((2, 3, 64, 80)) * 0.6 + 0.2
    return batch


def _isolated_augmentation(**enabled: Any) -> Pi05Augmentation:
    return Pi05Augmentation(
        enabled=True,
        brightness=0.0,
        contrast=0.0,
        saturation=0.0,
        hue=0.0,
        noise_std=0.0,
        blur_prob=0.0,
        camera_dropout_prob=0.0,
        white_balance=enabled.get("white_balance", 0.0),
        jpeg_prob=enabled.get("jpeg_prob", 0.0),
        jpeg_quality_min=20,
        jpeg_quality_max=20,
        occlusion_prob=enabled.get("occlusion_prob", 0.0),
        occlusion_fraction=0.08,
    )


@pytest.mark.parametrize("kind", ["white_balance", "jpeg", "occlusion"])
def test_each_pi05_camera_augmentation_changes_images_and_preserves_si_inputs(kind: str):
    batch = _batch()
    originals = {
        key: value.clone() for key, value in batch.items() if isinstance(value, torch.Tensor)
    }
    settings = {
        "white_balance": {"white_balance": 0.25},
        "jpeg": {"jpeg_prob": 1.0},
        "occlusion": {"occlusion_prob": 1.0},
    }
    output = augment_pi05(batch, _isolated_augmentation(**settings[kind]))

    for key in ("observation.state", "action"):
        assert torch.equal(output[key], originals[key])
        assert torch.equal(batch[key], originals[key])
    assert output["task"] == batch["task"]
    for key, original in originals.items():
        if not key.startswith("observation.images."):
            continue
        image = output[key]
        assert image.shape == original.shape == (2, 3, 64, 80)
        assert image.dtype == torch.float32
        assert torch.isfinite(image).all()
        assert float(image.min()) >= 0.0
        assert float(image.max()) <= 1.0
        assert not torch.equal(image, original)
        assert torch.equal(batch[key], original)
        if kind == "white_balance":
            assert torch.equal(image[:, 1], original[:, 1])
        elif kind == "jpeg":
            assert float((image - original).abs().mean()) > 0.01
        else:
            changed_fraction = (image != original).any(dim=1).float().mean()
            assert 0.0 < float(changed_fraction) < 0.25


def _configuration_document() -> dict[str, Any]:
    return {
        "mode": "smoke",
        "device": "cpu",
        "cache_root": "cache/pi05",
        "base_dir": "offline/pi05_base",
        "tokenizer_dir": "offline/tokenizer",
        "sources": {
            "sim": {
                "dataset": "recipes/sim.yaml",
                "root": "datasets/sim",
                "weight": 0.75,
                "domain": "sim",
            },
            "real": {
                "dataset": "recipes/real.yaml",
                "root": "datasets/real",
                "weight": 0.25,
                "domain": "real",
            },
        },
        "steps": {"smoke": 2, "overfit": 5, "full": 10},
        "output_root": "models",
        "logging_root": "logs/training",
    }


def _write_recipe(root: Path, document: dict[str, Any]) -> Path:
    path = root / "recipes/pi05_training.yaml"
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(yaml.safe_dump(document, sort_keys=False), encoding="utf-8")
    return path


def test_pi05_recipe_loads_local_paths_language_pool_and_protected_defaults(tmp_path: Path):
    root = tmp_path / "project"
    document = _configuration_document()
    document["sources"]["sim"]["task_texts"] = ["Place the cube.", "Stack the cube."]
    for relative in ("offline/pi05_base", "offline/tokenizer", "datasets/sim", "datasets/real"):
        (root / relative).mkdir(parents=True)
    path = _write_recipe(root, document)
    for name in ("sim", "real"):
        (root / f"recipes/{name}.yaml").write_text("{}\n", encoding="utf-8")

    config = load_pi05_training_config(path, root)
    assert isinstance(config, Pi05TrainingConfig)
    assert config.source == path
    assert config.project_root == root
    for key in ("cache_root", "base_dir", "tokenizer_dir", "output_root", "logging_root"):
        assert getattr(config, key) == root / document[key]
    for name in ("sim", "real"):
        assert config.sources[name].root == root / f"datasets/{name}"
        assert config.sources[name].dataset == root / f"recipes/{name}.yaml"
    assert config.sources["sim"].task_texts == ("Place the cube.", "Stack the cube.")
    assert config.training.gradient_checkpointing is True
    assert config.training.freeze_vision_encoder is True
    assert config.training.train_expert_only is True


@pytest.mark.parametrize("weight", [-0.25, 0.0])
def test_pi05_recipe_rejects_nonpositive_source_weights(tmp_path: Path, weight: float):
    document = _configuration_document()
    document["sources"]["real"]["weight"] = weight
    path = _write_recipe(tmp_path, document)
    with pytest.raises(ValueError, match="weight"):
        load_pi05_training_config(path, tmp_path)


def test_pi05_recipe_rejects_a_missing_training_budget(tmp_path: Path):
    document = _configuration_document()
    document["steps"].pop("full")
    path = _write_recipe(tmp_path, document)
    with pytest.raises(ValueError, match="budgets"):
        load_pi05_training_config(path, tmp_path)


def test_pi05_recipe_rejects_reversed_jpeg_quality_range(tmp_path: Path):
    document = _configuration_document()
    document["training"] = {"visual_augmentation": {"jpeg_quality_min": 95, "jpeg_quality_max": 30}}
    path = _write_recipe(tmp_path, document)
    with pytest.raises(ValueError, match="JPEG quality range"):
        load_pi05_training_config(path, tmp_path)
