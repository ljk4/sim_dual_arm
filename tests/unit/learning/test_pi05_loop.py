"""Exercise optimizer/save/reload control flow with a tiny real Torch policy."""

import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

torch = pytest.importorskip("torch")
from dual_arm_learning import pi05_training as training  # noqa: E402
from dual_arm_learning.training.bundle import read_model_metadata  # noqa: E402
from dual_arm_learning.training.pi05_data import MixedSources  # noqa: E402
from dual_arm_learning.training.support import TrainingError  # noqa: E402
from safetensors.torch import load_file  # noqa: E402


class TinyPolicy(torch.nn.Module):
    def __init__(self):
        super().__init__()
        self.offset = torch.nn.Parameter(torch.zeros(16))
        self.frozen = torch.nn.Parameter(torch.ones(16), requires_grad=False)

    def forward(self, batch):
        return (self.offset - batch["action"]).square().mean(), {}

    def predict_action_chunk(self, batch):
        state = batch["observation.state"].reshape(-1, 1, 16)
        return state.expand(-1, 50, -1) + self.offset


class Rows:
    def __getitem__(self, index):
        return {
            "observation.state": torch.full((16,), 0.1),
            "action": torch.full((50, 16), 0.2),
            "action_is_pad": torch.zeros(50, dtype=torch.bool),
            "task": "Stack the cube.",
        }


def _config(tmp_path):
    return training.Pi05TrainingConfig.model_validate(
        {
            "source": tmp_path / "training.yaml",
            "project_root": tmp_path,
            "mode": "full",
            "device": "cpu",
            "cache_root": tmp_path / "cache",
            "base_dir": tmp_path / "base",
            "tokenizer_dir": tmp_path / "tokenizer",
            "output_root": tmp_path / "models",
            "logging_root": tmp_path / "logs",
            "steps": {"smoke": 2, "overfit": 2, "full": 3},
            "sources": {
                "sim": {
                    "root": tmp_path / "data",
                    "dataset": tmp_path / "dataset.yaml",
                    "domain": "sim",
                    "weight": 1.0,
                }
            },
            "training": {
                "batch_size": 2,
                "val_every_steps": 2,
                "val_batches": 1,
                "visual_augmentation": {"enabled": False},
            },
        }
    )


def test_tiny_training_updates_trainable_weights_and_reloads_saved_final_model(
    tmp_path, monkeypatch
):
    config = _config(tmp_path)
    mixed = MixedSources([("sim", Rows(), np.arange(4), 1.0, ())])
    metadata = {"policy": "pi05", "synthetic": "true", "pi05_config_json": "{}"}
    monkeypatch.setattr(training, "_prepare_sources", lambda *a, **k: (mixed, mixed, metadata, []))
    monkeypatch.setattr(training, "load_pi05_weights", lambda *a: TinyPolicy())
    monkeypatch.setattr(
        training,
        "pi05_config",
        lambda *a, **k: SimpleNamespace(
            chunk_size=50,
            output_features={"action": SimpleNamespace(shape=(16,))},
            gradient_checkpointing=True,
            freeze_vision_encoder=True,
            train_expert_only=True,
        ),
    )
    monkeypatch.setattr(training, "pi05_processors", lambda *a: (lambda x: x, lambda x: x))
    reload_calls = []

    def reload_model(path, model_config):
        policy = TinyPolicy()
        policy.load_state_dict(load_file(path / "model.safetensors"), strict=True)
        reload_calls.append(path)
        return policy

    monkeypatch.setattr(training, "load_pi05_policy", reload_model)
    report = training.train_pi05(config, allow_synthetic=True)
    model_dir = Path(report["model_dir"])
    assert reload_calls == [model_dir]
    assert sorted(path.name for path in model_dir.iterdir()) == [
        "model.safetensors",
        "training_args.yaml",
    ]
    weights = load_file(model_dir / "model.safetensors")
    assert (weights["offset"] > 0).all()
    assert torch.equal(weights["frozen"], torch.ones(16))
    _, saved = read_model_metadata(model_dir)
    assert saved["step"] == "3" and saved["training_kind"] == "fine_tuned"
    assert report["source_samples"] == {"sim": 6}
    assert report["saved_step"] == 3
    assert np.isfinite(report["final_validation_loss"])
    assert report["offline_reload_shape"] == [1, 50, 16]
    metrics = [
        json.loads(line)
        for line in (config.logging_root / report["model_name"] / "metrics.jsonl")
        .read_text()
        .splitlines()
    ]
    assert any(row.get("step") == 3 and "validation_loss" in row for row in metrics)


def test_mixed_sources_reject_cross_source_train_validation_episode_leak(tmp_path, monkeypatch):
    config = _config(tmp_path)
    first = config.sources["sim"]
    config = config.model_copy(
        update={
            "sources": {
                "sim_a": first,
                "sim_b": first.model_copy(update={"root": tmp_path / "second"}),
            }
        }
    )
    from robot_contracts.profiles import load_profile

    project = Path(__file__).resolve().parents[3]
    profile_path = project / "shared/scenarios/marvin/mujoco/stack/profiles/robot/profile.json"
    profile = load_profile(profile_path, project / "shared/common/interfaces/schemas")
    recipe = SimpleNamespace(
        profile_path=profile_path,
        fps=30,
        action_lead_ns=33333333,
        camera_names=profile.camera_names,
        camera_width=640,
        camera_height=480,
        state_dim=16,
    )
    monkeypatch.setattr(training, "load_dataset_config", lambda *a: recipe)

    def manifest(_recipe, root):
        def episode(attempt, origin=None):
            return {"attempt_id": attempt, "source_facts": {"episode_id": origin or attempt}}

        return {
            "profile": {
                "semantic_sha256": profile.digest,
                "profile_id": profile.profile_id,
                "joint_names": profile.joint_names,
                "camera_names": profile.camera_names,
            },
            "synthetic": False,
            "splits": {
                "training": {
                    "episodes": [episode("train-a", "shared") if root == first.root else episode("new")]
                },
                "validation": {
                    "episodes": [episode("other") if root == first.root else episode("renamed", "shared")]
                },
            },
        }

    monkeypatch.setattr(training, "verify_source_identity", manifest)
    with pytest.raises(TrainingError, match="overlap across mixed"):
        training._prepare_sources(config, allow_synthetic=False)
