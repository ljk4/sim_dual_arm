"""Exercise optimizer/save/reload control flow with a tiny real Torch policy."""

import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

torch = pytest.importorskip("torch")
from dual_arm_learning import pi05_training as training  # noqa: E402
from dual_arm_learning.training.bundle import read_model_metadata  # noqa: E402
from dual_arm_learning.training.pi05_data import MixedSources  # noqa: E402
from dual_arm_learning.training.support import TrainingError  # noqa: E402
from safetensors.torch import load_file, save_file  # noqa: E402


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
    def __init__(self, action: float = 0.2):
        self.action = action

    def __getitem__(self, index):
        return {
            "observation.state": torch.full((16,), 0.1),
            "action": torch.full((50, 16), self.action),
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


@pytest.mark.parametrize("multi_export", [False, True])
def test_tiny_training_updates_trainable_weights_and_reloads_saved_models(
    tmp_path, monkeypatch, multi_export,
):
    config = _config(tmp_path)
    if multi_export:
        config = config.model_copy(update={
            "tag": "pi05-m4",
            "checkpoint": training.CheckpointExports(export=["best", "last"], save_every_steps=2),
        })
    mixed = MixedSources([("sim", Rows(), np.arange(4), 1.0, ())])
    # A genuinely different held-out target makes step 2 outperform the final step.
    validation = MixedSources([("sim", Rows(0.0), np.arange(4), 1.0, ())])
    metadata = {"policy": "pi05", "synthetic": "true", "pi05_config_json": "{}",
                "observation_schema_json": json.dumps({"cameras": ["cam"]}),
                "action_schema_json": json.dumps({"fps": 30})}
    sources = [{"dataset_name": "base", "dataset_manifest_sha256": "f" * 64}]
    if multi_export:
        sources.append({"dataset_name": "second", "dataset_manifest_sha256": "a" * 64})
    monkeypatch.setattr(training, "_prepare_sources", lambda *a, **k: (mixed, validation, metadata, sources))
    monkeypatch.delenv("TRAINING_GIT_COMMIT", raising=False)
    config.base_dir.mkdir()
    base_weights = config.base_dir / "model.safetensors"
    save_file(TinyPolicy().state_dict(), base_weights)
    monkeypatch.setattr(training, "load_pi05_weights", lambda *a: TinyPolicy())
    monkeypatch.setattr(
        training,
        "pi05_config",
        lambda *a, **k: SimpleNamespace(
            chunk_size=50,
            output_features={"action": SimpleNamespace(shape=(16,))},
            dtype=k.get("dtype", "bfloat16"),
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
    assert reload_calls == [Path(snapshot["model_dir"]) for snapshot in report["checkpoints"]]
    if multi_export:
        assert report["model_name"].endswith("_pi05-m4")
        assert {snapshot["kind"]: snapshot["step"] for snapshot in report["checkpoints"]} == {
            "s2": 2, "best": 2, "last": 3,
        }
        assert {path.name for path in reload_calls} == {
            f"{report['model_name']}_{suffix}" for suffix in ("s2", "best", "last")
        }
        assert report["best_validation_loss"] < report["final_validation_loss"]
        best = load_file(config.output_root / f"{report['model_name']}_best/model.safetensors")
        last = load_file(model_dir / "model.safetensors")
        assert not torch.equal(best["offset"], last["offset"])
    else:
        assert reload_calls == [model_dir]
        assert model_dir.name == report["model_name"]
    for path in reload_calls:
        assert sorted(child.name for child in path.iterdir()) == [
            "model.safetensors", "training_args.yaml",
        ]
        _, mirrored = read_model_metadata(path)
        args = yaml.safe_load((path / "training_args.yaml").read_text())
        expected = {
            "tag": "pi05-m4" if multi_export else None,
            "dataset_name": ["base", "second"] if multi_export else "base",
            "dataset_manifest_sha256": ["f" * 64, "a" * 64] if multi_export else "f" * 64,
            "fps": 30,
            "cameras": ["cam"],
            "chunk_size": 50,
            "sample_filter": "disabled",
            "git_commit": "unknown",
            "parent_model_digest": training.file_sha256(base_weights),
        }
        for key, value in expected.items():
            assert args[key] == value
            assert mirrored[key] == (value if isinstance(value, str) else json.dumps(value, sort_keys=True))
        assert args["trained_on"].endswith("+00:00") and mirrored["trained_on"] == args["trained_on"]
        assert mirrored["checkpoint_kind"] == args["checkpoint_kind"]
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


@pytest.mark.parametrize("mode", ["smoke", "overfit"])
def test_pi05_best_requires_validation_even_after_cli_mode_override(tmp_path, mode):
    config = _config(tmp_path).model_copy(update={
        "mode": mode,
        "checkpoint": training.CheckpointExports(export=["best"]),
    })
    with pytest.raises(ValueError, match="best requires validation"):
        training.train_pi05(config)
    assert not config.logging_root.exists()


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

    def manifest(_recipe, root, **_):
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


def test_pi05_checkpoint_write_failure_preserves_existing_weights(tmp_path, monkeypatch):
    from safetensors import torch as safetensors_torch

    root = tmp_path / "pending_best"
    root.mkdir()
    target = root / "model.safetensors"
    target.write_bytes(b"existing complete checkpoint")
    memo = root / "training_args.yaml"
    memo.write_text("saved_step: 2\n", encoding="utf-8")

    def interrupted_save(tensors, destination, *, metadata):
        assert destination == root / "model.safetensors.tmp"
        destination.write_bytes(b"partial")
        assert target.read_bytes() == b"existing complete checkpoint"
        raise OSError("interrupted write")

    monkeypatch.setattr(safetensors_torch, "save_file", interrupted_save)
    with pytest.raises(OSError, match="interrupted write"):
        training._save_trained_policy(
            torch.nn.Linear(1, 1), {}, {"saved_step": 3}, root, 3, pending_best=True
        )
    assert target.read_bytes() == b"existing complete checkpoint"
    assert memo.read_text(encoding="utf-8") == "saved_step: 2\n"
    assert not (root / "model.safetensors.tmp").exists()


def test_pi05_gradient_accumulation_matches_effective_batch_and_records_hardware(
    tmp_path, monkeypatch
):
    class IndexedRows:
        def __getitem__(self, index):
            return {
                "observation.state": torch.full((16,), 0.1),
                "action": torch.full((50, 16), 0.1 * (index + 1)),
                "action_is_pad": torch.zeros(50, dtype=torch.bool),
                "task": "Stack the cube.",
            }

    def run_once(subdir: str, *, batch_size: int, accum: int, amp_dtype: str = "bfloat16"):
        root = tmp_path / subdir
        cfg = _config(root)
        cfg = cfg.model_copy(
            update={
                "mode": "smoke",
                "training": cfg.training.model_copy(
                    update={
                        "batch_size": batch_size,
                        "gradient_accumulation_steps": accum,
                        "amp_dtype": amp_dtype,
                    }
                ),
            }
        )
        mixed = MixedSources([("sim", IndexedRows(), np.arange(4), 1.0, ())])
        validation = MixedSources([("sim", IndexedRows(), np.arange(4), 1.0, ())])
        metadata = {
            "policy": "pi05",
            "synthetic": "true",
            "pi05_config_json": "{}",
            "observation_schema_json": json.dumps({"cameras": ["cam"]}),
            "action_schema_json": json.dumps({"fps": 30}),
        }
        sources = [{"dataset_name": "base", "dataset_manifest_sha256": "f" * 64}]
        monkeypatch.setattr(
            training, "_prepare_sources", lambda *a, **k: (mixed, validation, metadata, sources)
        )
        cfg.base_dir.mkdir(parents=True)
        save_file(TinyPolicy().state_dict(), cfg.base_dir / "model.safetensors")
        monkeypatch.setattr(training, "load_pi05_weights", lambda *a: TinyPolicy())
        monkeypatch.setattr(
            training,
            "pi05_config",
            lambda *a, **k: SimpleNamespace(
                chunk_size=50,
                output_features={"action": SimpleNamespace(shape=(16,))},
                dtype=k.get("dtype", "bfloat16"),
                gradient_checkpointing=True,
                freeze_vision_encoder=True,
                train_expert_only=True,
            ),
        )
        monkeypatch.setattr(training, "pi05_processors", lambda *a: (lambda x: x, lambda x: x))

        def reload_model(path, _model_config):
            policy = TinyPolicy()
            policy.load_state_dict(load_file(path / "model.safetensors"), strict=True)
            return policy

        monkeypatch.setattr(training, "load_pi05_policy", reload_model)
        hw_record = {"requested": "gpu_32g", "profile": "gpu_32g", "effective_batch_size": 4}
        report = training.train_pi05(
            cfg, allow_synthetic=True, hardware=hw_record if accum > 1 else None
        )
        weights = load_file(Path(report["model_dir"]) / "model.safetensors")
        return report, weights

    ref_report, ref_weights = run_once("ref", batch_size=4, accum=1, amp_dtype="float16")
    acc_report, acc_weights = run_once("acc", batch_size=1, accum=4, amp_dtype="float16")

    assert ref_report["source_samples"] == {"sim": 8}
    assert acc_report["source_samples"] == {"sim": 8}
    assert acc_report["batch_size"] == 1
    assert acc_report["gradient_accumulation_steps"] == 4
    assert acc_report["effective_batch_size"] == 4
    assert acc_report["hardware_profile"]["profile"] == "gpu_32g"
    torch.testing.assert_close(acc_weights["offset"], ref_weights["offset"], rtol=1e-5, atol=1e-6)
    _, saved_meta = read_model_metadata(Path(acc_report["model_dir"]))
    assert json.loads(saved_meta["pi05_config_json"])["dtype"] == "float32"
