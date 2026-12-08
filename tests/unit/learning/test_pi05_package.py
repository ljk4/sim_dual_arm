"""Small offline Pi05 package and processor checks without allocating a VLM."""

import json
from functools import partial
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

torch = pytest.importorskip("torch")
safetensors = pytest.importorskip("safetensors.torch")
pytest.importorskip("lerobot")

import dual_arm_learning.training.local_dataset as local_dataset_module  # noqa: E402
import dual_arm_learning.training.manifest as manifest_module  # noqa: E402
from dual_arm_learning.config import load_dataset_config  # noqa: E402
from dual_arm_learning.pi05_package import (  # noqa: E402
    load_pi05_policy,
    pi05_config,
    pi05_processors,
    prepare_pi05_package,
)
from dual_arm_learning.training.bundle import read_model_metadata  # noqa: E402
from dual_arm_learning.training.support import TrainingError  # noqa: E402
from learning_fixtures import profile_hash  # noqa: E402

ROOT = Path(__file__).resolve().parents[3]
DATASET_CONFIG = ROOT / "shared/scenarios/marvin/mujoco/stack/configs/learning/act_dataset.yaml"
GRIPPERS = ["left_gripper_width", "right_gripper_width"]


def _stats(*, bound=1.0, mean=0.0):
    return {
        "mean": np.full(16, mean, dtype=np.float32),
        "std": np.ones(16, dtype=np.float32),
        "min": np.full(16, -bound, dtype=np.float32),
        "max": np.full(16, bound, dtype=np.float32),
        "q01": np.full(16, -bound, dtype=np.float32),
        "q99": np.full(16, bound, dtype=np.float32),
        "count": np.asarray([100], dtype=np.int64),
    }


@pytest.fixture
def prepared(tmp_path, monkeypatch):
    stats_module = pytest.importorskip("lerobot.datasets.compute_stats")
    config = load_dataset_config(DATASET_CONFIG, ROOT)
    cache = tmp_path / "cache"
    for key, value in {
        "LEARNING_CACHE_ROOT": str(cache),
        "HF_HOME": str(cache),
        "HF_DATASETS_CACHE": str(cache / "datasets"),
        "HF_HUB_OFFLINE": "1",
        "HF_DATASETS_OFFLINE": "1",
        "TRANSFORMERS_OFFLINE": "1",
    }.items():
        monkeypatch.setenv(key, value)
    dataset_root = tmp_path / "dataset"
    dataset_root.mkdir()
    (dataset_root / "manifest.json").write_text(json.dumps({"synthetic": True}))
    training_rows = object()
    state_stats, relative_stats = _stats(), _stats(mean=0.25)
    train = SimpleNamespace(
        hf_dataset=training_rows,
        meta=SimpleNamespace(
            features={"action": {"shape": [16]}},
            stats={"observation.state": state_stats, "action": _stats(bound=9.0)},
        ),
    )
    observed = {}

    def local_dataset(root, *, fps, chunk_size):
        observed["dataset_root"] = root
        assert root == dataset_root / "train"
        assert fps == config.fps
        assert chunk_size == 50
        return train

    def verified_identity(dataset, root):
        assert dataset is config
        assert root == dataset_root
        return {"synthetic": True}

    def relative_calibration(rows, features, *, chunk_size, exclude_joints):
        assert rows is training_rows
        assert features is train.meta.features
        observed["chunk_size"] = chunk_size
        observed["exclude_joints"] = exclude_joints
        return relative_stats

    monkeypatch.setattr(local_dataset_module, "load_local_dataset", local_dataset)
    monkeypatch.setattr(manifest_module, "verify_source_identity", verified_identity)
    monkeypatch.setattr(stats_module, "compute_relative_action_stats", relative_calibration)
    base = tmp_path / "offline-base"
    base.mkdir()
    tensors = {
        "model.projection.weight": torch.arange(12, dtype=torch.float32).reshape(3, 4),
        "model.projection.bias": torch.tensor([0.125, -0.5, 2.0], dtype=torch.bfloat16),
    }
    safetensors.save_file(tensors, base / "model.safetensors", metadata={"asset": "synthetic"})
    (base / "config.json").write_text(json.dumps({"type": "pi05"}))
    for filename in ("policy_preprocessor.json", "policy_postprocessor.json"):
        (base / filename).write_text(json.dumps({"name": filename, "steps": []}))
    original = {path.name: path.read_bytes() for path in base.iterdir()}
    model_dir = prepare_pi05_package(
        base_dir=base,
        dataset_root=dataset_root,
        dataset_config=config,
        model_dir=tmp_path / "pi05_20261204_000000",
    )
    return SimpleNamespace(
        model_dir=model_dir,
        base=base,
        original=original,
        tensors=tensors,
        state_stats=state_stats,
        relative_stats=relative_stats,
        observed=observed,
    )


@pytest.fixture
def source_identity(tmp_path):
    config = load_dataset_config(DATASET_CONFIG, ROOT)
    root = tmp_path / "identity-source"
    profile = json.loads(config.profile_path.read_text())
    names = [joint["name"] for joint in profile["joints"]]
    features = {
        key: {"dtype": "float32", "shape": [len(names)], "names": names}
        for key in ("observation.state", "action")
    }
    features.update(
        {
            f"observation.images.{camera}": {
                "dtype": "image",
                "shape": [config.camera_height, config.camera_width, 3],
            }
            for camera in config.camera_names
        }
    )
    facts = {
        "task": {"outcome": "succeeded", "reason": "TASK_SUCCEEDED"},
        "runtime": {"outcome": "stopped", "reason": "TASK_SUCCEEDED"},
        "recording": {"complete": True},
        "quality_qualified": True,
    }
    splits = {}
    for index, (label, directory) in enumerate(
        (("training", "train"), ("validation", "validation"))
    ):
        info = root / directory / "meta/info.json"
        info.parent.mkdir(parents=True)
        info.write_text(
            json.dumps(
                {
                    "fps": config.fps,
                    "total_episodes": 1,
                    "features": features,
                }
            )
        )
        splits[label] = {
            "root": directory,
            "episode_count": 1,
            "episodes": [{
                "global_success_index": index,
                "source_facts": {**facts, "episode_id": ("a", "b")[index]},
            }],
        }
    manifest = {
        "status": "complete",
        "synthetic": True,
        "dataset_name": "base",
        "sources": [{"select": "fixture.json", "sha256": "0" * 64}],
        "transforms": [],
        "apply_transforms_to_validation": False,
        "cameras": list(config.camera_names),
        "fps": config.fps,
        "action_lead_ns": config.action_lead_ns,
        "split_seed": 0,
        "config_sha256": "1" * 64,
        "pinned_validation_ids": ["b"],
        "expected": {
            "formal_episodes": 2, "training_episodes": 1, "validation_episodes": 1,
            "validation_percent": 10,
        },
        "profile": {"semantic_sha256": profile_hash(config), "profile_id": profile["profile_id"]},
        "lerobot": {
            "source_revision": config.lerobot_source_revision,
            "source_archive_sha256": config.lerobot_source_archive_sha256,
            "fps": config.fps,
            "action_lead_ns": config.action_lead_ns,
            "image_encoding": "PNG_RGB8",
        },
        "processors": {"training_stats_only": True},
        "splits": splits,
    }
    (root / "manifest.json").write_text(json.dumps(manifest))
    return SimpleNamespace(config=config, root=root, manifest=manifest)


def test_source_identity_accepts_matching_profile_axes_fps_and_lossless_cameras(source_identity):
    verified = manifest_module.verify_source_identity(source_identity.config, source_identity.root)
    assert verified == source_identity.manifest


@pytest.mark.parametrize(
    ("fault", "message"),
    [
        ("profile_hash", "profile hash"),
        ("action_order", "action axes"),
        ("manifest_fps", "source frequency"),
        ("split_fps", "split frequency"),
        ("camera_shape", "lossless RGB shape"),
        ("overlap", "splits overlap"),
    ],
)
def test_source_identity_rejects_incompatible_data(source_identity, fault, message):
    root = source_identity.root
    manifest_path = root / "manifest.json"
    manifest = json.loads(manifest_path.read_text())
    info_path = root / "train/meta/info.json"
    info = json.loads(info_path.read_text())
    if fault == "profile_hash":
        manifest["profile"]["semantic_sha256"] = "0" * 64
    elif fault == "action_order":
        info["features"]["action"]["names"].reverse()
    elif fault == "manifest_fps":
        manifest["lerobot"]["fps"] = 20
    elif fault == "split_fps":
        info["fps"] = 20
    elif fault == "camera_shape":
        camera = source_identity.config.camera_names[0]
        info["features"][f"observation.images.{camera}"]["shape"] = [240, 320, 3]
    else:
        manifest["splits"]["validation"]["episodes"][0]["source_facts"]["episode_id"] = "a"
    manifest_path.write_text(json.dumps(manifest))
    info_path.write_text(json.dumps(info))
    with pytest.raises(TrainingError, match=message):
        manifest_module.verify_source_identity(source_identity.config, root)


@pytest.mark.parametrize(
    "missing", ["meta/info.json", "meta/stats.json", "meta/tasks.parquet", "meta/episodes", "data"]
)
def test_incomplete_local_sources_fail_without_calling_upstream_downloads(
    tmp_path, monkeypatch, missing
):
    datasets = pytest.importorskip("lerobot.datasets.lerobot_dataset")
    metadata = pytest.importorskip("lerobot.datasets.dataset_metadata")
    root = tmp_path / "incomplete-source"
    for name in (
        "meta/info.json",
        "meta/stats.json",
        "meta/tasks.parquet",
        "meta/episodes/chunk-000/file-000.parquet",
        "data/chunk-000/file-000.parquet",
    ):
        path = root / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(b"synthetic guard fixture")
    missing_path = root / missing
    if missing_path.is_file():
        missing_path.unlink()
    else:
        next(missing_path.rglob("*.parquet")).unlink()
    calls = []

    def forbid_download(*args, **kwargs):
        calls.append((args, kwargs))
        raise AssertionError("a local source must not fall back to a Hub download")

    monkeypatch.setattr(datasets.LeRobotDataset, "_download", forbid_download)
    monkeypatch.setattr(metadata.LeRobotDatasetMetadata, "_pull_from_repo", forbid_download)
    with pytest.raises(TrainingError) as caught:
        local_dataset_module.load_local_dataset(root, fps=30, chunk_size=50)
    assert str(missing_path) in str(caught.value)
    assert calls == []


def test_offline_package_preserves_tensors_and_uses_train_only_chunk50_calibration(prepared):
    assert sorted(path.name for path in prepared.model_dir.iterdir()) == [
        "model.safetensors",
        "training_args.yaml",
    ]
    loaded = safetensors.load_file(prepared.model_dir / "model.safetensors")
    assert set(loaded) == set(prepared.tensors)
    for name, tensor in prepared.tensors.items():
        assert loaded[name].dtype == tensor.dtype
        assert torch.equal(loaded[name], tensor)
    assert {path.name: path.read_bytes() for path in prepared.base.iterdir()} == prepared.original
    _, metadata = read_model_metadata(prepared.model_dir)
    assert metadata["policy"] == "pi05"
    assert metadata["synthetic"] == "true"
    options = json.loads(metadata["pi05_config_json"])
    assert options["dtype"] == "bfloat16"
    assert options["chunk_size"] == options["n_action_steps"] == 50
    assert options["use_relative_actions"] is True
    assert options["relative_exclude_joints"] == GRIPPERS
    assert options["image_resolution"] == [224, 224]
    assert prepared.observed["chunk_size"] == 50
    assert prepared.observed["exclude_joints"] == GRIPPERS
    stats = json.loads(metadata["stats_json"])
    for key, value in prepared.relative_stats.items():
        np.testing.assert_array_equal(stats["action"][key], value)
    for key, value in prepared.state_stats.items():
        np.testing.assert_array_equal(stats["observation.state"][key], value)


@pytest.mark.parametrize(
    ("corruption", "message"),
    [("missing", "Missing key"), ("shape", "size mismatch")],
)
def test_strict_pi05_loader_rejects_incomplete_or_mismatched_weights(
    tmp_path, monkeypatch, corruption, message
):
    modeling = pytest.importorskip("lerobot.policies.pi05.modeling_pi05")

    class TinyPolicy(torch.nn.Module):
        def __init__(self, config):
            super().__init__()
            self.model = torch.nn.Linear(2, 3)

        @staticmethod
        def _fix_pytorch_state_dict_keys(tensors, config):
            return tensors

    monkeypatch.setattr(modeling, "PI05Policy", TinyPolicy)
    model_file = tmp_path / "model.safetensors"
    expected = {
        "model.weight": torch.arange(6, dtype=torch.float32).reshape(3, 2),
        "model.bias": torch.tensor([0.25, -0.5, 0.75]),
    }
    safetensors.save_file(expected, model_file, metadata={"policy": "pi05"})
    loaded = load_pi05_policy(model_file, SimpleNamespace())
    assert loaded.training is False
    for name, value in expected.items():
        assert torch.equal(loaded.state_dict()[name], value)
    corrupted = dict(expected)
    if corruption == "missing":
        del corrupted["model.bias"]
    else:
        corrupted["model.weight"] = torch.zeros(2, 2)
    safetensors.save_file(corrupted, model_file, metadata={"policy": "pi05"})
    with pytest.raises(RuntimeError, match=message):
        load_pi05_policy(model_file, SimpleNamespace())


def test_official_processors_round_trip_relative_arms_absolute_grippers_and_state_prompt(
    prepared, tmp_path, monkeypatch
):
    transformers = pytest.importorskip("transformers")
    processors = pytest.importorskip("lerobot.policies.pi05.processor_pi05")
    from lerobot.processor import TokenizerProcessorStep
    from lerobot.utils.constants import OBS_LANGUAGE_ATTENTION_MASK, OBS_LANGUAGE_TOKENS

    class LocalTokenizer:
        def __call__(self, texts, **kwargs):
            self.prompts = list(texts)
            shape = (len(texts), kwargs["max_length"])
            return {
                "input_ids": torch.zeros(shape, dtype=torch.long),
                "attention_mask": torch.ones(shape, dtype=torch.long),
            }

    tokenizer = LocalTokenizer()
    monkeypatch.setattr(
        processors, "TokenizerProcessorStep", partial(TokenizerProcessorStep, tokenizer=tokenizer)
    )
    _, metadata = read_model_metadata(prepared.model_dir)
    config = pi05_config(metadata, device="cpu")
    stats = {
        name: {key: torch.as_tensor(value) for key, value in values.items()}
        for name, values in json.loads(metadata["stats_json"]).items()
    }
    original_pre, original_post = processors.make_pi05_pre_post_processors(config, stats)
    metadata["preprocessor_config_json"] = json.dumps(original_pre.get_config())
    metadata["postprocessor_config_json"] = json.dumps(original_post.get_config())
    tokenizer_dir = tmp_path / "local-tokenizer"
    tokenizer_dir.mkdir()

    def load_local_tokenizer(path, **kwargs):
        assert Path(path) == tokenizer_dir
        assert kwargs["local_files_only"] is True
        return tokenizer

    monkeypatch.setattr(transformers.AutoTokenizer, "from_pretrained", load_local_tokenizer)
    pre, post = pi05_processors(metadata, config, tokenizer_dir)
    state = torch.zeros(16)
    state[:3] = torch.tensor([-1.0, 0.0, 1.0])
    state[[7, 15]] = torch.tensor([0.03, 0.06])
    absolute = state.repeat(1, 50, 1)
    absolute[:, :, 0] += 0.2
    absolute[:, :, 8] += 0.4
    absolute[:, :, 7] = 0.045
    absolute[:, :, 15] = 0.08
    batch = pre({"observation.state": state, "task": " place_block\n", "action": absolute})
    assert tokenizer.prompts[0].startswith("Task: place block, State: 0 128 255 ")
    assert tokenizer.prompts[0].endswith(";\nAction: ")
    assert tuple(batch[OBS_LANGUAGE_TOKENS].shape) == (1, config.tokenizer_max_length)
    assert batch[OBS_LANGUAGE_ATTENTION_MASK].dtype == torch.bool
    torch.testing.assert_close(batch["action"][0, :, 0], torch.full((50,), 0.2))
    torch.testing.assert_close(batch["action"][0, :, 8], torch.full((50,), 0.4))
    torch.testing.assert_close(batch["action"][0, :, 7], torch.full((50,), 0.045))
    torch.testing.assert_close(batch["action"][0, :, 15], torch.full((50,), 0.08))
    torch.testing.assert_close(post(batch["action"]), absolute)


def test_pi05_camera_subset_resolves_full_public_hash_and_rebuilds_features(prepared):
    from act_fixtures import ACTION, OBSERVATION, PROFILE
    from dual_arm_learning.pi05_package import pi05_config
    from dual_arm_learning.policy_config import load_policy_config
    from robot_contracts.io import canonical_sha256

    model_file, metadata = read_model_metadata(prepared.model_dir)
    observation = json.loads(metadata["observation_schema_json"])
    chosen = (observation["cameras"][-1], observation["cameras"][0])
    observation["cameras"] = list(chosen)
    metadata["observation_schema_json"] = json.dumps(observation)
    safetensors.save_file(prepared.tensors, model_file, metadata=metadata)
    service_cfg = load_policy_config(
        ROOT / "shared/scenarios/marvin/mujoco/stack/configs/learning/policy.yaml",
        model_path=prepared.model_dir,
        robot_profile_path=PROFILE,
        observation_schema_path=OBSERVATION,
        action_schema_path=ACTION,
        require_formal=False,
        device="cpu",
    )
    assert service_cfg.policy_family == "pi05" and service_cfg.camera_names == chosen
    assert service_cfg.observation_schema_hash == canonical_sha256(json.loads(OBSERVATION.read_text()))
    rebuilt = pi05_config(metadata, device="cpu")
    assert list(rebuilt.image_features) == [f"observation.images.{name}" for name in chosen]
