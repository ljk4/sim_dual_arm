"""Offline Pi05 model configuration, processors and self-contained SI calibration."""

from __future__ import annotations

import json
import shutil
import struct
from pathlib import Path
from typing import Any

import numpy as np

from .training.bundle import ModelError, read_model_metadata, write_training_args

PI05_CHUNK_SIZE = 50


def pi05_config(metadata: dict[str, str], *, device: str, **overrides: Any) -> Any:
    """Rebuild the policy with deployment features and its padded 32-axis backbone."""
    from lerobot.configs import FeatureType, PolicyFeature
    from lerobot.policies.pi05.configuration_pi05 import PI05Config
    from lerobot.policies.rtc.configuration_rtc import RTCConfig

    observation = json.loads(metadata["observation_schema_json"])
    action = json.loads(metadata["action_schema_json"])
    options = json.loads(metadata["pi05_config_json"])
    options.update(overrides)
    options["image_resolution"] = tuple(options["image_resolution"])
    if options.get("rtc_config") is not None:
        options["rtc_config"] = RTCConfig(**options["rtc_config"])
    inputs = {"observation.state": PolicyFeature(FeatureType.STATE, (observation["state_dim"],))}
    inputs.update(
        {
            f"observation.images.{camera}": PolicyFeature(
                FeatureType.VISUAL, (3, observation["image_height"], observation["image_width"])
            )
            for camera in observation["cameras"]
        }
    )
    return PI05Config(
        input_features=inputs,
        output_features={"action": PolicyFeature(FeatureType.ACTION, (action["dim"],))},
        device=device,
        **options,
    )


def load_pi05_policy(model_path: Path, config: Any) -> Any:
    """Load every parameter strictly; a missing or mismatched weight always fails."""
    model_file, metadata = read_model_metadata(model_path)
    if metadata["policy"] != "pi05":
        raise ModelError("Pi05 loader requires a Pi05 model package")
    return load_pi05_weights(model_file, config)


def load_pi05_weights(model_file: Path, config: Any) -> Any:
    """Load an explicitly local safetensors file with complete parameter matching."""
    from lerobot.policies.pi05.modeling_pi05 import PI05Policy
    from safetensors.torch import load_file

    policy = PI05Policy(config)
    tensors = load_file(str(model_file), device="cpu")
    tensors = policy._fix_pytorch_state_dict_keys(tensors, config)
    tensors = {
        name if name.startswith("model.") else f"model.{name}": tensor
        for name, tensor in tensors.items()
    }
    policy.load_state_dict(tensors, strict=True)
    policy.eval()
    return policy


def pi05_processors(metadata: dict[str, str], config: Any, tokenizer_dir: Path) -> tuple[Any, Any]:
    """Use official processor definitions with an explicitly local tokenizer."""
    # Import the registered state-prompt step before rebuilding its saved pipeline.
    import lerobot.policies.pi05.processor_pi05  # noqa: F401
    import torch
    from lerobot.policies.factory import _reconnect_relative_absolute_steps
    from lerobot.processor import (
        PolicyProcessorPipeline,
        policy_action_to_transition,
        transition_to_policy_action,
    )
    from transformers import AutoTokenizer

    if not tokenizer_dir.is_dir():
        raise ModelError(f"local tokenizer directory is missing: {tokenizer_dir}")
    tokenizer = AutoTokenizer.from_pretrained(
        str(tokenizer_dir),
        local_files_only=True,
        use_fast=True,
    )
    stats = {
        feature: {name: torch.tensor(value) for name, value in values.items()}
        for feature, values in json.loads(metadata["stats_json"]).items()
    }
    normalization = {"norm_map": config.normalization_mapping, "stats": stats}
    pre = PolicyProcessorPipeline.from_config(
        json.loads(metadata["preprocessor_config_json"]),
        overrides={
            "tokenizer_processor": {"tokenizer": tokenizer},
            "relative_actions_processor": {
                "enabled": config.use_relative_actions,
                "exclude_joints": config.relative_exclude_joints,
                "action_names": config.action_feature_names,
            },
            "normalizer_processor": {
                **normalization,
                "features": config.input_features | config.output_features,
            },
            "device_processor": {"device": config.device},
        },
    )
    post = PolicyProcessorPipeline.from_config(
        json.loads(metadata["postprocessor_config_json"]),
        overrides={
            "unnormalizer_processor": {**normalization, "features": config.output_features},
            "absolute_actions_processor": {"enabled": config.use_relative_actions},
        },
        to_transition=policy_action_to_transition,
        to_output=transition_to_policy_action,
    )
    _reconnect_relative_absolute_steps(pre, post)
    return pre, post


def build_pi05_metadata(
    *,
    base_dir: Path,
    dataset_root: Path,
    dataset_config: Any,
    num_inference_steps: int = 10,
    calibration_stats: dict[str, Any] | None = None,
) -> dict[str, str]:
    """Calibrate immutable base weights using an admitted local training split."""
    from .dataset.common import configure_local_caches
    from .training.local_dataset import load_local_dataset
    from .training.manifest import verify_source_identity

    source_manifest = verify_source_identity(dataset_config, dataset_root)
    configure_local_caches(dataset_config.cache_root, data_root=dataset_root)
    from lerobot.datasets.compute_stats import compute_relative_action_stats
    from robot_teleop.config import load_teleop_settings

    required = (
        "model.safetensors",
        "config.json",
        "policy_preprocessor.json",
        "policy_postprocessor.json",
    )
    for name in required:
        if not (base_dir / name).is_file():
            raise ModelError(f"offline Pi05 asset is missing: {base_dir / name}")
    if json.loads((base_dir / "config.json").read_text())["type"] != "pi05":
        raise ModelError("base config is not a LeRobot PyTorch Pi05 policy")
    profile = json.loads(dataset_config.profile_path.read_text())
    kinematics = load_teleop_settings(dataset_config.kinematics_path)
    grippers = [arm.gripper_joint for arm in kinematics.arms.values()]
    stats = calibration_stats
    if stats is None:
        dataset = load_local_dataset(
            dataset_root / "train",
            fps=dataset_config.fps,
            chunk_size=PI05_CHUNK_SIZE,
        )
        relative = compute_relative_action_stats(
            dataset.hf_dataset,
            dataset.meta.features,
            chunk_size=PI05_CHUNK_SIZE,
            exclude_joints=grippers,
        )
        stats = {"observation.state": dataset.meta.stats["observation.state"], "action": relative}
    stats_document = {
        feature: {name: np.asarray(value).tolist() for name, value in values.items()}
        for feature, values in stats.items()
    }
    names = [joint["name"] for joint in profile["joints"]]
    options = {
        "dtype": "bfloat16",
        "chunk_size": PI05_CHUNK_SIZE,
        "n_action_steps": PI05_CHUNK_SIZE,
        "image_resolution": [224, 224],
        "num_inference_steps": num_inference_steps,
        "use_relative_actions": True,
        "relative_exclude_joints": grippers,
        "action_feature_names": names,
        "gradient_checkpointing": True,
        "freeze_vision_encoder": True,
        "rtc_config": None,
    }
    observation = {
        "state_dim": len(names),
        "state_names": names,
        "state_units": [joint["unit"] for joint in profile["joints"]],
        "cameras": list(dataset_config.camera_names),
        "image_height": dataset_config.camera_height,
        "image_width": dataset_config.camera_width,
        "channels": 3,
    }
    action = {
        "dim": len(names),
        "names": names,
        "units": observation["state_units"],
        "chunk_size": PI05_CHUNK_SIZE,
        "action_lead_ns": dataset_config.action_lead_ns,
        "fps": dataset_config.fps,
    }
    metadata = {
        "policy": "pi05",
        "step": "0",
        "synthetic": str(source_manifest["synthetic"]).lower(),
        "config_sha256": "",
        "pi05_config_json": json.dumps(options),
        "stats_json": json.dumps(stats_document),
        "observation_schema_json": json.dumps(observation),
        "action_schema_json": json.dumps(action),
        "preprocessor_config_json": (base_dir / "policy_preprocessor.json").read_text(),
        "postprocessor_config_json": (base_dir / "policy_postprocessor.json").read_text(),
    }
    return metadata


def prepare_pi05_package(
    *,
    base_dir: Path,
    dataset_root: Path,
    dataset_config: Any,
    model_dir: Path,
    num_inference_steps: int = 10,
) -> Path:
    """Attach train-only SI calibration while preserving every base tensor byte."""
    metadata = build_pi05_metadata(
        base_dir=base_dir,
        dataset_root=dataset_root,
        dataset_config=dataset_config,
        num_inference_steps=num_inference_steps,
    )
    model_dir.mkdir(parents=True, exist_ok=False)
    source = base_dir / "model.safetensors"
    # Safetensors offsets are relative to the data body. Preserve the immutable tensors.
    with source.open("rb") as reader, (model_dir / "model.safetensors").open("wb") as writer:
        length = struct.unpack("<Q", reader.read(8))[0]
        header = json.loads(reader.read(length))
        header["__metadata__"] = {**header.get("__metadata__", {}), **metadata}
        encoded = json.dumps(header, separators=(",", ":")).encode()
        encoded += b" " * (-len(encoded) % 8)
        writer.write(struct.pack("<Q", len(encoded)))
        writer.write(encoded)
        shutil.copyfileobj(reader, writer, length=8 * 1024**2)
    write_training_args(
        model_dir / "training_args.yaml",
        {
            "purpose": "pretrained_base_calibration_smoke",
            "base": str(base_dir),
            "training_data": str(dataset_root / "train"),
            "policy": json.loads(metadata["pi05_config_json"]),
        },
    )
    return model_dir
