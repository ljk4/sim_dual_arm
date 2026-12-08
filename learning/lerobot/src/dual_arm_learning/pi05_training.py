"""Offline Pi05 fine-tuning with explicit weighted simulation and real sources."""

from __future__ import annotations

import json
import random
import time
from collections import Counter
from pathlib import Path
from typing import Annotated, Any, Literal

import numpy as np
from pydantic import BeforeValidator, Field, model_validator
from robot_contracts.profiles import load_profile
from robot_contracts.project_paths import project_path, resolve_shared_root
from robot_contracts.validation import StrictMappingModel, as_tuple

from .config import load_dataset_config, load_yaml_mapping
from .dataset.common import configure_local_caches
from .pi05_package import (
    PI05_CHUNK_SIZE,
    build_pi05_metadata,
    load_pi05_policy,
    load_pi05_weights,
    pi05_config,
    pi05_processors,
)
from .training.bundle import write_training_args
from .training.local_dataset import load_local_dataset
from .training.manifest import verify_source_identity
from .training.pi05_data import MixedSources, Pi05Augmentation, augment_pi05, valid_anchors
from .training.support import MetricsWriter, TrainingError


class Pi05Source(StrictMappingModel):
    dataset: Path
    root: Path
    weight: float = Field(gt=0.0, strict=True)
    domain: Literal["sim", "real"]
    task_texts: Annotated[tuple[str, ...], BeforeValidator(as_tuple)] = ()
    provenance_attestation: Path | None = None
    provenance_attestation_sha256: str | None = None


class Pi05Training(StrictMappingModel):
    batch_size: int = Field(default=1, ge=1, le=128, strict=True)
    num_workers: int = Field(default=0, ge=0, le=16, strict=True)
    lr: float = Field(default=2.5e-5, gt=0.0, strict=True)
    weight_decay: float = Field(default=0.01, ge=0.0, strict=True)
    grad_clip_norm: float = Field(default=1.0, gt=0.0, strict=True)
    log_every_steps: int = Field(default=10, ge=1, strict=True)
    val_every_steps: int = Field(default=1000, ge=1, strict=True)
    val_batches: int = Field(default=8, ge=1, strict=True)
    gradient_checkpointing: bool = True
    freeze_vision_encoder: bool = True
    train_expert_only: bool = True
    num_inference_steps: int = Field(default=5, ge=1, le=100, strict=True)
    visual_augmentation: Pi05Augmentation = Field(default_factory=Pi05Augmentation)


class Pi05TrainingConfig(StrictMappingModel):
    source: Path
    project_root: Path
    mode: Literal["smoke", "overfit", "full"] = "smoke"
    seed: int = Field(default=20261204, ge=0, le=2**31 - 1, strict=True)
    device: str = "cuda"
    cache_root: Path
    base_dir: Path
    tokenizer_dir: Path
    sources: dict[str, Pi05Source] = Field(min_length=1)
    steps: dict[str, int]
    training: Pi05Training = Field(default_factory=Pi05Training)
    output_root: Path
    logging_root: Path

    @model_validator(mode="after")
    def _training_contract(self) -> Pi05TrainingConfig:
        if set(self.steps) != {"smoke", "overfit", "full"} or any(
            isinstance(value, bool) or value < 1 for value in self.steps.values()
        ):
            raise ValueError("steps must define positive smoke, overfit and full budgets")
        for name, source in self.sources.items():
            if not name or not name.replace("_", "").isalnum():
                raise ValueError("source names must contain only letters, digits and underscores")
            if any(not text.strip() for text in source.task_texts):
                raise ValueError("task_texts must contain nonempty natural-language instructions")
        augmentation = self.training.visual_augmentation
        if augmentation.jpeg_quality_min > augmentation.jpeg_quality_max:
            raise ValueError("JPEG quality range is reversed")
        return self


def load_pi05_training_config(path: Path, root: Path) -> Pi05TrainingConfig:
    document = load_yaml_mapping(path)
    for key in ("base_dir", "tokenizer_dir", "cache_root", "output_root", "logging_root"):
        document[key] = project_path(document[key], root)
    for source in document["sources"].values():
        for key in ("root", "dataset", "provenance_attestation"):
            if source.get(key) is not None:
                source[key] = project_path(source[key], root)
    return Pi05TrainingConfig.model_validate({**document, "source": path, "project_root": root})


def _audit_sources(
    config: Pi05TrainingConfig, *, allow_synthetic: bool, audit_raw: bool = False
) -> tuple[dict, list]:
    """Audit all sources before allocating a model or loading dataset images."""
    from .dataset.source_provenance import SourceProvenanceError, verify_source_provenance

    schemas = resolve_shared_root(project_root=config.project_root) / "common/interfaces/schemas"
    admitted = []
    descriptions = []
    baseline = None
    identities: dict[str, set[tuple[str, str]]] = {"training": set(), "validation": set()}
    for name, source in config.sources.items():
        recipe = load_dataset_config(source.dataset, config.project_root)
        manifest = verify_source_identity(recipe, source.root)
        is_synthetic = manifest.get("synthetic")
        if type(is_synthetic) is not bool:
            raise TrainingError(f"source {name}: synthetic declaration must be boolean")
        if is_synthetic and (not allow_synthetic or config.mode == "full" or source.domain == "real"):
            raise TrainingError(f"source {name}: synthetic data is not allowed in this mode or Real")
        profile = load_profile(recipe.profile_path, schemas)
        recorded = manifest["profile"]
        if (
            recorded.get("semantic_sha256") != profile.digest
            or recorded.get("profile_id") != profile.profile_id
            or recorded.get("interface_digest", profile.interface_digest) != profile.interface_digest
            or tuple(recorded.get("joint_names", ())) != profile.joint_names
            or tuple(recorded.get("camera_names", ())) != profile.camera_names
            or recipe.camera_names != profile.camera_names
            or len(profile.joints) != recipe.state_dim
            or any(
                (camera.width, camera.height) != (recipe.camera_width, recipe.camera_height)
                for camera in profile.cameras
            )
        ):
            raise TrainingError(f"source {name}: recorded profile, axes or ordered cameras do not match")
        if source.domain == "real" and profile.test_only:
            raise TrainingError(f"source {name}: test-only profile cannot be used as Real")

        signature = (profile.interface_digest, recipe.fps, recipe.action_lead_ns)
        if baseline is not None and signature != baseline:
            raise TrainingError(
                f"source {name}: mixed sources must share interface_digest, SI axes, cameras and frequency"
            )
        baseline = signature
        try:
            provenance = verify_source_provenance(
                source.root,
                manifest,
                domain=source.domain,
                attestation=source.provenance_attestation,
                attestation_sha256=source.provenance_attestation_sha256,
                audit_raw=audit_raw,
            )
        except SourceProvenanceError as error:
            raise TrainingError(f"source {name}: {error}") from error
        content_ids = provenance["episode_content_ids"]
        for split, split_ids in identities.items():
            for episode in manifest["splits"][split]["episodes"]:
                attempt = episode.get("attempt_id")
                origin = episode.get("source_facts", {}).get("episode_id")
                if not all(isinstance(value, str) and value for value in (attempt, origin)):
                    raise TrainingError(f"source {name}: episode is missing attempt or recording identity")
                keys = {
                    ("attempt", attempt),
                    ("recorded_episode", origin),
                    *(("mcap_sha256", digest) for digest in content_ids.get(attempt, ())),
                }
                split_ids.update(keys)
        if identities["training"] & identities["validation"]:
            raise TrainingError("source episodes overlap across mixed training and validation")
        admitted.append((name, source, recipe, manifest))
        descriptions.append({
            "name": name,
            "domain": source.domain,
            "root": str(source.root),
            "weight": source.weight,
            "synthetic": is_synthetic,
            "profile_sha256": profile.digest,
            "interface_digest": profile.interface_digest,
            "joint_axes": [[joint.name, joint.unit] for joint in profile.joints],
            "camera_order": list(profile.camera_names),
            "camera_size": [recipe.camera_width, recipe.camera_height],
            "fps": recipe.fps,
            "action_lead_ns": recipe.action_lead_ns,
            "split_episodes": {
                split: len(manifest["splits"][split]["episodes"]) for split in identities
            },
            "provenance": {
                key: value for key, value in provenance.items() if key != "episode_content_ids"
            },
        })
    return {
        "training_started": False,
        "audit_raw_recordings": audit_raw,
        "split_overlap": 0,
        "sources": descriptions,
    }, admitted


def preflight_pi05_sources(
    config: Pi05TrainingConfig, *, allow_synthetic: bool = False, audit_raw: bool = False
) -> dict:
    """Read-only dataset admission, without running PyTorch, optimizer or training."""
    return _audit_sources(config, allow_synthetic=allow_synthetic, audit_raw=audit_raw)[0]


def _prepare_sources(
    config: Pi05TrainingConfig, *, allow_synthetic: bool
) -> tuple[Any, Any, dict, list]:
    audit, admitted = _audit_sources(config, allow_synthetic=allow_synthetic)
    from datasets import Dataset, concatenate_datasets
    from lerobot.datasets.compute_stats import RunningQuantileStats, compute_relative_action_stats

    training, validation, vector_sets = [], [], []
    descriptions = audit["sources"]
    next_episode = 0
    first_recipe = None
    synthetic = any(entry["synthetic"] for entry in descriptions)
    for (name, source, recipe, _manifest), description in zip(admitted, descriptions, strict=True):
        first_recipe = first_recipe or recipe
        for split, destination in (("train", training), ("validation", validation)):
            dataset = load_local_dataset(
                source.root / split,
                fps=recipe.fps,
                chunk_size=PI05_CHUNK_SIZE,
            )
            episodes = np.asarray(dataset.hf_dataset["episode_index"], dtype=np.int64)
            anchors = valid_anchors(episodes, PI05_CHUNK_SIZE)
            if split == "train" and config.mode == "overfit":
                anchors = anchors[:1]
            destination.append(
                (
                    name,
                    dataset,
                    anchors,
                    source.weight,
                    source.task_texts if split == "train" else (),
                )
            )
            if split == "train":
                vector_sets.append(
                    Dataset.from_dict(
                        {
                            "action": np.asarray(dataset.hf_dataset["action"], dtype=np.float32),
                            "observation.state": np.asarray(
                                dataset.hf_dataset["observation.state"], dtype=np.float32
                            ),
                            "episode_index": episodes + next_episode,
                        }
                    )
                )
                next_episode += int(episodes.max()) + 1
                description["valid_anchors"] = len(anchors)
    primary = next(iter(config.sources.values()))
    stats = None
    if len(vector_sets) > 1:
        from robot_teleop.config import load_teleop_settings

        vectors = concatenate_datasets(vector_sets)
        kinematics = load_teleop_settings(first_recipe.kinematics_path)
        grippers = [arm.gripper_joint for arm in kinematics.arms.values()]
        relative = compute_relative_action_stats(
            vectors,
            training[0][1].meta.features,
            chunk_size=PI05_CHUNK_SIZE,
            exclude_joints=grippers,
        )
        state_stats = RunningQuantileStats()
        states = np.asarray(vectors["observation.state"], dtype=np.float32)
        for offset in range(0, len(states), 50000):
            state_stats.update(states[offset : offset + 50000])
        stats = {"observation.state": state_stats.get_statistics(), "action": relative}
    metadata = build_pi05_metadata(
        base_dir=config.base_dir,
        dataset_root=primary.root,
        dataset_config=first_recipe,
        num_inference_steps=config.training.num_inference_steps,
        calibration_stats=stats,
    )
    metadata["synthetic"] = str(synthetic).lower()
    metadata["normalization_source"] = "all_training_splits_unweighted_union"
    return MixedSources(training), MixedSources(validation), metadata, descriptions


def _save_trained_policy(
    policy: Any, metadata: dict, config: Pi05TrainingConfig, model_dir: Path, steps: int
) -> None:
    from safetensors.torch import save_file

    model_dir.mkdir(parents=True, exist_ok=False)
    metadata = {**metadata, "step": str(steps), "training_kind": "fine_tuned"}
    # Independent CPU copies preserve tied parameter names for a strict offline reload.
    tensors = {
        name: tensor.detach().to(device="cpu", copy=True).contiguous()
        for name, tensor in policy.state_dict().items()
    }
    save_file(tensors, model_dir / "model.safetensors", metadata=metadata)
    write_training_args(model_dir / "training_args.yaml", config.model_dump(mode="json"))


def train_pi05(
    config: Pi05TrainingConfig,
    *,
    allow_synthetic: bool = False,
    max_steps: int | None = None,
    progress: Any = None,
) -> dict[str, Any]:
    """Fine-tune the protected base offline and prove the saved model reloads."""
    import torch
    from torch.utils.data import DataLoader, WeightedRandomSampler

    if max_steps is not None and max_steps < 1:
        raise TrainingError("max_steps must be positive")
    configure_local_caches(config.cache_root)
    random.seed(config.seed)
    np.random.seed(config.seed)
    torch.manual_seed(config.seed)
    steps = min(config.steps[config.mode], max_steps or config.steps[config.mode])
    name = f"pi05_{time.strftime('%Y%m%d_%H%M%S')}"
    model_dir, log_dir = config.output_root / name, config.logging_root / name
    log_dir.mkdir(parents=True, exist_ok=False)
    (log_dir / "resolved_config.json").write_text(config.model_dump_json(indent=2) + "\n")
    metrics = MetricsWriter(log_dir)
    started = time.monotonic()
    if progress:
        progress.phase("校验数据与相对动作统计")
    train_set, validation_set, metadata, sources = _prepare_sources(
        config, allow_synthetic=allow_synthetic
    )
    model_config = pi05_config(
        metadata,
        device=config.device,
        gradient_checkpointing=config.training.gradient_checkpointing,
        freeze_vision_encoder=config.training.freeze_vision_encoder,
        train_expert_only=config.training.train_expert_only,
    )
    options = json.loads(metadata["pi05_config_json"])
    for key in ("gradient_checkpointing", "freeze_vision_encoder", "train_expert_only"):
        options[key] = getattr(model_config, key)
    metadata["pi05_config_json"] = json.dumps(options)
    policy = load_pi05_weights(config.base_dir / "model.safetensors", model_config)
    preprocessor, _postprocessor = pi05_processors(metadata, model_config, config.tokenizer_dir)
    parameters = [parameter for parameter in policy.parameters() if parameter.requires_grad]
    optimizer = torch.optim.AdamW(
        parameters,
        lr=config.training.lr,
        weight_decay=config.training.weight_decay,
        betas=(0.9, 0.95),
    )
    generator = torch.Generator().manual_seed(config.seed)
    sampler = WeightedRandomSampler(
        train_set.weights, steps * config.training.batch_size, replacement=True, generator=generator
    )
    loader = DataLoader(
        train_set,
        batch_size=config.training.batch_size,
        sampler=sampler,
        num_workers=config.training.num_workers,
    )
    counts: Counter[str] = Counter()
    best_validation = None
    final_validation = None
    if progress:
        progress.phase("Pi05 微调", total=steps, unit="step")
    policy.train()
    for step, batch in enumerate(loader, start=1):
        counts.update(batch.pop("source_name"))
        batch = augment_pi05(batch, config.training.visual_augmentation)
        optimizer.zero_grad(set_to_none=True)
        with torch.autocast(device_type=torch.device(config.device).type, dtype=torch.bfloat16):
            loss, _details = policy(preprocessor(batch))
        if not torch.isfinite(loss):
            raise TrainingError(f"nonfinite Pi05 loss at step {step}")
        loss.backward()
        norm = torch.nn.utils.clip_grad_norm_(
            parameters, config.training.grad_clip_norm, error_if_nonfinite=True
        )
        optimizer.step()
        row = {
            "step": step,
            "loss": float(loss.detach()),
            "grad_norm": float(norm),
            "source_samples": dict(counts),
            "elapsed_seconds": time.monotonic() - started,
        }
        if step == 1 or step % config.training.log_every_steps == 0 or step == steps:
            metrics.write(row)
        if config.mode == "full" and (step % config.training.val_every_steps == 0 or step == steps):
            policy.eval()
            losses = []
            validation_sampler = WeightedRandomSampler(
                validation_set.weights,
                config.training.val_batches * config.training.batch_size,
                replacement=True,
                generator=torch.Generator().manual_seed(config.seed),
            )
            validation_loader = DataLoader(
                validation_set,
                batch_size=config.training.batch_size,
                sampler=validation_sampler,
                num_workers=0,
            )
            cuda_devices = [torch.cuda.current_device()] if config.device.startswith("cuda") else []
            with torch.random.fork_rng(devices=cuda_devices), torch.inference_mode():
                torch.manual_seed(config.seed)
                for validation_batch in validation_loader:
                    validation_batch.pop("source_name")
                    with torch.autocast(
                        device_type=torch.device(config.device).type, dtype=torch.bfloat16
                    ):
                        val_loss, _ = policy(preprocessor(validation_batch))
                    losses.append(float(val_loss))
            value = float(np.mean(losses))
            if not np.isfinite(value):
                raise TrainingError(f"nonfinite Pi05 validation loss at step {step}")
            final_validation = value
            best_validation = value if best_validation is None else min(best_validation, value)
            metrics.write({"step": step, "validation_loss": value})
            policy.train()
        if progress:
            progress.update(step, detail=f"loss={float(loss.detach()):.5f}")
    _save_trained_policy(policy, metadata, config, model_dir, steps)
    del optimizer, parameters, policy, preprocessor, _postprocessor, loss
    if config.device.startswith("cuda"):
        torch.cuda.empty_cache()
    reloaded = load_pi05_policy(model_dir, model_config)
    preprocessor, postprocessor = pi05_processors(metadata, model_config, config.tokenizer_dir)
    sample = train_set[0]
    sample.pop("source_name")
    sample.pop("action")
    reloaded.eval()
    with torch.inference_mode():
        predictions = postprocessor(reloaded.predict_action_chunk(preprocessor(sample)))
    expected = (1, model_config.chunk_size, model_config.output_features["action"].shape[0])
    if tuple(predictions.shape) != expected or not torch.isfinite(predictions).all():
        raise TrainingError("saved Pi05 model failed absolute SI prediction self-check")
    report = {
        "reason": "completed",
        "model_name": name,
        "model_dir": str(model_dir),
        "mode": config.mode,
        "steps": steps,
        "device": config.device,
        "duration_seconds": time.monotonic() - started,
        "source_samples": dict(counts),
        "sources": sources,
        "best_validation_loss": best_validation,
        "final_validation_loss": final_validation,
        "saved_step": steps,
        "offline_reload_shape": list(expected),
    }
    (log_dir / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    return report
