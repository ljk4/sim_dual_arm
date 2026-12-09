"""Offline Pi05 fine-tuning with explicit weighted simulation and real sources."""

from __future__ import annotations

import json
import random
import tempfile
import time
from collections import Counter
from pathlib import Path
from typing import Annotated, Any, Literal

import numpy as np
from pydantic import BeforeValidator, Field, field_validator, model_validator
from robot_contracts.profiles import load_profile
from robot_contracts.project_paths import project_path, resolve_shared_root
from robot_contracts.validation import StrictMappingModel, as_tuple

from .config import load_dataset_config, load_yaml_mapping, normalize_recipe_paths
from .dataset.common import configure_local_caches, file_sha256
from .pi05_package import (
    PI05_CHUNK_SIZE,
    build_pi05_metadata,
    load_pi05_policy,
    load_pi05_weights,
    pi05_config,
    pi05_processors,
)
from .training.bundle import read_model_metadata, write_training_args
from .training.local_dataset import load_local_dataset
from .training.manifest import effective_dataset, verify_source_identity
from .training.pi05_data import MixedSources, Pi05Augmentation, augment_pi05, valid_anchors
from .training.support import MetricsWriter, TrainingError
from .training.versioning import (
    CheckpointExports,
    checkpoint_dir,
    git_commit,
    lineage_metadata,
    reserve_run_name,
    trained_on,
    validate_tag,
)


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
    gradient_accumulation_steps: int = Field(default=1, ge=1, le=256, strict=True)
    amp_dtype: Literal["bfloat16", "float16"] = "bfloat16"
    num_workers: int = Field(default=0, ge=0, le=32, strict=True)
    prefetch_factor: int = Field(default=2, ge=1, le=32, strict=True)
    pin_memory: bool = True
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
    selected_dataset_name: str | None = None
    steps: dict[str, int]
    training: Pi05Training = Field(default_factory=Pi05Training)
    output_root: Path
    logging_root: Path
    tag: str | None = None
    checkpoint: CheckpointExports = Field(default_factory=CheckpointExports)

    @field_validator("tag")
    @classmethod
    def _safe_tag(cls, value: str | None) -> str | None:
        return None if value is None else validate_tag(value)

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
        self.checkpoint.validate_mode(self.mode == "full")
        augmentation = self.training.visual_augmentation
        if augmentation.jpeg_quality_min > augmentation.jpeg_quality_max:
            raise ValueError("JPEG quality range is reversed")
        return self


_PI05_PATH_FIELDS = ("base_dir", "tokenizer_dir", "cache_root", "output_root", "logging_root")
_PI05_SOURCE_FIELDS = ("root", "dataset", "provenance_attestation")


def normalize_pi05_recipe(
    document: dict[str, Any], directory: Path, root: Path
) -> dict[str, Any]:
    fields = [(key,) for key in _PI05_PATH_FIELDS]
    sources = document.get("sources")
    if isinstance(sources, dict):
        fields.extend(("sources", name, key) for name in sources for key in _PI05_SOURCE_FIELDS)
    return normalize_recipe_paths(document, directory, root, fields=tuple(fields))


def parse_pi05_training_config(
    document: dict[str, Any], *, source: Path, root: Path
) -> Pi05TrainingConfig:
    def paths(mapping: dict[str, Any], fields: tuple[str, ...]) -> dict[str, Any]:
        return {
            key: project_path(value, root)
            if key in fields and isinstance(value, str) and value.strip()
            else value
            for key, value in mapping.items()
        }

    values = paths(document, _PI05_PATH_FIELDS)
    sources = values.get("sources")
    if isinstance(sources, dict):
        values["sources"] = {
            name: paths(entry, _PI05_SOURCE_FIELDS) if isinstance(entry, dict) else entry
            for name, entry in sources.items()
        }
    return Pi05TrainingConfig.model_validate({**values, "source": source, "project_root": root})


def load_pi05_training_config(path: Path, root: Path) -> Pi05TrainingConfig:
    return parse_pi05_training_config(load_yaml_mapping(path), source=path, root=root)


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
        manifest = verify_source_identity(
            recipe, source.root, expected_name=config.selected_dataset_name
        )
        if manifest.get("transforms"):
            recipe = effective_dataset(recipe, manifest)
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
            or tuple(name for name in profile.camera_names if name in recipe.camera_names) != recipe.camera_names
            or len(profile.joints) != recipe.state_dim
            or any(
                (camera.width, camera.height) != (recipe.camera_width, recipe.camera_height)
                for camera in profile.cameras if camera.name in recipe.camera_names
            )
        ):
            raise TrainingError(f"source {name}: recorded profile, axes or ordered cameras do not match")
        if source.domain == "real" and profile.test_only:
            raise TrainingError(f"source {name}: test-only profile cannot be used as Real")

        signature = (profile.interface_digest, recipe.camera_names, recipe.fps, recipe.action_lead_ns)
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
            "camera_order": list(recipe.camera_names),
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
    for (name, source, recipe, manifest), description in zip(admitted, descriptions, strict=True):
        first_recipe = first_recipe or recipe
        description.update(
            dataset_name=manifest["dataset_name"],
            dataset_manifest_sha256=file_sha256(source.root / "manifest.json"),
        )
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
    policy: Any, metadata: dict, args: dict, model_dir: Path, steps: int, *,
    pending_best: bool = False,
) -> None:
    from safetensors.torch import save_file

    model_dir.mkdir(parents=True, exist_ok=pending_best)
    metadata = {**metadata, **lineage_metadata(args), "step": str(steps), "training_kind": "fine_tuned"}
    # Independent CPU copies preserve tied parameter names for a strict offline reload.
    tensors = {
        name: tensor.detach().to(device="cpu", copy=True).contiguous()
        for name, tensor in policy.state_dict().items()
    }
    target = model_dir / "model.safetensors"
    temporary = target.with_suffix(".safetensors.tmp")
    try:
        save_file(tensors, temporary, metadata=metadata)
        temporary.replace(target)
    finally:
        temporary.unlink(missing_ok=True)
    write_training_args(model_dir / "training_args.yaml", args)


def _lineage(config: Pi05TrainingConfig, sources: list[dict], metadata: dict) -> dict:
    def source_field(key: str):
        values = [source[key] for source in sources]
        return values[0] if len(values) == 1 else values

    return {
        "tag": config.tag,
        "dataset_name": source_field("dataset_name"),
        "dataset_manifest_sha256": source_field("dataset_manifest_sha256"),
        "cameras": json.loads(metadata["observation_schema_json"])["cameras"],
        "fps": json.loads(metadata["action_schema_json"])["fps"],
        "chunk_size": PI05_CHUNK_SIZE,
        "sample_filter": "disabled",
        "parent_model_digest": file_sha256(config.base_dir / "model.safetensors"),
        "git_commit": git_commit(config.project_root),
        "trained_on": trained_on(),
    }


def _verify_saved_policy(
    model_dir: Path, config: Pi05TrainingConfig, train_set: Any,
) -> list[int]:
    import torch

    _, saved_metadata = read_model_metadata(model_dir)
    model_config = pi05_config(saved_metadata, device=config.device)
    reloaded = load_pi05_policy(model_dir, model_config)
    preprocessor, postprocessor = pi05_processors(saved_metadata, model_config, config.tokenizer_dir)
    sample = train_set[0]
    sample.pop("source_name")
    sample.pop("action")
    reloaded.eval()
    with torch.inference_mode():
        predictions = postprocessor(reloaded.predict_action_chunk(preprocessor(sample)))
    expected = (1, model_config.chunk_size, model_config.output_features["action"].shape[0])
    if tuple(predictions.shape) != expected or not torch.isfinite(predictions).all():
        raise TrainingError(f"{model_dir}: saved Pi05 model failed absolute SI prediction self-check")
    return list(expected)


_MAX_AMP_OVERFLOW_SKIPS = 32


def _pi05_precision(config: Pi05TrainingConfig) -> tuple[str, Any, bool, str, Any]:
    import torch

    device_type = torch.device(config.device).type
    use_cuda = device_type == "cuda" and torch.cuda.is_available()
    if config.training.amp_dtype == "float16":
        if use_cuda:
            return (
                device_type,
                torch.float16,
                True,
                "float32",
                torch.amp.GradScaler("cuda", enabled=True),
            )
        return (
            device_type,
            torch.bfloat16,
            False,
            "float32",
            torch.amp.GradScaler("cuda", enabled=False),
        )
    return (
        device_type,
        torch.bfloat16,
        True,
        "bfloat16",
        torch.amp.GradScaler("cuda", enabled=False),
    )


def train_pi05(
    config: Pi05TrainingConfig,
    *,
    allow_synthetic: bool = False,
    max_steps: int | None = None,
    progress: Any = None,
    selection: dict[str, Any] | None = None,
    hardware: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Fine-tune the protected base offline and prove the saved model reloads."""
    import torch
    from torch.utils.data import DataLoader, WeightedRandomSampler

    if max_steps is not None and max_steps < 1:
        raise TrainingError("max_steps must be positive")
    config.checkpoint.validate_mode(config.mode == "full")
    configure_local_caches(config.cache_root)
    random.seed(config.seed)
    np.random.seed(config.seed)
    torch.manual_seed(config.seed)
    steps = min(config.steps[config.mode], max_steps or config.steps[config.mode])
    accum = int(config.training.gradient_accumulation_steps)
    effective_batch_size = config.training.batch_size * accum
    name = reserve_run_name("pi05", config.tag, config.output_root, config.logging_root)
    log_dir = config.logging_root / name
    resolved = config.model_dump(mode="json")
    resolved["effective_batch_size"] = effective_batch_size
    if selection is not None:
        resolved["selection"] = selection
    if hardware is not None:
        resolved["hardware_profile"] = hardware
    (log_dir / "resolved_config.json").write_text(json.dumps(resolved, indent=2) + "\n")
    metrics = MetricsWriter(log_dir)
    started = time.monotonic()
    if progress:
        progress.phase("校验数据与相对动作统计")
    train_set, validation_set, metadata, sources = _prepare_sources(
        config, allow_synthetic=allow_synthetic
    )
    device_type, autocast_dtype, autocast_enabled, policy_dtype, scaler = _pi05_precision(config)
    scaler_enabled = bool(scaler.is_enabled())
    use_cuda = device_type == "cuda" and torch.cuda.is_available()
    model_config = pi05_config(
        metadata,
        device=config.device,
        dtype=policy_dtype,
        gradient_checkpointing=config.training.gradient_checkpointing,
        freeze_vision_encoder=config.training.freeze_vision_encoder,
        train_expert_only=config.training.train_expert_only,
    )
    options = json.loads(metadata["pi05_config_json"])
    for key in ("dtype", "gradient_checkpointing", "freeze_vision_encoder", "train_expert_only"):
        options[key] = getattr(model_config, key)
    metadata["pi05_config_json"] = json.dumps(options)
    lineage = _lineage(config, sources, metadata)
    policy = load_pi05_weights(config.base_dir / "model.safetensors", model_config)
    snapshots: list[dict] = []

    def export(kind: str, step: int, pending: Path | None = None) -> None:
        component = config.checkpoint.component(kind, step)
        model_dir = checkpoint_dir(config.output_root, name, component)
        args = {
            **resolved, **lineage,
            "checkpoint_kind": component if kind == "step" else kind,
            "saved_step": step,
        }
        _save_trained_policy(
            policy, metadata, args, pending or model_dir, step, pending_best=pending is not None,
        )
        if pending is None:
            snapshots.append({"kind": args["checkpoint_kind"], "step": step, "model_dir": str(model_dir)})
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
        train_set.weights,
        steps * config.training.batch_size * accum,
        replacement=True,
        generator=generator,
    )
    workers = config.training.num_workers
    loader = DataLoader(
        train_set,
        batch_size=config.training.batch_size,
        sampler=sampler,
        num_workers=workers,
        pin_memory=bool(config.training.pin_memory and use_cuda),
        prefetch_factor=config.training.prefetch_factor if workers > 0 else None,
        persistent_workers=workers > 0,
    )
    loader_iter = iter(loader)

    def _next_train_batch() -> dict[str, Any]:
        nonlocal loader_iter
        try:
            return next(loader_iter)
        except StopIteration:
            loader_iter = iter(loader)
            return next(loader_iter)

    counts: Counter[str] = Counter()
    best_validation = None
    final_validation = None
    if progress:
        progress.phase("Pi05 微调", total=steps, unit="step")
    policy.train()
    config.output_root.mkdir(parents=True, exist_ok=True)
    pending_best = tempfile.TemporaryDirectory(prefix=f".{name}_best_", dir=config.output_root) if (
        "best" in config.checkpoint.export
    ) else None
    loss = None
    try:
        best_step = None
        for step in range(1, steps + 1):
            overflow_skips = 0
            while True:
                optimizer.zero_grad(set_to_none=True)
                loss_sum = 0.0
                for _ in range(accum):
                    batch = _next_train_batch()
                    counts.update(batch.pop("source_name"))
                    batch = augment_pi05(batch, config.training.visual_augmentation)
                    with torch.autocast(
                        device_type=device_type, dtype=autocast_dtype, enabled=autocast_enabled
                    ):
                        loss, _details = policy(preprocessor(batch))
                    if not torch.isfinite(loss):
                        raise TrainingError(f"nonfinite Pi05 loss at step {step}")
                    backward_loss = loss if accum == 1 else loss / accum
                    scaler.scale(backward_loss).backward()
                    loss_sum += float(loss.detach())
                scaler.unscale_(optimizer)
                norm = torch.nn.utils.clip_grad_norm_(
                    parameters,
                    config.training.grad_clip_norm,
                    error_if_nonfinite=not scaler_enabled,
                )
                grad_finite = bool(torch.isfinite(norm))
                scale_before = scaler.get_scale() if scaler_enabled else 0.0
                scaler.step(optimizer)
                scaler.update()
                if scaler_enabled and scaler.get_scale() < scale_before:
                    overflow_skips += 1
                    if overflow_skips >= _MAX_AMP_OVERFLOW_SKIPS:
                        raise TrainingError(
                            f"nonfinite Pi05 gradient norm at step {step} "
                            f"after {overflow_skips} consecutive GradScaler backoffs"
                        )
                    continue
                if not grad_finite:
                    raise TrainingError(f"nonfinite Pi05 gradient norm at step {step}")
                break
            mean_loss = loss_sum / accum
            row = {
                "step": step,
                "loss": mean_loss,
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
                cuda_devices = [torch.cuda.current_device()] if use_cuda else []
                with torch.random.fork_rng(devices=cuda_devices), torch.inference_mode():
                    torch.manual_seed(config.seed)
                    for validation_batch in validation_loader:
                        validation_batch.pop("source_name")
                        with torch.autocast(
                            device_type=device_type,
                            dtype=autocast_dtype,
                            enabled=autocast_enabled,
                        ):
                            val_loss, _ = policy(preprocessor(validation_batch))
                        losses.append(float(val_loss))
                value = float(np.mean(losses))
                if not np.isfinite(value):
                    raise TrainingError(f"nonfinite Pi05 validation loss at step {step}")
                final_validation = value
                if best_validation is None or value < best_validation:
                    best_validation, best_step = value, step
                    if pending_best is not None:
                        export("best", step, Path(pending_best.name))
                metrics.write({"step": step, "validation_loss": value})
                policy.train()
            if config.checkpoint.periodic(step):
                export("step", step)
            if progress:
                progress.update(step, detail=f"loss={mean_loss:.5f}")
        if pending_best is not None:
            if best_step is None:
                raise TrainingError("Pi05 best requested but no validation completed")
            best_dir = checkpoint_dir(
                config.output_root, name, config.checkpoint.component("best", best_step),
            )
            Path(pending_best.name).rename(best_dir)
            snapshots.append({"kind": "best", "step": best_step, "model_dir": str(best_dir)})
        if not config.checkpoint.export or "last" in config.checkpoint.export:
            export("last", steps)
    finally:
        if pending_best is not None:
            pending_best.cleanup()
    del loader_iter, loader, optimizer, parameters, policy, preprocessor, _postprocessor, loss
    if config.device.startswith("cuda"):
        torch.cuda.empty_cache()
    for snapshot in snapshots:
        snapshot["offline_reload_shape"] = _verify_saved_policy(
            Path(snapshot["model_dir"]), config, train_set,
        )
    primary = next((item for item in snapshots if item["kind"] == "last"), snapshots[-1])
    report = {
        "reason": "completed",
        "model_name": name,
        "model_dir": primary["model_dir"],
        "mode": config.mode,
        "steps": steps,
        "batch_size": config.training.batch_size,
        "gradient_accumulation_steps": accum,
        "effective_batch_size": effective_batch_size,
        "amp_dtype": config.training.amp_dtype,
        "device": config.device,
        "duration_seconds": time.monotonic() - started,
        "source_samples": dict(counts),
        "sources": sources,
        "best_validation_loss": best_validation,
        "final_validation_loss": final_validation,
        "saved_step": primary["step"],
        "offline_reload_shape": primary["offline_reload_shape"],
        "checkpoints": snapshots,
    }
    if selection is not None:
        report["selection"] = selection
    if hardware is not None:
        report["hardware_profile"] = hardware
    (log_dir / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    return report
