"""ACT training context, step loop and deployable checkpoint exports."""

from __future__ import annotations

import json
import random
import signal
import time
from collections.abc import Iterator
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np

from ..config import TrainingConfig
from ..console_progress import ConsoleProgress
from ..dataset.sample_filter import SampleFilterMask
from .bundle import (
    build_schema,
    save_model_package,
)
from .versioning import checkpoint_dir, git_commit, reserve_run_name, trained_on
from .manifest import sample_filter as _sample_filter
from .manifest import verify_dataset_manifest
from .support import (
    DatasetAudit,
    MetricsWriter,
    TrainingError,
    TrainingInterrupted,
    build_act_config,
    build_optimizer_param_groups,
    build_policy,
    build_processors,
    build_report,
    masked_l1,
)
from .support import (
    augment_visual_batch as _augment_visual_batch,
)
from .support import (
    emit as _emit,
)
from .support import (
    load_dataset as _dataset,
)
from .support import (
    loader as _loader,
)
from .support import (
    make_logger as _make_logger,
)
from .support import (
    process_batch as _process_batch,
)
from .support import (
    sample_keys as _sample_keys,
)
from .support import (
    validation_loss as _validation,
)


@dataclass
class _TrainingContext:
    config: TrainingConfig
    audit: DatasetAudit
    sample_filter: SampleFilterMask | None
    model_name: str
    model_dir: Path
    log_root: Path
    logger: Any
    metrics: MetricsWriter
    started: float
    steps_total: int
    progress: ConsoleProgress | None = None
    selection: dict[str, Any] | None = None
    overrides: dict[str, Any] | None = None
    hardware: dict[str, Any] | None = None
    stop_signal: int | None = None
    final_reason: str = "completed"
    interrupted: TrainingInterrupted | None = None
    original_error: BaseException | None = None
    errors: list[str] = field(default_factory=list)
    policy: Any = None
    act_config: Any = None
    optimizer: Any = None
    scheduler: Any = None
    pre: Any = None
    post: Any = None
    train_dataset: Any = None
    validation_dataset: Any = None
    policy_loader: Any = None
    validation_loader: Any = None
    iterator: Iterator[Any] | None = None
    step: int = 0
    best_step: int | None = None
    best_val: float | None = None
    checkpoints: dict[str, Path] = field(default_factory=dict)
    git_revision: str = "unknown"
    training_date: str = ""
    loaded_backbone: int = 0
    weights_sha256: str = ""
    previous_sigint: Any = None
    previous_sigterm: Any = None


def _create_context(
    config: TrainingConfig,
    allow_synthetic: bool,
    max_steps: int | None,
    *,
    progress: ConsoleProgress | None = None,
    selection: dict[str, Any] | None = None,
    overrides: dict[str, Any] | None = None,
    hardware: dict[str, Any] | None = None,
) -> _TrainingContext:
    config.checkpoint.validate_mode(config.mode_spec.validation)
    if config.mode == "full" and allow_synthetic:
        raise TrainingError("full mode never accepts synthetic source data")
    audit = verify_dataset_manifest(
        config, allow_synthetic=allow_synthetic, require_full=config.mode == "full"
    )
    if audit.dataset is not None:
        config = config.model_copy(update={"dataset": audit.dataset})
    sample_filter = _sample_filter(config, audit)
    model_name = reserve_run_name("act", config.tag, config.checkpoint.root, config.logging.root)
    preferred = config.checkpoint.export[0] if config.checkpoint.export else None
    model_dir = checkpoint_dir(config.checkpoint.root, model_name, preferred)
    logger, log_root = _make_logger(config, model_name)
    context = _TrainingContext(
        config=config,
        audit=audit,
        sample_filter=sample_filter,
        model_name=model_name,
        model_dir=model_dir,
        log_root=log_root,
        logger=logger,
        metrics=MetricsWriter(log_root),
        started=time.monotonic(),
        steps_total=(
            config.mode_spec.steps if max_steps is None else min(config.mode_spec.steps, max_steps)
        ),
        progress=progress,
        selection=selection,
        overrides=overrides,
        hardware=hardware,
        git_revision=git_commit(config.project_root),
        training_date=trained_on(),
    )
    context.previous_sigint = signal.signal(signal.SIGINT, _request_stop(context))
    context.previous_sigterm = signal.signal(signal.SIGTERM, _request_stop(context))
    return context


def _request_stop(context: _TrainingContext):
    def request(signum: int, _frame: object) -> None:
        if context.stop_signal is None:
            context.stop_signal = signum

    return request


def _seed_everything(config: TrainingConfig) -> None:
    import torch

    torch.manual_seed(config.seed)
    np.random.seed(config.seed)
    random.seed(config.seed)
    if torch.cuda.is_available():
        torch.cuda.manual_seed_all(config.seed)
    if config.deterministic:
        torch.use_deterministic_algorithms(True, warn_only=True)


def _prepare_datasets(context: _TrainingContext) -> None:
    config = context.config
    mode = config.mode_spec
    train_episodes = mode.episodes
    if train_episodes is not None:
        if max(train_episodes) >= len(context.audit.train_episodes):
            raise TrainingError("mode episode list is outside the training split")
        train_episodes = tuple(train_episodes)
    validation_episodes = tuple(range(len(context.audit.validation_episodes)))
    context.train_dataset = _dataset(
        config, context.audit.train_root, train_episodes, training=True
    )
    if context.sample_filter is not None:
        if len(context.train_dataset) != context.sample_filter.source_frames:
            raise TrainingError("filtered training dataset size differs from the sample filter")
        if max(context.sample_filter.eligible_indices) >= len(context.train_dataset):
            raise TrainingError("sample filter contains an out-of-range anchor")
    if mode.validation:
        context.validation_dataset = _dataset(
            config, context.audit.validation_root, validation_episodes, training=False
        )


def _prepare_model(context: _TrainingContext) -> None:
    import torch

    config = context.config
    context.policy, context.act_config, context.loaded_backbone, context.weights_sha256 = (
        build_policy(config)
    )
    context.pre, context.post = build_processors(
        config, context.train_dataset, context.act_config
    )
    context.optimizer = torch.optim.AdamW(
        build_optimizer_param_groups(context.policy, config),
        lr=config.lr,
        weight_decay=config.weight_decay,
    )
    context.scheduler = torch.optim.lr_scheduler.ConstantLR(
        context.optimizer, factor=1.0, total_iters=max(1, context.steps_total)
    )


def _visual_augmentation_active(config: Any) -> bool:
    visual_aug = getattr(config, "visual_augmentation", None)
    return bool(
        visual_aug is not None
        and getattr(visual_aug, "enabled", False)
        and getattr(config, "mode", None) == "full"
    )


def _emit_model_ready(context: _TrainingContext) -> None:
    config = context.config
    sample_filter = context.sample_filter
    mode = config.mode_spec
    train_episodes = mode.episodes
    if train_episodes is not None:
        train_episodes = tuple(train_episodes)
    _emit(
        context.logger,
        "training.model_ready",
        batch_size=config.batch_size,
        gradient_accumulation_steps=config.gradient_accumulation_steps,
        effective_batch_size=config.batch_size * config.gradient_accumulation_steps,
        lr=config.lr,
        lr_backbone=(config.lr if config.lr_backbone is None else config.lr_backbone),
        visual_augmentation_enabled=config.visual_augmentation.enabled,
        visual_augmentation_active=_visual_augmentation_active(config),
        loaded_backbone_tensors=context.loaded_backbone,
        weights_sha256=context.weights_sha256,
        train_frames=len(context.train_dataset),
        train_source_frames=len(context.train_dataset),
        train_eligible_frames=(
            len(context.train_dataset)
            if sample_filter is None
            else len(sample_filter.eligible_indices)
        ),
        train_excluded_frames=(0 if sample_filter is None else sample_filter.excluded_frames),
        sample_filter_digest=("" if sample_filter is None else sample_filter.digest),
        sample_filter_sha256=("" if sample_filter is None else sample_filter.source_sha256),
        validation_frames=(
            0 if context.validation_dataset is None else len(context.validation_dataset)
        ),
        train_episodes=len(context.audit.train_episodes)
        if train_episodes is None
        else len(train_episodes),
        validation_episodes=(
            0 if context.validation_dataset is None else len(context.audit.validation_episodes)
        ),
        parameters=sum(parameter.numel() for parameter in context.policy.parameters()),
    )


def _prepare_training_context(context: _TrainingContext) -> None:
    config = context.config
    if context.progress is not None:
        context.progress.message(f"模型目录：{context.model_dir}")
        context.progress.phase("初始化模型和数据")
    _seed_everything(config)
    _prepare_datasets(context)
    _prepare_model(context)
    _emit_model_ready(context)
    context.policy_loader = _loader(
        context.train_dataset,
        config,
        training=True,
        indices=(None if context.sample_filter is None else context.sample_filter.eligible_indices),
    )
    if context.validation_dataset is not None:
        context.validation_loader = _loader(context.validation_dataset, config, training=False)
    context.iterator = iter(context.policy_loader)
    context.policy.train()
    if context.progress is not None:
        context.progress.phase("训练", context.steps_total, unit="step", initial=context.step)


def _signal_reason(context: _TrainingContext) -> TrainingInterrupted:
    reason = "sigterm" if context.stop_signal == signal.SIGTERM else "sigint"
    return TrainingInterrupted(reason)


_MAX_AMP_OVERFLOW_SKIPS = 32


def _amp_settings(config: TrainingConfig) -> tuple[bool, Any, Any]:
    import torch

    enabled = bool(
        config.use_amp and config.device.startswith("cuda") and torch.cuda.is_available()
    )
    dtype = torch.bfloat16 if config.amp_dtype == "bfloat16" else torch.float16
    scaler = torch.amp.GradScaler("cuda", enabled=enabled and config.amp_dtype == "float16")
    return enabled, dtype, scaler


def _train_step(context: _TrainingContext, amp: tuple[bool, Any, Any]) -> dict[str, Any]:
    import torch

    config = context.config
    accum = int(config.gradient_accumulation_steps)
    amp_enabled, amp_dtype, scaler = amp
    scaler_enabled = bool(scaler.is_enabled())
    overflow_skips = 0
    while True:
        if context.stop_signal is not None:
            raise _signal_reason(context)
        step_started = time.monotonic()
        context.optimizer.zero_grad(set_to_none=True)
        loss_sum = 0.0
        l1_sum = 0.0
        kl_sum = 0.0
        for _ in range(accum):
            if context.stop_signal is not None:
                raise _signal_reason(context)
            try:
                batch = next(context.iterator)
            except StopIteration:
                context.iterator = iter(context.policy_loader)
                batch = next(context.iterator)
            if _visual_augmentation_active(config):
                batch = _augment_visual_batch(
                    batch,
                    config.visual_augmentation,
                    device=getattr(config, "device", None),
                )
            processed = _process_batch(context.pre, batch, _sample_keys(config))
            with torch.amp.autocast(device_type="cuda", dtype=amp_dtype, enabled=amp_enabled):
                loss, loss_metrics = context.policy.forward(processed)
            if not torch.isfinite(loss):
                raise TrainingError(f"non-finite training loss at step {context.step}")
            backward_loss = loss if accum == 1 else loss / accum
            scaler.scale(backward_loss).backward()
            loss_sum += float(loss.detach().cpu())
            l1_sum += float(loss_metrics.get("l1_loss", 0.0))
            kl_sum += float(loss_metrics.get("kld_loss", 0.0))
        scaler.unscale_(context.optimizer)
        grad_norm = torch.nn.utils.clip_grad_norm_(
            context.policy.parameters(), config.grad_clip_norm
        )
        grad_finite = bool(torch.isfinite(grad_norm))
        if not grad_finite and not scaler_enabled:
            raise TrainingError(f"non-finite gradient norm at step {context.step}")
        scale_before = scaler.get_scale() if scaler_enabled else 0.0
        scaler.step(context.optimizer)
        scaler.update()
        if scaler_enabled and scaler.get_scale() < scale_before:
            overflow_skips += 1
            if overflow_skips >= _MAX_AMP_OVERFLOW_SKIPS:
                raise TrainingError(
                    f"non-finite gradient norm at step {context.step} "
                    f"after {overflow_skips} consecutive GradScaler backoffs"
                )
            continue
        if not grad_finite:
            raise TrainingError(f"non-finite gradient norm at step {context.step}")
        context.scheduler.step()
        context.step += 1
        if context.stop_signal is not None:
            raise _signal_reason(context)
        return {
            "loss": loss_sum / accum,
            "l1_loss": l1_sum / accum,
            "kl_loss": kl_sum / accum,
            "grad_norm": float(grad_norm.detach().cpu()),
            "step_seconds": time.monotonic() - step_started,
        }


def _step_row(context: _TrainingContext, metrics: dict[str, Any]) -> dict[str, Any]:
    import torch

    vram_alloc = vram_reserved = 0.0
    if torch.cuda.is_available():
        vram_alloc = torch.cuda.max_memory_allocated() / (1024 * 1024)
        vram_reserved = torch.cuda.max_memory_reserved() / (1024 * 1024)
    return {
        "step": context.step,
        "phase": "train",
        "unit": "step",
        **metrics,
        "lr": float(context.optimizer.param_groups[0]["lr"]),
        "elapsed_seconds": time.monotonic() - context.started,
        "vram_allocated_mb": vram_alloc,
        "vram_reserved_mb": vram_reserved,
    }


def _training_args(context: _TrainingContext, *, kind: str, step: int) -> dict[str, Any]:
    config = context.config
    selection = context.selection or {}
    model_values = config.model.model_dump(mode="json")
    model_values.pop("weights_path", None)
    training_values = {
        "batch_size": config.batch_size,
        "gradient_accumulation_steps": config.gradient_accumulation_steps,
        "effective_batch_size": config.batch_size * config.gradient_accumulation_steps,
        "num_workers": config.num_workers,
        "pin_memory": config.pin_memory,
        "prefetch_factor": config.prefetch_factor,
        "use_amp": config.use_amp,
        "amp_dtype": config.amp_dtype,
        "lr": config.lr,
        "lr_backbone": config.lr_backbone,
        "weight_decay": config.weight_decay,
        "grad_clip_norm": config.grad_clip_norm,
        "log_every_steps": config.log_every_steps,
        "val_every_steps": config.val_every_steps,
        "val_batches": config.val_batches,
        "deterministic": config.deterministic,
        "visual_augmentation": config.visual_augmentation.model_dump(mode="json"),
    }
    payload = {
        "model_name": "act",
        "trained_at": context.training_date,
        "trained_on": context.training_date,
        "tag": config.tag,
        "dataset_name": context.audit.dataset_name,
        "dataset_manifest_sha256": context.audit.manifest_sha256,
        "cameras": list(config.dataset.camera_names),
        "fps": config.dataset.fps,
        "chunk_size": config.dataset.chunk_size,
        "sample_filter": context.sample_filter.summary() if context.sample_filter else "disabled",
        "checkpoint_kind": kind,
        "saved_step": step,
        "parent_model_digest": context.weights_sha256 or None,
        "parent_model_kind": "backbone" if context.weights_sha256 else None,
        "git_commit": context.git_revision,
        "robot": selection.get("robot", ""),
        "task": selection.get("task", ""),
        "mode": config.mode,
        "seed": config.seed,
        "steps_completed": context.step,
        "best_step": context.best_step,
        "best_val_l1": context.best_val,
        "elapsed_seconds": time.monotonic() - context.started,
        "dataset_root": str(config.data_root),
        "model_hyperparameters": model_values,
        "training_hyperparameters": training_values,
    }
    if context.hardware is not None:
        payload["hardware_profile"] = context.hardware
    return payload


def _schema(context: _TrainingContext) -> tuple[dict, dict]:
    profile = json.loads(context.config.dataset.profile_path.read_text(encoding="utf-8"))
    return build_schema(context.config, profile)


def _save_model(context: _TrainingContext, *, kind: str, step: int) -> None:
    if context.policy is None or context.act_config is None:
        return
    if context.progress is not None:
        context.progress.detail("保存 model.safetensors")
    observation, action = _schema(context)
    component = context.config.checkpoint.component(kind, step)
    target = checkpoint_dir(context.config.checkpoint.root, context.model_name, component)
    save_model_package(
        target,
        policy=context.policy,
        act_config=context.act_config,
        dataset_root=context.config.data_root,
        step=step,
        synthetic=context.audit.synthetic,
        config_sha256=context.config.sha256,
        observation_schema=observation,
        action_schema=action,
        training_args=_training_args(context, kind=component if kind == "step" else kind, step=step),
    )
    context.checkpoints[component if kind == "step" else kind] = target
    _emit(context.logger, "training.model", path=str(target), step=step, checkpoint_kind=kind)


def _maybe_validate(context: _TrainingContext) -> None:
    config = context.config
    if context.validation_dataset is None:
        return
    if not (context.step % config.val_every_steps == 0 or context.step == context.steps_total):
        return
    validation = _validation(
        context.policy,
        context.pre,
        context.validation_dataset,
        config,
        max_batches=config.val_batches,
        progress=context.progress,
        data_loader=context.validation_loader,
    )
    validation.update({"step": context.step, "phase": "validation", "unit": "step"})
    context.metrics.write(validation)
    _emit(context.logger, "training.validation", **validation)
    if context.best_val is None or validation["val_l1"] < context.best_val:
        context.best_val = validation["val_l1"]
        context.best_step = context.step
        if not config.checkpoint.export or "best" in config.checkpoint.export:
            _save_model(context, kind="best", step=context.step)


def _run_training_steps(context: _TrainingContext) -> None:
    config = context.config
    amp = _amp_settings(config)
    while context.step < context.steps_total:
        metrics = _train_step(context, amp)
        if context.progress is not None:
            context.progress.update(context.step, detail=f"loss={metrics['loss']:.5f}")
        if context.step % config.log_every_steps == 0 or context.step == 1:
            row = _step_row(context, metrics)
            context.metrics.write(row)
            _emit(context.logger, "training.step", **row)
        _maybe_validate(context)
        if config.checkpoint.periodic(context.step):
            _save_model(context, kind="step", step=context.step)
        if context.progress is not None:
            detail = f"loss={metrics['loss']:.5f}"
            if context.best_val is not None:
                detail += f" · best_val={context.best_val:.5f}"
            context.progress.detail(detail)
    if context.stop_signal is not None and context.final_reason == "completed":
        raise _signal_reason(context)


def _close_logging(context: _TrainingContext) -> None:
    event_reason = "failed" if context.errors else context.final_reason
    if context.original_error is not None:
        try:
            context.logger.emit(
                "training.exception",
                level="ERROR",
                exception=context.original_error,
                fields={"reason": context.final_reason, "step": context.step},
            )
        except BaseException as error:
            context.errors.append(f"exception event failed: {type(error).__name__}: {error}")
    else:
        try:
            _emit(
                context.logger,
                "training.end",
                reason=event_reason,
                step=context.step,
            )
        except BaseException as error:
            context.errors.append(f"training.end event failed: {type(error).__name__}: {error}")
    try:
        context.logger.close()
    except BaseException as error:
        context.errors.append(f"logger close failed: {type(error).__name__}: {error}")


def _peak_vram() -> tuple[float, float]:
    import torch

    if not torch.cuda.is_available():
        return 0.0, 0.0
    return (
        torch.cuda.max_memory_allocated() / (1024 * 1024),
        torch.cuda.max_memory_reserved() / (1024 * 1024),
    )


def _report_payload(context: _TrainingContext) -> dict[str, Any]:
    config = context.config
    reason = "failed" if context.errors else context.final_reason
    peak_alloc, peak_reserved = _peak_vram()
    report = build_report(
        config=config,
        audit=context.audit,
        model_name=context.model_name,
        model_dir=context.model_dir,
        reason=reason,
        step=context.step,
        steps_total=context.steps_total,
        device=config.device,
        policy=context.policy,
        loaded_backbone=context.loaded_backbone,
        started=context.started,
        best_step=context.best_step,
        best_val=context.best_val,
        errors=context.errors,
        peak_alloc=peak_alloc,
        peak_reserved=peak_reserved,
        sample_filter=context.sample_filter,
        weights_sha256=context.weights_sha256,
        selection=context.selection,
        overrides=context.overrides,
    )

    report["checkpoints"] = {name: str(path) for name, path in context.checkpoints.items()}
    report["batch_size"] = config.batch_size
    report["gradient_accumulation_steps"] = config.gradient_accumulation_steps
    report["effective_batch_size"] = config.batch_size * config.gradient_accumulation_steps
    if context.hardware is not None:
        report["hardware_profile"] = context.hardware
    return report


def _write_report(context: _TrainingContext, report: dict[str, Any]) -> None:
    try:
        payload = json.dumps(report, indent=2, allow_nan=False, default=str) + "\n"
        (context.log_root / "training_report.json").write_text(payload, encoding="utf-8")
    except BaseException as error:
        context.errors.append(f"training report write failed: {type(error).__name__}: {error}")


def _restore_signals(context: _TrainingContext) -> None:
    signal.signal(signal.SIGINT, context.previous_sigint)
    signal.signal(signal.SIGTERM, context.previous_sigterm)


def _save_final_model(context: _TrainingContext) -> None:
    if context.final_reason == "failed" or context.policy is None or context.act_config is None:
        return
    requested = context.config.checkpoint.export
    try:
        if "last" in requested or (not requested and "best" not in context.checkpoints):
            _save_model(context, kind="last", step=context.step)
        if "best" in requested and "best" not in context.checkpoints and context.final_reason == "completed":
            raise TrainingError("checkpoint.export best was requested but no validation result was produced")
    except BaseException as error:
        context.errors.append(f"model save failed: {type(error).__name__}: {error}")
    for name in (*requested, "best", "last", *context.checkpoints):
        if name in context.checkpoints:
            context.model_dir = context.checkpoints[name]
            break


def _finalize_training(context: _TrainingContext) -> dict[str, Any]:
    _save_final_model(context)
    _close_logging(context)
    report = _report_payload(context)
    _write_report(context, report)
    _restore_signals(context)
    return report


def _raise_training_outcome(context: _TrainingContext, report: dict[str, Any]) -> None:
    if context.errors:
        message = "; ".join(context.errors)
        if context.original_error is not None:
            context.original_error.add_note(message)
            raise context.original_error
        raise TrainingError(message)
    if context.original_error is not None:
        raise context.original_error
    if context.interrupted is not None:
        raise context.interrupted


def train(
    config: Any,
    *,
    allow_synthetic: bool = False,
    max_steps: int | None = None,
    progress: ConsoleProgress | None = None,
    selection: dict[str, Any] | None = None,
    overrides: dict[str, Any] | None = None,
    hardware: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Run one mode and export standalone policy packages."""
    context: _TrainingContext = _create_context(
        config,
        allow_synthetic,
        max_steps,
        progress=progress,
        selection=selection,
        overrides=overrides,
        hardware=hardware,
    )
    try:
        _prepare_training_context(context)
        _run_training_steps(context)
    except TrainingInterrupted as error:
        context.final_reason = f"{error.reason}_save_requested"
        context.interrupted = error
    except BaseException as error:
        context.final_reason = "failed"
        context.original_error = error
    finally:
        if progress is not None:
            progress.phase("保存模型与训练报告")
        report = _finalize_training(context)
    _raise_training_outcome(context, report)
    return report


__all__ = [
    "DatasetAudit",
    "TrainingError",
    "TrainingInterrupted",
    "_TrainingContext",
    "_create_context",
    "_finalize_training",
    "_prepare_training_context",
    "_raise_training_outcome",
    "_run_training_steps",
    "build_act_config",
    "build_policy",
    "build_processors",
    "build_report",
    "masked_l1",
    "train",
    "verify_dataset_manifest",
]
