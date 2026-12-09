"""Public command line for dataset conversion and offline ACT / Pi05 training."""

from __future__ import annotations

import argparse
import contextlib
import json
import os
import sys
import time
from collections.abc import Sequence
from pathlib import Path

from robot_contracts.hardware import (
    HARDWARE_CHOICES,
    GpuInfo,
    ResolvedHardwareOverride,
    detect_hardware,
    format_environment_summary,
    resolve_training_hardware,
)
from robot_contracts.project_paths import dataset_name, named_dataset_root, project_path
from robot_dataset_io.errors import ExportError

from .config import (
    ConfigError,
    load_dataset_config,
    load_training_config,
    normalize_act_recipe,
    normalize_dataset_recipe,
    parse_dataset_config,
    parse_training_config,
)
from .console_progress import OperatorConsole
from .dataset import convert
from .dataset.sample_filter import FilterError
from .scenario import (
    ScenarioSelectionError,
    artifact_paths,
    check_dataset_recipe_consistency,
    check_profile_consistency,
    select_scenario,
)
from .training.support import TrainingError
from .training.versioning import validate_tag


def _default_root() -> Path:
    root = os.environ.get("PROJECT_ROOT")
    return Path(root) if root else Path(__file__).resolve().parents[4]


def _print(value: object) -> None:
    print(json.dumps(value, indent=2, sort_keys=True, default=str))


def _timestamped_log(directory: Path, prefix: str) -> Path:
    stamp = time.strftime("%Y%m%d_%H%M%S")
    candidate = directory / f"{prefix}_{stamp}.log"
    if not candidate.exists():
        return candidate
    suffix = 2
    while (directory / f"{prefix}_{stamp}_{suffix}.log").exists():
        suffix += 1
    return directory / f"{prefix}_{stamp}_{suffix}.log"


def _add_selection_arguments(parser: argparse.ArgumentParser) -> None:
    """Every command needs one explicit recipe source; there is no default."""
    parser.add_argument("--config", type=Path, default=None, help="direct recipe path")
    parser.add_argument("--variant", help="overlay name or path for the bound scenario recipe")
    parser.add_argument(
        "--robot", help="robot id under <shared-root>/scenarios/<robot>/<backend>/<task>/"
    )
    parser.add_argument(
        "--backend", help="backend id under <shared-root>/scenarios/<robot>/<backend>/<task>/"
    )
    parser.add_argument("--task", help="task id for --robot/--backend")
    parser.add_argument("--policy-family", choices=("act", "pi05"), default="act")
    parser.add_argument(
        "--shared-root", type=Path, default=None, help="shared tree containing scenarios/"
    )


def _dataset_argument(value: str) -> str:
    try:
        return dataset_name(value)
    except ValueError as error:
        raise argparse.ArgumentTypeError(str(error)) from error


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--project-root", type=Path, default=_default_root())
    parser.add_argument("--debug", action="store_true", help="show a traceback on failure")
    sub = parser.add_subparsers(dest="command", required=True)

    convert_parser = sub.add_parser(
        "convert", help="convert accepted exports to independent train/validation datasets"
    )
    _add_selection_arguments(convert_parser)
    convert_parser.add_argument("--select", type=Path, default=None, help="campaign select JSON")
    convert_target = convert_parser.add_mutually_exclusive_group()
    convert_target.add_argument("--dataset", type=_dataset_argument, help="named dataset slot (default: base)")
    convert_target.add_argument(
        "--output-root", type=Path,
        help="explicit dataset output directory",
    )
    convert_parser.add_argument(
        "--replace", action="store_true", help="replace our own incomplete output"
    )
    convert_parser.add_argument(
        "--synthetic",
        action="store_true",
        help="test fixture only; recorded as synthetic and never claims formal data",
    )

    train_parser = sub.add_parser("train", help="run ACT or Pi05 smoke/overfit/full training")
    _add_selection_arguments(train_parser)
    train_parser.add_argument("--mode", choices=("smoke", "overfit", "full"), default=None)
    train_parser.add_argument("--max-steps", type=int, default=None)
    train_target = train_parser.add_mutually_exclusive_group()
    train_target.add_argument("--dataset", type=_dataset_argument, help="named dataset slot (default: base)")
    train_target.add_argument("--data-root", type=Path, default=None)
    train_parser.add_argument("--tag", help="safe experiment label used in the model directory name")
    sample_filter = train_parser.add_mutually_exclusive_group()
    sample_filter.add_argument(
        "--sample-filter", type=Path, help="ACT full: override the anchor filter rule YAML"
    )
    sample_filter.add_argument(
        "--no-sample-filter", action="store_true", help="ACT: disable the configured anchor filter"
    )
    train_parser.add_argument("--allow-synthetic", action="store_true")
    train_parser.add_argument(
        "--preflight-only",
        action="store_true",
        help="Pi05 only: verify local sources and disjoint splits without training",
    )
    train_parser.add_argument(
        "--audit-raw-recordings",
        action="store_true",
        help="Pi05 preflight only: recheck original local recordings against the pinned receipt",
    )
    train_parser.add_argument(
        "--visual-augment",
        action=argparse.BooleanOptionalAction,
        default=None,
        help="override configured visual augmentation",
    )
    train_parser.add_argument(
        "--hardware",
        choices=HARDWARE_CHOICES,
        default=None,
        help="in-memory orthogonal hardware resource profile override (auto or profile name)",
    )

    for command_parser in (convert_parser, train_parser):
        command_parser.add_argument(
            "--progress",
            action=argparse.BooleanOptionalAction,
            default=False,
            help="show concise operator progress and send detailed output to a log file",
        )
        command_parser.add_argument("--log-file", type=Path, help="detail log with --progress")

    return parser


def _target(args: argparse.Namespace) -> tuple[str, str, str] | None:
    if args.robot is None and args.backend is None and args.task is None:
        return None
    if args.robot is None or args.backend is None or args.task is None:
        raise ScenarioSelectionError("--robot, --backend, and --task must be passed together")
    if args.config is not None:
        raise ScenarioSelectionError("--config cannot be combined with --robot/--backend/--task")
    return args.robot, args.backend, args.task


def _training_config(
    args: argparse.Namespace,
    config_path: Path,
    selection: object | None = None,
    *,
    variant_document: dict | None = None,
) -> object:
    config = (
        load_training_config(config_path, args.project_root)
        if variant_document is None
        else parse_training_config(
            variant_document, project_root=args.project_root, source=config_path, expanded=True
        )
    )
    updates: dict[str, object] = {}
    if getattr(args, "mode", None):
        updates["mode"] = args.mode
    name = getattr(args, "dataset", None)
    explicit_root = getattr(args, "data_root", None)
    if selection is not None:
        paths = artifact_paths(
            selection.robot, selection.backend, selection.task, args.project_root
        )
        if explicit_root is None:
            chosen = name if name is not None else config.dataset.dataset_name
            updates.update(
                data_root=named_dataset_root(paths["dataset"], chosen),
                selected_dataset_name=chosen,
            )
        updates["cache_root"] = paths["cache"]
        updates["checkpoint"] = config.checkpoint.model_copy(update={"root": paths["models"]})
        updates["logging"] = config.logging.model_copy(update={"root": paths["training_logs"]})
    elif name is not None:
        updates.update(
            data_root=named_dataset_root(config.data_root.parent, name),
            selected_dataset_name=name,
        )
    if explicit_root is not None:
        updates["data_root"] = project_path(explicit_root, args.project_root)
    if getattr(args, "visual_augment", None) is not None:
        updates["visual_augmentation"] = config.visual_augmentation.model_copy(
            update={"enabled": bool(args.visual_augment)}
        )
    if getattr(args, "tag", None) is not None:
        updates["tag"] = validate_tag(args.tag)
    if getattr(args, "no_sample_filter", False):
        updates["sample_filter"] = None
    if getattr(args, "sample_filter", None) is not None:
        if updates.get("mode", config.mode) != "full":
            raise ValueError("--sample-filter is only applied in ACT full mode")
        updates["sample_filter"] = project_path(args.sample_filter, args.project_root)
    return config.model_copy(update=updates)


def _resolve(path: Path, root: Path) -> Path:
    return project_path(path, root)


def _learning_selection(args: argparse.Namespace, root: Path, *, recipe_field: str):
    """Return the real recipe path and the robot/backend/task provenance (or None)."""
    target = _target(args)
    if target is not None:
        selection = select_scenario(
            robot=target[0],
            backend=target[1],
            task=target[2],
            recipe_field=recipe_field,
            stage="learning",
            project_root=root,
            policy_family=args.policy_family,
            shared_root=args.shared_root,
        )
        return selection.recipe_path, selection
    if args.shared_root is not None:
        raise ScenarioSelectionError("--shared-root requires --robot/--backend/--task")
    if args.variant is not None:
        raise ScenarioSelectionError("--variant requires --robot/--backend/--task")
    if args.config is None:
        raise ScenarioSelectionError("either --robot/--backend/--task or --config is required")
    return _resolve(args.config, root), None


def _variant_recipe(args, root, baseline, selection, normalize, *, overlay_fields=None):
    if args.variant is None:
        return None, None
    from robot_contracts.recipe_variants import load_variant_recipe

    paths = artifact_paths(selection.robot, selection.backend, selection.task, root)
    return load_variant_recipe(
        baseline,
        args.variant,
        project_root=root,
        source_roots=(selection.resolved.root, *selection.resolved.source_roots),
        debug_recipes=paths["cache"].parent / "recipes",
        normalize=lambda document, directory: normalize(document, directory, root),
        overlay_fields=overlay_fields,
    )


def _check_selection(
    selection, *, profile_path: Path, dataset_config_path: Path | None = None
) -> None:
    if selection is None:
        return
    check_profile_consistency(selection, profile_path)
    if dataset_config_path is not None:
        check_dataset_recipe_consistency(selection, dataset_config_path)


def _selection_manifest(
    selection, *, dataset_recipe: bool = False, variant: dict | None = None, config=None
) -> dict | None:
    if selection is None:
        return None
    result = selection.summary(include_dataset_recipe=dataset_recipe)
    if variant is not None:
        result["recipe_variant"] = variant
        if config is not None:
            result["effective_config"] = config.model_dump(mode="json")
    return result


def _torch_gpu_probe() -> GpuInfo | None:
    try:
        import torch
    except ImportError:
        return None
    if not torch.cuda.is_available():
        return None
    index = torch.cuda.current_device()
    props = torch.cuda.get_device_properties(index)
    total_mib = int(props.total_memory // (1024 * 1024))
    try:
        free_bytes, total_bytes = torch.cuda.mem_get_info(index)
        free_mib = int(free_bytes // (1024 * 1024))
        total_mib = int(total_bytes // (1024 * 1024))
    except RuntimeError:
        free_mib = total_mib
    return GpuInfo(
        name=props.name,
        memory_total_mib=total_mib,
        memory_free_mib=free_mib,
        compute_major=int(props.major),
        compute_minor=int(props.minor),
    )


def _resolve_hardware_override(
    spec: str | None,
    *,
    family: str,
    base_batch_size: int,
    base_grad_accum: int,
    allow_torch_fallback: bool = True,
) -> ResolvedHardwareOverride | None:
    if spec is None:
        return None
    snapshot = detect_hardware()
    if allow_torch_fallback and snapshot.gpu is None and snapshot.gpu_query_failed:
        snapshot = detect_hardware(gpu_probe=_torch_gpu_probe)
    return resolve_training_hardware(
        spec,
        family=family,  # type: ignore[arg-type]
        base_batch_size=base_batch_size,
        base_grad_accum=base_grad_accum,
        snapshot=snapshot,
    )


def _training_overrides(args: argparse.Namespace, root: Path) -> dict[str, object]:
    overrides: dict[str, object] = {}
    if getattr(args, "mode", None) is not None:
        overrides["mode"] = args.mode
    if getattr(args, "max_steps", None) is not None:
        overrides["max_steps"] = args.max_steps
    if getattr(args, "data_root", None) is not None:
        overrides["data_root"] = str(_resolve(args.data_root, root))
    if getattr(args, "dataset", None) is not None:
        overrides["dataset"] = args.dataset
    if getattr(args, "allow_synthetic", False):
        overrides["allow_synthetic"] = True
    if getattr(args, "visual_augment", None) is not None:
        overrides["visual_augment"] = bool(args.visual_augment)
    if getattr(args, "hardware", None) is not None:
        overrides["hardware"] = args.hardware
    if getattr(args, "tag", None) is not None:
        overrides["tag"] = args.tag
    if getattr(args, "no_sample_filter", False):
        overrides["sample_filter"] = None
    if getattr(args, "sample_filter", None) is not None:
        overrides["sample_filter"] = str(_resolve(args.sample_filter, root))
    return overrides


def _operator_console(args, title, settings, default_log):
    if not args.progress:
        return contextlib.nullcontext(None)
    path = args.log_file or default_log
    return OperatorConsole(_resolve(path, args.project_root), title, settings)


def _print_effective_config(
    title: str,
    config_path: Path,
    selection: object,
    config: object,
    *,
    variant: dict | None = None,
    hardware: ResolvedHardwareOverride | None = None,
) -> None:
    del config
    print(f"=== {title} ===", flush=True)
    if selection is not None:
        print(
            f"方案:            {selection.robot}/{selection.backend}/{selection.task}",
            flush=True,
        )
        print(f"Binding 文件:    {selection.resolved.path}", flush=True)
    print(f"配置文件路径:    {config_path}", flush=True)
    if variant is not None:
        print(f"变体配置路径:    {variant['variant']['path']}", flush=True)
    if hardware is not None:
        print(
            f"硬件档位:        {hardware.profile_name}（请求: {hardware.requested}）",
            flush=True,
        )
        print(
            f"硬件探测:        {format_environment_summary(hardware.snapshot)}",
            flush=True,
        )
        for hint in hardware.hints:
            print(f"资源提示:        {hint}", flush=True)
    print("=" * (len(title) + 8), flush=True)


def _write_effective_config_log(log_path: Path, config: object) -> None:
    log_path.parent.mkdir(parents=True, exist_ok=True)
    payload = json.dumps(config.model_dump(mode="json"), indent=2, ensure_ascii=False)
    with log_path.open("a", encoding="utf-8") as stream:
        stream.write("--- 展开后有效配置快照 ---\n")
        stream.write(payload + "\n")
        stream.write("--------------------------\n")


def _logs_root(args: argparse.Namespace, root: Path) -> Path:
    target = _target(args)
    if target is not None:
        return artifact_paths(target[0], target[1], target[2], root)["logs"]
    return project_path(Path("output") / "_direct" / "logs", root)


def _command_convert(args: argparse.Namespace, root: Path) -> int:
    config_path, selection = _learning_selection(args, root, recipe_field="dataset")
    overlay_fields: set[str] = set()
    document, variant = _variant_recipe(
        args, root, config_path, selection, normalize_dataset_recipe, overlay_fields=overlay_fields
    )
    config = (
        load_dataset_config(config_path, root)
        if document is None else parse_dataset_config(document, root)
    )
    _check_selection(selection, profile_path=config.profile_path)
    changes: dict[str, object] = {}
    overrides: dict[str, object] = {}
    name = args.dataset if args.dataset is not None else config.dataset_name
    if selection is not None:
        paths = artifact_paths(selection.robot, selection.backend, selection.task, root)
        changes["cache_root"] = paths["cache"]
        if "sources" not in overlay_fields:
            changes["sources"] = (
                config.sources[0].model_copy(update={"select": paths["select"]}), *config.sources[1:]
            )
        if args.output_root is None:
            changes["output_root"] = named_dataset_root(paths["dataset"], name)
    elif args.dataset is not None:
        changes["output_root"] = named_dataset_root(config.output_root.parent, name)
    if args.dataset is not None:
        changes["dataset_name"] = name
        overrides["dataset"] = name
    if args.select is not None:
        if len(config.sources) != 1:
            raise ValueError("--select cannot replace a multi-source dataset recipe")
        selected = _resolve(args.select, root)
        changes["sources"] = (config.sources[0].model_copy(update={"select": selected}),)
        overrides["select"] = str(selected)
    if args.output_root is not None:
        changes["output_root"] = _resolve(args.output_root, root)
        overrides["output_root"] = str(changes["output_root"])
    if args.replace:
        overrides["replace"] = True
    if args.synthetic:
        overrides["synthetic"] = True
    if changes:
        config = config.model_copy(update=changes)
    split_text = (
        f"验证哈希阈值 {config.validation_percent}%；种子 {config.split_seed}；"
        f"固定验证 {len(config.pinned_validation_ids)} 条"
    )
    settings = [
        *(f"清单（{source.source_domain}）：{source.select}" for source in config.sources),
        f"输出：{config.output_root}",
        (
            f"{split_text}；{config.fps} Hz；"
            f"{len(config.camera_names)} 路 {config.camera_width}×{config.camera_height} RGB"
        ),
    ]
    default_log = _timestamped_log(_logs_root(args, root) / "convert", "convert")
    if args.progress:
        _print_effective_config(
            "数据转换配置与详细参数", config_path, selection, config, variant=variant
        )
        _write_effective_config_log(_resolve(args.log_file or default_log, root), config)
    with _operator_console(args, "数据转换配置", settings, default_log) as console:
        manifest = convert(
            select_path=config.select_path if len(config.sources) == 1 else None,
            config=config,
            config_path=config_path,
            replace=args.replace,
            synthetic=args.synthetic,
            progress=None if console is None else console.progress,
            selection=_selection_manifest(selection, variant=variant, config=config),
            overrides=overrides or None,
        )
    if args.progress:
        splits = manifest["splits"]
        print(
            f"转换完成：训练 {splits['training']['episode_count']} 条 / "
            f"{splits['training']['frame_count']} 帧；"
            f"验证 {splits['validation']['episode_count']} 条 / "
            f"{splits['validation']['frame_count']} 帧"
        )
        print(f"数据集：{config.output_root}")
        return 0
    _print(
        {
            "status": manifest["status"],
            "synthetic": manifest["synthetic"],
            "output_root": str(config.output_root),
            "training_episodes": manifest["splits"]["training"]["episode_count"],
            "validation_episodes": manifest["splits"]["validation"]["episode_count"],
            "training_frames": manifest["splits"]["training"]["frame_count"],
            "validation_frames": manifest["splits"]["validation"]["frame_count"],
            "manifest": str(config.output_root / "manifest.json"),
        }
    )
    return 0


def _command_train(args: argparse.Namespace, root: Path) -> int:
    if args.audit_raw_recordings and (args.policy_family != "pi05" or not args.preflight_only):
        raise ValueError("--audit-raw-recordings requires Pi05 --preflight-only")
    if args.policy_family == "pi05":
        if args.sample_filter is not None or args.no_sample_filter:
            raise ValueError("--sample-filter and --no-sample-filter are ACT-only; Pi05 does not use anchor filtering")
        return _command_train_pi05(args, root)
    if args.preflight_only:
        raise ValueError("--preflight-only requires --policy-family pi05")
    from .training.engine import train

    config_path, selection = _learning_selection(args, root, recipe_field="training")
    document, variant = _variant_recipe(args, root, config_path, selection, normalize_act_recipe)
    config = _training_config(args, config_path, selection, variant_document=document)
    hardware = _resolve_hardware_override(
        args.hardware,
        family="act",
        base_batch_size=config.batch_size,
        base_grad_accum=config.gradient_accumulation_steps,
    )
    if hardware is not None:
        config = config.model_copy(update=hardware.overrides)
    config.checkpoint.validate_mode(config.mode_spec.validation)
    _check_selection(
        selection,
        profile_path=config.dataset.profile_path,
        dataset_config_path=config.dataset_config_path,
    )
    steps = (
        config.mode_spec.steps
        if args.max_steps is None
        else min(config.mode_spec.steps, args.max_steps)
    )
    eff_batch = config.batch_size * config.gradient_accumulation_steps
    batch_text = (
        f"{config.batch_size}×{config.gradient_accumulation_steps}={eff_batch}"
        if config.gradient_accumulation_steps > 1
        else str(config.batch_size)
    )
    settings = [
        f"模式：{config.mode}；设备：{config.device}；目标：{steps} step；"
        f"batch：{batch_text}",
        f"学习率：{config.lr:g}；AMP：{config.amp_dtype if config.use_amp else '关闭'}；"
        f"数据 worker：{config.num_workers}（prefetch={config.prefetch_factor}，"
        f"pin_memory={'开' if config.pin_memory else '关'}）",
        *(
            [f"硬件档位：{hardware.profile_name}（请求：{hardware.requested}）"]
            if hardware is not None
            else []
        ),
        (
            f"视觉增强：{'开启' if config.visual_augmentation.enabled else '关闭'}"
            "（仅 full 生效；"
            f"camera_dropout_prob={config.visual_augmentation.camera_dropout_prob:g}）"
        ),
        f"数据集：{config.data_root}",
        f"模型目录：{config.checkpoint.root}",
        f"验证：每 {config.val_every_steps} step",
    ]
    default_log = _timestamped_log(config.logging.root / "_console", "train")
    if args.progress:
        _print_effective_config(
            "ACT 训练配置与详细参数",
            config_path,
            selection,
            config,
            variant=variant,
            hardware=hardware,
        )
        _write_effective_config_log(_resolve(args.log_file or default_log, root), config)
    with _operator_console(args, "ACT 训练配置", settings, default_log) as console:
        if console is not None:
            console.progress.phase("校验训练数据")
        report = train(
            config,
            allow_synthetic=args.allow_synthetic,
            max_steps=args.max_steps,
            progress=None if console is None else console.progress,
            selection=_selection_manifest(
                selection, dataset_recipe=True, variant=variant, config=config
            ),
            overrides=_training_overrides(args, root) or None,
            hardware=None if hardware is None else hardware.to_record(),
        )
    if args.progress:
        val_l1 = report.get("best_val_l1")
        val_text = f"{val_l1:.6f}" if isinstance(val_l1, (int, float)) else "-"
        print(
            f"训练结束：{report['reason']}；{report['steps']}/{steps} step；"
            f"best_val_l1={val_text}；用时 {report['duration_seconds']:.1f}s"
        )
        print(f"model_dir: {report['model_dir']}")
        return 0
    _print(
        {
            "status": report["reason"],
            "model_name": report["model_name"],
            "mode": report["mode"],
            "steps": report["steps"],
            "device": report["device"],
            "best_step": report["best_step"],
            "best_val_l1": report["best_val_l1"],
            "duration_seconds": report["duration_seconds"],
            "model_dir": report["model_dir"],
        }
    )
    return 0


def _command_train_pi05(args: argparse.Namespace, root: Path) -> int:
    from .pi05_training import (
        load_pi05_training_config,
        normalize_pi05_recipe,
        parse_pi05_training_config,
        preflight_pi05_sources,
        train_pi05,
    )

    config_path, selection = _learning_selection(args, root, recipe_field="training")
    document, variant = _variant_recipe(args, root, config_path, selection, normalize_pi05_recipe)
    config = (
        load_pi05_training_config(config_path, root)
        if document is None
        else parse_pi05_training_config(document, source=config_path, root=root)
    )
    updates: dict[str, object] = {}
    if args.tag is not None:
        updates["tag"] = validate_tag(args.tag)
    paths = (
        artifact_paths(selection.robot, selection.backend, selection.task, root)
        if selection is not None else None
    )
    if paths is not None:
        updates.update(
            cache_root=paths["cache"], output_root=paths["models"],
            logging_root=paths["training_logs"],
        )
    if args.mode is not None:
        updates["mode"] = args.mode
    if args.data_root is not None or args.dataset is not None:
        if len(config.sources) != 1:
            option = "--dataset" if args.dataset is not None else "--data-root"
            raise ValueError(f"{option} requires a single Pi05 source; configure mixed roots in YAML")
        name, source = next(iter(config.sources.items()))
        if args.dataset is not None:
            parent = source.root.parent if paths is None else paths["dataset"]
            data_root = named_dataset_root(parent, args.dataset)
            updates["selected_dataset_name"] = args.dataset
        else:
            data_root = _resolve(args.data_root, root)
        updates["sources"] = {name: source.model_copy(update={"root": data_root})}
    training_updates: dict[str, object] = {}
    if args.visual_augment is not None:
        training_updates["visual_augmentation"] = config.training.visual_augmentation.model_copy(
            update={"enabled": args.visual_augment}
        )
    hardware = _resolve_hardware_override(
        args.hardware,
        family="pi05",
        base_batch_size=config.training.batch_size,
        base_grad_accum=config.training.gradient_accumulation_steps,
        allow_torch_fallback=not args.preflight_only,
    )
    if hardware is not None:
        training_updates.update(hardware.overrides)
    if training_updates:
        updates["training"] = config.training.model_copy(update=training_updates)
    config = config.model_copy(update=updates)
    config.checkpoint.validate_mode(config.mode == "full")
    primary = next(iter(config.sources.values()))
    dataset = load_dataset_config(primary.dataset, root)
    _check_selection(
        selection, profile_path=dataset.profile_path, dataset_config_path=primary.dataset
    )
    if args.preflight_only:
        report = preflight_pi05_sources(
            config, allow_synthetic=args.allow_synthetic, audit_raw=args.audit_raw_recordings
        )
        if variant is not None:
            report["selection"] = _selection_manifest(
                selection, dataset_recipe=True, variant=variant, config=config
            )
        if hardware is not None:
            report["hardware_profile"] = hardware.to_record()
        _print(report)
        return 0
    pi05_eff = config.training.batch_size * config.training.gradient_accumulation_steps
    pi05_batch_text = (
        f"{config.training.batch_size}×{config.training.gradient_accumulation_steps}={pi05_eff}"
        if config.training.gradient_accumulation_steps > 1
        else str(config.training.batch_size)
    )
    settings = [
        f"模式：{config.mode}；设备：{config.device}；batch：{pi05_batch_text}；"
        f"AMP：{config.training.amp_dtype}；"
        f"grad_ckpt={'开' if config.training.gradient_checkpointing else '关'}",
        f"数据 worker：{config.training.num_workers}（prefetch={config.training.prefetch_factor}，"
        f"pin_memory={'开' if config.training.pin_memory else '关'}）",
        *(
            [f"硬件档位：{hardware.profile_name}（请求：{hardware.requested}）"]
            if hardware is not None
            else []
        ),
        f"基础权重：{config.base_dir}；tokenizer：{config.tokenizer_dir}",
        *[
            f"数据源 {name}（{source.domain}）：{source.root}；权重 {source.weight:g}"
            for name, source in config.sources.items()
        ],
        f"模型目录：{config.output_root}；训练日志：{config.logging_root}",
    ]
    default_log = _timestamped_log(config.logging_root / "_console", "pi05_train")
    _print_effective_config(
        "Pi05 训练配置与详细参数",
        config_path,
        selection,
        config,
        variant=variant,
        hardware=hardware,
    )
    if args.progress:
        _write_effective_config_log(_resolve(args.log_file or default_log, root), config)
    else:
        _print(config.model_dump(mode="json"))
    with _operator_console(args, "Pi05 微调与加权混采", settings, default_log) as console:
        report = train_pi05(
            config,
            allow_synthetic=args.allow_synthetic,
            max_steps=args.max_steps,
            progress=None if console is None else console.progress,
            selection=(
                _selection_manifest(selection, dataset_recipe=True, variant=variant)
                if variant is not None else None
            ),
            hardware=None if hardware is None else hardware.to_record(),
        )
    _print(report)
    return 0


_COMMANDS = {
    "convert": _command_convert,
    "train": _command_train,
}


def main(argv: Sequence[str] | None = None) -> int:
    parser = build_parser()
    try:
        args = parser.parse_args(argv)
    except SystemExit as error:
        return int(error.code or 0)
    root = args.project_root.resolve()
    try:
        command = _COMMANDS.get(args.command)
        if command is None:
            parser.error(f"unknown command {args.command!r}")
        return command(args, root)
    except (
        ConfigError,
        ExportError,
        FilterError,
        TrainingError,
        ScenarioSelectionError,
        OSError,
        ValueError,
    ) as error:
        if args.debug:
            raise
        print(f"错误: 学习端执行失败 ({type(error).__name__}): {error}", file=sys.stderr)
        return 1
    except Exception as error:
        if args.debug or not getattr(args, "progress", False):
            raise
        print(
            f"错误: 学习端执行异常 ({type(error).__name__}): {error}（可加 --debug 查看完整堆栈）",
            file=sys.stderr,
        )
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
