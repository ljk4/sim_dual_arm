"""ROS-free entry for the selected ACT or Pi05 Policy service."""

from __future__ import annotations

import argparse
import json
import os
import sys
import time
from pathlib import Path

from policy_serving.config import PolicyConfigError, PolicyServiceConfig
from policy_serving.server import serve_forever
from policy_serving.types import PolicyError
from robot_contracts.project_paths import project_path

from .adapters.lerobot_act import load_act_adapter
from .policy_config import (
    load_policy_config,
    normalize_policy_recipe,
    parse_policy_recipe,
)
from .scenario import (
    LearningScenario,
    ScenarioSelectionError,
    select_policy_model,
    select_scenario,
)
from .training.bundle import ModelError, deployment_summary


def _project_root() -> Path:
    root = os.environ.get("PROJECT_ROOT")
    return Path(root) if root else Path(__file__).resolve().parents[4]


def _write_startup_failure(
    directory: Path,
    *,
    stage: str,
    error: BaseException,
    config_path: Path,
    config: PolicyServiceConfig | None,
    model_path: str | Path | None = None,
) -> None:
    """Leave a bounded, structured failure artefact even before the logger exists."""
    try:
        directory.mkdir(parents=True, exist_ok=True)
        payload = {
            "status": "failed",
            "stage": stage,
            "error_type": type(error).__name__,
            "error": str(error),
            "wall_time_ns": time.time_ns(),
            "config_path": str(config_path),
            "model": (
                str(model_path)
                if model_path is not None
                else ("" if config is None or config.model_path is None else str(config.model_path))
            ),
            "profile": "" if config is None else str(config.robot_profile_path),
            "observation_schema": ("" if config is None else str(config.observation_schema_path)),
            "action_schema": "" if config is None else str(config.action_schema_path),
            "device": "" if config is None else config.device,
            "contract": None if config is None else deployment_summary(config),
        }
        (directory / "startup_failure.json").write_text(
            json.dumps(payload, indent=2, allow_nan=False) + "\n", encoding="utf-8"
        )
    except Exception:  # noqa: BLE001 - preserve the original startup failure
        pass


def _scalar_fields(value: dict[str, object]) -> dict[str, object]:
    return {
        key: item
        for key, item in value.items()
        if isinstance(item, bool | int | float | str) or item is None
    }


def _port_number(value: str) -> int:
    try:
        port = int(value)
    except ValueError as error:
        raise argparse.ArgumentTypeError("port must be an integer in 1..65535") from error
    if not 1 <= port <= 65535:
        raise argparse.ArgumentTypeError("port must be an integer in 1..65535")
    return port


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=None, help="direct policy recipe path")
    parser.add_argument(
        "--variant", help="scenario policy recipe variant (short name or YAML path)"
    )
    parser.add_argument(
        "--robot", help="robot id under <shared-root>/scenarios/<robot>/<backend>/<task>/"
    )
    parser.add_argument(
        "--backend", help="backend id under <shared-root>/scenarios/<robot>/<backend>/<task>/"
    )
    parser.add_argument("--task", help="task id for --robot/--backend")
    parser.add_argument("--policy-family", choices=("act", "pi05"), default="act")
    parser.add_argument("--port", type=_port_number, help="override the policy service listening port")
    parser.add_argument("--tokenizer-dir", type=Path, help="local Pi05 tokenizer directory")
    parser.add_argument("--num-inference-steps", type=int, default=None)
    parser.add_argument("--compile-model", action="store_true")
    parser.add_argument("--shared-root", type=Path, help="shared tree containing scenarios/")
    model_selection = parser.add_mutually_exclusive_group()
    model_selection.add_argument(
        "--model",
        dest="model_path",
        help="scenario short directory name, or an explicit path (use ./ for a local relative path)",
    )
    model_selection.add_argument(
        "--latest", action="store_true",
        help="select the latest model in the chosen scenario and policy family",
    )
    parser.add_argument("--robot-profile", type=Path)
    parser.add_argument("--observation-schema", type=Path)
    parser.add_argument("--action-schema", type=Path)
    parser.add_argument("--device", choices=("cpu", "cuda", "cuda:0"))
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=None,
        help="service log and prediction output directory",
    )
    parser.add_argument("--run-id", default=None)
    parser.add_argument("--snapshot-name", default="resolved_contract.json")
    parser.add_argument(
        "--save-predictions",
        action="store_true",
        help="persist per-prediction .npz artifacts under <output-dir>/predictions",
    )
    parser.add_argument("--debug", action="store_true")
    return parser


def parse_arguments(argv: list[str] | None = None) -> argparse.Namespace:
    return _parser().parse_args(argv)


def _snapshot(
    config: PolicyServiceConfig,
    adapter: object,
    summary: dict,
    *,
    config_path: Path,
    selection: LearningScenario | None = None,
    overrides: dict[str, object] | None = None,
    variant: dict | None = None,
    model_source: str | None = None,
) -> dict:
    record = {
        "model": summary,
        "service": config.to_document(),
        "provider": adapter.summary(),
        "task_id": config.task_id,
        "task_text": config.task_text,
        "config": {"path": str(config_path.resolve())},
        "source": {
            "model": str(config.model_path),
            "profile": str(config.robot_profile_path),
            "observation_schema": str(config.observation_schema_path),
            "action_schema": str(config.action_schema_path),
            "device": config.device,
        },
    }
    if selection is not None:
        record["selection"] = selection.summary()
        record["model_source"] = {
            "source": model_source,
            "path": str(config.model_path),
            "model_digest": config.model_bundle_digest,
        }
    if overrides:
        record["overrides"] = overrides
    if variant is not None:
        record["config"]["variant"] = variant
    return record


def _default_run_id(port: int | None = None) -> str:
    base = f"policy_{time.strftime('%Y%m%d_%H%M%S')}"
    return base if port is None else f"{base}_p{port}"


def _serve(
    config: PolicyServiceConfig,
    adapter: object,
    startup: dict,
    snapshot: dict,
    args: object,
    config_path: Path,
) -> int:
    run_id = args.run_id or _default_run_id()
    code = serve_forever(
        config,
        adapter,
        log_directory=args.output_dir,
        prediction_directory=(
            args.output_dir / "predictions" if getattr(args, "save_predictions", False) else None
        ),
        prediction_max_bytes=config.logging.max_total_bytes,
        run_id=run_id,
        startup_fields=startup,
        snapshot=snapshot,
        snapshot_name=args.snapshot_name,
    )
    if code != 0:
        _write_startup_failure(
            args.output_dir,
            stage="serve",
            error=RuntimeError(f"policy service exited {code}"),
            config_path=config_path,
            config=config,
        )
    return code


def _fail(
    args: object,
    stage: str,
    error: BaseException,
    config_path: Path,
    config: PolicyServiceConfig | None,
) -> int:
    _write_startup_failure(
        args.output_dir,
        stage=stage,
        error=error,
        config_path=config_path,
        config=config,
        model_path=args.model_path,
    )
    if args.debug:
        raise error
    print(
        f"错误: 策略推理服务启动失败 ({stage}, {type(error).__name__}): {error}",
        file=sys.stderr,
    )
    print(f"故障记录: {args.output_dir / 'startup_failure.json'}", file=sys.stderr)
    return 1


def _target(
    args: argparse.Namespace, parser: argparse.ArgumentParser
) -> tuple[str, str, str] | None:
    if args.config is not None and args.latest:
        parser.error("--config cannot be combined with --latest; pass --model with an explicit path")
    if args.robot is None and args.backend is None and args.task is None:
        if args.variant is not None:
            parser.error("--variant requires --robot/--backend/--task and cannot use --config")
        if args.config is None:
            parser.error("either --robot/--backend/--task or --config is required")
        return None
    if args.robot is None or args.backend is None or args.task is None:
        parser.error("--robot, --backend, and --task must be passed together")
    if args.config is not None:
        parser.error("--config cannot be combined with --robot/--backend/--task")
    return args.robot, args.backend, args.task


def _default_log_directory(
    robot: str | None, backend: str | None, task: str | None, run_id: str
) -> tuple[str, Path]:
    segment = (
        "_direct"
        if robot is None or backend is None or task is None
        else f"{robot}/{backend}/{task}"
    )
    service_root = Path(os.environ.get("DATA_ROOT", "/data")) / segment / "logs" / "policy-service"
    if not os.environ.get("ACT_RUN_ID") and (service_root / run_id).exists():
        suffix = 2
        while (service_root / f"{run_id}_{suffix}").exists():
            suffix += 1
        run_id = f"{run_id}_{suffix}"
    return run_id, service_root / run_id


def _load_scenario_policy_config(
    selection: LearningScenario, args: argparse.Namespace, project_root: Path, model_path: Path
) -> tuple[PolicyServiceConfig, dict | None]:
    baseline = selection.recipe_path
    identities = {
        "robot_profile_path": selection.profile_path("robot"),
        "observation_schema_path": selection.profile_path("observation"),
        "action_schema_path": selection.profile_path("action"),
    }
    overrides = {**identities, "model_path": model_path, "device": args.device}
    if args.variant is None:
        return load_policy_config(baseline, **overrides), None

    from robot_contracts.recipe_variants import load_variant_recipe

    base = project_path(Path("output") / selection.scenario_id, project_root)
    layers: list[dict] = []

    def normalize_layer(document: dict, directory: Path) -> dict:
        normalized = normalize_policy_recipe(document, directory)
        layers.append(normalized)
        return normalized

    document, variant = load_variant_recipe(
        baseline,
        args.variant,
        project_root=project_root,
        source_roots=(selection.resolved.root, *selection.resolved.source_roots),
        debug_recipes=base / "debug" / "recipes",
        normalize=normalize_layer,
    )
    # Keep scenario mode's existing binding substitution for baseline values.
    # Only a variant-authored identity field is required to name that binding path.
    baseline_document, overlay = layers
    overlay_model = overlay.get("model")
    if isinstance(overlay_model, dict):
        for key, expected in identities.items():
            if key in overlay_model and overlay_model[key] != str(expected.resolve()):
                raise PolicyConfigError(
                    str(baseline), f"model.{key}", "must match the scenario binding"
                )
    model = document.get("model")
    baseline_model = baseline_document.get("model", {})
    if isinstance(model, dict) and isinstance(baseline_model, dict):
        if model.get("model_path") != baseline_model.get("model_path"):
            raise PolicyConfigError(
                str(baseline), "model.model_path", "choose the model with the existing --model flag"
            )
        for key in (
            "require_formal",
            "max_prediction_corrections",
            "soft_prediction_corrections",
            "max_consecutive_soft_overruns",
        ):
            if model.get(key) != baseline_model.get(key):
                raise PolicyConfigError(
                    str(baseline), f"model.{key}", "variant must preserve the baseline safety guard"
                )
    service = document.get("service")
    baseline_service = baseline_document.get("service")
    if isinstance(service, dict) and isinstance(baseline_service, dict):
        if service.get("test_only") != baseline_service.get("test_only"):
            raise PolicyConfigError(
                str(baseline), "service.test_only", "variant must preserve baseline admission"
            )
    return parse_policy_recipe(document, baseline, strict=True, **overrides), variant


def main(argv: list[str] | None = None) -> int:
    parser = _parser()
    args = parser.parse_args(argv)
    project_root = _project_root()
    target = _target(args, parser)
    if args.shared_root is not None and target is None:
        parser.error("--shared-root requires --robot/--backend/--task")
    if args.latest and target is None:
        parser.error("--latest requires --robot/--backend/--task")
    args.run_id = args.run_id or os.environ.get("ACT_RUN_ID") or _default_run_id(args.port)
    if args.output_dir is None:
        env_output_dir = os.environ.get("ACT_OUTPUT_DIR")
        if env_output_dir:
            args.output_dir = Path(env_output_dir)
        else:
            args.run_id, args.output_dir = _default_log_directory(
                *(target or (None, None, None)), args.run_id
            )
    if target is not None and any(
        value is not None
        for value in (args.robot_profile, args.observation_schema, args.action_schema)
    ):
        parser.error(
            "--robot-profile/--observation-schema/--action-schema cannot be combined "
            "with --robot/--backend/--task; the binding supplies the profile identity"
        )
    config_path = (
        Path(f"scenario:{target[0]}/{target[1]}/{target[2]}")
        if target is not None
        else project_path(args.config, project_root)
    )
    selection: LearningScenario | None = None
    overrides: dict[str, object] = {}
    config: PolicyServiceConfig | None = None
    variant: dict | None = None
    model_source: str | None = None
    stage = "config"
    try:
        if target is not None:
            robot, backend, task = target
            model_path, model_source = select_policy_model(
                robot, backend, task, project_root, policy_family=args.policy_family,
                requested=args.model_path, latest=args.latest,
            )
            model_root = model_path.parent if model_path.is_file() else model_path
            selection = select_scenario(
                robot=robot,
                backend=backend,
                task=task,
                recipe_field="policy_service",
                stage="inference",
                project_root=project_root,
                policy_family=args.policy_family,
                shared_root=args.shared_root,
                model=model_root,
            )
            config_path = selection.recipe_path
            config, variant = _load_scenario_policy_config(
                selection, args, project_root, model_path
            )
            if args.model_path is not None:
                overrides["model_path"] = {"value": str(model_path), "source": "argument"}
            if args.device is not None:
                overrides["device"] = {"value": args.device, "source": "argument"}
        else:
            config = load_policy_config(
                config_path,
                model_path=(
                    None if args.model_path is None else project_path(args.model_path, project_root)
                ),
                robot_profile_path=(
                    None
                    if args.robot_profile is None
                    else project_path(args.robot_profile, project_root)
                ),
                observation_schema_path=(
                    None
                    if args.observation_schema is None
                    else project_path(args.observation_schema, project_root)
                ),
                action_schema_path=(
                    None
                    if args.action_schema is None
                    else project_path(args.action_schema, project_root)
                ),
                device=args.device,
            )
        if config.model_path is None and not config.test_only:
            raise ModelError("--model is required for a non-test policy service")
        if args.port is not None:
            config = config.model_copy(update={"port": args.port})
            overrides["port"] = {"value": args.port, "source": "argument"}
        stage = "load_warm"
        print("=== 策略推理服务启动 ===", flush=True)
        if selection is not None:
            print(
                f"方案: {selection.robot}/{selection.backend}/{selection.task} | "
                f"Binding: {selection.resolved.path}",
                flush=True,
            )
        print(f"配置文件: {config_path}", flush=True)
        if variant is not None:
            print(f"配置变体: {variant['variant']['path']}", flush=True)
        print(f"模型: {config.model_path}", flush=True)
        print(
            f"服务: {config.bind_address}:{config.port} | "
            f"设备: {config.device} | 日志: {args.output_dir}",
            flush=True,
        )
        print(f"详细参数: {args.output_dir / args.snapshot_name}", flush=True)
        if selection is not None and config.policy_family != args.policy_family:
            raise PolicyConfigError(
                str(config_path), "policy_family", "model differs from selected slot"
            )
        if config.policy_family == "pi05":
            from .adapters.lerobot_pi05 import load_pi05_adapter

            if args.tokenizer_dir is None:
                raise PolicyConfigError(
                    str(config_path), "tokenizer_dir", "Pi05 requires a local directory"
                )
            model_overrides = {"compile_model": args.compile_model}
            if args.num_inference_steps is not None:
                if args.num_inference_steps < 1:
                    raise PolicyConfigError(
                        str(config_path), "num_inference_steps", "must be positive"
                    )
                model_overrides["num_inference_steps"] = args.num_inference_steps
            adapter = load_pi05_adapter(config, tokenizer_dir=args.tokenizer_dir, **model_overrides)
        else:
            adapter = load_act_adapter(config)
        summary = deployment_summary(config)
        startup = _scalar_fields(
            {
                **summary,
                **adapter.summary(),
                "task_id": config.task_id,
                "task_text": config.task_text,
                "test_only": config.test_only,
            }
        )
        stage = "serve"
        snapshot = _snapshot(
            config,
            adapter,
            summary,
            config_path=config_path,
            selection=selection,
            overrides=overrides or None,
            variant=variant,
            model_source=model_source,
        )
        return _serve(config, adapter, startup, snapshot, args, config_path)
    except (
        PolicyConfigError,
        PolicyError,
        ModelError,
        ScenarioSelectionError,
        OSError,
        ValueError,
    ) as error:
        return _fail(args, stage, error, config_path, config)
    except Exception as error:  # noqa: BLE001 - startup must fail visibly
        return _fail(args, stage, error, config_path, config)


__all__ = ["main", "parse_arguments"]

if __name__ == "__main__":
    raise SystemExit(main())
