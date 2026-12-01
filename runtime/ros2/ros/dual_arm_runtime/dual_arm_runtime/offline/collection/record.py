#!/usr/bin/env python3
"""Unified single-stream collection and ledger status CLI (scripts/record.sh)."""

from __future__ import annotations

import argparse
import json
import os
import signal
import sys
import time
from pathlib import Path
from typing import Any

import yaml
from robot_contracts.binding import load_binding
from robot_contracts.project_paths import (
    project_path,
    resolve_shared_root,
    scenario_segment,
)

from dual_arm_runtime.offline.collection import campaign
from dual_arm_runtime.offline.collection.campaign_execution import (
    acquire_run_lock,
    attempt_log_directory,
    default_backend_log,
    handle_sigterm,
    reject_docker_command,
)
from dual_arm_runtime.offline.collection.campaign_ledger import (
    CampaignError,
    Ledger,
    check_environment,
    load,
    read_records,
    summarize,
)
from dual_arm_runtime.offline.collection.collect_attempt import (
    check_policy_sdk,
    check_ros_sdk,
)
from dual_arm_runtime.offline.collection.scenario_selection import (
    select_campaign_status,
    select_collection,
    select_policy_collection,
)

ROOT = Path(os.environ.get("PROJECT_ROOT") or Path(__file__).resolve().parents[7])

_LEDGER_MODE_BY_SOURCE = {
    "teacher": "teacher",
    "teleop": "teleop_gamepad",
    "policy": "policy",
}


def positive_int(value: str) -> int:
    try:
        number = int(value)
    except ValueError as error:
        raise argparse.ArgumentTypeError("must be a positive integer") from error
    if number < 1:
        raise argparse.ArgumentTypeError("must be a positive integer")
    return number


def _add_selection_arguments(
    sub: argparse.ArgumentParser,
    *,
    include_runtime_config: bool = True,
    include_binding_digest: bool = False,
) -> None:
    sub.add_argument("--project-root", dest="sub_project_root", type=Path, default=None)
    sub.add_argument("--robot")
    sub.add_argument("--backend")
    sub.add_argument("--task")
    sub.add_argument("--shared-root", type=Path)
    if include_binding_digest:
        sub.add_argument(
            "--binding-sha256",
            help="expected binding digest from the read-only preflight",
        )
    sub.add_argument(
        "--campaign-config",
        type=Path,
        default=None,
        help="direct campaign budget/quality recipe (conflicts with --robot/--backend/--task)",
    )
    if include_runtime_config:
        sub.add_argument(
            "--runtime-config",
            type=Path,
            default=None,
            help="direct runtime recipe (conflicts with --robot/--backend/--task)",
        )


def _add_common_collection_arguments(sub: argparse.ArgumentParser) -> None:
    sub.add_argument(
        "--purpose",
        choices=("pilot", "formal"),
        default="pilot",
        help="collection purpose: pilot (default) or formal",
    )
    sub.add_argument(
        "--episodes",
        type=positive_int,
        default=1,
        help="number of NEW qualified episodes to record in this invocation (default: 1)",
    )
    sub.add_argument(
        "--max-failures",
        type=positive_int,
        default=3,
        help="stop after this many consecutive unqualified attempts (default: 3)",
    )


def parser() -> argparse.ArgumentParser:
    root = argparse.ArgumentParser(
        prog="scripts/record.sh",
        description="Unified single-stream data collection (teacher | teleop | policy) and ledger status.",
    )
    root.add_argument("--project-root", type=Path, default=None)
    subparsers = root.add_subparsers(dest="command", required=True)

    teacher_sub = subparsers.add_parser(
        "teacher",
        help="record qualified episodes from the simulation scripted Teacher",
    )
    _add_selection_arguments(teacher_sub, include_runtime_config=True, include_binding_digest=True)
    _add_common_collection_arguments(teacher_sub)
    teacher_sub.add_argument(
        "--backend-log",
        type=Path,
        default=None,
        help="log directory of the running teacher backend",
    )
    teacher_sub.add_argument("--worker-manifest", type=Path, help=argparse.SUPPRESS)
    teacher_sub.add_argument("--target-episodes", type=positive_int, help=argparse.SUPPRESS)

    teleop_sub = subparsers.add_parser(
        "teleop",
        help="record human demonstrations via gamepad teleoperation (simulation or hardware)",
    )
    _add_selection_arguments(teleop_sub, include_runtime_config=True, include_binding_digest=False)
    _add_common_collection_arguments(teleop_sub)
    teleop_sub.add_argument("--device-name", default="", help="SDL gamepad device name")
    teleop_sub.add_argument("--device-id", type=int, default=0, help="SDL gamepad device index")
    teleop_sub.add_argument(
        "--external-joy",
        action="store_true",
        help="use an already running /teleop/joy publisher instead of spawning game_controller_node",
    )
    teleop_sub.add_argument(
        "--hud",
        action="store_true",
        help="serve the three cameras and teleop state on localhost",
    )
    teleop_sub.add_argument("--hud-port", type=int, default=8766, help="teleop HUD port (default: 8766)")

    policy_sub = subparsers.add_parser(
        "policy",
        help="record qualified rollouts from an external PolicyService (RL / ACT / VLA)",
    )
    _add_selection_arguments(policy_sub, include_runtime_config=True, include_binding_digest=True)
    _add_common_collection_arguments(policy_sub)
    policy_sub.add_argument(
        "--policy-endpoint",
        metavar="HOST:PORT",
        default=None,
        help="PolicyService gRPC address (overrides recipe default)",
    )
    policy_sub.add_argument("--worker-manifest", type=Path, help=argparse.SUPPRESS)
    policy_sub.add_argument("--target-episodes", type=positive_int, help=argparse.SUPPRESS)

    status_sub = subparsers.add_parser(
        "status",
        help="show formal/pilot progress, per-source counts, disk usage and formal-select status",
    )
    _add_selection_arguments(status_sub, include_runtime_config=False, include_binding_digest=False)
    return root


def _scenario_campaign_config(
    campaign_path: Path,
    *,
    robot: str | None,
    backend: str | None,
    task: str | None,
    source: str,
) -> dict[str, Any]:
    """Load campaign config and isolate paths per selected scenario."""
    raw = load(campaign_path)
    config = dict(raw)
    paths = dict(raw.get("paths") or {})
    if robot is not None and backend is not None and task is not None:
        segment = scenario_segment(robot, backend, task)
        paths["attempts_root"] = f"output/{segment}/datasets/raw"
        paths["ledger"] = f"output/{segment}/logs/collection/attempts.jsonl"
        paths["lock"] = f"output/{segment}/logs/collection/.ledger.lock"
        paths["run_lock"] = f"output/{segment}/logs/collection/.run.lock"
        paths["formal_select"] = f"output/{segment}/datasets/raw/formal-select.json"
    elif source == "teleop" or "attempts_root" not in paths:
        paths["attempts_root"] = "output/_direct/datasets/raw"
        paths["ledger"] = "output/_direct/logs/collection/attempts.jsonl"
        paths["lock"] = "output/_direct/logs/collection/.ledger.lock"
        paths["run_lock"] = "output/_direct/logs/collection/.run.lock"
        paths["formal_select"] = "output/_direct/datasets/raw/formal-select.json"
    if source in {"teleop", "policy"}:
        # Non-teacher sources do not require Teacher recipes/extensions.
        paths["required_paths"] = []
        paths.setdefault("sdk_marker", "")
    config["paths"] = paths
    config.setdefault("quality", {"sidecar": "export/quality.json"})
    config.setdefault("launch", {"command": [], "timeout_s": 600.0, "stop_grace_s": 45.0})
    return config


def _resolve_selection(args: argparse.Namespace, cli: argparse.ArgumentParser) -> None:
    """Resolve scenario or direct inputs once, before any ledger or backend work."""
    source = args.command
    has_scenario = any(value is not None for value in (args.robot, args.backend, args.task))
    if has_scenario:
        if not (args.robot and args.backend and args.task):
            cli.error("--robot, --backend, and --task must be passed together")
        if args.campaign_config is not None or getattr(args, "runtime_config", None) is not None:
            cli.error(
                "--robot/--backend/--task cannot be combined with "
                "--campaign-config or --runtime-config"
            )
        if source == "teacher":
            selection = select_collection(
                robot=args.robot,
                backend=args.backend,
                task=args.task,
                shared_root=args.shared_root,
                project_root=args.project_root,
                binding_sha256=getattr(args, "binding_sha256", None),
                require_parallel=getattr(args, "worker_manifest", None) is not None,
            )
            args.campaign_config = selection["recipes"]["campaign"]["path"]
            args.runtime_config = selection["recipes"]["runtime_teacher"]["path"]
            args.selection = selection
        elif source == "policy":
            selection = select_policy_collection(
                robot=args.robot,
                backend=args.backend,
                task=args.task,
                shared_root=args.shared_root,
                project_root=args.project_root,
                binding_sha256=getattr(args, "binding_sha256", None),
                require_parallel=getattr(args, "worker_manifest", None) is not None,
            )
            args.campaign_config = selection["recipes"]["campaign"]["path"]
            args.runtime_config = selection["recipes"]["runtime_policy"]["path"]
            args.selection = selection
        elif source == "teleop":
            from dual_arm_runtime.runtime_config import load_runtime_configuration_document
            from dual_arm_runtime.scenario_runtime import resolve_scenario_runtime

            resolved = resolve_scenario_runtime(
                robot=args.robot,
                backend=args.backend,
                task=args.task,
                role="teleop",
                shared_root=args.shared_root,
                project_root=args.project_root,
            )
            binding = load_binding(
                Path(resolved.selection["binding"]["path"]),
                shared_root=resolve_shared_root(args.shared_root, args.project_root),
            )
            campaign_ref = binding.references.get("recipes.campaign")
            if campaign_ref is None:
                cli.error("selected binding declares no recipes.campaign budget")
            args.campaign_config = str(campaign_ref.path)
            args.runtime_config = str(resolved.selection["recipe"]["path"])
            args.selection = resolved.selection
            args.teleop_configuration = load_runtime_configuration_document(
                resolved.document,
                source=resolved.source,
                base_dir=resolved.base_dir,
                project_root=args.project_root,
                selection=resolved.selection,
            )
            args.teleop_runtime_args = [
                "--robot",
                args.robot,
                "--backend",
                args.backend,
                "--task",
                args.task,
                "--role",
                "teleop",
                *(["--shared-root", str(args.shared_root)] if args.shared_root is not None else []),
            ]
        elif source == "status":
            selection = select_campaign_status(
                robot=args.robot,
                backend=args.backend,
                task=args.task,
                shared_root=args.shared_root,
                project_root=args.project_root,
            )
            args.campaign_config = selection["recipes"]["campaign"]["path"]
            args.selection = selection
    else:
        if args.shared_root is not None:
            cli.error("--shared-root requires --robot/--backend/--task")
        if getattr(args, "binding_sha256", None) is not None:
            cli.error("--binding-sha256 requires --robot/--backend/--task")
        if args.campaign_config is None:
            cli.error("one of --robot/--backend/--task or --campaign-config is required")
        if source != "status" and args.runtime_config is None:
            cli.error("--runtime-config is required with --campaign-config")
        args.selection = None
        if source == "teleop":
            from dual_arm_runtime.runtime_config import load_runtime_configuration

            runtime_path = project_path(args.runtime_config, args.project_root).resolve()
            args.teleop_configuration = load_runtime_configuration(runtime_path, args.project_root)
            args.teleop_runtime_args = ["--config", str(runtime_path)]

    args.campaign_config = str(project_path(args.campaign_config, args.project_root))
    if source != "status":
        args.runtime_config = str(project_path(args.runtime_config, args.project_root))
    if source == "teacher" and args.backend_log is None:
        args.backend_log = default_backend_log(args.robot, args.backend, args.task)


def _collector_command(args: argparse.Namespace) -> list[str]:
    source = getattr(args, "command", "teacher")
    command = [
        sys.executable,
        "-m",
        "dual_arm_runtime.offline.collection.collect_attempt",
        "--source",
        source,
        "--campaign-config",
        str(args.campaign_config),
    ]
    if source == "teacher" and getattr(args, "backend_log", None) is not None:
        command += ["--backend-log", str(args.backend_log)]
    if source == "policy" and getattr(args, "policy_endpoint", None) is not None:
        command += ["--policy-endpoint", str(args.policy_endpoint)]
    if getattr(args, "robot", None) is not None:
        command += ["--robot", args.robot, "--backend", args.backend, "--task", args.task]
        if getattr(args, "shared_root", None) is not None:
            command += ["--shared-root", str(args.shared_root)]
        if getattr(args, "robot_namespace", None) is not None:
            command += ["--robot-namespace", args.robot_namespace]
    else:
        command += ["--runtime-config", str(args.runtime_config)]
    return command


def _preflight(args: argparse.Namespace) -> int:
    source = args.command
    if not project_path(args.runtime_config, args.project_root).is_file():
        raise CampaignError(f"runtime config is missing: {args.runtime_config}")
    if source == "teacher":
        if not args.backend_log.is_dir():
            raise CampaignError(f"teacher backend log is missing: {args.backend_log}")
    elif source == "teleop":
        if args.teleop_configuration.recipe.teleop is None:
            raise CampaignError("selected recipe must use action_source: teleop_gamepad")
        if not args.external_joy and not Path("/dev/input").is_dir():
            raise CampaignError(
                "/dev/input is unavailable; connect the controller "
                "and run ./env.sh up runtime on the host"
            )
    code = check_ros_sdk(
        args.project_root,
        robot=getattr(args, "robot", None),
        backend=getattr(args, "backend", None),
        task=getattr(args, "task", None),
        shared_root=getattr(args, "shared_root", None),
    )
    if code:
        return code
    if source == "policy":
        return check_policy_sdk(
            args.project_root,
            shared_root=getattr(args, "shared_root", None),
        )
    return 0


def _unique_timestamped_path(parent: Path, prefix: str, suffix: str = "") -> Path:
    stamp = time.strftime("%Y%m%d_%H%M%S")
    candidate = parent / f"{prefix}_{stamp}{suffix}"
    if not candidate.exists():
        return candidate
    index = 2
    while (parent / f"{prefix}_{stamp}_{index}{suffix}").exists():
        index += 1
    return parent / f"{prefix}_{stamp}_{index}{suffix}"


def _next_run_id(records: list[dict[str, Any]], prefix: str = "record") -> str:
    stamp = time.strftime("%Y%m%d_%H%M%S")
    existing = {item.get("run_id") for item in records if isinstance(item, dict)}
    base = f"{prefix}_{stamp}"
    if base not in existing:
        return base
    index = 2
    while f"{base}_{index}" in existing:
        index += 1
    return f"{base}_{index}"


def _run_subprocess_attempt(
    args: argparse.Namespace,
    config: dict[str, Any],
    ledger: Ledger,
    output: Path,
    run_id: str,
    mode: str,
) -> tuple[int, dict[str, Any] | None]:
    check_environment(args.project_root, config, output)
    command = _collector_command(args)
    reject_docker_command(command, "launch command")
    reserve_args = argparse.Namespace(
        purpose=args.purpose,
        kind="rollout",
        mode=mode,
        seed=None,
        episode_id=None,
        runtime_config=args.runtime_config,
    )
    attempt = campaign._reserve(ledger, config, reserve_args, output, run_id)
    with ledger.locked():
        ledger.append(
            {
                "event": "RUNNING",
                "attempt_id": attempt.attempt_id,
                "started_at_ns": time.time_ns(),
            }
        )
    log_directory = attempt_log_directory(config, args.project_root, attempt)
    log_directory.mkdir(parents=True, exist_ok=True)
    console = (log_directory / "console.log").open("w", encoding="utf-8")
    try:
        code, wall_s, failure = campaign._execute(
            command, attempt, config, args.project_root, output, console=console
        )
    finally:
        console.close()
    event, classification, _raw_bytes = campaign._finish_attempt(
        ledger, attempt, config, code, wall_s, failure
    )
    runtime_reason = classification.get("runtime_reason") or ""
    reason_text = f"（{runtime_reason}）" if runtime_reason else ""
    event_zh = {"FINISHED": "已完成", "FAILED": "失败", "INTERRUPTED": "已中断"}.get(event, event)
    task_zh = {"succeeded": "成功", "failed": "失败"}.get(
        str(classification.get("task_outcome") or ""),
        classification.get("task_outcome") or "-",
    )
    verdict = "合格" if classification["qualified"] else "不合格"
    print(
        f"本次尝试：{attempt.attempt_id} | {event_zh} | 退出码 {code} | "
        f"用时 {wall_s:.1f}s | 任务 {task_zh}{reason_text} | "
        f"{verdict} | 日志 {log_directory / 'console.log'}",
        flush=True,
    )
    if not classification["qualified"]:
        diag = classification.get("diagnostics") or {}
        reasons: list[str] = []
        if failure:
            reasons.append(failure)
        if diag.get("recording_failure_reason"):
            reasons.append(f"录制: {diag['recording_failure_reason']}")
        if diag.get("task_reason"):
            reasons.append(f"任务: {diag['task_reason']}")
        for item in diag.get("quality_failure_reasons") or ():
            reasons.append(f"质量: {item}")
        if reasons:
            print(f"  不合格原因: {'; '.join(reasons)}", flush=True)
    result_record = {"event": event, **classification}
    exit_code = code if code in {124, 125, 130} else (1 if code else 0)
    return exit_code, result_record


def _write_and_print_summary(
    args: argparse.Namespace,
    config: dict[str, Any],
    summary: dict[str, Any],
) -> None:
    if args.selection is not None:
        summary["selection"] = {
            "mode": args.selection["mode"],
            "scenario_id": args.selection["scenario_id"],
            "binding": args.selection["binding"],
        }
    summaries_dir = project_path(config["paths"]["ledger"], args.project_root).parent / "summaries"
    summaries_dir.mkdir(parents=True, exist_ok=True)
    summary_path = _unique_timestamped_path(summaries_dir, "record", ".json")
    summary_path.write_text(
        json.dumps(summary, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
    reason_text = {
        "target_reached": "目标达成",
        "consecutive_failures": "连续失败达到上限",
        "interrupted": "已中断",
        "campaign_stopped": "采集停止",
        "attempt_incomplete": "本次尝试未完整结束",
    }.get(summary["reason"], summary["reason"])
    print(
        f"采集结束：{reason_text} | 合格 {summary['qualified']}/{summary['requested']} | "
        f"已尝试 {summary['attempted']} | 连续失败 {summary['consecutive_failures']}/"
        f"{summary['max_failures']}",
        flush=True,
    )
    if "formal_select" in summary:
        print(f"合格录制清单: {summary['formal_select']}", flush=True)
    print(f"运行摘要: {summary_path}", flush=True)


def record(args: argparse.Namespace, config: dict[str, Any], ledger: Ledger) -> int:
    source = args.command
    mode = _LEDGER_MODE_BY_SOURCE[source]
    output = project_path(config["paths"]["attempts_root"], args.project_root).resolve()
    run_lock = project_path(config["paths"]["run_lock"], args.project_root)
    acquire_run_lock(run_lock)
    previous_sigterm = signal.signal(signal.SIGTERM, handle_sigterm)
    try:
        if source == "teleop":
            from dual_arm_runtime.teleop.record import run_teleop_collection

            summary, exit_code = run_teleop_collection(
                args,
                config,
                ledger,
                configuration=args.teleop_configuration,
                runtime_args=args.teleop_runtime_args,
            )
            _write_and_print_summary(args, config, summary)
            return exit_code

        qualified = attempted = consecutive_failures = 0
        stop_reason, exit_code = "target_reached", 0
        try:
            while qualified < args.episodes:
                with ledger.locked():
                    existing_records = ledger.records()
                run_id = _next_run_id(existing_records, prefix=f"record-{source}")
                try:
                    code, result = _run_subprocess_attempt(
                        args, config, ledger, output, run_id, mode
                    )
                except CampaignError as error:
                    print(f"错误: {error}", file=sys.stderr, flush=True)
                    stop_reason, exit_code = "campaign_stopped", 2
                    break
                if result is None:
                    stop_reason, exit_code = "campaign_stopped", code or 2
                    break
                attempted += 1
                if code == 0 and result["event"] == "FINISHED" and result.get("qualified") is True:
                    qualified += 1
                    consecutive_failures = 0
                else:
                    consecutive_failures += 1
                print(
                    f"录制进度：合格 {qualified}/{args.episodes}，已尝试 {attempted} 次，"
                    f"连续失败 {consecutive_failures}/{args.max_failures}",
                    flush=True,
                )
                if code == 130 or result["event"] == "INTERRUPTED":
                    stop_reason, exit_code = "interrupted", 130
                    break
                if consecutive_failures >= args.max_failures:
                    stop_reason, exit_code = "consecutive_failures", 1
                    break
        except KeyboardInterrupt:
            stop_reason, exit_code = "interrupted", 130

        summary: dict[str, Any] = {
            "event": "recording.finished",
            "source": source,
            "mode": mode,
            "reason": stop_reason,
            "requested": args.episodes,
            "qualified": qualified,
            "attempted": attempted,
            "consecutive_failures": consecutive_failures,
            "max_failures": args.max_failures,
        }
        if args.purpose == "formal" and stop_reason == "target_reached":
            destination = campaign.write_formal_selection(
                args.project_root, config, ledger.records(), args.campaign_config
            )
            if destination is not None:
                summary["formal_select"] = str(destination)
        _write_and_print_summary(args, config, summary)
        return exit_code
    finally:
        signal.signal(signal.SIGTERM, previous_sigterm)
        run_lock.unlink(missing_ok=True)


def _format_mode_breakdown(by_mode: dict[str, dict[str, int]]) -> str:
    if not by_mode:
        return ""
    parts = [
        f"{name} {stats.get('qualified', 0)}/{stats.get('reserved_attempts', 0)}"
        for name, stats in sorted(by_mode.items())
    ]
    return " | 来源分布(合格/尝试): " + ", ".join(parts)


def _print_status(
    args: argparse.Namespace, config: dict[str, Any], records: list[dict[str, Any]]
) -> None:
    paths = config["paths"]
    output = project_path(str(paths["attempts_root"]), args.project_root).resolve()
    summary = summarize(records, config, output)
    formal = summary["purposes"].get("formal", {})
    pilot = summary["purposes"].get("pilot", {})
    formal_qualified = int(formal.get("qualified", 0))
    used_mb = summary["raw_bytes"] / (1024 * 1024)
    title = args.selection["scenario_id"] if args.selection is not None else "direct"
    print(f"=== 数据集与采集状态 ({title}) ===", flush=True)
    print(
        f"正式采集 (formal): 合格 {formal_qualified} 条，"
        f"总尝试 {formal.get('reserved_attempts', 0)} 次"
        f"（已结束 {formal.get('terminal_attempts', 0)}，"
        f"进行中/异常 {formal.get('running_or_crashed', 0)}）"
        f"{_format_mode_breakdown(formal.get('by_mode') or {})}",
        flush=True,
    )
    print(
        f"试采验证 (pilot):  合格 {pilot.get('qualified', 0)} 条，"
        f"总尝试 {pilot.get('reserved_attempts', 0)} 次（不计入正式采集）"
        f"{_format_mode_breakdown(pilot.get('by_mode') or {})}",
        flush=True,
    )
    print(f"磁盘占用:          {used_mb:.1f} MB", flush=True)
    formal_select_rel = paths.get("formal_select")
    if formal_select_rel:
        formal_select_path = project_path(formal_select_rel, args.project_root).resolve()
        if formal_select_path.is_file():
            doc = json.loads(formal_select_path.read_text(encoding="utf-8"))
            status = doc.get("status", "UNKNOWN")
            qualified = doc["qualified"]
            print(
                f"合格录制清单:      {status}（{qualified} 条） -> {formal_select_path}",
                flush=True,
            )
        else:
            print(
                f"合格录制清单:      未生成（完成正式采集后自动生成于 {formal_select_path}）",
                flush=True,
            )
    print("======================================", flush=True)


def _print_startup_info(args: argparse.Namespace, config: dict[str, Any], ledger: Ledger) -> None:
    ledger_path = project_path(config["paths"]["ledger"], args.project_root)
    ledger_path.parent.mkdir(parents=True, exist_ok=True)
    detail_path = _unique_timestamped_path(ledger_path.parent, "startup", ".yaml")
    detail_doc: dict[str, Any] = {
        "source": args.command,
        "selection": {
            key: args.selection[key]
            for key in ("mode", "scenario_id", "binding")
            if args.selection is not None and key in args.selection
        }
        if args.selection is not None
        else None,
        "campaign_config": str(project_path(args.campaign_config, args.project_root)),
        "runtime_config": str(project_path(args.runtime_config, args.project_root)),
        "purpose": args.purpose,
        "episodes": args.episodes,
        "max_failures": args.max_failures,
        "campaign": config,
    }
    if getattr(args, "backend_log", None) is not None:
        detail_doc["backend_log"] = str(args.backend_log)
    if getattr(args, "policy_endpoint", None) is not None:
        detail_doc["policy_endpoint"] = str(args.policy_endpoint)
    detail_path.write_text(
        "# 采集配方与运行参数\n" + yaml.safe_dump(detail_doc, sort_keys=False, allow_unicode=True),
        encoding="utf-8",
    )
    print(f"=== 采集启动 ({args.command}) ===", flush=True)
    if args.selection is not None:
        print(f"方案: {args.selection['scenario_id']}", flush=True)
        print(f"Binding: {args.selection['binding']['path']}", flush=True)
    print(
        f"来源: {args.command} | 用途: {args.purpose} | 目标: 合格 {args.episodes} 条 | "
        f"连败上限: {args.max_failures}",
        flush=True,
    )
    if getattr(args, "backend_log", None) is not None:
        print(f"Backend 日志: {args.backend_log}", flush=True)
    if getattr(args, "policy_endpoint", None) is not None:
        print(f"策略服务: {args.policy_endpoint}", flush=True)
    print(f"详细参数: {detail_path}", flush=True)
    _print_status(args, config, ledger.records())


def main(argv: list[str] | None = None) -> int:
    cli = parser()
    args = cli.parse_args(argv)
    args.project_root = (args.sub_project_root or args.project_root or ROOT).resolve()

    if args.command == "status":
        try:
            _resolve_selection(args, cli)
            config = _scenario_campaign_config(
                Path(args.campaign_config),
                robot=args.robot,
                backend=args.backend,
                task=args.task,
                source="status",
            )
            records = read_records(project_path(config["paths"]["ledger"], args.project_root))
            _print_status(args, config, records)
            return 0
        except (CampaignError, OSError, ValueError) as error:
            print(f"错误: 查询采集状态失败: {error}", file=sys.stderr)
            return 2

    if (
        getattr(args, "target_episodes", None) is not None
        and getattr(args, "worker_manifest", None) is None
    ):
        cli.error("--target-episodes is supported through record_parallel.sh")

    try:
        _resolve_selection(args, cli)
        if args.command == "teacher" and args.backend_log is not None:
            args.backend_log = project_path(args.backend_log, args.project_root).resolve()
        config = _scenario_campaign_config(
            Path(args.campaign_config),
            robot=args.robot,
            backend=args.backend,
            task=args.task,
            source=args.command,
        )
        if getattr(args, "worker_manifest", None) is not None:
            from dual_arm_runtime.offline.collection.record_pool import record_parallel

            return record_parallel(args, config)
        code = _preflight(args)
        if code:
            return code
        paths = config["paths"]
        if "formal_select" in paths:
            project_path(paths["formal_select"], args.project_root).parent.mkdir(
                parents=True, exist_ok=True
            )
        ledger = Ledger(
            project_path(paths["ledger"], args.project_root),
            project_path(paths["lock"], args.project_root),
        )
        _print_startup_info(args, config, ledger)
        return record(args, config, ledger)
    except (CampaignError, OSError, ValueError) as error:
        message = str(error)
        hint = (
            "（请先在仿真后端容器启动 scripts/backend.sh --role teacher，"
            "或通过 --backend-log 指定后端 log 目录）"
            if "teacher backend log is missing" in message
            else ""
        )
        print(f"错误: 采集失败: {message}{hint}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
