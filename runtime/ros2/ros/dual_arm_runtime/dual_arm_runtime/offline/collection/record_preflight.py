#!/usr/bin/env python3
"""Read-only collection preflight executed inside the runtime container.

The host parallel launcher calls this before it creates a pool directory,
reserves budget, allocates a seed or starts a simulation backend.  The command
prints one JSON plan to stdout and all diagnostics to stderr.  It never writes
a ledger or campaign attempt.
"""

from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
from pathlib import Path
from typing import Any

from robot_contracts.project_paths import project_path

from dual_arm_runtime.offline.collection.campaign_ledger import (
    CampaignError,
    check_environment,
    read_records,
    summarize,
)
from dual_arm_runtime.offline.collection.campaign_ledger import (
    load as load_campaign,
)
from dual_arm_runtime.offline.collection.collect_attempt import (
    policy_sdk_check_command,
    sdk_check_command,
)
from dual_arm_runtime.offline.collection.scenario_selection import (
    _check_runtime_references,
    _check_teacher_templates,
    _load_yaml,
    direct_selection,
    select_collection,
    select_policy_collection,
)

ROOT = Path(os.environ.get("PROJECT_ROOT") or Path(__file__).resolve().parents[7])


def _sdk_check(
    project_root: Path,
    *,
    robot: str | None = None,
    backend: str | None = None,
    task: str | None = None,
    shared_root: Path | None = None,
    source: str = "teacher",
) -> tuple[int, str]:
    result = subprocess.run(
        sdk_check_command(
            project_root,
            robot=robot,
            backend=backend,
            task=task,
            shared_root=shared_root,
        ),
        check=False,
        capture_output=True,
        text=True,
    )
    if result.returncode or source != "policy":
        return result.returncode, (result.stdout + result.stderr).strip()
    policy_result = subprocess.run(
        policy_sdk_check_command(project_root, shared_root=shared_root),
        check=False,
        capture_output=True,
        text=True,
    )
    return policy_result.returncode, (policy_result.stdout + policy_result.stderr).strip()


def _campaign_status(project_root: Path, config: dict[str, Any]) -> dict[str, Any]:
    paths = config["paths"]
    output = (project_path(str(paths["attempts_root"]), project_root)).resolve()
    records = read_records(project_path(str(paths["ledger"]), project_root))
    return summarize(records, config, output)


def build_plan(args: argparse.Namespace) -> dict[str, Any]:
    project_root = Path(args.project_root).resolve()
    source = getattr(args, "source", "teacher")
    if any(value is not None for value in (args.robot, args.backend, args.task)):
        if not (args.robot and args.backend and args.task):
            raise CampaignError("--robot, --backend, and --task must be passed together")
        if args.campaign_config is not None or args.runtime_config is not None:
            raise CampaignError(
                "--robot/--backend/--task cannot be combined with --campaign-config/--runtime-config"
            )
        if args.backend_config is not None:
            raise CampaignError(
                "--robot/--backend/--task cannot be combined with --backend-config"
            )
        if source == "policy":
            selection = select_policy_collection(
                robot=args.robot,
                backend=args.backend,
                task=args.task,
                shared_root=args.shared_root,
                project_root=project_root,
                binding_sha256=args.binding_sha256,
                require_parallel=args.parallel,
            )
            campaign_path = Path(selection["recipes"]["campaign"]["path"])
            runtime_path = Path(selection["recipes"]["runtime_policy"]["path"])
            backend_path = (
                Path(selection["recipes"]["simulation_policy"]["path"])
                if "simulation_policy" in selection["recipes"]
                else None
            )
        else:
            selection = select_collection(
                robot=args.robot,
                backend=args.backend,
                task=args.task,
                shared_root=args.shared_root,
                project_root=project_root,
                binding_sha256=args.binding_sha256,
                require_parallel=args.parallel,
            )
            campaign_path = Path(selection["recipes"]["campaign"]["path"])
            runtime_path = Path(selection["recipes"]["runtime_teacher"]["path"])
            backend_path = Path(selection["recipes"]["simulation_teacher"]["path"])
    elif args.shared_root is not None:
        raise CampaignError("--shared-root requires --robot/--backend/--task")
    else:
        if args.campaign_config is None or args.runtime_config is None:
            raise CampaignError(
                "direct preflight requires --campaign-config and --runtime-config"
            )
        if args.parallel and args.backend_config is None:
            raise CampaignError("parallel preflight requires --backend-config")
        selection = direct_selection(
            campaign=args.campaign_config,
            runtime_config=args.runtime_config,
            backend_config=args.backend_config,
            project_root=project_root,
            source=source,
        )
        runtime_field = "runtime_policy" if source == "policy" else "runtime_teacher"
        backend_field = "simulation_policy" if source == "policy" else "simulation_teacher"
        campaign_path = Path(selection["recipes"]["campaign"]["path"])
        runtime_path = Path(selection["recipes"][runtime_field]["path"])
        backend_path = (
            Path(selection["recipes"][backend_field]["path"])
            if backend_field in selection["recipes"]
            else None
        )
        runtime_document = _load_yaml(runtime_path, f"runtime {source} recipe")
        _check_runtime_references(runtime_path, runtime_document)
        if source == "policy":
            if runtime_document.get("action_source") != "policy":
                raise CampaignError(
                    f"runtime policy recipe must declare action_source: policy ({runtime_path})"
                )
            if backend_path is not None:
                backend_document = _load_yaml(backend_path, "simulation policy recipe")
                robot_section = backend_document.get("robot")
                if not isinstance(robot_section, dict):
                    raise CampaignError(
                        f"simulation policy recipe has no robot object: {backend_path}"
                    )
                if "task_mode" in robot_section and robot_section.get("task_mode") != "inference":
                    raise CampaignError(
                        f"simulation policy recipe must declare robot.task_mode: inference ({backend_path})"
                    )
        elif backend_path is not None:
            backend_document = _load_yaml(backend_path, "simulation teacher recipe")
            _check_teacher_templates(
                runtime_path,
                runtime_document,
                backend_path,
                backend_document,
                require_parallel=args.parallel,
            )

    config = load_campaign(campaign_path)
    if source == "policy":
        config = {
            **config,
            "paths": {**dict(config.get("paths") or {}), "required_paths": []},
        }
    paths = config["paths"]
    attempts_root = (project_path(str(paths["attempts_root"]), project_root)).resolve()
    check_environment(project_root, config, attempts_root)
    status = _campaign_status(project_root, config)
    if args.target_episodes is not None and args.target_episodes < 1:
        raise CampaignError("--target-episodes must be positive")
    plan: dict[str, Any] = {
        "source": source,
        "selection": selection,
        "campaign_config": str(campaign_path),
        "runtime_config": str(runtime_path),
        "backend_config": None if backend_path is None else str(backend_path),
        "campaign_status": status,
        "stop_grace_s": float(config.get("launch", {}).get("stop_grace_s", 10.0)),
        "sdk": {"checked": not args.skip_sdk_check, "ok": None},
    }
    if not args.skip_sdk_check:
        code, output = _sdk_check(
            project_root,
            robot=args.robot,
            backend=args.backend,
            task=args.task,
            shared_root=args.shared_root,
            source=source,
        )
        plan["sdk"] = {"checked": True, "ok": code == 0, "output": output}
        if code:
            raise CampaignError(f"SDK check failed ({code}): {output}")
    return plan


def parser() -> argparse.ArgumentParser:
    result = argparse.ArgumentParser(description=__doc__)
    result.add_argument("--project-root", type=Path, default=ROOT)
    result.add_argument("--shared-root", type=Path)
    result.add_argument("--source", choices=("teacher", "policy"), default="teacher")
    result.add_argument("--robot")
    result.add_argument("--backend")
    result.add_argument("--task")
    result.add_argument("--binding-sha256")
    result.add_argument("--campaign-config", type=Path)
    result.add_argument("--runtime-config", type=Path)
    result.add_argument("--backend-config", type=Path)
    result.add_argument("--parallel", action="store_true")
    result.add_argument("--purpose", choices=("formal", "pilot"), default="formal")
    result.add_argument("--target-episodes", type=int)
    result.add_argument("--skip-sdk-check", action="store_true", help=argparse.SUPPRESS)
    return result


def main(argv: list[str] | None = None) -> int:
    args = parser().parse_args(argv)
    try:
        plan = build_plan(args)
    except (CampaignError, OSError) as error:
        print(json.dumps({"error": str(error)}), file=sys.stderr)
        return 2
    json.dump(plan, sys.stdout, indent=2, sort_keys=True, allow_nan=False)
    sys.stdout.write("\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
