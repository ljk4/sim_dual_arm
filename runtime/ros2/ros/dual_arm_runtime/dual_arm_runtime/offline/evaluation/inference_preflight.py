"""Read-only preflight for the parallel inference launcher (runs in runtime)."""

from __future__ import annotations

import argparse
import json
import os
import sys
from pathlib import Path
from typing import Any

from robot_contracts.io import sha256_file
from robot_contracts.project_paths import project_path

from dual_arm_runtime.offline.collection.collect_attempt import check_ros_sdk
from dual_arm_runtime.offline.collection.scenario_selection import select_inference

ROOT = Path(os.environ.get("PROJECT_ROOT") or Path(__file__).resolve().parents[7])


def _record(field: str, value: Path, project_root: Path) -> dict[str, object]:
    path = project_path(value, project_root).resolve()
    if not path.is_file():
        raise ValueError(f"direct {field} recipe is missing: {path}")
    return {
        "field": f"direct.{field}",
        "declared": None,
        "path": str(path),
        "sha256": sha256_file(path),
    }


def effective_runtime_metadata(
    args: argparse.Namespace,
    runtime_config: Path,
    selection: dict[str, Any],
    project_root: Path,
) -> dict[str, Any]:
    """Resolve the exact Runtime variant and CLI overrides without motion or ROS."""
    from dual_arm_runtime.runtime_config import (
        load_runtime_configuration,
        load_runtime_configuration_document,
    )
    from dual_arm_runtime.scenario_runtime import resolve_scenario_runtime

    overrides = {"record_mode": args.record_mode, "policy_endpoint": args.policy_endpoint}
    if args.runtime_variant is None:
        configuration = load_runtime_configuration(runtime_config, project_root, **overrides)
    else:
        resolved = resolve_scenario_runtime(
            robot=selection["robot"],
            backend=selection["backend"],
            task=selection["task"],
            shared_root=args.shared_root,
            project_root=project_root,
            variant=args.runtime_variant,
        )
        configuration = load_runtime_configuration_document(
            resolved.document,
            source=resolved.source,
            base_dir=resolved.base_dir,
            project_root=project_root,
            selection=resolved.selection,
            **overrides,
        )
    recipe = configuration.recipe
    if recipe.policy is None:
        raise ValueError("parallel inference requires a policy Runtime recipe")
    return {
        "policy_endpoint": recipe.policy.endpoint,
        "record_mode": recipe.recording.mode,
        "homing": {"on_start": recipe.homing.on_start, "on_finish": recipe.homing.on_finish},
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--project-root", type=Path, default=ROOT)
    parser.add_argument("--robot")
    parser.add_argument("--backend")
    parser.add_argument("--task")
    parser.add_argument("--shared-root", type=Path)
    parser.add_argument("--runtime-config", type=Path)
    parser.add_argument("--backend-config", type=Path)
    parser.add_argument("--runtime-variant")
    parser.add_argument("--record-mode", choices=("full", "telemetry_only", "off"))
    parser.add_argument("--policy-endpoint")
    args = parser.parse_args(argv)
    if any(value is not None for value in (args.robot, args.backend, args.task)):
        if not (args.robot and args.backend and args.task):
            parser.error("--robot, --backend, and --task must be passed together")
        if args.runtime_config is not None or args.backend_config is not None:
            parser.error("--robot/--backend/--task cannot be combined with direct recipes")
    else:
        if args.shared_root is not None or args.runtime_variant is not None:
            parser.error("--shared-root and --runtime-variant require --robot/--backend/--task")
        if args.runtime_config is None or args.backend_config is None:
            parser.error("direct mode requires --runtime-config and --backend-config")
    code = check_ros_sdk(
        args.project_root,
        robot=args.robot,
        backend=args.backend,
        task=args.task,
        shared_root=args.shared_root,
    )
    if code:
        return code
    try:
        if args.robot is not None:
            selection = select_inference(
                robot=args.robot,
                backend=args.backend,
                task=args.task,
                shared_root=args.shared_root,
                project_root=args.project_root,
            )
        else:
            selection = {
                "mode": "direct",
                "robot": None,
                "backend": None,
                "task": None,
                "scenario_id": None,
                "binding": None,
                "recipes": {
                    "runtime_policy": _record(
                        "runtime_policy", args.runtime_config, args.project_root
                    ),
                    "simulation_policy": _record(
                        "simulation_policy", args.backend_config, args.project_root
                    ),
                },
                "overrides": ["direct recipes supplied explicitly"],
            }
        runtime_metadata = effective_runtime_metadata(
            args, Path(selection["recipes"]["runtime_policy"]["path"]), selection, args.project_root
        )
    except Exception as error:  # noqa: BLE001 - preflight reports one bounded reason
        print(json.dumps({"error": str(error)}), file=sys.stderr, flush=True)
        return 2
    print(json.dumps({"selection": selection, "runtime_metadata": runtime_metadata}), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
