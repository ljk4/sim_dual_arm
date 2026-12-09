#!/usr/bin/env python3
"""Host-only launcher for isolated headless recording workers (stdlib + Docker)."""

from __future__ import annotations

import argparse
import concurrent.futures
import json
import random
import signal
import subprocess
import sys
import time
from pathlib import Path

from host import docker_pool as _pool
from host.docker_pool import (
    CONTAINER_MOUNTS,
    HARDWARE_CHOICES,
    MAX_PARALLEL_WORKERS,
    ROOT,
    BaseDockerWorkers,
    ResolvedHardwareOverride,
    automatic_workers,
    container_path_to_host,
    format_environment_summary,
    host_path_to_container,
    positive_int,
    resolve_pool_hardware,
    scenario_root,
    shared_root_to_container,
)


def parser() -> argparse.ArgumentParser:
    result = argparse.ArgumentParser(
        prog="./record_parallel.sh",
        description=__doc__,
    )
    result.add_argument(
        "--source",
        choices=("teacher", "policy"),
        default="teacher",
        help="headless collection source: teacher (default) or policy (teleop/drag are single-stream)",
    )
    quantity = result.add_mutually_exclusive_group()
    quantity.add_argument(
        "--episodes",
        type=positive_int,
        help="number of NEW qualified episodes (default: 1)",
    )
    quantity.add_argument(
        "--target-episodes",
        type=positive_int,
        help="resume until the campaign has this many qualified episodes in total",
    )
    result.add_argument(
        "--workers",
        default="auto",
        help=f"1..{MAX_PARALLEL_WORKERS} or auto (default: auto)",
    )
    result.add_argument(
        "--hardware",
        choices=HARDWARE_CHOICES,
        default=None,
        help="orthogonal hardware profile for --workers auto (auto or profile name)",
    )
    result.add_argument(
        "--max-failures",
        type=positive_int,
        default=3,
        help="stop after this many consecutive unqualified attempts per worker (default: 3)",
    )
    result.add_argument("--purpose", choices=("formal", "pilot"), default="formal")
    result.add_argument("--project-root", type=Path, default=ROOT)
    result.add_argument("--robot")
    result.add_argument("--backend")
    result.add_argument("--task")
    result.add_argument(
        "--shared-root",
        type=Path,
        help="host path of the scenario shared tree (default: <project>/shared)",
    )
    result.add_argument(
        "--campaign-config",
        default=None,
        help="direct campaign recipe (conflicts with --robot/--backend/--task)",
    )
    result.add_argument(
        "--runtime-config",
        default=None,
        help="direct runtime recipe (conflicts with --robot/--backend/--task)",
    )
    result.add_argument(
        "--backend-config",
        default=None,
        help="direct simulation backend recipe (conflicts with --robot/--backend/--task)",
    )
    result.add_argument(
        "--policy-endpoint",
        metavar="HOST:PORT",
        default=None,
        help="PolicyService gRPC address (only valid with --source policy)",
    )
    result.add_argument("--domain-base", type=int)
    return result


class DockerWorkers(BaseDockerWorkers):
    def __init__(self, args: argparse.Namespace, directory: Path) -> None:
        super().__init__(args, directory, batch_name=directory.name)

    def preflight_command(self) -> list[str]:
        source = getattr(self.args, "source", "teacher")
        command = [
            "python3",
            "-m",
            "dual_arm_runtime.offline.collection.record_preflight",
            "--project-root",
            "/app",
            "--source",
            source,
            "--purpose",
            self.args.purpose,
            "--parallel",
        ]
        if getattr(self.args, "robot", None) is not None:
            command += [
                "--robot",
                self.args.robot,
                "--backend",
                self.args.backend,
                "--task",
                self.args.task,
                "--shared-root",
                shared_root_to_container(
                    getattr(self.args, "shared_root", None), self.args.project_root
                ),
            ]
        else:
            command += [
                "--campaign-config",
                host_path_to_container(self.args.campaign_config, self.args.project_root),
                "--runtime-config",
                host_path_to_container(self.args.runtime_config, self.args.project_root),
                "--backend-config",
                host_path_to_container(self.args.backend_config, self.args.project_root),
            ]
        if self.args.target_episodes is not None:
            command += ["--target-episodes", str(self.args.target_episodes)]
        return command

    def preflight(self) -> dict:
        """Resolve the binding and validate every read-only gate before Docker work."""
        self.ensure_runtime()
        result = subprocess.run(
            self.runtime_command(self.preflight_command()),
            check=False,
            capture_output=True,
            text=True,
            timeout=120,
        )
        if result.returncode:
            message = result.stderr.strip()
            try:
                message = json.loads(message.splitlines()[-1])["error"]
            except (ValueError, KeyError, IndexError):
                message = message or f"preflight exited {result.returncode}"
            raise RuntimeError(f"preflight failed: {message}")
        self.plan = json.loads(result.stdout)
        return self.plan

    def resolve_target(self, plan: dict) -> bool:
        """Read campaign progress before creating any simulation workers."""
        status = plan["campaign_status"]
        current = int(status["purposes"][self.args.purpose]["qualified"])
        self.args.episodes = max(0, self.args.target_episodes - current)
        print(
            f"{self.args.purpose} 合格总数 {current}/{self.args.target_episodes}，"
            f"本次需补采 {self.args.episodes} 条",
            flush=True,
        )
        return self.args.episodes == 0

    def prepare(self, plan: dict | None = None) -> list[dict]:
        self.ensure_runtime()
        source = getattr(self.args, "source", "teacher")
        result = subprocess.run(
            self.runtime_command(
                [
                    "python3",
                    "-m",
                    "dual_arm_runtime.offline.collection.record_workers",
                    "--directory",
                    host_path_to_container(self.directory, self.args.project_root),
                    "--workers",
                    str(self.args.workers),
                    "--domain-base",
                    str(self.args.domain_base),
                    "--source",
                    source,
                    *self._worker_selection_arguments(plan),
                ]
            ),
            capture_output=True,
            text=True,
            timeout=60,
        )
        if result.returncode:
            raise RuntimeError(result.stderr.strip() or result.stdout.strip())
        return json.loads((self.directory / "workers.json").read_text())["workers"]

    def run(self, plan: dict | None = None) -> int:
        relative = Path(host_path_to_container(self.directory, self.args.project_root))
        source = getattr(self.args, "source", "teacher")
        selection_arguments = self._scenario_selection_arguments(plan)
        if selection_arguments is None:
            selection_arguments = [
                "--campaign-config",
                host_path_to_container(self.args.campaign_config, self.args.project_root),
                "--runtime-config",
                host_path_to_container(self.args.runtime_config, self.args.project_root),
            ]
        command = self.runtime_command(
            [
                "python3",
                "-m",
                "dual_arm_runtime.offline.collection.record",
                source,
                "--episodes",
                str(self.args.episodes),
                "--max-failures",
                str(self.args.max_failures),
                "--purpose",
                self.args.purpose,
                *selection_arguments,
                *(
                    ["--policy-endpoint", self.args.policy_endpoint]
                    if source == "policy" and getattr(self.args, "policy_endpoint", None) is not None
                    else []
                ),
                "--worker-manifest",
                str(relative / "workers.json"),
                *(
                    ["--target-episodes", str(self.args.target_episodes)]
                    if self.args.target_episodes is not None
                    else []
                ),
            ],
            pid_file=str(relative / "controller.pid"),
        )
        self.controller = subprocess.Popen(command, start_new_session=True)
        return self.controller.wait()

    def cleanup(self) -> None:
        # Delegate through module-local subprocess so unit test monkeypatching works.
        original = _pool.subprocess
        _pool.subprocess = subprocess
        try:
            super().cleanup()
        finally:
            _pool.subprocess = original


def _print_startup_info(
    args: argparse.Namespace,
    plan: dict,
    directory: Path,
    *,
    hardware_resolved: ResolvedHardwareOverride | None = None,
) -> None:
    print(f"=== 并行采集启动 ({args.source}) ===", flush=True)
    selection = plan.get("selection") or {}
    if selection.get("mode") == "scenario":
        print(
            f"方案: {selection.get('robot')}/{selection.get('backend')}/{selection.get('task')} | "
            f"Binding: {(selection.get('binding') or {}).get('path', '-')}",
            flush=True,
        )
    else:
        print(f"Campaign 配置: {args.campaign_config}", flush=True)
        print(f"Runtime 配置: {args.runtime_config}", flush=True)
        print(f"Backend 配置: {args.backend_config}", flush=True)
    if hardware_resolved is not None:
        print(
            f"硬件档位: {hardware_resolved.profile_name}（请求: {hardware_resolved.requested}） | "
            f"{format_environment_summary(hardware_resolved.snapshot)}",
            flush=True,
        )
        for hint in hardware_resolved.hints:
            print(f"资源提示: {hint}", flush=True)
    target = (
        f"目标总数 {args.target_episodes}"
        if args.target_episodes is not None
        else f"本次 {args.episodes} 条"
    )
    print(
        f"来源: {args.source} | 用途: {args.purpose} | {target} | "
        f"并行 worker: {args.workers}（无可视化） | "
        f"最大连败: {args.max_failures}",
        flush=True,
    )
    if args.policy_endpoint is not None:
        print(f"策略服务: {args.policy_endpoint}", flush=True)
    print(f"批次目录: {directory}", flush=True)
    status = plan.get("campaign_status")
    if isinstance(status, dict):
        formal = (status.get("purposes") or {}).get("formal", {})
        print(
            f"当前台账: 正式合格 {formal.get('qualified', 0)} 条",
            flush=True,
        )


def main(argv: list[str] | None = None) -> int:
    cli = parser()
    args = cli.parse_args(argv)
    if args.episodes is None and args.target_episodes is None:
        args.episodes = 1
    if args.policy_endpoint is not None and args.source != "policy":
        cli.error("--policy-endpoint requires --source policy")
    try:
        if any(value is not None for value in (args.robot, args.backend, args.task)):
            if not (args.robot and args.backend and args.task):
                cli.error("--robot, --backend, and --task must be passed together")
            explicit = [
                name
                for name in ("campaign_config", "runtime_config", "backend_config")
                if getattr(args, name) is not None
            ]
            if explicit:
                cli.error(
                    "--robot/--backend/--task cannot be combined with "
                    + ", ".join("--" + name.replace("_", "-") for name in explicit)
                )
        else:
            if args.shared_root is not None:
                cli.error("--shared-root requires --robot/--backend/--task")
            missing = [
                name
                for name in ("campaign_config", "runtime_config", "backend_config")
                if getattr(args, name) is None
            ]
            if missing:
                cli.error(
                    "one of --robot/--backend/--task or all of --campaign-config/"
                    "--runtime-config/--backend-config is required"
                )
        hardware_resolved: ResolvedHardwareOverride | None = None
        if args.workers == "auto":
            if args.hardware is not None:
                hardware_resolved = resolve_pool_hardware(args.hardware)
                args.workers = int(hardware_resolved.overrides["parallel_workers"])
            else:
                args.workers = automatic_workers()
        else:
            args.workers = int(args.workers)
        if not 1 <= args.workers <= MAX_PARALLEL_WORKERS:
            raise ValueError(f"workers must be 1..{MAX_PARALLEL_WORKERS} or auto")
        if args.domain_base is None:
            args.domain_base = random.randint(100, 200 - args.workers)
        if not 0 <= args.domain_base <= 232 - args.workers + 1:
            raise ValueError("ROS domain IDs must stay in 0..232")
        args.project_root = args.project_root.resolve()
    except ValueError as error:
        cli.error(str(error))
    pools_root = (
        scenario_root(args.project_root / "output", args.robot, args.backend, args.task)
        / "logs"
        / "collection"
        / "record-pools"
    )
    pool_stamp = time.strftime("%Y%m%d_%H%M%S")
    directory = pools_root / f"pool_{pool_stamp}"
    if directory.exists():
        suffix = 2
        while (pools_root / f"pool_{pool_stamp}_{suffix}").exists():
            suffix += 1
        directory = pools_root / f"pool_{pool_stamp}_{suffix}"
    docker = DockerWorkers(args, directory)

    def interrupted(signum: int, frame: object) -> None:
        raise KeyboardInterrupt

    previous = signal.signal(signal.SIGTERM, interrupted)
    try:
        plan = docker.preflight()
        if args.target_episodes is not None:
            reached = docker.resolve_target(plan)
            if reached:
                if args.episodes is None:
                    args.episodes = 0
                _print_startup_info(args, plan, directory, hardware_resolved=hardware_resolved)
                return 0
            args.workers = min(args.workers, args.episodes)
            _print_startup_info(args, plan, directory, hardware_resolved=hardware_resolved)
        else:
            args.workers = min(args.workers, args.episodes)
            _print_startup_info(args, plan, directory, hardware_resolved=hardware_resolved)
        directory.parent.mkdir(parents=True, exist_ok=True)
        workers = docker.prepare(plan)
        print(f"正在启动 {args.workers} 个无头仿真 worker 并等待就绪...", flush=True)
        with concurrent.futures.ThreadPoolExecutor(max_workers=args.workers) as executor:
            list(executor.map(docker.start_backend, workers))
        docker.wait_ready(workers)
        print(f"全部 {args.workers} 个 worker 已就绪，开始并行采集。", flush=True)
        return docker.run(plan)
    except KeyboardInterrupt:
        print("\n收到中断信号，正在停止并行采集并清理 worker 容器...", file=sys.stderr, flush=True)
        return 130
    except (OSError, RuntimeError, ValueError, subprocess.SubprocessError) as error:
        print(f"错误: 并行采集失败: {error}", file=sys.stderr, flush=True)
        return 2
    finally:
        signal.signal(signal.SIGTERM, previous)
        docker.cleanup()


__all__ = [
    "CONTAINER_MOUNTS",
    "DockerWorkers",
    "ROOT",
    "automatic_workers",
    "container_path_to_host",
    "host_path_to_container",
    "main",
    "parser",
    "positive_int",
    "shared_root_to_container",
]


if __name__ == "__main__":
    raise SystemExit(main())
