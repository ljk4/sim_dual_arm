"""User-started teleop collection with the existing reservation and quality ledger."""

from __future__ import annotations

import argparse
import json
import os
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

from robot_contracts.binding import load_binding
from robot_contracts.project_paths import container_data_root, resolve_shared_root, scenario_root

from dual_arm_runtime.offline.collection.campaign import (
    _finish_attempt,
    _reserve,
    write_formal_selection,
)
from dual_arm_runtime.offline.collection.campaign_ledger import Ledger
from dual_arm_runtime.offline.collection.campaign_ledger import load as load_campaign
from dual_arm_runtime.offline.progress import (
    ascii_bar,
    finish_progress_line,
    is_progress_tty,
    write_progress_line,
)
from dual_arm_runtime.runtime_config import (
    load_runtime_configuration,
    load_runtime_configuration_document,
)
from dual_arm_runtime.scenario_runtime import resolve_scenario_runtime
from dual_arm_runtime.teleop.export import export_teleop_episode


def _positive(value: str) -> int:
    number = int(value)
    if number <= 0:
        raise argparse.ArgumentTypeError("must be positive")
    return number


def _collection_configuration(campaign_path: Path, root: Path) -> dict:
    """Consume the campaign budget while keeping products under this selection."""
    return {
        "budget": load_campaign(campaign_path)["budget"],
        "paths": {
            "ledger": str(root / "logs/collection/attempts.jsonl"),
            "formal_select": str(root / "datasets/raw/formal-select.json"),
        },
        "quality": {"sidecar": "export/quality.json"},
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--project-root", type=Path, default=Path("/app"))
    selection = parser.add_mutually_exclusive_group(required=True)
    selection.add_argument("--robot")
    selection.add_argument("--config", type=Path)
    parser.add_argument("--backend")
    parser.add_argument("--task")
    parser.add_argument("--shared-root", type=Path)
    parser.add_argument(
        "--campaign-config", type=Path, help="campaign budget recipe, required with --config"
    )
    parser.add_argument("--purpose", choices=("pilot", "formal"), required=True)
    parser.add_argument("--count", type=_positive, default=1)
    parser.add_argument("--max-consecutive-failures", type=_positive, default=3)
    parser.add_argument("--device-name", default="")
    parser.add_argument("--device-id", type=int, default=0)
    parser.add_argument(
        "--external-joy", action="store_true", help="use an already running /teleop/joy publisher"
    )
    parser.add_argument(
        "--hud", action="store_true", help="serve the three cameras and teleop state on localhost"
    )
    parser.add_argument("--hud-port", type=int, default=8766)
    args = parser.parse_args(argv)
    if args.robot is not None and (args.backend is None or args.task is None):
        parser.error("--robot, --backend and --task must be passed together")
    if args.config is not None and (args.backend is not None or args.task is not None):
        parser.error("--config conflicts with --backend/--task")
    if args.config is not None and args.campaign_config is None:
        parser.error("--config requires --campaign-config")
    if args.robot is not None and args.campaign_config is not None:
        parser.error("--campaign-config requires --config; scenario selection uses its binding")
    root = scenario_root(container_data_root(), args.robot, args.backend, args.task)
    if args.robot:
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
        campaign = binding.references.get("recipes.campaign")
        if campaign is None:
            parser.error("selected binding declares no recipes.campaign budget")
        campaign_path = campaign.path
        configuration = load_runtime_configuration_document(
            resolved.document,
            source=resolved.source,
            base_dir=resolved.base_dir,
            project_root=args.project_root,
            selection=resolved.selection,
        )
        runtime_args = [
            "--robot",
            args.robot,
            "--backend",
            args.backend,
            "--task",
            args.task,
            "--role",
            "teleop",
        ]
        if args.shared_root is not None:
            runtime_args += ["--shared-root", str(args.shared_root)]
    else:
        configuration = load_runtime_configuration(args.config, args.project_root)
        runtime_args = ["--config", str(args.config.resolve())]
        campaign_path = args.campaign_config.resolve()
    if configuration.recipe.teleop is None:
        parser.error("selected recipe must use action_source: teleop_gamepad")
    if not args.external_joy and not Path("/dev/input").is_dir():
        parser.error(
            "/dev/input is unavailable; connect the controller "
            "and run ./env.sh up runtime on the host"
        )
    config = _collection_configuration(campaign_path, root)
    root.mkdir(parents=True, exist_ok=True)
    print(
        f"Binding/recipe: {configuration.configuration_source}\n"
        f"Teleop: {configuration.recipe.teleop.config}\n"
        f"Campaign budget: {campaign_path}\nOutput: {root}\n"
        "Effective: period=50ms, block=2, "
        f"timeout={configuration.teleop_settings['input_timeout_s']}s, "
        f"purpose={args.purpose}, count={args.count}, external_joy={args.external_joy}\n"
        f"Budget: pilot_seed_first={config['budget']['pilot_seed_first']}, "
        f"formal_seed_first={config['budget']['formal_seed_first']}, "
        f"min_free_bytes={config['budget']['min_free_bytes']}",
        flush=True,
    )
    print(
        "Start 开始/结束；LT 按住使能；LB 换臂后先释放 LT；RB 姿态；RT 夹爪；右摇杆按键精细档；"
        "View 丢弃；X+Y 锁存软停。",
        flush=True,
    )
    ledger = Ledger(root / "logs/collection/attempts.jsonl", root / "logs/collection/.ledger.lock")
    children: list[subprocess.Popen] = []
    active: subprocess.Popen | None = None
    previous = {}

    def interrupt(signum: int, _frame: object) -> None:
        if active is not None and active.poll() is None:
            active.send_signal(signal.SIGINT)
        raise KeyboardInterrupt

    try:
        for signum in (signal.SIGINT, signal.SIGTERM):
            previous[signum] = signal.signal(signum, interrupt)
        if not args.external_joy:
            joy_log = root / "logs/collection/joy.log"
            joy_log.parent.mkdir(parents=True, exist_ok=True)
            with joy_log.open("a") as log:
                command = [
                    "ros2",
                    "run",
                    "joy",
                    "game_controller_node",
                    "--ros-args",
                    "-r",
                    "joy:=" + configuration.recipe.teleop.joy_topic,
                    "-r",
                    "joy/set_feedback:=" + configuration.recipe.teleop.joy_topic + "/set_feedback",
                    "-p",
                    "autorepeat_rate:=50.0",
                    "-p",
                    "deadzone:=0.0",
                    "-p",
                    "coalesce_interval_ms:=1",
                ]
                command += (
                    ["-p", f"device_name:={args.device_name}"]
                    if args.device_name
                    else ["-p", f"device_id:={args.device_id}"]
                )
                children.append(
                    subprocess.Popen(
                        command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True
                    )
                )
        if args.hud:
            command = [
                sys.executable,
                "-m",
                "dual_arm_runtime.teleop.hud",
                "--port",
                str(args.hud_port),
                "--namespace",
                configuration.recipe.robot_namespace,
                "--cameras",
                *configuration.profile.camera_names,
            ]
            children.append(subprocess.Popen(command, start_new_session=True))
            print(f"HUD: http://127.0.0.1:{args.hud_port}", flush=True)
        qualified = failures = 0
        while qualified < args.count and failures < args.max_consecutive_failures:
            if any(child.poll() is not None for child in children):
                raise RuntimeError("joy or HUD process exited; see logs/collection/joy.log")
            if shutil.disk_usage(root).free < config["budget"]["min_free_bytes"]:
                raise RuntimeError("insufficient free space for recording")
            reserve_args = argparse.Namespace(
                purpose=args.purpose,
                kind="rollout",
                mode="teleop_gamepad",
                seed=None,
                episode_id=None,
                runtime_config=configuration.configuration_source,
            )
            run_id = f"teleop-{time.time_ns()}"
            attempt = _reserve(ledger, config, reserve_args, root / "datasets/raw", run_id)
            started = time.monotonic()
            logs = root / "logs/collection/attempts" / attempt.directory.name
            logs.mkdir(parents=True)
            raw = attempt.directory / "raw"
            code, failure = 1, ""
            ledger.append(
                {
                    "event": "RUNNING",
                    "attempt_id": attempt.attempt_id,
                    "started_at_ns": time.time_ns(),
                }
            )
            try:
                command = [
                    sys.executable,
                    "-m",
                    "dual_arm_runtime.runtime_node",
                    "--project-root",
                    str(args.project_root),
                    *runtime_args,
                    "--once",
                    "--reset-seed",
                    str(attempt.seed),
                    "--run-id",
                    run_id,
                    "--episode-id",
                    attempt.episode_id,
                    "--episode-dir",
                    str(raw),
                    "--output",
                    str(raw),
                    "--runs-output",
                    str(logs),
                ]
                print(f"等待 Start：{attempt.episode_id}", flush=True)
                active = subprocess.Popen(
                    command, env={**os.environ, "TELEOP_QUALIFIED": str(qualified)}
                )
                code = active.wait()
                if (raw / "manifest.json").is_file():
                    export_teleop_episode(raw, attempt.directory / "export")
            except KeyboardInterrupt:
                code, failure = 130, "interrupted"
                if active is not None and active.poll() is None:
                    active.wait(timeout=25)
            except Exception as error:
                code, failure = 1, str(error)
            finally:
                if active is not None and active.poll() is None:
                    active.send_signal(signal.SIGINT)
                    try:
                        active.wait(timeout=25)
                    except subprocess.TimeoutExpired:
                        active.kill()
                        active.wait()
                active = None
                _event, result, _size = _finish_attempt(
                    ledger, attempt, config, code, time.monotonic() - started, failure
                )
            qualified += int(result["qualified"])
            if args.purpose == "formal" and result["qualified"]:
                write_formal_selection(
                    args.project_root, config, ledger.records(), configuration.configuration_source
                )
            failures = 0 if result["qualified"] else failures + 1
            tty = is_progress_tty()
            write_progress_line(
                f"采集 [{ascii_bar(qualified, args.count)}] {qualified}/{args.count} "
                f"qualified | 连续失败 {failures} | {failure or result['runtime_reason']}",
                tty=tty,
            )
            finish_progress_line(tty=tty)
            if code == 130:
                return code
        print(
            json.dumps(
                {"qualified": qualified, "requested": args.count, "ledger": str(ledger.path)}
            ),
            flush=True,
        )
        return 0 if qualified == args.count else 1
    finally:
        for child in reversed(children):
            if child.poll() is None:
                os.killpg(child.pid, signal.SIGINT)
                try:
                    child.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(child.pid, signal.SIGKILL)
                    child.wait()
        for signum, handler in previous.items():
            signal.signal(signum, handler)


if __name__ == "__main__":
    raise SystemExit(main())
