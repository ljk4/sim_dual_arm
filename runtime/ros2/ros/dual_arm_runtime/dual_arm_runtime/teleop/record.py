"""Gamepad teleoperation driver invoked by the unified ``scripts/record.sh teleop`` CLI."""

from __future__ import annotations

import argparse
import os
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path
from typing import Any

from robot_contracts.project_paths import project_path

from dual_arm_runtime.offline.collection.campaign import (
    _finish_attempt,
    _reserve,
    write_formal_selection,
)
from dual_arm_runtime.offline.collection.campaign_execution import attempt_log_directory
from dual_arm_runtime.offline.collection.campaign_ledger import Ledger
from dual_arm_runtime.offline.progress import (
    ascii_bar,
    finish_progress_line,
    is_progress_tty,
    write_progress_line,
)
from dual_arm_runtime.teleop.export import export_teleop_episode


def _spawn_teleop_helpers(
    args: argparse.Namespace,
    configuration: Any,
    ledger_dir: Path,
) -> list[subprocess.Popen]:
    children: list[subprocess.Popen] = []
    if not args.external_joy:
        joy_log = ledger_dir / "joy.log"
        joy_log.parent.mkdir(parents=True, exist_ok=True)
        with joy_log.open("a", encoding="utf-8") as log:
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
    return children


def _stop_helpers(children: list[subprocess.Popen]) -> None:
    for child in reversed(children):
        if child.poll() is None:
            os.killpg(child.pid, signal.SIGINT)
            try:
                child.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid, signal.SIGKILL)
                child.wait()


def run_teleop_collection(
    args: argparse.Namespace,
    config: dict[str, Any],
    ledger: Ledger,
    *,
    configuration: Any,
    runtime_args: list[str],
) -> tuple[dict[str, Any], int]:
    """Run user-started teleop episodes under the shared campaign ledger and lock."""
    attempts_root = project_path(config["paths"]["attempts_root"], args.project_root).resolve()
    attempts_root.mkdir(parents=True, exist_ok=True)
    ledger_dir = ledger.path.parent
    export_cfg = config.get("export") if isinstance(config.get("export"), dict) else {}
    max_labels = int(export_cfg.get("max_labels", 4096))

    print(
        f"Teleop 配置: {configuration.recipe.teleop.config} | "
        f"period=50ms, block=2, timeout={configuration.teleop_settings['input_timeout_s']}s, "
        f"external_joy={args.external_joy}",
        flush=True,
    )
    print(
        "Start 开始/结束；LT 按住使能；LB 换臂后先释放 LT；RB 姿态；RT 夹爪；右摇杆按键精细档；"
        "View 丢弃；X+Y 锁存软停。",
        flush=True,
    )

    children: list[subprocess.Popen] = []
    active: subprocess.Popen | None = None
    previous: dict[int, Any] = {}

    def interrupt(signum: int, _frame: object) -> None:
        del signum
        if active is not None and active.poll() is None:
            active.send_signal(signal.SIGINT)
        raise KeyboardInterrupt

    qualified = attempted = failures = 0
    stop_reason, exit_code = "target_reached", 0
    formal_select_written: Path | None = None
    try:
        for signum in (signal.SIGINT, signal.SIGTERM):
            previous[signum] = signal.signal(signum, interrupt)
        children = _spawn_teleop_helpers(args, configuration, ledger_dir)
        while qualified < args.episodes and failures < args.max_failures:
            if any(child.poll() is not None for child in children):
                raise RuntimeError("joy or HUD process exited; see logs/collection/joy.log")
            disk_probe = attempts_root if attempts_root.exists() else args.project_root
            if shutil.disk_usage(disk_probe).free < int(config["budget"]["min_free_bytes"]):
                stop_reason, exit_code = "campaign_stopped", 2
                break
            reserve_args = argparse.Namespace(
                purpose=args.purpose,
                kind="rollout",
                mode="teleop_gamepad",
                seed=None,
                episode_id=None,
                runtime_config=configuration.configuration_source,
            )
            run_id = f"teleop-{time.time_ns()}"
            attempt = _reserve(ledger, config, reserve_args, attempts_root, run_id)
            attempted += 1
            started = time.monotonic()
            logs = attempt_log_directory(config, args.project_root, attempt)
            logs.mkdir(parents=True, exist_ok=True)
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
                    "--seed",
                    str(attempt.seed),
                    "--run-id",
                    run_id,
                    "--episode-id",
                    attempt.episode_id,
                    "--episode-dir",
                    str(raw),
                    "--output-dir",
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
                    export_teleop_episode(raw, attempt.directory / "export", max_labels=max_labels)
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
            if result["qualified"]:
                qualified += 1
                failures = 0
                if args.purpose == "formal":
                    formal_select_written = write_formal_selection(
                        args.project_root,
                        config,
                        ledger.records(),
                        configuration.configuration_source,
                    )
            else:
                failures += 1
            tty = is_progress_tty()
            write_progress_line(
                f"采集 [{ascii_bar(qualified, args.episodes)}] {qualified}/{args.episodes} "
                f"qualified | 连续失败 {failures}/{args.max_failures} | "
                f"{failure or result['runtime_reason']}",
                tty=tty,
            )
            finish_progress_line(tty=tty)
            if code == 130:
                stop_reason, exit_code = "interrupted", 130
                break
        else:
            if qualified >= args.episodes:
                stop_reason, exit_code = "target_reached", 0
            elif failures >= args.max_failures:
                stop_reason, exit_code = "consecutive_failures", 1
    except KeyboardInterrupt:
        stop_reason, exit_code = "interrupted", 130
    finally:
        _stop_helpers(children)
        for signum, handler in previous.items():
            signal.signal(signum, handler)

    summary: dict[str, Any] = {
        "event": "recording.finished",
        "source": "teleop",
        "mode": "teleop_gamepad",
        "reason": stop_reason,
        "requested": args.episodes,
        "qualified": qualified,
        "attempted": attempted,
        "consecutive_failures": failures,
        "max_failures": args.max_failures,
    }
    if formal_select_written is not None:
        summary["formal_select"] = str(formal_select_written)
    return summary, exit_code
