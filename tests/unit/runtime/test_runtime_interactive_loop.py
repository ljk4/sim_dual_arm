"""Exercise local loop commands/labels without starting ROS or any backend."""

from __future__ import annotations

import json
import os
import subprocess
import threading
from pathlib import Path

import pytest
from robot_contracts.models import ContractError

from dual_arm_runtime.interactive_loop import InteractiveLoop
from dual_arm_runtime.offline.evaluation.report import GENERIC_CLASSIFICATION
from dual_arm_runtime.runtime_cli import _parse_arguments


_SCENARIO = ["--robot", "synthetic", "--backend", "test", "--task", "task"]


@pytest.mark.parametrize(
    "flags",
    [
        ["--loop"],
        ["--loop", "-i", "--once"],
        ["--loop", "-i", "--episode-dir", "/tmp/single"],
        ["--loop", "-i", "--episode-id", "single"],
        ["--loop", "-i", "--role", "teacher"],
        ["--record-mode", "full", "--no-record"],
        ["--auto-home", "--no-auto-home"],
    ],
)
def test_cli_rejects_conflicting_flags(flags):
    with pytest.raises(SystemExit) as error:
        _parse_arguments(_SCENARIO + flags)
    assert error.value.code == 2


def test_cli_retains_defaults_and_honors_explicit_overrides():
    args, _ = _parse_arguments(_SCENARIO + ["--once"])
    assert args.once and not args.loop and not args.interactive
    assert args.record_mode is None and args.auto_home is None
    args, _ = _parse_arguments(_SCENARIO + ["--loop", "-i", "--no-record", "--no-auto-home"])
    assert args.loop and args.interactive and not args.once
    assert args.record_mode == "off" and args.auto_home is False


@pytest.mark.parametrize(
    ("flags", "once_count"),
    [([], 1), (["--loop", "-i"], 0), (["--once", "--loop", "-i"], 1), (["--once"], 1)],
)
def test_shell_wrapper_does_not_force_once_in_loop(tmp_path, flags, once_count):
    root = Path(os.environ.get("PROJECT_ROOT") or Path(__file__).resolve().parents[3])
    wrapper = root / "runtime/ros2/scripts/run_policy.sh"
    if not wrapper.is_file():
        wrapper = root / "scripts/run_policy.sh"
    python = tmp_path / "python3"
    python.write_text("#!/bin/bash\nprintf '%s\\n' \"$@\"\n")
    python.chmod(0o755)
    result = subprocess.run(
        ["bash", str(wrapper), *flags, "--help"],
        env={**os.environ, "PATH": f"{tmp_path}:{os.environ['PATH']}", "PROJECT_SETUP": "/dev/null"},
        check=True, capture_output=True, text=True,
    )
    assert result.stdout.splitlines().count("--once") == once_count
    assert result.stdout.splitlines().count("--loop") == flags.count("--loop")


class _Node:
    def __init__(self, output: Path) -> None:
        self.output = output
        self.index = 0
        self.done = threading.Event()
        self.failure_reason = ""
        self.record_directory = ""
        self.busy = False
        self.reject_homing = False
        self.homing_calls = 0

    def worker_alive(self) -> bool:
        return self.busy

    def start_episode(self) -> str:
        self.index += 1
        self.done.clear()
        self.failure_reason = ""
        self.record_directory = str(self.output / f"ep{self.index}")
        self.busy = True
        return f"ep{self.index}"

    def start_homing(self) -> str:
        self.homing_calls += 1
        if self.reject_homing:
            raise ContractError("HOMING", "fault still active")
        self.failure_reason = ""
        self.done.clear()
        self.busy = True
        return "homing"

    def complete(self, *, failed: bool = False, episode: bool = True) -> None:
        if episode:
            directory = Path(self.record_directory)
            directory.mkdir(parents=True)
            facts = {
                "recording_mode": "off",
                "recording_complete": None,
                "recording_failure_reason": "",
                "runtime_outcome": "failed" if failed else "stopped",
            }
            (directory / "summary.json").write_text(json.dumps(facts))
            (directory / "task_result.json").write_text(
                json.dumps({**facts, "task": {"state": "FAILED" if failed else "SUCCEEDED"}})
            )
        self.failure_reason = "CONTROL_FAULT" if failed else ""
        self.busy = False
        self.done.set()


def _fixture(tmp_path, monkeypatch, commands, *, allow_recovery=False):
    output = tmp_path / "debug/eval-sessions/session"
    node = _Node(output / "episodes")
    loop = InteractiveLoop(output, node.output, 29, GENERIC_CLASSIFICATION, allow_recovery=allow_recovery)
    iterator = iter(commands)
    monkeypatch.setattr(loop, "_read_command", lambda: next(iterator, None))
    return node, loop


def _read(loop):
    return json.loads((loop.session_dir / "report.json").read_text())


def test_loop_writes_each_verdict_before_prompt_and_labels_without_changing_machine_success(tmp_path, monkeypatch):
    node, loop = _fixture(tmp_path, monkeypatch, ["start", None, "discarded 相机遮挡", "start"])
    assert loop.tick(node, lambda: False)
    assert node.index == 1
    node.complete()

    assert loop.tick(node, lambda: False)
    report = _read(loop)
    assert report["attempted"] == report["succeeded"] == 1
    assert report["episodes"][0]["human_label"] is None

    assert loop.tick(node, lambda: False)
    report = _read(loop)
    assert report["success_rate_percent"] == 100.0
    assert report["episodes"][0]["human_label"] == "discarded"
    assert report["episodes"][0]["human_note"] == "相机遮挡"
    assert "相机遮挡" in (loop.session_dir / "report.json").read_text(encoding="utf-8")

    assert loop.tick(node, lambda: False)
    assert node.index == 2
    node.complete()
    loop.collect_finished(node, exit_code=130)
    loop.write_report(stopped_early=True)
    report = _read(loop)
    assert report["attempted"] == 2 and report["failed"] == 1
    assert report["episodes"][0]["human_label"] == "discarded"
    assert report["episodes"][1]["human_label"] is None
    assert report["stopped_early"]
    assert not list(loop.session_dir.glob("*.tmp"))


@pytest.mark.parametrize("allow_recovery", [False, True])
def test_loop_holds_on_fault_and_does_not_run_automatic_motion(tmp_path, monkeypatch, allow_recovery):
    node, loop = _fixture(
        tmp_path, monkeypatch, ["start", "failed", "start", "home", "home", "start"],
        allow_recovery=allow_recovery,
    )
    loop.tick(node, lambda: False)
    node.complete(failed=True)
    loop.tick(node, lambda: False)
    assert _read(loop)["episodes"][0]["human_label"] == "failed"
    loop.tick(node, lambda: False)
    assert node.index == 1
    node.reject_homing = True
    loop.tick(node, lambda: False)
    assert node.homing_calls == (1 if allow_recovery else 0)
    assert loop.hold
    node.reject_homing = False
    loop.tick(node, lambda: False)
    if allow_recovery:
        assert loop.homing_active
        node.complete(episode=False)
    loop.tick(node, lambda: False)
    assert node.index == (2 if allow_recovery else 1)
    assert _read(loop)["attempted"] == 1


def test_signal_observed_before_dispatch_disarms_input(tmp_path, monkeypatch):
    node, loop = _fixture(tmp_path, monkeypatch, ["start"])
    assert loop.tick(node, lambda: True)
    assert node.index == node.homing_calls == 0


def test_unknown_label_command_shows_choices_and_preserves_pending_label(tmp_path, monkeypatch, capsys):
    node, loop = _fixture(tmp_path, monkeypatch, ["start", "typo", "skip"])
    assert loop.tick(node, lambda: False)
    node.complete()

    assert loop.tick(node, lambda: False)
    assert "标记命令无效" in capsys.readouterr().out
    assert loop.awaiting_label
    assert _read(loop)["episodes"][0]["human_label"] is None

    assert loop.tick(node, lambda: False)
    assert not loop.awaiting_label


def test_reports_observed_policy_identity_without_guessing_for_mixed_sessions(tmp_path, monkeypatch):
    node, loop = _fixture(tmp_path, monkeypatch, ["start", "skip", "start", "skip"])
    loop.experiment = {
        "policy_endpoint": "policy:50052",
        "runtime_variant": "telemetry",
        "record_mode": "off",
        "homing": {"on_start": False, "on_finish": True},
    }
    loop.write_report()
    assert _read(loop)["model_bundle_digest"] is None
    for digest in ("a" * 64, "b" * 64):
        loop.tick(node, lambda: False)
        node.complete()
        summary = Path(node.record_directory) / "summary.json"
        payload = json.loads(summary.read_text())
        summary.write_text(json.dumps({
            **payload,
            "model_bundle_digest": digest,
            "processor_digest": "c" * 64,
            "required_camera_names": ["wrist_right", "wrist_left"],
        }))
        loop.tick(node, lambda: False)
        report = _read(loop)
        assert report["episodes"][-1]["model_bundle_digest"] == digest
        assert report["runtime_variant"] == "telemetry"
        assert report["homing"] == {"on_start": False, "on_finish": True}
        if digest.startswith("a"):
            assert report["model_bundle_digest"] == digest
            assert report["required_camera_names"] == ["wrist_right", "wrist_left"]
        else:
            assert report["model_bundle_digest"] is None
            assert report["processor_digest"] is None
            assert report["succeeded"] == 2
