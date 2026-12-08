"""Variant forwarding and effective evidence without starting a simulator."""

from __future__ import annotations

import json
import os
import re
import subprocess
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml
from host import eval_parallel

from dual_arm_runtime.offline.evaluation import inference_preflight, inference_worker
from dual_arm_runtime.offline.evaluation.inference_workers import prepare_workers

_ROOT = Path(os.environ.get("PROJECT_ROOT") or Path(__file__).resolve().parents[3])
_SCENARIO = ["--robot", "marvin", "--backend", "mujoco", "--task", "stack"]
_RUNTIME = _ROOT / "shared/scenarios/marvin/mujoco/stack/configs/runtime/policy_rollout.yaml"


def _value(command, flag):
    return command[command.index(flag) + 1]


def test_host_forwards_variants_and_recording_override(tmp_path, monkeypatch):
    args = eval_parallel.parser().parse_args(
        [
            *_SCENARIO, "--project-root", str(tmp_path), "--workers", "1",
            "--domain-base", "102", "--seed-start", "10", "--runtime-variant", "runtime-fast",
            "--backend-variant", "shared/variants/ood.yaml", "--no-record",
            "--policy-endpoint", "localhost:50052",
        ]
    )
    directory = tmp_path / "output/workers"
    directory.mkdir(parents=True)
    host = eval_parallel.DockerWorkers(args, directory, "example")
    host.runtime = "fake-runtime"
    commands = []
    selection = {
        "mode": "scenario", "robot": "marvin", "backend": "mujoco", "task": "stack",
        "binding": {"sha256": "binding-digest"},
    }
    metadata = {"record_mode": "off", "policy_endpoint": "localhost:50052", "homing": {}}

    def fake_run(command, **_kwargs):
        commands.append(command)
        if "dual_arm_runtime.offline.evaluation.inference_preflight" in command:
            return SimpleNamespace(
                returncode=0, stdout=json.dumps({"selection": selection, "runtime_metadata": metadata})
            )
        return SimpleNamespace(returncode=0, stdout="")

    def fake_popen(command, **_kwargs):
        commands.append(command)
        return SimpleNamespace(wait=lambda: 0)

    monkeypatch.setattr(eval_parallel.subprocess, "run", fake_run)
    monkeypatch.setattr(eval_parallel.subprocess, "Popen", fake_popen)
    assert host.preflight()["runtime_metadata"] == metadata
    assert _value(commands[-1], "--runtime-variant") == "runtime-fast"
    assert _value(commands[-1], "--record-mode") == "off"
    worker = {
        "id": "worker-01", "domain_id": 102, "namespace": "/isolated",
        "backend_config": "/shared/base.yaml", "run_root": "/data/worker",
        "backend_run_id": host.backend_run_id,
    }
    (directory / "workers.json").write_text(json.dumps({"workers": [worker]}))
    assert host.prepare(host.plan) == [worker]
    assert _value(commands[-1], "--backend-run-id") == host.backend_run_id
    assert _value(commands[-1], "--binding-sha256") == "binding-digest"

    host.start_backend(worker)
    assert "--config" not in commands[-1]
    assert _value(commands[-1], "--variant") == "/shared/variants/ood.yaml"
    assert _value(commands[-1], "--namespace") == "/isolated"
    assert _value(commands[-1], "--run-id") == host.backend_run_id
    assert re.fullmatch(r"backend-\d{8}T\d{6}Z", host.backend_run_id)

    assert host.run() == 0
    assert _value(commands[-1], "--backend-variant") == "shared/variants/ood.yaml"
    assert _value(commands[-1], "--runtime-variant") == "runtime-fast"
    assert _value(commands[-1], "--record-mode") == "off"
    assert json.loads(_value(commands[-1], "--runtime-metadata")) == {
        **metadata,
        "runtime_variant": "runtime-fast",
    }


@pytest.mark.parametrize(
    "flags",
    [
        [*_SCENARIO, "--record-mode", "full", "--no-record"],
        ["--runtime-config", "runtime.yml", "--backend-config", "backend.yml", "--runtime-variant", "fast"],
        ["--runtime-config", "runtime.yml", "--backend-config", "backend.yml", "--backend-variant", "fast"],
    ],
)
def test_host_rejects_incompatible_or_unscoped_flags(flags):
    with pytest.raises(SystemExit) as exc:
        eval_parallel.main(flags)
    assert exc.value.code == 2


def test_preflight_resolves_actual_runtime_variant_and_takes_record_override(tmp_path, monkeypatch, capsys):
    project = tmp_path / "repo"
    project.mkdir()
    (project / "shared").symlink_to(_ROOT / "shared")
    variant = project / "output/marvin/mujoco/stack/debug/recipes/runtime.yaml"
    variant.parent.mkdir(parents=True)
    variant.write_text(yaml.safe_dump({
        "extends": str(_RUNTIME),
        "policy": {"endpoint": "variant.test:50052"},
        "recording": {"mode": "telemetry_only"},
        "homing": {"on_finish": True},
    }))
    monkeypatch.setattr(inference_preflight, "check_ros_sdk", lambda *_a, **_kw: 0)
    common = [
        "--project-root", str(project), *_SCENARIO, "--shared-root", str(_ROOT / "shared"),
        "--runtime-variant", str(variant),
    ]
    assert inference_preflight.main(common) == 0
    assert json.loads(capsys.readouterr().out)["runtime_metadata"] == {
        "policy_endpoint": "variant.test:50052",
        "record_mode": "telemetry_only",
        "homing": {"on_start": False, "on_finish": True},
    }
    assert inference_preflight.main(common + ["--record-mode", "off"]) == 0
    assert json.loads(capsys.readouterr().out)["runtime_metadata"]["record_mode"] == "off"
    variant.write_text(yaml.safe_dump({
        "extends": str(_RUNTIME), "homing": {"on_start": True},
    }))
    assert inference_preflight.main(common) == 2
    assert "reset.enabled" in capsys.readouterr().err


def test_prepare_workers_uses_exact_ready_path_for_backend_variant(tmp_path):
    runtime = tmp_path / "runtime.yaml"
    runtime.write_text("action_source: policy\n")
    backend = tmp_path / "backend.yaml"
    backend.write_text("robot: {task_mode: inference}\n")
    run_id = "backend-20261208T000000Z"
    path = prepare_workers(
        tmp_path, tmp_path / "output/workers", 1, 102, runtime, backend, backend_run_id=run_id
    )
    worker = json.loads(path.read_text())["workers"][0]
    assert worker["backend_run_id"] == run_id
    assert Path(worker["backend_ready"]).parts[-2:] == (run_id, "ready.json")
    assert Path(worker["backend_log"]).parts[-2:] == (run_id, "log")


def test_batch_report_uses_off_facts_and_verified_log_digest(tmp_path, monkeypatch):
    report_path = tmp_path / "debug/batch-policy/example/report.json"
    recordings = tmp_path / "recordings"
    runs = tmp_path / "runs"
    manifest = tmp_path / "workers.json"
    manifest.write_text(json.dumps({
        "selection": {"mode": "scenario", "robot": "robot", "backend": "sim", "task": "task"},
        "workers": [{"id": "worker-01", "domain_id": 102, "namespace": "/worker"}],
    }))
    digest = "a" * 64

    def fake_run(command, **_kwargs):
        assert "--config" not in command
        assert _value(command, "--variant") == "runtime-fast"
        assert _value(command, "--robot-namespace") == "/worker"
        assert _value(command, "--record-mode") == "off"
        run_id = _value(command, "--episode-id")
        episode = recordings / run_id
        episode.mkdir()
        passed = _value(command, "--seed") == "25"
        facts = {
            "runtime_outcome": "stopped", "recording_mode": "off",
            "recording_failure_reason": "", "recording_complete": None,
        }
        (episode / "summary.json").write_text(json.dumps(facts))
        (episode / "task_result.json").write_text(json.dumps({
            **facts,
            "task": {"state": "SUCCEEDED"} if passed else {"state": "FAILED", "reason": "夹取失败"},
        }))
        if passed:
            logs = runs / run_id / "logs/runtime/instance-id"
            logs.mkdir(parents=True)
            event = {
                "event": "policy.info", "reason": "POLICY_INFO_VERIFIED",
                "fields": {"model_bundle_digest": digest, "required_camera_names": "camera0,camera1"},
            }
            (logs / "events.000001.jsonl").write_text("{unfinished\n" + json.dumps(event) + "\n")
        return subprocess.CompletedProcess(command, 0)

    monkeypatch.setattr(inference_worker.subprocess, "run", fake_run)
    assert inference_worker.main(
        [
            "--manifest", str(manifest), "--recordings", str(recordings), "--runs-root", str(runs),
            "--console-root", str(runs), "--report", str(report_path), "--batch-id", "example",
            "--episodes", "2", "--seed-start", "25", "--runtime-variant", "runtime-fast",
            "--backend-variant", "backend-ood", "--shared-root", "/shared", "--no-record",
            "--runtime-metadata", json.dumps({
                "policy_endpoint": "localhost:50052", "record_mode": "off",
                "homing": {"on_start": False, "on_finish": False},
            }),
        ]
    ) == 1
    output = report_path.read_text(encoding="utf-8")
    report = json.loads(output)
    assert "夹取失败" in output
    assert report["policy_endpoint"] == "localhost:50052"
    assert report["runtime_variant"] == "runtime-fast"
    assert report["backend_variant"] == "backend-ood"
    assert report["record_mode"] == "off"
    assert report["seed_start"] == 25
    assert report["requested"] == report["attempted"] == 2
    assert report["succeeded"] == 1
    assert report["failure_reason_counts"] == {"夹取失败": 1}
    assert report["model_bundle_digest"] == report["episodes"][0]["model_bundle_digest"] == digest
    assert report["required_camera_names"] == ["camera0", "camera1"]
    assert report["episodes"][1]["model_bundle_digest"] is None
    assert not list(recordings.glob("**/*.mcap"))


def test_host_preserves_host_variant_path_label_for_report(tmp_path, monkeypatch):
    host_rt = "output/marvin/mujoco/stack/debug/recipes/rt.yaml"
    host_be = "output/marvin/mujoco/stack/debug/recipes/be.yaml"
    args = eval_parallel.parser().parse_args(
        [
            *_SCENARIO, "--project-root", str(tmp_path), "--workers", "1",
            "--domain-base", "102", "--seed-start", "10",
            "--runtime-variant", host_rt, "--backend-variant", host_be,
        ]
    )
    directory = tmp_path / "output/workers"
    directory.mkdir(parents=True)
    host = eval_parallel.DockerWorkers(args, directory, "path-symmetry")
    host.runtime = "fake-runtime"
    host.plan = {
        "selection": {"mode": "scenario", "robot": "marvin", "backend": "mujoco", "task": "stack"},
        "runtime_metadata": {"record_mode": "full", "policy_endpoint": "127.0.0.1:50051", "homing": {}},
    }
    captured = []
    monkeypatch.setattr(
        eval_parallel.subprocess,
        "Popen",
        lambda command, **_kw: captured.append(command) or SimpleNamespace(wait=lambda: 0),
    )
    assert host.run() == 0
    cmd = captured[0]
    assert _value(cmd, "--runtime-variant") == "/data/marvin/mujoco/stack/debug/recipes/rt.yaml"
    assert _value(cmd, "--backend-variant") == host_be
    meta = json.loads(_value(cmd, "--runtime-metadata"))
    assert meta["runtime_variant"] == host_rt

    pool = inference_worker.InferencePool(
        SimpleNamespace(
            batch_id="path-symmetry", episodes=0, seed_start=10,
            runtime_variant=_value(cmd, "--runtime-variant"),
            backend_variant=_value(cmd, "--backend-variant"),
            recordings=tmp_path / "rec", runs_root=tmp_path / "runs", max_failures=None,
        ),
        [{"id": "worker-01"}],
        inference_worker.GENERIC_CLASSIFICATION,
        runtime_metadata=meta,
    )
    summary = pool.summary()
    assert summary["runtime_variant"] == host_rt
    assert summary["backend_variant"] == host_be
