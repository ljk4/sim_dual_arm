"""Parallel inference helpers: stage classification and worker preparation."""

from __future__ import annotations

import json
import os
from pathlib import Path

import yaml
from dual_arm_runtime.offline.evaluation.report import (
    _stage_state,
    classify_episode,
    load_classification,
)
from dual_arm_runtime.offline.evaluation.inference_workers import prepare_workers

_STACK_EVALUATION = (
    Path(os.environ.get("PROJECT_ROOT") or Path(__file__).resolve().parents[3])
    / "shared/scenarios/marvin/mujoco/stack/configs/runtime/evaluation.yaml"
)
CONFIG = load_classification(_STACK_EVALUATION)


def _task(reason: str, conditions: dict[str, bool], state: str = "FAILED") -> dict:
    return {
        "state": state,
        "reason": reason,
        "failure_reason": reason,
        "metrics": {
            "conditions": [
                {"name": name, "passed": passed} for name, passed in conditions.items()
            ]
        },
    }


def test_success_marks_every_milestone():
    stage, _reason, reached = _stage_state(_task("", {}, state="SUCCEEDED"), CONFIG)
    assert stage == ""
    assert reached == {"grasp": True, "place": True, "release": True, "stable": True}


def test_timeout_after_all_conditions_is_stable_wait():
    task = _task(
        "CONTROL_FAILED: TASK_TIMEOUT",
        {"source_not_on_table": True, "source_on_target_height": True,
         "right_gripper_opening": True},
    )
    stage, reason, reached = _stage_state(task, CONFIG)
    assert stage == "稳定确认"
    assert reason == "CONTROL_FAILED: TASK_TIMEOUT"
    assert all(reached.values())


def test_dropped_block_is_transport_failure():
    stage, _reason, _reached = _stage_state(
        _task("DROPPED: a block was dropped or left the table", {}), CONFIG
    )
    assert stage == "搬运/放置（掉落）"


def test_failed_grasp_is_first_stage():
    stage, _reason, reached = _stage_state(
        _task("CONTROL_FAILED: TASK_TIMEOUT", {"source_not_on_table": False}), CONFIG
    )
    assert stage == "抓取/抬起"
    assert reached["grasp"] is False


def test_failed_release_after_place_is_release_stage():
    stage, _reason, reached = _stage_state(
        _task(
            "CONTROL_FAILED: TASK_TIMEOUT",
            {"source_not_on_table": True, "source_on_target_height": True,
             "right_tcp_clearance": False},
        ),
        CONFIG,
    )
    assert stage == "释放/撤离"
    assert reached["place"] is True


def test_episode_classification_reads_recorded_artifacts(tmp_path):
    recordings = tmp_path / "recordings"
    episode = recordings / "run-1"
    episode.mkdir(parents=True)
    (episode / "task_result.json").write_text(
        json.dumps({"task": _task("", {}, state="SUCCEEDED")})
    )
    (episode / "manifest.json").write_text(
        json.dumps({"recording": {"complete": True}, "runtime": {"outcome": "stopped"}})
    )
    result = classify_episode(recordings / "run-1", 0, CONFIG)
    assert result["succeeded"] is True
    assert result["failure_stage"] == ""
    assert result["record_directory"] == str(episode)


def test_missing_artifacts_report_execution_failure(tmp_path):
    recordings = tmp_path / "recordings"
    recordings.mkdir()
    result = classify_episode(recordings / "missing-run", 1, CONFIG)
    assert result["succeeded"] is False
    assert result["failure_stage"] == "执行异常"


def _write(path: Path, document: dict) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(yaml.safe_dump(document), encoding="utf-8")
    return path


def test_prepare_workers_isolates_namespaces_and_domains(tmp_path):
    project = tmp_path / "project"
    (project / "output").mkdir(parents=True)
    runtime = _write(
        project / "runtime.yaml",
        {
            "action_source": "policy",
            "robot_namespace": "/robot",
        },
    )
    backend = _write(
        project / "backend.yaml",
        {
            "robot": {"namespace": "/robot", "task_mode": "inference"},
            "run": {},
        },
    )
    directory = project / "output" / "marvin" / "mujoco" / "stack" / "pool"
    manifest = prepare_workers(
        project, directory, 2, 120, runtime, backend
    )
    document = json.loads(manifest.read_text())
    workers = document["workers"]
    assert len(workers) == 2
    assert workers[0]["namespace"] != workers[1]["namespace"]
    assert [worker["domain_id"] for worker in workers] == [120, 121]
    for worker in workers:
        runtime_config = yaml.safe_load(Path(worker["runtime_config"]).read_text())
        assert runtime_config["robot_namespace"] == worker["namespace"]
        assert worker["backend_config"] == str(backend.resolve())
        assert worker["backend_ready"].endswith("backend-runs/backend/ready.json")
        assert not (directory / worker["id"] / "backend.yaml").exists()


def test_inference_pool_tty_progress_stays_on_single_line(tmp_path, monkeypatch, capsys):
    from dual_arm_runtime.offline import progress as offline_progress
    from dual_arm_runtime.offline.evaluation.inference_worker import InferencePool
    from dual_arm_runtime.offline.evaluation.report import GENERIC_CLASSIFICATION

    monkeypatch.setenv("RECORD_PROGRESS_TTY", "1")
    monkeypatch.setenv("COLUMNS", "80")
    monkeypatch.setattr(
        offline_progress.os,
        "get_terminal_size",
        lambda *_a: (_ for _ in ()).throw(OSError()),
    )
    args = type(
        "Args",
        (),
        {
            "recordings": tmp_path / "recordings",
            "runs_root": tmp_path / "runs",
            "console_root": tmp_path / "console",
            "episodes": 10,
            "seed_start": 100,
            "batch_id": "batch-1",
            "policy_endpoint": None,
            "max_failures": 3,
        },
    )()
    pool = InferencePool(args, [{"id": "worker-01", "domain_id": 100}], GENERIC_CLASSIFICATION)
    pool.active = 2
    pool._render_progress()
    pool.episodes.append({"succeeded": False, "seed": 100})
    pool.worker_failures["worker-01"] = 1
    pool._render_progress()
    pool.episodes.append({"succeeded": True, "seed": 101})
    pool.worker_failures["worker-01"] = 0
    pool._render_progress()

    out = capsys.readouterr().out
    assert "\n" not in out
    assert "█" not in out and "░" not in out
    frames = [seg for seg in out.split("\r\x1b[2K") if seg]
    assert len(frames) == 3
    for frame in frames:
        assert offline_progress.display_width(frame) < 80

    monkeypatch.setenv("COLUMNS", "50")
    pool._render_progress()
    narrow = capsys.readouterr().out.split("\r\x1b[2K")[-1]
    assert offline_progress.display_width(narrow) < 50


def test_classification_off_requires_consistent_artifacts_and_no_failure(tmp_path):
    task_path = tmp_path / "task_result.json"
    summary_path = tmp_path / "summary.json"
    outcome = {
        "recording_mode": "off",
        "recording_complete": None,
        "recording_failure_reason": "",
        "runtime_outcome": "stopped",
    }
    task_path.write_text(json.dumps({"task": {"state": "SUCCEEDED"}, **outcome}))
    summary_path.write_text(json.dumps(outcome))
    classified = classify_episode(tmp_path, 0, CONFIG)
    assert classified["succeeded"] is True
    assert classified["recording_complete"] is None
    assert not classify_episode(tmp_path, 1, CONFIG)["succeeded"]

    for changes in (
        {"runtime_outcome": "interrupted"},
        {"runtime_outcome": "completed"},
        {"recording_failure_reason": "write failed"},
        {"recording_complete": True},
    ):
        summary_path.write_text(json.dumps(outcome | changes))
        assert not classify_episode(tmp_path, 0, CONFIG)["succeeded"]
    summary_path.unlink()
    assert not classify_episode(tmp_path, 0, CONFIG)["succeeded"]


def test_classification_telemetry_still_requires_complete_manifest(tmp_path):
    (tmp_path / "task_result.json").write_text(json.dumps({"task": {"state": "SUCCEEDED"}}))
    for complete in (True, False, "true"):
        (tmp_path / "manifest.json").write_text(
            json.dumps({
                "recording": {"mode": "telemetry_only", "complete": complete},
                "runtime": {"outcome": "stopped"},
            })
        )
        result = classify_episode(tmp_path, 0, CONFIG)
        assert result["recording_mode"] == "telemetry_only"
        assert result["succeeded"] is (complete is True)


def test_batch_report_writes_readable_unicode(tmp_path):
    from dual_arm_runtime.offline.evaluation.inference_worker import main

    stage = "稳定确认"
    recipe = tmp_path / "evaluation.yaml"
    recipe.write_text(f"stages:\n  - name: {stage}\n    succeeded: true\n", encoding="utf-8")
    manifest = tmp_path / "workers.json"
    manifest.write_text(json.dumps({
        "workers": [{"id": "test"}],
        "selection": {"recipes": {"evaluation": {"path": str(recipe)}}},
    }), encoding="utf-8")
    report = tmp_path / "report.json"

    assert main([
        "--manifest", str(manifest), "--recordings", str(tmp_path / "recordings"),
        "--runs-root", str(tmp_path / "runs"), "--console-root", str(tmp_path / "console"),
        "--report", str(report), "--batch-id", "test", "--episodes", "0", "--seed-start", "1",
        "--runtime-metadata", json.dumps({
            "policy_endpoint": "example.test:50051",
            "record_mode": "full",
            "homing": {"on_start": False, "on_finish": False},
        }),
    ]) == 0

    text = report.read_text(encoding="utf-8")
    assert stage in text
    report_document = json.loads(text)
    assert report_document["stages"][stage]["total"] == 0
    assert report_document["model_bundle_digest"] is None
    assert report_document["policy_endpoint"] == "example.test:50051"
