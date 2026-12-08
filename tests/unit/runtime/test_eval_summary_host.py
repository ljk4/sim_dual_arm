"""Run the local comparison through its public host entrypoint on isolated artifacts."""

from __future__ import annotations

import csv
import hashlib
import io
import json
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]


def _write_json(path: Path, document: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(document, ensure_ascii=False), encoding="utf-8")


@pytest.fixture
def scenario(tmp_path):
    return tmp_path / "output/test-robot/test-backend/test-task"


def _summary(tmp_path, *arguments):
    return subprocess.run(
        [
            "bash", str(ROOT / "eval_summary.sh"),
            "--project-root", str(tmp_path),
            "--robot", "test-robot", "--backend", "test-backend", "--task", "test-task",
            *arguments,
        ],
        cwd=tmp_path,
        check=False,
        capture_output=True,
        text=True,
    )


def _model(scenario: Path, name: str, data: bytes = b"model weights") -> str:
    model = scenario / "models" / name
    model.mkdir(parents=True)
    (model / "model.safetensors").write_bytes(data)
    (model / "training_args.yaml").write_text(
        "dataset_name: [variant_one, variant_two]\ntag: replay\nsaved_step: 200\n"
        "checkpoint_kind: s200\ncameras: [front, wrist]\n",
        encoding="utf-8",
    )
    return hashlib.sha256(data).hexdigest()


def _service(
    scenario, name, digest, port, postprocess, model_name,
    *, bind_address="127.0.0.1", processor_digest=None,
):
    _write_json(
        scenario / "logs/policy-service" / name / "resolved_contract.json",
        {
            "service": {
                "model_bundle_digest": digest,
                "model_path": f"/data/test-robot/test-backend/test-task/models/{model_name}/model.safetensors",
                "camera_names": ["front", "wrist"],
                "port": port,
                "bind_address": bind_address,
                "processor_digest": processor_digest,
                "postprocess": postprocess,
            }
        },
    )


def test_mixed_reports_join_digest_and_postprocessing_without_mixing_human_labels(tmp_path, scenario):
    pytest.importorskip("yaml")
    name = "act_20261212_100000_replay_s200"
    digest = _model(scenario, name)
    _service(scenario, "parallel-one", digest, 5001, [{"type": "boundary_blend", "steps": 3}], name)
    _service(scenario, "parallel-two", digest, 5002, [{"type": "lowpass_ema", "alpha": 0.4}], name)
    common = {
        "model_bundle_digest": digest,
        "record_mode": "telemetry_only",
        "homing": {"on_start": False, "on_finish": False},
    }
    _write_json(scenario / "debug/batch-policy/batch-one/report.json", {
        **common,
        "attempted": 2,
        "success_rate_percent": 50.0,
        "policy_endpoint": "127.0.0.1:5001",
        "runtime_variant": "compact",
        "backend_variant": "dr",
        "failure_groups": {"stop": {"reasons": {"timeout | settle": 1}}},
        "episodes": [{"succeeded": False}, {"succeeded": True}],
    })
    _write_json(scenario / "debug/eval-sessions/session-two/report.json", {
        **common,
        "attempted": 2,
        "success_rate_percent": 0.0,
        "record_mode": "off",
        "homing": {"on_start": True, "on_finish": True},
        "policy_endpoint": "localhost:5002",
        "required_camera_names": ["wrist", "front"],
        "failure_groups": {"planning": {"reasons": {"late": 1}}, "stop": {"reasons": {"late": 1}}},
        "episodes": [
            {"succeeded": False, "human_label": "succeeded"},
            {"succeeded": False, "human_label": "discarded"},
        ],
    })
    _write_json(scenario.parent / "other-task/debug/batch-policy/not-in-scope/report.json", common)

    result = _summary(tmp_path)
    assert result.returncode == 0, result.stderr
    assert "timeout \\| settle ×1" in result.stdout
    assert "not-in-scope" not in result.stdout
    assert len(result.stdout.splitlines()) == 4

    result = _summary(tmp_path, "--output-format", "csv")
    assert result.returncode == 0, result.stderr
    batch, session = csv.DictReader(io.StringIO(result.stdout))
    assert batch == {
        "批次": "batch-policy/batch-one",
        "数据集": "variant_one, variant_two",
        "模型(tag/step)": f"{name} (tag=replay, step=200, ckpt=s200)",
        "相机": "front, wrist",
        "后处理": 'boundary_blend {"steps": 3}',
        "Runtime(录制/归位)": "telemetry_only / off; runtime=compact; backend=dr",
        "局数": "2",
        "成功率": "50.00%",
        "Top 失败原因": "timeout | settle ×1",
        "人工标注": "-",
    }
    assert session["后处理"] == 'lowpass_ema {"alpha": 0.4}'
    assert session["相机"] == "wrist, front"
    assert session["Runtime(录制/归位)"] == "off / start+finish"
    assert session["成功率"] == "0.00%"
    assert session["Top 失败原因"] == "late ×2"
    assert session["人工标注"] == "succeeded=1; failed=0; discarded=1; unlabeled=0"


def test_missing_and_cross_machine_lineage_never_borrow_same_name_bundle(tmp_path, scenario):
    pytest.importorskip("yaml")
    name = "act_20261212_100000_replay_s200"
    local = _model(scenario, name)
    remote = "f" * 64
    _service(scenario, "old-log", remote, 5001, [], name)
    _write_json(scenario / "debug/batch-policy/remote/report.json", {
        "model_bundle_digest": remote,
        "policy_endpoint": "other-host:5009",
        "attempted": 1,
        "success_rate_percent": 0,
    })
    _write_json(scenario / "debug/batch-policy/mixed/report.json", {
        "model_bundle_digest": None,
        "episodes": [{"model_bundle_digest": local}, {"model_bundle_digest": remote}],
    })
    _write_json(scenario / "debug/batch-policy/old/report.json", {
        "attempted": 1,
        "episodes": [{"recording_mode": "full"}],
    })
    _write_json(scenario / "debug/eval-sessions/local-only/report.json", {
        "model_bundle_digest": local,
        "episodes": [{"human_label": None}],
    })
    bad = scenario / "debug/eval-sessions/corrupt/report.json"
    bad.parent.mkdir()
    bad.write_text("{", encoding="utf-8")

    result = _summary(tmp_path, "--csv")
    assert result.returncode == 0, result.stderr
    rows = {row["批次"]: row for row in csv.DictReader(io.StringIO(result.stdout))}
    remote_row = rows["batch-policy/remote"]
    assert remote_row["模型(tag/step)"] == remote[:12]
    assert remote_row["数据集"] == remote_row["后处理"] == remote_row["相机"] == "-"
    mixed_row = rows["batch-policy/mixed"]
    assert mixed_row["模型(tag/step)"].startswith("混合: ")
    assert local[:12] in mixed_row["模型(tag/step)"]
    assert remote[:12] in mixed_row["模型(tag/step)"]
    assert mixed_row["数据集"] == "-"
    assert rows["batch-policy/old"]["Runtime(录制/归位)"] == "full / -"
    assert rows["eval-sessions/local-only"]["数据集"] == "variant_one, variant_two"
    assert rows["eval-sessions/local-only"]["后处理"] == "-"
    assert "corrupt/report.json" in result.stderr


def test_format_flags_are_exclusive_and_empty_scan_is_valid(tmp_path):
    assert _summary(tmp_path, "--csv", "--output-format", "markdown").returncode == 2
    empty = _summary(tmp_path, "--csv")
    assert empty.returncode == 0
    assert list(csv.DictReader(io.StringIO(empty.stdout))) == []


def test_equal_ports_do_not_link_remote_or_ambiguous_service_settings(tmp_path, scenario):
    digest = _model(scenario, "act_local")
    alpha = [{"type": "lowpass_ema", "alpha": 0.1}]
    beta = [{"type": "lowpass_ema", "alpha": 0.2}]
    _service(
        scenario, "first-local-service", digest, 5001, alpha, "act_local",
        bind_address="0.0.0.0", processor_digest="processor-a",
    )
    _service(
        scenario, "second-local-service", digest, 5001, beta, "act_local",
        bind_address="::", processor_digest="processor-b",
    )

    reports = {
        "remote": {"policy_endpoint": "external-service:5001", "processor_digest": "processor-a"},
        "ambiguous": {"policy_endpoint": "localhost:5001"},
        "processor-mismatch": {"policy_endpoint": "localhost:5001", "processor_digest": "other"},
        "verified": {"policy_endpoint": "[::1]:5001", "processor_digest": "processor-b"},
    }
    for name, metadata in reports.items():
        _write_json(scenario / f"debug/batch-policy/{name}/report.json", {
            **metadata,
            "model_bundle_digest": None,
            "episodes": [{"model_bundle_digest": digest}, {}],
        })

    result = _summary(tmp_path, "--csv")
    assert result.returncode == 0, result.stderr
    rows = {row["批次"]: row for row in csv.DictReader(io.StringIO(result.stdout))}
    for name in ("remote", "ambiguous", "processor-mismatch"):
        assert rows[f"batch-policy/{name}"]["后处理"] == "-"
    verified = rows["batch-policy/verified"]
    assert verified["后处理"] == 'lowpass_ema {"alpha": 0.2}'
    assert verified["模型(tag/step)"] != "-"
