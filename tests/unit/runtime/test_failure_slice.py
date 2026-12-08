"""Offline M4 failure slices retain evidence and cannot replace the input."""

from __future__ import annotations

import json

import pytest
from dual_arm_runtime.offline.evaluation.failure_slice import main, write_failure_slice
from robot_contracts.io import sha256_file


@pytest.fixture
def source(tmp_path):
    report = tmp_path / "openloop.json"
    report.write_text('{"test_only": true}')
    return report


@pytest.fixture
def params(source):
    return dict(
        origin="synthetic_mcap",
        test_only=True,
        reason="AXIS_STEP_GUARD",
        timestamp_field="backend_time_ns",
        anchor_ns=100,
        before_ns=20,
        after_ns=10,
        records=[
            {"backend_time_ns": t, "axis_step_exceedances": ["left_joint1"] if t == 100 else []}
            for t in (111, 110, 79, 100, 80)
        ],
        originals=[source, source],
    )


def test_window_and_provenance_are_preserved_without_inference(tmp_path, params, source):
    path = write_failure_slice(tmp_path, "marvin/tianji/stack", "guard", **params)
    assert path == tmp_path / "marvin/tianji/stack/debug/guard/failure_slice.json"
    archive = json.loads(path.read_text())
    assert archive["test_only"] is True
    assert archive["origin"] == "synthetic_mcap"
    assert archive["reason"] == "AXIS_STEP_GUARD"
    assert archive["window"] == {"start_ns": 80, "end_ns": 110, "inclusive": True}
    assert archive["supplied_record_count"] == 5
    assert archive["selected_record_count"] == 3
    assert archive["records"] == [params["records"][index] for index in (4, 3, 1)]
    assert archive["originals"] == [
        {"path": str(source), "sha256": sha256_file(source), "bytes": len(source.read_bytes())}
    ]
    assert source.read_text() == '{"test_only": true}'
    with pytest.raises(FileExistsError):
        write_failure_slice(tmp_path, "marvin/tianji/stack", "guard", **params)


@pytest.mark.parametrize(
    ("overrides", "message"),
    [
        ({"test_only": False}, "must be test_only"),
        ({"records": [{"monotonic_ns": 100}]}, "backend_time_ns"),
        ({"records": [{"backend_time_ns": 1}]}, "no evidence"),
        ({"before_ns": True}, "before_ns"),
    ],
)
def test_invalid_input_does_not_create_an_archive(tmp_path, params, overrides, message):
    with pytest.raises(ValueError, match=message):
        write_failure_slice(tmp_path, "marvin/tianji/stack", "guard", **(params | overrides))
    assert not (tmp_path / "marvin").exists()


def test_debug_symlink_and_slice_traversal_rejected(tmp_path, params):
    path = tmp_path / "marvin/tianji/stack"
    path.mkdir(parents=True)
    (path / "debug").symlink_to(tmp_path, target_is_directory=True)
    with pytest.raises(ValueError, match="symlink"):
        write_failure_slice(tmp_path, "marvin/tianji/stack", "escape", **params)
    with pytest.raises(ValueError, match="invalid slice id"):
        write_failure_slice(tmp_path, "marvin/tianji/stack", "../escape", **params)


def test_cli_reads_explicit_report_key_and_does_not_relabel_test_only(tmp_path, source):
    source.write_text(
        json.dumps(
            {"test_only": True, "trace": [{"monotonic_ns": 100}], "guard": {"threshold_deg": 1.0}}
        )
    )
    args = [
        "--output-root",
        str(tmp_path),
        "--scenario",
        "marvin/tianji/stack",
        "--slice-id",
        "pressure",
        "--origin",
        "recorded_episode",
        "--reason",
        "DEADLINE",
        "--timestamp-field",
        "monotonic_ns",
        "--anchor-ns",
        "100",
        "--before-ns",
        "5",
        "--after-ns",
        "5",
        "--report",
        str(source),
        "--records-key",
        "trace",
    ]
    with pytest.raises(SystemExit) as error:
        main(args)
    assert error.value.code == 2
    args[args.index("recorded_episode")] = "deterministic_fake"
    assert main([*args, "--test-only", "--context-key", "guard"]) == 0
    output = tmp_path / "marvin/tianji/stack/debug/pressure/failure_slice.json"
    archive = json.loads(output.read_text())
    assert archive["records"] == [{"monotonic_ns": 100}]
    assert archive["context"] == {"guard": {"threshold_deg": 1.0}}
