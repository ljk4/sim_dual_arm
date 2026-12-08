"""Preserve executed 20 Hz teleop actions through braking and idle holds."""

from __future__ import annotations

import threading
from collections import deque
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
from dual_arm_runtime.offline.export.label_export import ObservationFact
from dual_arm_runtime.teleop.export import (
    PERIOD_NS,
    attach_operator_finish,
    build_teleop_labels,
    finalize_teleop_labels,
    teleop_quality,
)
from robot_contracts.execution_feedback import ExecutionFeedback
from robot_contracts.models import ContractError, RunContext


def _observations(profile, count=9):
    return [
        ObservationFact(
            observation_id=index + 1,
            backend_time_ns=index * PERIOD_NS,
            state_seq=index + 1,
            measured_positions=profile.initial_positions,
            measured_velocities=(0.0,) * len(profile.joints),
            frame_seqs=(index + 1,) * len(profile.camera_names),
        )
        for index in range(count)
    ]


def _execution(profile, tick, *, command="segment-1", phase="STARTED", kind="CHUNK", offset=0.001):
    context = RunContext(
        profile.robot_id,
        profile.digest,
        "offline-teleop-test",
        "hardware-time",
        0,
        episode_id="teleop-test",
        control_epoch=1,
    )
    positions = list(profile.initial_positions)
    positions[0] += offset
    zero = (0.0,) * len(positions)
    terminal = phase in {"CANCELED", "COMPLETED", "FAILED"}
    velocities = zero if terminal else (0.02, *zero[1:])
    at = tick * PERIOD_NS
    return ExecutionFeedback(
        context=context,
        command_id=command,
        command_seq=1 if command == "segment-1" else 2,
        observation_id=1,
        phase=phase,
        reason="",
        stop_reason="DEADMAN_RELEASED" if terminal else "",
        motion_seq=1 if command == "segment-1" else 2,
        stream_id="stream-" + command,
        chunk_seq=1,
        accepted_backend_time_ns=0,
        accepted_wall_time_ns=1,
        has_started=True,
        started_backend_time_ns=0,
        started_wall_time_ns=1,
        has_finished=terminal,
        finished_backend_time_ns=at if terminal else None,
        finished_wall_time_ns=at + 1 if terminal else None,
        motion_phase="STOPPED" if terminal else "STOPPING" if phase == "STOPPING" else "RUNNING",
        reference_application_backend_time_ns=at,
        measurement_backend_time_ns=at,
        reference_elapsed_ns=at,
        stable_for_ns=0,
        joint_names=profile.joint_names,
        reference_positions=tuple(positions),
        reference_velocities=velocities,
        reference_accelerations=zero,
        measured_positions=profile.initial_positions,
        measured_velocities=zero,
        position_errors=tuple(
            value - measured
            for value, measured in zip(positions, profile.initial_positions, strict=True)
        ),
        velocity_errors=velocities,
        reference_kind=kind,
        tracking_quality="HOLD" if terminal else "FOLLOWING",
        tracking_violation_ns=0,
        grippers=(),
    )


def _timeline(profile):
    return [
        _execution(profile, 1, offset=0.001),
        _execution(profile, 2, phase="STOPPING", kind="BRAKE", offset=0.002),
        _execution(profile, 3, phase="CANCELED", kind="HOLD", offset=0.003),
        _execution(profile, 6, command="segment-2", offset=0.004),
        _execution(profile, 7, command="segment-2", phase="STOPPING", kind="BRAKE", offset=0.005),
        _execution(profile, 8, command="segment-2", phase="CANCELED", kind="HOLD", offset=0.006),
    ]


def _activities():
    return [
        (0, {"is_active": True, "arm": "right", "input_fresh": True}),
        (3 * PERIOD_NS, {"is_active": False, "arm": "right", "input_fresh": True}),
        (5 * PERIOD_NS, {"is_active": True, "arm": "left", "input_fresh": True}),
    ]


def _build(profile, observations=None, executions=None):
    return build_teleop_labels(
        _observations(profile) if observations is None else observations,
        _timeline(profile) if executions is None else executions,
        _activities(),
        profile=profile,
        max_labels=100,
    )


def test_braking_and_terminal_holds_preserve_full_twenty_hertz_timeline(profile):
    rows, raw, summary = _build(profile)
    assert len(rows) == len(raw) == 8
    assert [row["observation_backend_time_ns"] for row in rows] == [
        index * PERIOD_NS for index in range(8)
    ]
    assert all(
        row["label_backend_time_ns"] == row["observation_backend_time_ns"] + PERIOD_NS
        for row in rows
    )
    assert all(row["observation_period_ns"] == PERIOD_NS for row in rows)
    assert [row["reference_kind"] for row in rows] == [
        "CHUNK",
        "BRAKE",
        "HOLD",
        "HOLD",
        "HOLD",
        "CHUNK",
        "BRAKE",
        "HOLD",
    ]
    # The absent idle feedback at 200/250 ms extends an actual settled reference.
    assert (
        rows[2]["applied_positions"] == rows[3]["applied_positions"] == rows[4]["applied_positions"]
    )
    assert not rows[3]["is_active"] and not rows[4]["is_active"]
    assert rows[3]["measured_positions"] != rows[3]["applied_positions"]
    assert all(row["reference_source"] == "execution_feedback" for row in rows)
    assert summary["action_provenance"] == "executed_teleop_reference"
    assert not any(summary["rejected"].values())
    quality = teleop_quality(rows, summary)
    assert quality["qualified"] is True
    assert quality["idle_frames_retained"] is True


def test_multiple_commands_have_unique_raw_chunks_and_real_future_samples(profile):
    rows, raw, _summary = _build(profile)
    assert {row["command_id"] for row in rows} == {"segment-1", "segment-2"}
    sequences = [prediction.chunk_seq for prediction in raw]
    assert sequences == list(range(1, len(raw) + 1))
    assert len(set(sequences)) == len(raw)
    for index, (row, prediction) in enumerate(zip(rows, raw, strict=True)):
        assert row["chunk_seq"] == row["raw_chunk_seq"] == prediction.chunk_seq
        assert prediction.command_id == row["command_id"]
        assert prediction.source_observation_id == row["observation_id"]
        assert prediction.source_observation_time_ns == row["observation_backend_time_ns"]
        assert prediction.times_from_observation_ns == tuple(
            (offset + 1) * PERIOD_NS for offset in range(60)
        )
        assert len(prediction.positions) == 60
        for offset, positions in enumerate(prediction.positions):
            expected = rows[min(index + offset, len(rows) - 1)]["applied_positions"]
            np.testing.assert_array_equal(positions, expected)
    assert raw[-1].positions == (tuple(rows[-1]["applied_positions"]),) * 60


def test_missing_moving_feedback_rejects_sample_and_fails_quality(profile):
    executions = [_execution(profile, tick, offset=0.001 * tick) for tick in (1, 3, 4)]
    rows, _raw, summary = _build(profile, _observations(profile, 5), executions)
    assert summary["rejected"]["missing_reference"] == 1
    assert [row["label_backend_time_ns"] for row in rows] == [
        PERIOD_NS,
        3 * PERIOD_NS,
        4 * PERIOD_NS,
    ]
    assert teleop_quality(rows, summary)["qualified"] is False


def test_capture_gap_is_reported_without_retiming_or_stitching(profile):
    observations = [
        value for value in _observations(profile) if value.backend_time_ns != 3 * PERIOD_NS
    ]
    rows, _raw, summary = _build(profile, observations)
    assert summary["rejected"]["non_uniform_observation_period"] == 1
    assert teleop_quality(rows, summary)["qualified"] is False
    times = [row["observation_backend_time_ns"] for row in rows]
    assert any(right - left != PERIOD_NS for left, right in zip(times, times[1:], strict=False))
    assert all(
        value in {observation.backend_time_ns for observation in observations} for value in times
    )


@pytest.mark.parametrize(
    "corruption", ("above_maximum", "below_minimum", "nan_position", "infinite_velocity")
)
def test_invalid_reference_is_rejected(profile, corruption):
    sample = _execution(profile, 1)
    positions, velocities = list(sample.reference_positions), list(sample.reference_velocities)
    if corruption == "above_maximum":
        positions[0] = profile.joints[0].maximum + 0.1
    elif corruption == "below_minimum":
        positions[0] = profile.joints[0].minimum - 0.1
    elif corruption == "nan_position":
        positions[0] = float("nan")
    else:
        velocities[0] = float("inf")
    # Deliberately corrupted recorded data bypasses DTO construction validation.
    sample = sample.model_copy(
        update={"reference_positions": tuple(positions), "reference_velocities": tuple(velocities)}
    )
    with pytest.raises(ContractError, match="LABEL_EXPORT_REFERENCE"):
        _build(profile, _observations(profile, 2), [sample])


def test_failed_execution_cannot_be_extended_as_an_idle_hold(profile):
    failed = _execution(profile, 1, phase="FAILED", kind="HOLD")
    rows, raw, summary = _build(profile, _observations(profile, 4), [failed])
    assert rows == raw == []
    assert summary["rejected"]["missing_reference"] == 3
    assert teleop_quality(rows, summary)["qualified"] is False


def test_active_motion_evidence_is_required_for_qualification(profile):
    rows, _raw, summary = build_teleop_labels(
        _observations(profile),
        _timeline(profile),
        [],
        profile=profile,
        max_labels=100,
    )
    assert len(rows) == 8
    assert not any(row["is_active"] for row in rows)
    assert teleop_quality(rows, summary)["qualified"] is False


def test_terminal_query_does_not_drop_delayed_braking_feedback(profile):
    from dual_arm_runtime.runtime_node import RuntimeNode

    recorder = Mock()
    node = SimpleNamespace(
        _condition=threading.Condition(),
        _episode=recorder,
        _root="/robot",
        _execution_signatures=set(),
        _execution_order=deque(),
        _latest_execution={},
        _terminal_execution={},
        _execution_duplicates=0,
    )
    started, braking, terminal = _timeline(profile)[:3]
    # A service response can overtake the separate DDS feedback topic.
    for feedback in (started, terminal, braking, braking, terminal):
        RuntimeNode.record_execution(node, feedback)
    assert recorder.record.call_count == 3
    assert [call.args[2] for call in recorder.record.call_args_list] == [
        PERIOD_NS,
        3 * PERIOD_NS,
        2 * PERIOD_NS,
    ]
    assert node._latest_execution[terminal.command_id] == terminal
    assert node._terminal_execution[terminal.command_id] == terminal
    assert node._execution_duplicates == 2
    changed_terminal = terminal.model_copy(update={"stop_reason": "OTHER_STOP"})
    with pytest.raises(ContractError, match="terminal execution changed after freeze"):
        RuntimeNode.record_execution(node, changed_terminal)



@pytest.mark.parametrize(
    ("stamp", "recording", "outcome", "expected"),
    (
        (3 * PERIOD_NS, True, "succeeded", 3 * PERIOD_NS),
        (2 * PERIOD_NS + 1, True, "succeeded", 2 * PERIOD_NS + 1),
        (3 * PERIOD_NS, False, "succeeded", None),
        (3 * PERIOD_NS, True, "failed", None),
        (9 * PERIOD_NS, True, "succeeded", None),
        (0, True, "succeeded", None),
    ),
)
def test_only_recorded_accepted_finish_maps_to_capture_interval(
    profile, stamp, recording, outcome, expected
):
    rows, _, _ = _build(profile)
    activities = [
        (0, {"recording": True, "finish_requested": False}),
        (stamp, {"recording": recording, "finish_requested": True}),
        (stamp + 1, {"recording": False, "finish_requested": True}),
    ]
    assert attach_operator_finish(
        rows, activities, {"outcome": outcome, "reason": "TASK_SUCCEEDED"}
    ) == expected
    if expected is None:
        assert all("done" not in row and "reward" not in row for row in rows)
    else:
        assert [row["done"] for row in rows] == [False] * 2 + [True] * 6
        assert [row["reward"] for row in rows] == [0.0, 0.0, 1.0] + [0.0] * 5
        assert rows[2]["task_state_sample_backend_time_ns"] == expected
    assert all("phase" not in row and "contact_force" not in row for row in rows)



def test_recording_success_without_timestamp_does_not_qualify_teleop_export(profile):
    rows, _, summary = _build(profile)
    manifest = {
        "episode_id": "teleop-test",
        "task": {"outcome": "succeeded", "reason": "TASK_SUCCEEDED"},
    }
    quality = finalize_teleop_labels(
        rows, summary, {"activities": _activities(), "task_states": []}, manifest
    )
    assert quality["qualified"] is False
    assert any("no recorded terminal fact" in reason for reason in quality["failure_reasons"])
    assert "task_outcome_source" not in summary
    assert all("done" not in row and "reward" not in row for row in rows)
