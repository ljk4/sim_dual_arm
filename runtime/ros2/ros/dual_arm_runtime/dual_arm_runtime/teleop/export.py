"""Continuous teleop labels from actual backend references, including stops/holds."""

from __future__ import annotations

from bisect import bisect_right

import numpy as np
from robot_contracts.capture_clock import is_adjacent_capture
from robot_contracts.models import ContractError

from dual_arm_runtime.offline.export.label_export import RawPrediction
from dual_arm_runtime.simulation.options import STREAM_CHUNK_SIZE, STREAM_PERIOD_NS

PERIOD_NS = STREAM_PERIOD_NS


def add_ee_pose_columns(rows: list, settings: dict, joint_names: tuple[str, ...]) -> None:
    """Attach derived xyz/rotation-vector poses without changing joint actions."""
    from robot_teleop.config import TeleopSettings
    from robot_teleop.kinematics import EndEffectorKinematics

    config = TeleopSettings(**settings)
    kinematics = EndEffectorKinematics(config, joint_names)
    for row in rows:
        for source, destination in (
            ("measured_positions", "measured_ee_pose_6d"),
            ("applied_positions", "action_ee_pose_6d"),
        ):
            row[destination] = kinematics.poses(np.asarray(row[source]))


def build_teleop_labels(
    observations: list,
    executions: list,
    activities: list,
    *,
    profile: object,
    max_labels: int,
    period_ns: int = PERIOD_NS,
    control_grid_ns: int = 1,
) -> tuple[list, list, dict]:
    """Retain the full sampled reference timeline; never infer actions from measured q.

    Moving/braking labels require an exact feedback sample at the label time.
    A frozen terminal zero-velocity reference may extend through a real hold,
    until another command supplies a reference.  Missing feedback inside a
    motion interval is an error, never an interpolation or a deleted idle gap.
    """
    if len(observations) > max_labels or not 1 <= max_labels <= 4096:
        raise ContractError("LABEL_EXPORT_LIMIT", "teleop capture count exceeds max_labels")
    samples = sorted(executions, key=lambda value: value.measurement_backend_time_ns)
    sample_times = [value.measurement_backend_time_ns for value in samples]
    activities = sorted(activities, key=lambda value: value[0])
    activity_times = [value[0] for value in activities]
    ordered = sorted(observations, key=lambda value: value.backend_time_ns)
    rows = []
    rejected = {
        "before_first_reference": 0,
        "missing_reference": 0,
        "non_uniform_observation_period": 0,
    }
    for observation, following in zip(ordered, ordered[1:], strict=False):
        label_time = following.backend_time_ns
        actual_period_ns = label_time - observation.backend_time_ns
        if not is_adjacent_capture(actual_period_ns, period_ns, control_grid_ns):
            rejected["non_uniform_observation_period"] += 1
            continue
        index = bisect_right(sample_times, label_time) - 1
        if index < 0:
            rejected["before_first_reference"] += 1
            continue
        sample = samples[index]
        exact = sample.measurement_backend_time_ns == label_time
        terminal_hold = (
            sample.phase in {"CANCELED", "COMPLETED"}
            and max(abs(value) for value in sample.reference_velocities) < 1e-8
        )
        if sample.phase == "FAILED" or (not exact and not terminal_hold):
            rejected["missing_reference"] += 1
            continue
        q, v = tuple(sample.reference_positions), tuple(sample.reference_velocities)
        if len(q) != len(profile.joints) or not np.all(np.isfinite((*q, *v))):
            raise ContractError("LABEL_EXPORT_REFERENCE", "invalid recorded teleop reference")
        if any(
            not joint.minimum <= value <= joint.maximum
            for joint, value in zip(profile.joints, q, strict=True)
        ):
            raise ContractError("LABEL_EXPORT_REFERENCE", "teleop reference exceeds joint limits")
        activity_index = bisect_right(activity_times, observation.backend_time_ns) - 1
        activity = {} if activity_index < 0 else activities[activity_index][1]
        sequence = len(rows) + 1
        rows.append(
            {
                "observation_id": observation.observation_id,
                "state_seq": observation.state_seq,
                "capture_source": observation.source,
                "observation_backend_time_ns": observation.backend_time_ns,
                "label_backend_time_ns": label_time,
                "observation_period_ns": actual_period_ns,
                "chunk_seq": sequence,
                "raw_chunk_seq": sequence,
                "command_id": sample.command_id,
                "reference_start_backend_time_ns": sample.reference_application_backend_time_ns,
                "started_backend_time_ns": sample.measurement_backend_time_ns,
                "block_end_backend_time_ns": label_time,
                "applied_positions": list(q),
                "sampled_positions": list(q),
                "applied_velocities": list(v),
                "measured_positions": list(observation.measured_positions),
                "measured_velocities": list(observation.measured_velocities),
                "frame_seqs": list(observation.frame_seqs),
                "raw_source_observation_id": observation.observation_id,
                "raw_source_observation_time_ns": observation.backend_time_ns,
                "reference_source": "execution_feedback",
                "reference_kind": sample.reference_kind,
                "is_active": bool(activity.get("is_active", False)),
                "active_arm": activity.get("arm"),
                "input_fresh": bool(activity.get("input_fresh", False)),
            }
        )
    # Retrospective human demonstrations have no model prediction.  Preserve
    # the consumer's 60-point container with actual future command samples and
    # the same end padding used when building training action chunks.
    raw = []
    for index, row in enumerate(rows):
        positions = tuple(
            tuple(rows[min(index + offset, len(rows) - 1)]["applied_positions"])
            for offset in range(STREAM_CHUNK_SIZE)
        )
        raw.append(
            RawPrediction(
                row["chunk_seq"],
                row["command_id"],
                row["observation_id"],
                row["observation_backend_time_ns"],
                tuple((offset + 1) * period_ns for offset in range(STREAM_CHUNK_SIZE)),
                positions,
            )
        )
    return (
        rows,
        raw,
        {
            "observations": len(observations),
            "labels": len(rows),
            "rejected": rejected,
            "lead_ns": period_ns,
            "expected_period_ns": period_ns,
            "control_grid_ns": control_grid_ns,
            "max_labels": max_labels,
            "phase_observations": {},
            "action_provenance": "executed_teleop_reference",
        },
    )


def teleop_quality(rows: list, summary: dict) -> dict:
    """Check capture/reference integrity separately from the task acceptance fact."""
    failures = []
    if not rows:
        failures.append("no executed teleop labels")
    if (
        summary["rejected"]["missing_reference"]
        or summary["rejected"]["non_uniform_observation_period"]
    ):
        failures.append("missing teleop reference or capture samples")
    if not any(row["is_active"] for row in rows):
        failures.append("no active teleop motion")
    if rows and not any(abs(value) > 1e-8 for row in rows for value in row["applied_velocities"]):
        failures.append("no moving backend reference")
    return {
        "qualified": not failures,
        "failure_reasons": failures,
        "quality_source": "teleop_capture_and_reference",
        "visibility_qualified": None,
        "visibility_source": "operator_review",
        "idle_frames_retained": True,
    }


def attach_operator_finish(rows: list[dict], activities: list, task: dict) -> int | None:
    """Map a recorded, accepted operator finish onto the original capture intervals."""
    if task.get("outcome") != "succeeded" or task.get("reason") != "TASK_SUCCEEDED":
        return None
    activities = sorted(activities, key=lambda item: item[0])
    finish = next(
        (stamp for stamp, item in activities
         if item.get("recording") is True and item.get("finish_requested") is True),
        None,
    )
    if finish is None or not any(
        row["observation_backend_time_ns"] < finish <= row["label_backend_time_ns"]
        for row in rows
    ):
        return None

    times = [stamp for stamp, item in activities if item.get("recording") is True]
    for row in rows:
        label_time = row["label_backend_time_ns"]
        index = bisect_right(times, label_time) - 1
        if index < 0:
            continue
        row["task_state_sample_backend_time_ns"] = min(times[index], finish)
        row["done"] = label_time >= finish
        row["reward"] = float(row["observation_backend_time_ns"] < finish <= label_time)
    return finish


def finalize_teleop_labels(rows: list[dict], summary: dict, metadata: dict, manifest: dict) -> dict:
    """Use the same terminal evidence and quality rule for recording and offline re-export."""
    from dual_arm_runtime.offline.export.export_episode import _attach_task_outcomes

    finish = attach_operator_finish(rows, metadata["activities"], manifest.get("task") or {})
    if finish is not None:
        summary["task_outcome_source"] = "recorded_operator_finish"
        summary["operator_finish_backend_time_ns"] = finish
    else:
        _attach_task_outcomes(rows, metadata["task_states"], manifest["episode_id"])
        if any("done" in row for row in rows):
            summary["task_outcome_source"] = "recorded_task_state"

    quality = teleop_quality(rows, summary)
    if rows and (not all("done" in row for row in rows) or not any(row.get("done") for row in rows)):
        quality["qualified"] = False
        quality["failure_reasons"].append(
            "no recorded terminal fact aligned with a complete teleop label segment"
        )
    elif (manifest.get("task") or {}).get("outcome") == "succeeded" and not any(
        row.get("reward") == 1.0 for row in rows
    ):
        quality["qualified"] = False
        quality["failure_reasons"].append("recorded success did not cross a teleop label boundary")
    return quality


def export_teleop_episode(episode: object, out: object, max_labels: int = 4096) -> dict:
    """Write the established labels/RGB/quality artifacts without Teacher phases."""
    from dual_arm_runtime.offline.export.export_episode import (
        _camera_sizes,
        _load_episode,
        _observations,
        _read_metadata,
        _trajectory_flags,
        _write_documents,
    )
    from dual_arm_runtime.offline.export.export_media import write_images

    manifest, configuration, profile, recipe, root, _context = _load_episode(episode)
    if recipe.get("action_source") != "teleop_gamepad":
        raise ValueError("teleop export requires a teleop_gamepad recording")
    metadata = _read_metadata(episode / "recording", root)
    cameras = metadata["camera_names"]
    observations, _times, frame_map = _observations(metadata, cameras)
    rows, raw, summary = build_teleop_labels(
        observations,
        metadata["executions"],
        metadata["activities"],
        profile=profile,
        max_labels=max_labels,
        period_ns=int(recipe.get("observation", {}).get("capture_period_ns", PERIOD_NS)),
        control_grid_ns=metadata.get("control_grid_ns") or 1,
    )
    add_ee_pose_columns(rows, configuration["teleop_settings"], profile.joint_names)
    rgb = write_images(
        metadata["frames"], out, cameras, rows, frame_map, _camera_sizes(configuration)
    )
    for index, row in enumerate(rows):
        row["rgb"] = rgb.get(index, {})
    quality = finalize_teleop_labels(rows, summary, metadata, manifest)
    _trajectory_flags(rows, cameras, quality)
    _write_documents(
        out, manifest, profile, configuration, recipe, rows, raw, cameras, summary, quality
    )
    return quality
