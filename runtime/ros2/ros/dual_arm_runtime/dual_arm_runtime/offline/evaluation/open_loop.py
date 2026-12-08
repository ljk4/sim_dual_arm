"""Audit a recorded label export against offline absolute-SI predictions."""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np
from robot_contracts.profiles import load_profile
from robot_contracts.project_paths import resolve_shared_root


def _vector(value, width: int) -> np.ndarray:
    result = np.asarray(value, dtype=np.float64)
    if result.shape != (width,) or not np.isfinite(result).all():
        raise ValueError("expected one finite absolute-SI value per profile axis")
    return result


def _time(value) -> int:
    if type(value) is not int or value < 0:
        raise ValueError("expected an integer backend clock timestamp")
    return value


def compare_open_loop(labels: dict, predictions: dict, profile, *, joint_step_deg: float) -> dict:
    """Match exact observation IDs and timestamps; never send or retime a command."""
    if not math.isfinite(joint_step_deg) or joint_step_deg <= 0:
        raise ValueError("joint step guard must be finite and positive")
    if (
        labels["robot_profile_hash"] != profile.digest
        or predictions["robot_profile_hash"] != profile.digest
        or labels["episode_id"] != predictions["episode_id"]
        or tuple(predictions["action_joint_names"]) != profile.joint_names
        or tuple(labels["camera_order"]) != profile.camera_names
        or type(labels.get("test_only")) is not bool
    ):
        raise ValueError("predictions, recording and profile identities do not match")
    grid = _time(labels["summary"]["control_grid_ns"])
    lead = _time(predictions["nominal_action_lead_ns"])
    if grid < 1 or lead != labels["summary"]["expected_period_ns"] or lead < grid:
        raise ValueError("prediction action lead differs from the recorded control grid")
    rows, predicted = labels["labels"], predictions["predictions"]
    if not rows or len(rows) != len(predicted):
        raise ValueError("predictions must cover every selected recording label exactly once")

    width = len(profile.joints)
    is_rotation = np.asarray([joint.unit == "rad" for joint in profile.joints], dtype=bool)
    if not any(is_rotation):
        raise ValueError("the degree step guard needs at least one revolute axis")
    previous_label = previous_observation_id = None
    previous_model = previous_applied = None
    frames, delta_model, delta_applied = [], [], []
    raw_model = raw_applied = projected_model = projected_applied = 0
    worst_raw_model = worst_raw_applied = worst_projected_model = worst_projected_applied = 0.0

    for label, prediction in zip(rows, predicted, strict=True):
        observation_id = _time(label["observation_id"])
        observation_ns = _time(label["observation_backend_time_ns"])
        label_ns = _time(label["label_backend_time_ns"])
        if (
            _time(prediction["observation_id"]) != observation_id
            or _time(prediction["observation_backend_time_ns"]) != observation_ns
            or label_ns <= observation_ns
            or abs(label_ns - observation_ns - lead) >= grid
            or (previous_label is not None and observation_ns != previous_label)
            or (previous_observation_id is not None and observation_id <= previous_observation_id)
        ):
            raise ValueError("predictions and label clocks are not exactly aligned")
        tick_span = label_ns - (observation_ns if previous_label is None else previous_label)
        ticks, residual = divmod(tick_span, grid)
        if ticks < 1 or residual:
            raise ValueError("successive recorded label intervals must align to the control grid")
        measured = _vector(label["measured_positions"], width)
        applied = _vector(label["applied_positions"], width)
        model = _vector(prediction["absolute_si"], width)
        delta_model.append(model - measured)
        delta_applied.append(applied - measured)
        model_step = np.rad2deg(np.abs(model - (measured if previous_model is None else previous_model)))
        applied_step = np.rad2deg(
            np.abs(applied - (measured if previous_applied is None else previous_applied))
        )
        model_turn = model_step[is_rotation]
        applied_turn = applied_step[is_rotation]
        raw_model += int(np.sum(model_turn > joint_step_deg))
        raw_applied += int(np.sum(applied_turn > joint_step_deg))
        projected_model += int(np.sum(model_turn / ticks > joint_step_deg))
        projected_applied += int(np.sum(applied_turn / ticks > joint_step_deg))
        worst_raw_model = max(worst_raw_model, float(model_turn.max()))
        worst_raw_applied = max(worst_raw_applied, float(applied_turn.max()))
        worst_projected_model = max(worst_projected_model, float(model_turn.max()) / ticks)
        worst_projected_applied = max(worst_projected_applied, float(applied_turn.max()) / ticks)
        over_model = [
            joint.name for i, joint in enumerate(profile.joints)
            if is_rotation[i] and model_step[i] / ticks > joint_step_deg
        ]
        over_applied = [
            joint.name for i, joint in enumerate(profile.joints)
            if is_rotation[i] and applied_step[i] / ticks > joint_step_deg
        ]
        frames.append({
            "observation_id": observation_id,
            "observation_backend_time_ns": observation_ns,
            "backend_time_ns": label_ns,
            "control_ticks": ticks,
            "prediction_to_label_lead_error_ns": label_ns - observation_ns - lead,
            "predicted_absolute_si": model.tolist(),
            "applied_absolute_si": applied.tolist(),
            "measured_absolute_si": measured.tolist(),
            "projected_prediction_exceedance_axes": over_model,
            "projected_applied_exceedance_axes": over_applied,
            "prediction_max_delta_deg": float(model_turn.max()),
            "applied_max_delta_deg": float(applied_turn.max()),
        })
        previous_label, previous_observation_id = label_ns, observation_id
        previous_model, previous_applied = model, applied

    model, applied = np.asarray(delta_model), np.asarray(delta_applied)
    error = model - applied
    axes = []
    for i, joint in enumerate(profile.joints):
        prediction_moves = np.abs(model[:, i]) > 1e-6
        reference_moves = np.abs(applied[:, i]) > 1e-6
        comparable = prediction_moves & reference_moves
        agreement = np.sign(model[:, i]) == np.sign(applied[:, i])
        axes.append({
            "name": joint.name,
            "unit": joint.unit,
            "direction_matches": int(np.sum(comparable & agreement)),
            "direction_comparable": int(np.sum(comparable)),
            "reference_active": int(np.sum(reference_moves)),
            "prediction_stationary_when_reference_active": int(
                np.sum(reference_moves & ~prediction_moves)
            ),
            "prediction_active_when_reference_stationary": int(
                np.sum(prediction_moves & ~reference_moves)
            ),
            "prediction_abs_delta_p95": float(np.percentile(np.abs(model[:, i]), 95)),
            "applied_abs_delta_p95": float(np.percentile(np.abs(applied[:, i]), 95)),
            "bias": float(error[:, i].mean()),
            "mae": float(np.abs(error[:, i]).mean()),
            "rmse": float(np.sqrt(np.square(error[:, i]).mean())),
            "abs_error_p95": float(np.percentile(np.abs(error[:, i]), 95)),
            "abs_error_max": float(np.abs(error[:, i]).max()),
        })
    return {
        "episode_id": labels["episode_id"],
        "test_only": labels["test_only"],
        "prediction_source": predictions.get("prediction_source"),
        "label_source": labels.get("action_source"),
        "robot_profile_hash": profile.digest,
        "compared_rows": len(frames),
        "axis_metrics": axes,
        "direction_zero_tolerance_si": 1e-6,
        "step_guard": {
            "threshold_deg": joint_step_deg,
            "control_grid_ns": grid,
            "revolute_axis_samples": int(is_rotation.sum()) * len(frames),
            "raw_prediction_exceedances": raw_model,
            "raw_applied_exceedances": raw_applied,
            "raw_prediction_max_deg": worst_raw_model,
            "raw_applied_max_deg": worst_raw_applied,
            "projected_prediction_exceedances": projected_model,
            "projected_applied_exceedances": projected_applied,
            "projected_prediction_max_deg_per_tick": worst_projected_model,
            "projected_applied_max_deg_per_tick": worst_projected_applied,
            "interpretation": (
                "Raw values are target-to-target; projected values divide by recorded control ticks. "
                "Neither measures actuator clipping or proves low-speed admission."
            ),
        },
        "rows": frames,
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--export-dir", type=Path, required=True)
    parser.add_argument("--predictions", type=Path, required=True)
    parser.add_argument("--profile", type=Path, required=True)
    parser.add_argument("--joint-step-deg", type=float, required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args(argv)
    out = args.out.resolve()
    if "debug" not in out.parent.parts:
        parser.error("open-loop reports must be written under debug")
    profile = load_profile(args.profile, resolve_shared_root() / "common/interfaces/schemas")
    labels = (args.export_dir / "labels.json").resolve()
    report = compare_open_loop(
        json.loads(labels.read_text(encoding="utf-8")),
        json.loads(args.predictions.read_text(encoding="utf-8")),
        profile,
        joint_step_deg=args.joint_step_deg,
    )
    report["inputs"] = {
        "labels": str(labels),
        "predictions": str(args.predictions.resolve()),
        "profile": str(args.profile.resolve()),
    }
    out.parent.mkdir(parents=True, exist_ok=True)
    with out.open("x", encoding="utf-8") as stream:
        json.dump(report, stream, indent=2, allow_nan=False)
        stream.write("\n")
    print(f"Compared {report['compared_rows']} recorded action labels: {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
