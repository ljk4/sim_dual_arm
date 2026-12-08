"""Timing and SI diagnostics must not confuse 30 Hz target deltas with actuator steps."""

import copy
import math

import pytest

from dual_arm_runtime.offline.evaluation.open_loop import compare_open_loop


def _inputs(profile):
    q = list(profile.initial_positions)
    starts = (1_000_000_000, 1_030_000_000, 1_060_000_000)
    stops = (*starts[1:], 1_100_000_000)
    rows, predictions = [], []
    for index, (start, stop) in enumerate(zip(starts, stops, strict=True)):
        actual = q.copy()
        pred = q.copy()
        actual[0] += math.radians(index + 1)
        pred[0] += math.radians(1.5 if index == 0 else 10)
        pred[7] += 0.001 * (index + 1)
        fact = {"observation_id": index + 1, "observation_backend_time_ns": start}
        rows.append({
            **fact, "label_backend_time_ns": stop,
            "applied_positions": actual, "measured_positions": q,
        })
        predictions.append({**fact, "absolute_si": pred})
    identity = {"episode_id": "pilot", "robot_profile_hash": profile.digest}
    return {
        **identity, "test_only": True, "camera_order": profile.camera_names,
        "action_source": "teleop_gamepad", "labels": rows,
        "summary": {"control_grid_ns": 10_000_000, "expected_period_ns": 33_333_333},
    }, {
        **identity, "action_joint_names": profile.joint_names,
        "nominal_action_lead_ns": 33_333_333, "predictions": predictions,
    }


def test_open_loop_separates_projected_revolute_guard_and_gripper_si(profile):
    labels, predictions = _inputs(profile)
    report = compare_open_loop(labels, predictions, profile, joint_step_deg=1.0)
    assert [row["control_ticks"] for row in report["rows"]] == [3, 3, 4]
    assert report["axis_metrics"][0]["direction_matches"] == 3
    assert report["axis_metrics"][7]["unit"] == "m"
    assert report["axis_metrics"][7]["prediction_active_when_reference_stationary"] == 3
    assert report["axis_metrics"][7]["mae"] == pytest.approx(0.002)
    guard = report["step_guard"]
    assert guard["raw_prediction_exceedances"] == 2
    assert guard["projected_prediction_exceedances"] == 1
    assert guard["projected_prediction_max_deg_per_tick"] == pytest.approx(8.5 / 3)
    assert guard["projected_applied_exceedances"] == 0


@pytest.mark.parametrize(
    "mutation",
    ["shifted_time", "axis_order", "nan_prediction", "profile", "gap", "coverage"],
)
def test_open_loop_fails_closed_on_invalid_recording_or_prediction(mutation, profile):
    labels, predictions = copy.deepcopy(_inputs(profile))
    if mutation == "shifted_time":
        predictions["predictions"][1]["observation_backend_time_ns"] += 1
    elif mutation == "axis_order":
        predictions["action_joint_names"] = profile.joint_names[::-1]
    elif mutation == "nan_prediction":
        predictions["predictions"][1]["absolute_si"][1] = math.nan
    elif mutation == "profile":
        predictions["robot_profile_hash"] = "mismatch"
    elif mutation == "gap":
        del predictions["predictions"][1]
        del labels["labels"][1]
    elif mutation == "coverage":
        predictions["predictions"].pop()
    with pytest.raises(ValueError):
        compare_open_loop(labels, predictions, profile, joint_step_deg=1.0)
