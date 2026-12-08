"""Ordered inference transforms preserve safety and publish only committed state."""

from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from policy_serving.config import (
    BoundaryBlendStep,
    DeltaClampStep,
    GripperHysteresisStep,
    LowpassEmaStep,
    PreprocessConfig,
    TemporalEnsembleStep,
)
from policy_serving.pipeline import ChunkedPolicyPipeline, PredictionBudget
from policy_serving.postprocess import Postprocess
from policy_serving.types import PolicyError


def _config(*steps, soft=False, period_ns=10, chunk_size=3):
    return SimpleNamespace(
        postprocess=steps,
        preprocess=PreprocessConfig(),
        action_period_ns=period_ns,
        action_joint_names=("test_axis", "jaw"),
        joint_lower_bounds=(-1.0, 0.0),
        joint_upper_bounds=(1.0, 1.0),
        max_prediction_corrections={"jaw": 0.01} if soft else {},
        soft_prediction_corrections={"jaw": 0.1} if soft else {},
        max_consecutive_soft_overruns=2 if soft else 0,
        chunk_size=chunk_size,
    )


def _chunk(axes=0.0, jaws=0.0):
    return np.column_stack((np.broadcast_to(axes, (3,)), np.broadcast_to(jaws, (3,))))


def test_order_changes_named_axis_results_and_leaves_unspecified_axis_unchanged():
    delta = DeltaClampStep(type="delta_clamp", joint_names=("test_axis",), max_step_si={"test_axis": 0.2})
    ema = LowpassEmaStep(type="lowpass_ema", joint_names=("test_axis",), alpha=0.5)
    raw = _chunk(0.8, 0.7)
    first = Postprocess(_config(delta, ema)).preview(raw, np.zeros(2), 0, 1)
    reverse = Postprocess(_config(ema, delta)).preview(raw, np.zeros(2), 0, 1)
    np.testing.assert_allclose(first.positions[:, 0], [0.1, 0.25, 0.425])
    np.testing.assert_allclose(reverse.positions[:, 0], [0.2, 0.4, 0.6])
    np.testing.assert_array_equal(first.positions[:, 1], raw[:, 1])
    np.testing.assert_array_equal(reverse.positions[:, 1], raw[:, 1])


def test_boundary_uses_previous_committed_final_values_and_skips_off_grid():
    pipeline = Postprocess(_config(BoundaryBlendStep(type="boundary_blend", steps=2)))
    first = pipeline.preview(_chunk(0.2), np.zeros(2), 0, 1)
    raw = _chunk(0.8)
    pending = pipeline.preview(raw, np.zeros(2), 10, 2)
    np.testing.assert_array_equal(pending.positions, raw)
    # Published boundary anchors must represent final admission, not earlier stages.
    pipeline.commit(first, _chunk([0.1, 0.4, 0.6]), 0, 1)
    within = pipeline.preview(raw, np.zeros(2), 10, 2).positions
    np.testing.assert_allclose(within[:, 0], [0.4 * 2 / 3 + 0.8 / 3, 0.6 / 3 + 0.8 * 2 / 3, 0.8])
    np.testing.assert_array_equal(pipeline.preview(raw, np.zeros(2), 11, 2).positions, raw)
    pipeline.reset()
    np.testing.assert_array_equal(pipeline.preview(raw, np.zeros(2), 10, 2).positions, raw)


@pytest.mark.parametrize(("elapsed_ns", "offset"), [
    (32_000_000, 1), (34_000_000, 1),  # MuJoCo 2 ms capture ticks.
    (66_000_000, 2), (68_000_000, 2),
    (30_000_000, 1), (40_000_000, 1),  # TianJi 10 ms capture ticks.
    (60_000_000, 2), (70_000_000, 2),
    (100_000_000, 3),  # Exactly three 30 Hz frames, not 3 * 33_333_333.
    (170_000_000, 5),  # Only one overlapping frame; the tail is untouched.
])
def test_boundary_blends_30hz_quantized_overlap(elapsed_ns, offset):
    pipeline = Postprocess(_config(
        BoundaryBlendStep(type="boundary_blend", steps=2), period_ns=33_333_333, chunk_size=6
    ))
    anchor, observed = 8_000_000_000, np.zeros(2)
    raw = np.full((6, 2), 0.8)
    accepted = np.arange(12, dtype=np.float64).reshape(6, 2) / 20
    first = pipeline.preview(raw, observed, anchor, 1)
    pipeline.commit(first, accepted, anchor, 1)
    expected = raw.copy()
    for row in range(min(2, 6 - offset)):
        weight = (row + 1) / 3
        expected[row] = (1 - weight) * accepted[offset + row] + weight * raw[row]
    np.testing.assert_allclose(
        pipeline.preview(raw, observed, anchor + elapsed_ns, 2).positions, expected
    )


@pytest.mark.parametrize("elapsed_ns", [0, -1, 50_000_000, 200_000_000])
def test_boundary_30hz_skips_unaligned_or_nonoverlapping_history(elapsed_ns):
    pipeline = Postprocess(_config(
        BoundaryBlendStep(type="boundary_blend", steps=2), period_ns=33_333_333, chunk_size=6
    ))
    anchor, observed = 8_000_000_000, np.zeros(2)
    raw = np.full((6, 2), 0.8)
    previous = pipeline.preview(np.full_like(raw, 0.2), observed, anchor, 1)
    pipeline.commit(previous, previous.positions, anchor, 1)
    np.testing.assert_array_equal(
        pipeline.preview(raw, observed, anchor + elapsed_ns, 2).positions, raw
    )


def test_gripper_hysteresis_latches_after_commit_only_and_does_not_learn_the_speculative_tail():
    pipeline = Postprocess(_config(GripperHysteresisStep(
        type="gripper_hysteresis", joint_names=("jaw",), close_threshold=0.2,
        open_threshold=0.8, close_target=0.0, open_target=1.0,
    )))
    observed = np.array([0.0, 0.9])
    closing = pipeline.preview(_chunk(0.1, [0.1, 0.5, 0.9]), observed, 0, 1)
    np.testing.assert_array_equal(closing.positions[:, 1], [0, 0, 1])
    band = _chunk(0.1, 0.5)
    np.testing.assert_array_equal(pipeline.preview(band, observed, 10, 2).positions[:, 1], 1)
    pipeline.commit(closing, closing.positions, 0, 1)
    reopened = pipeline.preview(_chunk(0.1, [0.9, 0.5, 0.5]), observed, 10, 2)
    np.testing.assert_array_equal(reopened.positions[:, 1], 1)
    np.testing.assert_array_equal(pipeline.preview(band, observed, 20, 3).positions[:, 1], 0)
    pipeline.reset()
    np.testing.assert_array_equal(pipeline.preview(band, observed, 20, 3).positions[:, 1], 1)


class _Adapter:
    action_dim = 2
    chunk_size = 3

    def __init__(self, outputs):
        self._outputs = iter(outputs)

    def predict_raw_chunk(self, *_args, **_kw):
        return next(self._outputs)

    def reset(self):
        pass


class _IsolatedPipeline(ChunkedPolicyPipeline):
    def _prepare_inputs(self, cameras, joint_positions, observation_id):
        return {}, np.asarray(joint_positions)


def _predict(pipeline, step, state=(0.0, 0.0)):
    return pipeline.predict(
        identity=f"step-{step}", observation_id=step, observation_time_ns=step * 10,
        cameras=(), joint_positions=state,
    )


def test_raw_guard_and_final_admission_are_independent_with_canonical_evidence(tmp_path):
    ema = LowpassEmaStep(type="lowpass_ema", joint_names=("test_axis",), alpha=0.1)
    pipeline = _IsolatedPipeline(
        _Adapter([_chunk(2.0), _chunk(0.0), _chunk(0.0)]),
        _config(ema),
        prediction_directory=tmp_path,
    )
    with pytest.raises(PolicyError, match="outside hard limits"):
        _predict(pipeline, 1)
    with pytest.raises(PolicyError, match="outside hard limits"):
        _predict(pipeline, 2, state=(3.0, 0.0))
    result = _predict(pipeline, 3)
    assert isinstance(result.artifact, Path)
    files = sorted(tmp_path.glob("*.npz"))
    assert len(files) == 3
    rejected = []
    for file in files:
        with np.load(file, allow_pickle=False) as evidence:
            assert {"raw", "postprocessed", "admitted", "correction", "accepted", "reason", "raw_correction"} == set(evidence.files)
            if not bool(evidence["accepted"]):
                rejected.append((evidence["raw"][0, 0], evidence["postprocessed"].copy()))
            else:
                np.testing.assert_array_equal(evidence["admitted"], result.targets)
    raw_hard, final_hard = sorted(rejected, key=lambda value: -value[0])
    assert raw_hard[1].shape == (0, 2)
    assert np.all(final_hard[1][:, 0] > 1)


def test_soft_raw_cannot_be_smoothed_out_of_streak_and_advances_once_per_commit():
    delta = DeltaClampStep(type="delta_clamp", joint_names=("jaw",), max_step_si={"jaw": 0.1})
    overrun = _chunk(0.0, 1.05)
    clean = _chunk(0.0, 0.3)
    pipeline = _IsolatedPipeline(_Adapter([overrun, overrun, overrun, clean, overrun]), _config(delta, soft=True))
    for step in (1, 2):
        result = _predict(pipeline, step)
        assert result.soft_overrun
        np.testing.assert_allclose(result.admitted[:, 1], [0.1, 0.2, 0.3])
        pipeline.commit(result)
    with pytest.raises(PolicyError, match="consecutive soft overruns 3"):
        _predict(pipeline, 3)
    pipeline.commit(_predict(pipeline, 4))
    assert _predict(pipeline, 5).soft_overrun



@pytest.mark.parametrize(("output", "reason"), [
    (np.zeros((2, 2)), "expected"), (_chunk(float("nan")), "non-finite"),
    (_chunk(0.1j), "non-real"),
])
def test_raw_invalid_shape_or_nonfinite_is_rejected_without_diagnostics(output, reason):
    pipeline = _IsolatedPipeline(_Adapter([output]), _config())
    with pytest.raises(PolicyError, match=reason):
        _predict(pipeline, 1)


def test_prediction_artifact_failure_never_publishes_state_or_debits_budget(tmp_path):
    temporal = TemporalEnsembleStep(type="temporal_ensemble", coeff=0.01)
    pipeline = _IsolatedPipeline(
        _Adapter([_chunk(0.2), _chunk(0.3), _chunk(0.4)]), _config(temporal),
        prediction_directory=tmp_path,
    )
    first = _predict(pipeline, 1)
    pipeline.commit(first)
    used = pipeline.budget.used
    pipeline.prediction_max_bytes = used
    with pytest.raises(ValueError, match="byte budget"):
        _predict(pipeline, 2)
    assert pipeline.budget.used == used and len(list(tmp_path.iterdir())) == 1
    pipeline.prediction_max_bytes *= 10
    third = _predict(pipeline, 3)
    np.testing.assert_array_equal(third.ensemble.history_observation_ids, [1])



def test_predicted_evidence_never_exceeds_shared_budget_across_sessions(tmp_path):
    chunk = _chunk(0.2)
    reference = _IsolatedPipeline(
        _Adapter([chunk]), _config(), prediction_directory=tmp_path / "reference",
    )
    size = _predict(reference, 1).artifact.stat().st_size
    directory = tmp_path / "parallel"
    budget = PredictionBudget()
    limit = 3 * size // 2

    def save(step):
        session = _IsolatedPipeline(
            _Adapter([chunk]), _config(), prediction_directory=directory,
            prediction_max_bytes=limit, budget=budget,
        )
        try:
            return _predict(session, step).artifact
        except ValueError as error:
            assert "byte budget" in str(error)
            return None

    with ThreadPoolExecutor(max_workers=2) as threads:
        paths = [path for path in threads.map(save, (1, 2)) if path is not None]
    assert len(paths) == 1
    assert budget.used == paths[0].stat().st_size <= limit
    assert list(directory.iterdir()) == paths
