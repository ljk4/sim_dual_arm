"""Chunked policy pipeline: decode, infer, guard, postprocess and admit."""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Any

import numpy as np

from policy_serving.adapter import PolicyModelAdapter
from policy_serving.chunk_admission import (
    Admission,
    admit_action_chunk,
    save_prediction,
)
from policy_serving.config import PolicyServiceConfig
from policy_serving.images import decode_rgb8, rgb8_to_float
from policy_serving.postprocess import Postprocess, PostprocessPreview
from policy_serving.preprocess import mask_rgb8_cameras
from policy_serving.temporal_ensemble import EnsembleResult
from policy_serving.types import PolicyError, ProviderCameraSample


@dataclass(slots=True)
class PredictionBudget:
    """Shared byte budget for every prediction artifact of one service."""

    used: int = 0
    lock: threading.Lock = field(default_factory=threading.Lock, repr=False)


@dataclass(frozen=True, slots=True)
class PipelineResult:
    """One admitted execution chunk plus the evidence that produced it."""

    raw: np.ndarray
    postprocessed: np.ndarray
    admitted: np.ndarray
    correction: np.ndarray
    inference_duration_ns: int
    observation_id: int
    observation_time_ns: int
    ensemble: EnsembleResult | None = None
    artifact: Path | None = None
    soft_overrun: bool = False
    admission_reason: str = ""
    _preview: PostprocessPreview | None = None

    @property
    def targets(self) -> np.ndarray:
        return self.admitted


class ChunkedPolicyPipeline:
    """Session-scoped chunk pipeline over one stateless model adapter."""

    def __init__(
        self,
        adapter: PolicyModelAdapter,
        config: PolicyServiceConfig,
        *,
        prediction_directory: Path | None = None,
        prediction_max_bytes: int = 268435456,
        budget: PredictionBudget | None = None,
    ) -> None:
        if adapter.action_dim != len(config.action_joint_names) or adapter.chunk_size != config.chunk_size:
            raise ValueError("adapter action shape differs from the configured chunk/joints")
        self.adapter, self.config = adapter, config
        self.prediction_directory = prediction_directory
        self.prediction_max_bytes = prediction_max_bytes
        self.budget = budget or PredictionBudget()
        self._consecutive_soft_overruns = 0
        self._postprocess = Postprocess(config)

    def clear_session_state(self) -> None:
        """Drop session-local history without resetting the shared model adapter."""
        self._consecutive_soft_overruns = 0
        self._postprocess.reset()

    def reset(self) -> None:
        self.clear_session_state()
        self.adapter.reset()

    def warm_up(self) -> None:
        """Warm up the adapter on the active RPC worker thread without recording state."""
        warm_up = getattr(self.adapter, "warm_up", None)
        if callable(warm_up):
            previous = getattr(self.adapter, "predictions", None)
            warm_up()
            if isinstance(previous, int) and previous > 0:
                self.adapter.predictions = previous

    def _prepare_inputs(
        self,
        cameras: tuple[ProviderCameraSample, ...],
        joint_positions: tuple[float, ...],
        observation_id: int,
    ) -> tuple[dict[str, np.ndarray], np.ndarray]:
        from dual_arm_policy import policy_pb2

        config = self.config
        if tuple(camera.camera_name for camera in cameras) != config.camera_names:
            raise PolicyError("INVALID_OBSERVATION", "camera names/order differ")
        images = {
            camera.camera_name: decode_rgb8(
                camera.payload,
                config.camera_width,
                config.camera_height,
                policy_pb2.ImageEncoding.Name(camera.encoding),
            )
            for camera in cameras
        }
        state = np.asarray(joint_positions, dtype=np.float32)
        if state.shape != (len(config.action_joint_names),) or not np.isfinite(state).all():
            raise PolicyError("INVALID_OBSERVATION", "state must cover every action joint and be finite")
        images = mask_rgb8_cameras(
            images, observation_id=observation_id, settings=config.preprocess.mask_cameras,
        )
        return {name: rgb8_to_float(image) for name, image in images.items()}, state

    def _run_adapter(
        self, images: dict[str, np.ndarray], state: np.ndarray, task_text: str
    ) -> tuple[np.ndarray, int]:
        started = time.monotonic_ns()
        try:
            prediction = self.adapter.predict_raw_chunk(images, state, task_text=task_text)
        except PolicyError:
            raise
        except Exception as error:  # noqa: BLE001 - model failure is explicit
            raise PolicyError("PROVIDER_ERROR", f"model failed: {error}") from error
        inference_duration_ns = time.monotonic_ns() - started
        try:
            output = np.asarray(prediction)
        except (ValueError, TypeError, OverflowError) as error:
            raise PolicyError("INVALID_PREDICTION", "model returned non-numeric actions") from error
        if output.dtype.kind not in "fiu":
            raise PolicyError("INVALID_PREDICTION", "model returned non-real numeric actions")
        expected = (self.config.chunk_size, len(self.config.action_joint_names))
        if tuple(output.shape) != expected:
            raise PolicyError(
                "INVALID_PREDICTION",
                f"model returned {list(output.shape)}, expected {list(expected)}",
            )
        if not np.isfinite(output).all():
            raise PolicyError("INVALID_PREDICTION", "model returned non-finite actions")
        return output.astype(np.float64), inference_duration_ns

    def _admit(self, positions: np.ndarray) -> Admission:
        config = self.config
        return admit_action_chunk(
            positions,
            config.action_joint_names,
            config.joint_lower_bounds,
            config.joint_upper_bounds,
            config.max_prediction_corrections,
            soft_corrections=config.soft_prediction_corrections,
        )

    def _check_soft_streak(self, decision: Admission) -> Admission:
        next_streak = self._consecutive_soft_overruns + 1
        limit = self.config.max_consecutive_soft_overruns
        if decision.accepted and decision.soft_overrun and next_streak > limit:
            return replace(
                decision,
                accepted=False,
                reason=f"{decision.reason}; consecutive soft overruns {next_streak} exceeds {limit}",
            )
        return decision

    def _save_artifact(
        self,
        identity: str,
        raw: np.ndarray,
        postprocessed: np.ndarray,
        raw_decision: Admission,
        decision: Admission,
        ensemble: EnsembleResult | None,
    ) -> Path | None:
        if self.prediction_directory is None:
            return None
        extras: dict[str, Any] = {}
        if ensemble is not None:
            extras = {
                "ensemble_counts": ensemble.counts,
                "history_observation_ids": ensemble.history_observation_ids,
                "history_observation_time_ns": ensemble.history_observation_time_ns,
            }
        with self.budget.lock:
            artifact, size = save_prediction(
                self.prediction_directory,
                identity,
                raw,
                decision,
                postprocessed=postprocessed,
                raw_correction=raw_decision.correction,
                bytes_used=self.budget.used,
                max_bytes=self.prediction_max_bytes,
                **extras,
            )
            self.budget.used += size
        return artifact

    def predict(
        self,
        *,
        identity: str,
        observation_id: int,
        observation_time_ns: int,
        cameras: tuple[ProviderCameraSample, ...],
        joint_positions: tuple[float, ...],
        task_text: str = "",
    ) -> PipelineResult:
        """Reject unsafe raw output, then always admit the final postprocessed candidates."""
        images, state = self._prepare_inputs(cameras, joint_positions, observation_id)
        raw, inference_duration_ns = self._run_adapter(images, state, task_text)
        raw_decision = self._check_soft_streak(self._admit(raw))
        preview = None
        if not raw_decision.accepted:
            # Never claim that postprocessing ran when the raw guard blocked it.
            postprocessed = np.empty((0, raw.shape[1]), dtype=np.float64)
            decision = raw_decision
        else:
            if self.config.postprocess:
                try:
                    preview = self._postprocess.preview(
                        raw_decision.positions, state, observation_time_ns, observation_id,
                    )
                except ValueError as error:
                    raise PolicyError("INVALID_OBSERVATION", f"postprocess: {error}") from error
                postprocessed = preview.positions
            else:
                postprocessed = raw.copy()
            decision = self._admit(postprocessed)
            if decision.accepted and raw_decision.soft_overrun and not decision.soft_overrun:
                decision = replace(decision, reason=raw_decision.reason, soft_overrun=True)
            decision = self._check_soft_streak(decision)

        ensemble = None if preview is None else preview.ensemble
        artifact = self._save_artifact(
            identity, raw, postprocessed, raw_decision, decision, ensemble,
        )
        if not decision.accepted:
            raise PolicyError("INVALID_PREDICTION", decision.reason)
        return PipelineResult(
            raw=raw,
            postprocessed=postprocessed,
            admitted=decision.positions,
            correction=decision.correction,
            inference_duration_ns=inference_duration_ns,
            observation_id=observation_id,
            observation_time_ns=observation_time_ns,
            ensemble=ensemble,
            artifact=artifact,
            soft_overrun=decision.soft_overrun,
            admission_reason=decision.reason,
            _preview=preview,
        )

    def commit(self, result: PipelineResult) -> None:
        """Publish history and overrun state only after downstream request checks pass."""
        if result._preview is not None:
            try:
                self._postprocess.commit(
                    result._preview, result.admitted, result.observation_time_ns, result.observation_id,
                )
            except ValueError as error:
                raise PolicyError("INVALID_OBSERVATION", f"postprocess commit: {error}") from error
        if result.soft_overrun:
            self._consecutive_soft_overruns += 1
        else:
            self._consecutive_soft_overruns = 0


__all__ = ["ChunkedPolicyPipeline", "PipelineResult", "PredictionBudget"]
