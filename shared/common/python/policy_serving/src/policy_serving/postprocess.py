"""Ordered postprocessing previews with session-local, commit-only state."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from policy_serving.config import PolicyServiceConfig
from policy_serving.temporal_ensemble import EnsembleResult, TemporalEnsemble, action_frame_offset


@dataclass(frozen=True, slots=True)
class PostprocessPreview:
    positions: np.ndarray
    temporal_inputs: tuple[tuple[int, np.ndarray], ...]
    gripper_states: tuple[tuple[int, np.ndarray], ...]
    ensemble: EnsembleResult | None


class Postprocess:
    """Process named axes; preview never publishes history or latch state."""

    def __init__(self, config: PolicyServiceConfig) -> None:
        self._steps = config.postprocess
        self._period_ns = config.action_period_ns
        names = config.action_joint_names
        self._indices = {
            index: np.asarray([names.index(name) for name in step.joint_names or names], dtype=np.intp)
            for index, step in enumerate(self._steps)
            if step.type in {"lowpass_ema", "gripper_hysteresis", "delta_clamp"}
        }
        self._delta_limits = {
            index: np.asarray([step.max_step_si[name] for name in step.joint_names], dtype=np.float64)
            for index, step in enumerate(self._steps)
            if step.type == "delta_clamp"
        }
        self._temporal = {
            index: TemporalEnsemble(
                step.coeff, chunk_size=config.chunk_size, action_dim=len(names),
                period_ns=self._period_ns,
            )
            for index, step in enumerate(self._steps)
            if step.type == "temporal_ensemble"
        }
        self._grippers: dict[int, np.ndarray] = {}
        self._boundary: tuple[int, np.ndarray] | None = None

    def reset(self) -> None:
        for ensemble in self._temporal.values():
            ensemble.reset()
        self._grippers.clear()
        self._boundary = None

    def preview(
        self, positions: np.ndarray, observed: np.ndarray, observation_time_ns: int, observation_id: int,
    ) -> PostprocessPreview:
        chunk = positions.copy()
        ensemble = None
        temporal_inputs = []
        gripper_states = []
        for index, step in enumerate(self._steps):
            if step.type == "temporal_ensemble":
                temporal_inputs.append((index, chunk.copy()))
                try:
                    ensemble = self._temporal[index].preview(observation_time_ns, observation_id, chunk)
                except ValueError as error:
                    raise ValueError(f"temporal ensemble: {error}") from error
                chunk = ensemble.targets.copy()
            elif step.type == "boundary_blend":
                if self._boundary is None:
                    continue
                previous_time_ns, previous = self._boundary
                try:
                    offset = action_frame_offset(observation_time_ns - previous_time_ns, self._period_ns)
                except ValueError:
                    # Unlike temporal ensembling, an unaligned boundary is simply not blended.
                    continue
                overlap = min(step.steps, len(previous) - offset)
                for row in range(overlap):
                    weight = (row + 1) / (step.steps + 1)
                    chunk[row] = (1.0 - weight) * previous[offset + row] + weight * chunk[row]
            elif step.type == "lowpass_ema":
                axes = self._indices[index]
                anchor = observed[axes]
                for row in chunk:
                    anchor = step.alpha * row[axes] + (1.0 - step.alpha) * anchor
                    row[axes] = anchor
            elif step.type == "gripper_hysteresis":
                axes = self._indices[index]
                threshold_midpoint = (step.close_threshold + step.open_threshold) / 2.0
                closed = self._grippers.get(index, observed[axes] <= threshold_midpoint)
                for row_index, row in enumerate(chunk):
                    signal = row[axes]
                    closed = (signal <= step.close_threshold) | (
                        (signal < step.open_threshold) & closed
                    )
                    row[axes] = np.where(closed, step.close_target, step.open_target)
                    if row_index == 0:
                        # Only the first predicted command is causal session state; the rest
                        # is a preview of a possible future, not evidence of executed motion.
                        gripper_states.append((index, closed.copy()))
            elif step.type == "delta_clamp":
                axes = self._indices[index]
                cap = self._delta_limits[index]
                anchor = observed[axes]
                for row in chunk:
                    anchor = np.clip(row[axes], anchor - cap, anchor + cap)
                    row[axes] = anchor
        return PostprocessPreview(chunk, tuple(temporal_inputs), tuple(gripper_states), ensemble)

    def commit(
        self, preview: PostprocessPreview, admitted: np.ndarray, observation_time_ns: int,
        observation_id: int,
    ) -> None:
        for index, source in preview.temporal_inputs:
            self._temporal[index].commit(observation_time_ns, observation_id, source)
        self._grippers.update(preview.gripper_states)
        if any(step.type == "boundary_blend" for step in self._steps):
            self._boundary = observation_time_ns, admitted.copy()
