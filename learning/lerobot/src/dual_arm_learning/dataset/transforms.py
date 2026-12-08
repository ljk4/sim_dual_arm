"""Resolve conversion contracts and edit saved samples without inventing captures."""

from __future__ import annotations

from dataclasses import replace
from pathlib import Path

import numpy as np
from pydantic import TypeAdapter
from robot_contracts.capture_clock import is_adjacent_capture, sample_duration_ns
from robot_dataset_io.errors import ExportError

from ..config import DatasetConfig, load_yaml_mapping
from ..dataset_recipe import (
    STEP_CONSTRAINTS_DESCRIPTION,
    ActionAlign,
    AdaptiveSlow,
    CameraSubset,
    StepConstraints,
    Transform,
    TrimStatic,
    UniformDownsample,
)
from .common import file_sha256
from .export import SourceEpisode

_TRANSFORMS = TypeAdapter(list[Transform])


def transform_configs(steps: list) -> list[Transform]:
    return _TRANSFORMS.validate_python(steps)


def _step_contract(config: DatasetConfig, step: Transform) -> DatasetConfig:
    if isinstance(step, CameraSubset):
        if tuple(name for name in config.camera_names if name in step.cameras) != step.cameras:
            raise ExportError("camera_subset must be an ordered, unique subset of current cameras")
        return config.model_copy(update={"camera_names": step.cameras})
    if isinstance(step, UniformDownsample):
        if config.fps % step.stride:
            raise ExportError("uniform_downsample stride must divide input fps")
        lead = sample_duration_ns(config.action_lead_ns, step.stride)
        return config.model_copy(update={"fps": config.fps // step.stride, "action_lead_ns": lead})
    if isinstance(step, ActionAlign):
        return config.model_copy(update={"action_lead_ns": step.action_lead_ns})
    if isinstance(step, AdaptiveSlow) and config.fps != 30:
        raise ExportError("adaptive_slow requires a 30 Hz input and preserves that rate")
    return config


def effective_contract(config: DatasetConfig, steps: list[Transform] | tuple[Transform, ...]) -> DatasetConfig:
    for step in steps:
        config = _step_contract(config, step)
    return config


def structural(step: Transform) -> bool:
    return isinstance(step, (CameraSubset, UniformDownsample, ActionAlign))


def _limits(mapping: dict[str, float], names: tuple[str, ...], field: str) -> np.ndarray:
    if set(mapping) != set(names):
        raise ExportError(f"{field} must specify exactly the configured profile axes")
    return np.array([mapping[name] for name in names], dtype=np.float64)


def _mandatory(rows: tuple[dict, ...]) -> set[int]:
    indices = {0, len(rows) - 1}
    for index, row in enumerate(rows):
        if row["done"] or row["reward"]:
            indices.add(index)
        if index and any(row.get(key) != rows[index - 1].get(key) for key in ("phase", "gate_state")):
            indices.update((index - 1, index))
    return indices


def _runs(mask: np.ndarray) -> list[tuple[int, int]]:
    edges = np.flatnonzero(np.diff(np.r_[False, mask, False]))
    return [(int(lo), int(hi)) for lo, hi in zip(edges[::2], edges[1::2], strict=True)]


def _slow(rows: tuple[dict, ...], velocity: np.ndarray) -> np.ndarray:
    return np.all(np.abs([row["_vectors"]["velocity"] for row in rows]) <= velocity, axis=1)


def _trim(rows: tuple[dict, ...], velocity: np.ndarray, position: np.ndarray, minimum: int) -> tuple[dict, ...]:
    quiet = _slow(rows, velocity)
    measured = np.asarray([row["_vectors"]["measured"] for row in rows])
    applied = np.asarray([row["_vectors"]["applied"] for row in rows])
    keep = _mandatory(rows)
    for lo, hi in _runs(quiet):
        start = lo
        for index in range(lo + 1, hi + 1):
            if index < hi and np.all(np.abs(measured[index] - measured[start]) <= position) and np.all(
                np.abs(applied[index] - applied[start]) <= position
            ):
                continue
            if index - start >= minimum:
                keep.update((start, index - 1))
            else:
                keep.update(range(start, index))
            start = index
    keep.update(np.flatnonzero(~quiet))
    return tuple(rows[i] for i in sorted(keep))


def _adaptive(rows: tuple[dict, ...], velocity: np.ndarray, step: np.ndarray, stride: int) -> tuple[tuple[dict, ...], int]:
    quiet = _slow(rows, velocity)
    keep = _mandatory(rows) | set(np.flatnonzero(~quiet))
    for lo, hi in _runs(quiet):
        keep.update(range(lo, hi, stride))
        keep.add(hi - 1)
    measured = np.asarray([row["_vectors"]["measured"] for row in rows])
    applied = np.asarray([row["_vectors"]["applied"] for row in rows])

    def within(left: int, right: int) -> bool:
        return bool(
            np.all(np.abs(measured[right] - measured[left]) <= step)
            and np.all(np.abs(applied[right] - applied[left]) <= step)
        )

    anchors = [0]
    for target in sorted(keep - {0}):
        while not within(anchors[-1], target):
            candidates = (
                i for i in range(target - 1, anchors[-1], -1) if within(anchors[-1], i)
            )
            next_anchor = next(candidates, None)
            if next_anchor is None:
                raise ExportError("adaptive_slow cannot satisfy step limits with recorded anchors")
            anchors.append(next_anchor)
        anchors.append(target)
    return tuple(rows[i] for i in anchors), len(anchors) - len(keep)


def _with_action(obs: dict, label: dict, *, lead: int) -> dict:
    row = {
        **obs,
        "_vectors": {**obs["_vectors"], "applied": label["_vectors"]["applied"]},
        "label_backend_time_ns": label["label_backend_time_ns"],
        "action_lead_ns": lead,
        "raw_chunk_seq": label["raw_chunk_seq"],
    }
    if "applied_velocities" in label:
        row["applied_velocities"] = label["applied_velocities"]
    return row


def _uniform(rows: tuple[dict, ...], stride: int, after: DatasetConfig, grid_ns: int) -> tuple[dict, ...]:
    # Anchor the grid on the recorded end so a complete last stride retains the outcome.
    output = []
    for start in range(len(rows) % stride, len(rows), stride):
        block = rows[start:start + stride]
        if any(
            left["label_backend_time_ns"] != right["observation_backend_time_ns"]
            for left, right in zip(block[:-1], block[1:])
        ):
            raise ExportError("uniform_downsample needs contiguous recorded intervals; place it before trajectory edits")
        duration = block[-1]["label_backend_time_ns"] - block[0]["observation_backend_time_ns"]
        # Round once at the actual capture grid; each input row has independently passed capture audit.
        if not is_adjacent_capture(duration, after.action_lead_ns, grid_ns):
            raise ExportError("uniform_downsample interval differs from the effective capture grid")
        row = _with_action(block[0], block[-1], lead=after.action_lead_ns)
        row.update(done=any(item["done"] for item in block), reward=max(item["reward"] for item in block))
        output.append(row)
    if not output or any(row["done"] or row["reward"] for row in rows[:len(rows) % stride]):
        raise ExportError("uniform_downsample would remove the entire trajectory or drop a terminal")
    return tuple(output)


def _align(rows: tuple[dict, ...], original: tuple[dict, ...], step: ActionAlign, names: tuple[str, ...], units: dict[str, str]) -> tuple[dict, ...]:
    # An explicit lead selects a particular recorded label, unlike uniform downsampling
    # which groups already contiguous intervals. Quantizing here could choose a different action.
    labels = {row["label_backend_time_ns"]: row for row in original}
    last = original[-1]["label_backend_time_ns"]
    paired = []
    for obs in rows:
        target = obs["observation_backend_time_ns"] + step.action_lead_ns
        if target > last:
            break
        if target not in labels:
            raise ExportError(
                f"action_align target {target} ns (lead {step.action_lead_ns} ns) has no exact "
                "recorded label; choose a lead present on the recorded clock (no tick rounding)"
            )
        label = labels[target]
        row = _with_action(obs, label, lead=step.action_lead_ns)
        # Outcome is a fact at the selected label clock, not at the earlier observation.
        row.update(done=label["done"], reward=label["reward"])
        paired.append(row)
    if not paired or (any(row["done"] for row in rows) and not any(row["done"] for row in paired)):
        raise ExportError("action_align would drop the whole episode or its terminal label")
    if len({rule.axis for rule in step.gripper_debounce}) != len(step.gripper_debounce):
        raise ExportError("duplicate gripper debounce axis")
    for rule in step.gripper_debounce:
        if units.get(rule.axis) != "m":
            raise ExportError(f"gripper debounce axis {rule.axis!r} must be a named opening axis (m)")
        axis = names.index(rule.axis)
        actions = [row["_vectors"]["applied"].copy() for row in paired]
        held = float(actions[0][axis])
        pending = 0
        direction = 0
        for action in actions:
            delta = float(action[axis]) - held
            sign = (1 if delta > 0 else -1) if abs(delta) > rule.deadband_si else 0
            pending = (pending + 1 if sign == direction else 1) if sign else 0
            direction = sign
            if pending >= rule.min_frames:
                held = float(action[axis])
                pending = 0
            action[axis] = held
        for row, action in zip(paired, actions, strict=True):
            row["_vectors"]["applied"] = action
    return tuple(paired)


def apply_pipeline(
    config: DatasetConfig, training: list[SourceEpisode], validation: list[SourceEpisode],
    *, joint_units: dict[str, str],
) -> tuple[DatasetConfig, list[SourceEpisode], list[SourceEpisode], list[dict]]:
    names = tuple(joint_units)
    splits = {"training": training, "validation": validation}
    originals = {episode.global_index: episode.rows for eps in splits.values() for episode in eps}
    report = []
    active = config
    for step in config.transforms:
        updated = _step_contract(active, step)
        record = {"config": step.model_dump(mode="json"), "splits": {}}
        if isinstance(step, (TrimStatic, AdaptiveSlow)):
            velocity = _limits(step.velocity_threshold_si, names, "velocity_threshold_si")
        if isinstance(step, TrimStatic):
            position = _limits(step.position_threshold_si, names, "position_threshold_si")
        if isinstance(step, AdaptiveSlow):
            constraints = step.control_constraints
            if isinstance(constraints, Path):
                try:
                    settings = StepConstraints.model_validate(load_yaml_mapping(constraints))
                except ValueError as error:
                    raise ExportError(
                        f"adaptive_slow control_constraints {constraints}: "
                        f"{STEP_CONSTRAINTS_DESCRIPTION} {error}"
                    ) from error
                record["control_constraints_sha256"] = file_sha256(constraints)
            else:
                settings = constraints
            cap = _limits(settings.max_step_si, names, "control_constraints.max_step_si")
        for split, episodes in tuple(splits.items()):
            enabled = split == "training" or structural(step) or config.apply_transforms_to_validation
            before = sum(len(episode.rows) for episode in episodes)
            anchors = 0
            output = []
            for episode in episodes:
                rows = episode.rows
                if enabled:
                    if isinstance(step, TrimStatic):
                        rows = _trim(rows, velocity, position, step.min_frames)
                    elif isinstance(step, AdaptiveSlow):
                        rows, added = _adaptive(rows, velocity, cap, step.stride)
                        anchors += added
                    elif isinstance(step, UniformDownsample):
                        rows = _uniform(rows, step.stride, updated, episode.source_facts.get("control_grid_ns", 1))
                    elif isinstance(step, ActionAlign):
                        rows = _align(rows, originals[episode.global_index], step, names, joint_units)
                output.append(replace(episode, rows=rows))
            splits[split] = output
            record["splits"][split] = {
                "applied": enabled, "frames_before": before,
                "frames_after": sum(len(episode.rows) for episode in output),
                "anchors_reinserted": anchors,
            }
        active = updated
        report.append(record)
    return active, splits["training"], splits["validation"], report
