"""Per-axis bounded target admission with original-output evidence."""

from __future__ import annotations

import hashlib
import os
from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path

import numpy as np


@dataclass(frozen=True)
class Admission:
    positions: np.ndarray
    correction: np.ndarray
    accepted: bool
    reason: str
    soft_overrun: bool = False


def admit_action_chunk(
    raw,
    names,
    lower,
    upper,
    corrections: Mapping[str, float],
    *,
    soft_corrections: Mapping[str, float] | None = None,
) -> Admission:
    """Project named axes to the profile bounds and enforce Tier-1/Tier-2 overrun limits."""
    original = np.asarray(raw, dtype=np.float64)
    admitted = original.copy()
    if original.ndim != 2 or original.shape[0] < 1 or original.shape[1] != len(names):
        return Admission(admitted, np.zeros_like(original), False, "invalid action chunk shape")
    if not np.isfinite(original).all():
        return Admission(admitted, np.zeros_like(original), False, "non-finite action chunk")
    hard_reason = ""
    soft_reason = ""
    soft_map = soft_corrections or {}
    for index, name in enumerate(names):
        tier1 = float(corrections.get(name, 0.0))
        tier2 = max(tier1, float(soft_map.get(name, tier1)))
        values = original[:, index]
        if tier2 > 0.0:
            admitted[:, index] = np.clip(values, lower[index], upper[index])
            correction = float(np.max(np.abs(admitted[:, index] - values)))
            if correction > tier2 and not hard_reason:
                hard_reason = f"{name}: admission correction {correction:.6g} exceeds {tier2:.6g}"
            elif correction > tier1 and not soft_reason:
                soft_reason = (
                    f"{name}: soft admission correction {correction:.6g} "
                    f"exceeds {tier1:.6g} (soft limit {tier2:.6g})"
                )
        elif (np.any(values < lower[index]) or np.any(values > upper[index])) and not hard_reason:
            hard_reason = f"{name}: prediction outside hard limits"
    if hard_reason:
        return Admission(admitted, admitted - original, False, hard_reason, soft_overrun=False)
    if soft_reason:
        return Admission(admitted, admitted - original, True, soft_reason, soft_overrun=True)
    return Admission(admitted, admitted - original, True, "", soft_overrun=False)


def save_prediction(
    directory: Path,
    identity: str,
    raw,
    decision: Admission,
    *,
    bytes_used: int,
    max_bytes: int,
    postprocessed,
    raw_correction=None,
    ensemble_counts=None,
    history_observation_ids=None,
    history_observation_time_ns=None,
    fsync: bool = False,
) -> tuple[Path, int]:
    """Atomically save the three prediction stages and their admission evidence."""
    extras = {
        "raw_correction": raw_correction,
        "ensemble_counts": ensemble_counts,
        "history_observation_ids": history_observation_ids,
        "history_observation_time_ns": history_observation_time_ns,
    }
    saved_extras = {name: np.asarray(value) for name, value in extras.items() if value is not None}
    directory.mkdir(parents=True, exist_ok=True)
    path = directory / (hashlib.sha256(identity.encode()).hexdigest() + ".npz")
    temporary = path.with_suffix(".tmp")
    if path.exists():
        raise ValueError("prediction artifact identity already exists")
    try:
        with temporary.open("xb") as stream:
            np.savez_compressed(
                stream,
                raw=np.asarray(raw),
                postprocessed=np.asarray(postprocessed),
                admitted=decision.positions,
                correction=decision.correction,
                accepted=decision.accepted,
                reason=decision.reason,
                **saved_extras,
            )
            stream.flush()
            if fsync:
                os.fsync(stream.fileno())
        size = temporary.stat().st_size
        if bytes_used + size > max_bytes:
            raise ValueError("prediction artifact byte budget exhausted")
        temporary.replace(path)
        return path, size
    finally:
        temporary.unlink(missing_ok=True)
