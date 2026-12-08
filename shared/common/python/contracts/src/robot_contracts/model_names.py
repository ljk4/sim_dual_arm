"""Portable model-directory names and deterministic latest ordering."""

from __future__ import annotations

import re

from .project_paths import SEGMENT_PATTERN


def model_sort_key(name: str, policy_family: str) -> tuple[str, int, int, str] | None:
    """Recognize one family's model; prefer best, then last, then highest step for ties."""
    match = re.fullmatch(rf"{re.escape(policy_family)}_([0-9]{{8}}_[0-9]{{6}})(?:_(.+))?", name)
    if match is None:
        return None
    timestamp, suffix = match.groups()
    checkpoint_rank = step_number = 0
    if suffix:
        tag = suffix
        head, _, ending = suffix.rpartition("_")
        if ending in {"best", "last"}:
            tag = head
            checkpoint_rank = 3 if ending == "best" else 2
        elif checkpoint := re.fullmatch(r"s([0-9]{1,18})", ending):
            tag = head
            checkpoint_rank = 1
            step_number = int(checkpoint.group(1))
        if (not tag and suffix != ending) or (
            tag and (SEGMENT_PATTERN.fullmatch(tag) is None or ".." in tag)
        ):
            return None
    return timestamp, checkpoint_rank, step_number, name
