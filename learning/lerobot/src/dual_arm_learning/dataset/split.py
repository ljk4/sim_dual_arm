"""Deterministic dataset partitioning by original recording identity."""

from collections.abc import Iterable
from decimal import Decimal
from hashlib import sha256

from robot_dataset_io.errors import ExportError


def recording_split(
    episode_ids: Iterable[str],
    *,
    split_seed: int,
    validation_percent: float,
    pinned_validation_ids: Iterable[str],
) -> set[str]:
    """Return validation IDs under a stable hash threshold; never reroll a subset."""
    identities = set(episode_ids)
    pins = tuple(pinned_validation_ids)
    pinned = set(pins)
    if len(pinned) != len(pins):
        raise ExportError("pinned_validation_ids contains duplicates")
    if missing := pinned - identities:
        raise ExportError(f"pinned_validation_ids not present in source: {sorted(missing)}")
    numerator, denominator = (Decimal(str(validation_percent)) / 100).as_integer_ratio()
    threshold = (1 << 256) * numerator
    validation = pinned | {
        episode_id
        for episode_id in identities
        if int.from_bytes(sha256(f"{split_seed}:{episode_id}".encode("utf-8")).digest(), "big")
        * denominator < threshold
    }
    if not validation or not identities - validation:
        raise ExportError(
            "empty train or validation split: use pinned_validation_ids for a small pilot "
            "or supply more distinct recordings"
        )
    return validation
