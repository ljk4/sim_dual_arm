"""Shared names, export policy and mirrored ACT/Pi05 model lineage."""

from __future__ import annotations

import fcntl
import json
import os
import re
import subprocess
from datetime import UTC, datetime, timedelta
from pathlib import Path
from typing import Annotated, Literal

from pydantic import BeforeValidator, Field, model_validator
from robot_contracts.project_paths import SEGMENT_PATTERN
from robot_contracts.validation import StrictMappingModel, as_tuple

LINEAGE_FIELDS = (
    "tag", "dataset_name", "dataset_manifest_sha256", "cameras", "fps", "chunk_size",
    "sample_filter", "checkpoint_kind", "parent_model_digest", "git_commit", "trained_on",
)


def validate_tag(value: str) -> str:
    """One safe, nonempty tag segment, independent of filesystem layout."""
    if not isinstance(value, str) or not SEGMENT_PATTERN.fullmatch(value) or ".." in value:
        raise ValueError("model tag must be a safe segment without whitespace, '/' or '..'")
    return value


class CheckpointExports(StrictMappingModel):
    export: Annotated[tuple[Literal["best", "last"], ...], BeforeValidator(as_tuple)] = ()
    save_every_steps: Annotated[int, Field(strict=True, ge=1)] | None = None

    @model_validator(mode="after")
    def _unique(self) -> CheckpointExports:
        if len(set(self.export)) != len(self.export):
            raise ValueError("checkpoint.export cannot contain duplicates")
        return self

    def validate_mode(self, validation: bool) -> None:
        if "best" in self.export and not validation:
            raise ValueError("checkpoint.export best requires validation; choose last or periodic snapshots")

    def periodic(self, step: int) -> bool:
        return self.save_every_steps is not None and step > 0 and step % self.save_every_steps == 0

    def component(self, kind: str, step: int) -> str | None:
        if kind == "step":
            return f"s{step}"
        return kind if self.export else None


def reserve_run_name(arch: str, tag: str | None, models_root: Path, logs_root: Path) -> str:
    """Reserve one timestamp per architecture to avoid tag/checkpoint suffix collisions."""
    if tag is not None:
        validate_tag(tag)
    logs_root.mkdir(parents=True, exist_ok=True)
    fd = os.open(logs_root, os.O_RDONLY | os.O_DIRECTORY)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX)
        instant = datetime.now(UTC)
        while True:
            prefix = f"{arch}_{instant:%Y%m%d_%H%M%S}"
            if not any(
                path.name == prefix or path.name.startswith(prefix + "_")
                for root in (models_root, logs_root)
                for path in root.glob(prefix + "*")
            ):
                name = prefix if tag is None else f"{prefix}_{tag}"
                (logs_root / name).mkdir()
                return name
            instant += timedelta(seconds=1)
    finally:
        os.close(fd)


def checkpoint_dir(root: Path, run_name: str, component: str | None) -> Path:
    return root / (run_name if component is None else f"{run_name}_{component}")


def lineage_metadata(document: dict) -> dict[str, str]:
    """Mirror YAML lineage into the safetensors string-only metadata."""
    return {
        key: value if isinstance(value, str) else json.dumps(value, ensure_ascii=False, sort_keys=True)
        for key in LINEAGE_FIELDS if key in document
        for value in (document[key],)
    }


def git_commit(root: Path) -> str:
    provided = os.environ.get("TRAINING_GIT_COMMIT", "")
    if re.fullmatch(r"[0-9a-fA-F]{7,64}", provided):
        return provided.lower()
    # A normal training container has no checkout metadata.
    if not (root / ".git").exists():
        return "unknown"
    try:
        value = subprocess.run(
            ["git", "-C", str(root), "rev-parse", "HEAD"], capture_output=True,
            text=True, check=True, timeout=2,
        ).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        return "unknown"
    return value if re.fullmatch(r"[0-9a-f]{40,64}", value) else "unknown"


def trained_on() -> str:
    return datetime.now(UTC).isoformat(timespec="seconds")
