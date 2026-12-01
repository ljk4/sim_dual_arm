"""Strict robot-level (task-free) manifest loading for pure teleop and Real2Sim comparison."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from types import MappingProxyType
from typing import Any

from pydantic import Field

from .binding import BindingError, RESERVED_ROBOT_IDS, ScenarioId
from .io import read_yaml_unique_mapping, sha256_file
from .profiles import load_document, load_profile, validate_bindings
from .validation import NonEmptyStr, StrictContractModel, StrictMappingError

__all__ = [
    "ResolvedRobotManifest",
    "RobotManifest",
    "load_robot_manifest",
    "resolve_robot_manifest_path",
]


class RobotProfilesSpec(StrictContractModel):
    robot: NonEmptyStr
    observation: NonEmptyStr
    action: NonEmptyStr


class RobotRecipesSpec(StrictContractModel):
    simulation_teleop: NonEmptyStr | None = None
    hardware_backend: NonEmptyStr | None = None
    runtime_teleop: NonEmptyStr | None = None


class RobotTeleopSpec(StrictContractModel):
    config: NonEmptyStr
    overrides: dict[str, Any] = Field(default_factory=dict)


class RobotManifest(StrictContractModel):
    robot_id: ScenarioId
    profiles: RobotProfilesSpec
    recipes: RobotRecipesSpec
    teleop: RobotTeleopSpec


@dataclass(frozen=True)
class ResolvedRobotManifest:
    path: Path
    sha256: str
    manifest: RobotManifest
    profiles: MappingProxyType[str, Path]
    recipes: MappingProxyType[str, Path]
    teleop_config: Path


def resolve_robot_manifest_path(shared_root: Path, robot: str) -> Path:
    if not robot or "/" in robot or "\\" in robot or robot in {".", ".."}:
        raise BindingError("BINDING_REFERENCE", f"invalid robot id: {robot!r}")
    if robot in RESERVED_ROBOT_IDS:
        raise BindingError("BINDING_REFERENCE", f"reserved robot id: {robot!r}")
    return (Path(shared_root) / "robots" / robot / "robot.yaml").resolve()


def _resolve_file(base: Path, raw: str, field: str) -> Path:
    path = (base / raw).resolve()
    if not path.is_file():
        raise BindingError("BINDING_REFERENCE", f"{field} file is missing: {path}")
    return path


def load_robot_manifest(robot: str, shared_root: Path) -> ResolvedRobotManifest:
    """Load and validate ``shared/robots/<robot>/robot.yaml``."""
    root = Path(shared_root).resolve()
    path = resolve_robot_manifest_path(root, robot)
    if not path.is_file():
        raise BindingError("BINDING_REFERENCE", f"robot manifest is missing: {path}")
    raw = read_yaml_unique_mapping(
        path,
        label="robot manifest",
        error_cls=lambda msg: BindingError("BINDING_SCHEMA", msg),
    )
    try:
        manifest = RobotManifest(**raw)
    except StrictMappingError as error:
        raise BindingError("BINDING_SCHEMA", f"{path}.{error.field}: {error.message}") from error
    if manifest.robot_id != robot:
        raise BindingError(
            "BINDING_SCHEMA",
            f"robot manifest {path} declares robot_id={manifest.robot_id!r}, expected {robot!r}",
        )
    base = path.parent
    profiles = {
        "robot": _resolve_file(base, manifest.profiles.robot, "profiles.robot"),
        "observation": _resolve_file(base, manifest.profiles.observation, "profiles.observation"),
        "action": _resolve_file(base, manifest.profiles.action, "profiles.action"),
    }
    schemas = root / "common/interfaces/schemas"
    profile = load_profile(profiles["robot"], schemas)
    obs_doc = load_document(profiles["observation"])
    act_doc = load_document(profiles["action"])
    validate_bindings(profile, obs_doc, act_doc, schemas)

    recipes: dict[str, Path] = {}
    for field in ("simulation_teleop", "hardware_backend", "runtime_teleop"):
        rel = getattr(manifest.recipes, field)
        if rel is not None:
            recipes[field] = _resolve_file(base, rel, f"recipes.{field}")
    teleop_config = _resolve_file(base, manifest.teleop.config, "teleop.config")
    return ResolvedRobotManifest(
        path=path,
        sha256=sha256_file(path),
        manifest=manifest,
        profiles=MappingProxyType(profiles),
        recipes=MappingProxyType(recipes),
        teleop_config=teleop_config,
    )
