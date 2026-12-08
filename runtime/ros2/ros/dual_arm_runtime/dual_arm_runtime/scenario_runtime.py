"""Resolve a ``(robot, backend, task)`` binding into one in-memory runtime configuration."""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from robot_contracts.binding import (
    BindingError,
    ResolvedBinding,
    load_binding,
    resolve_binding_path,
)
from robot_contracts.io import read_yaml_unique_mapping
from robot_contracts.models import ContractError
from robot_contracts.project_paths import project_path, resolve_shared_root as _contracts_shared_root
from robot_contracts.recipe_variants import load_variant_recipe
from robot_contracts.robot_manifest import load_robot_manifest

from dual_arm_runtime.simulation.scenario import configure_simulation_scenario

ROLE_RECIPES = {
    "teleop": ("runtime_teleop", "teleop"),
    "teacher": ("runtime_teacher", "collection"),
    "policy": ("runtime_policy", "inference"),
}
POLICY_FIELDS = (
    ("robot_profile", "robot"),
    ("observation_schema", "observation"),
    ("action_schema", "action"),
)


class ScenarioRuntimeError(ValueError):
    """The requested scenario cannot produce one deployable runtime recipe."""


@dataclass(frozen=True)
class ScenarioRuntime:
    document: dict[str, Any]
    base_dir: Path
    selection: dict[str, Any]

    @property
    def source(self) -> str:
        return (
            f"scenario:{self.selection['robot']}/{self.selection['backend']}"
            f"/{self.selection['task']}/{self.selection['role']}"
        )


def resolve_shared_root(explicit: Path | None, project_root: Path) -> Path:
    return _contracts_shared_root(explicit, project_root)


def _binding_path(shared_root: Path, robot: str, backend: str, task: str) -> Path:
    try:
        path = resolve_binding_path(shared_root, robot, backend, task)
    except BindingError as error:
        raise ScenarioRuntimeError(str(error)) from error
    if not path.is_file():
        raise ScenarioRuntimeError(
            f"scenario {robot}/{backend}/{task} has no binding file: {path}"
        )
    return path


def _load_recipe(path: Path) -> dict[str, Any]:
    return read_yaml_unique_mapping(
        path, label="runtime recipe", error_cls=ScenarioRuntimeError
    )


def _override_profile_paths(document: dict[str, Any], resolved: ResolvedBinding) -> None:
    for field, name in POLICY_FIELDS:
        document[field] = str(resolved.references[f"profiles.{name}"].path)


def _normalize_recipe_paths(document: dict[str, Any], directory: Path) -> dict[str, Any]:
    """Resolve references at the layer that declares them, never the final overlay."""
    for name in (*[field for field, _ in POLICY_FIELDS], "control_constraints", "follower_config"):
        value = document.get(name)
        if isinstance(value, str) and value:
            document[name] = str((directory / value).resolve())
    teleop = document.get("teleop")
    if isinstance(teleop, dict):
        config = teleop.get("config")
        if isinstance(config, str) and config:
            teleop["config"] = str((directory / config).resolve())
    return document


def _check_variant_contract(document: dict[str, Any], resolved: ResolvedBinding) -> None:
    for field, name in POLICY_FIELDS:
        expected = str(resolved.references[f"profiles.{name}"].path)
        if field in document and document[field] != expected:
            raise ScenarioRuntimeError(f"variant {field} differs from binding profile {expected}")
    if document.get("action_source") != "policy":
        raise ScenarioRuntimeError("Runtime policy variant must preserve action_source=policy")


def resolve_scenario_runtime(
    *,
    robot: str,
    backend: str,
    task: str,
    role: str = "policy",
    shared_root: Path | None = None,
    project_root: Path,
    seed: int | None = None,
    variant: str | Path | None = None,
    default_seed: Callable[[], int] | None = None,
) -> ScenarioRuntime:
    """Resolve one runtime role into a document ready for strict validation."""
    if role not in ROLE_RECIPES:
        raise ScenarioRuntimeError("role must be 'teacher', 'policy' or 'teleop'")
    if variant is not None and role != "policy":
        raise ScenarioRuntimeError("--variant is only supported by the Runtime policy role")
    recipe_field, stage = ROLE_RECIPES[role]
    if seed is not None and (not isinstance(seed, int) or isinstance(seed, bool)):
        raise ScenarioRuntimeError("seed must be an integer")
    root = resolve_shared_root(shared_root, project_root)
    binding_path = _binding_path(root, robot, backend, task)
    try:
        resolved = load_binding(binding_path, shared_root=root)
    except (BindingError, ContractError, OSError) as error:
        raise ScenarioRuntimeError(str(error)) from error
    if (
        resolved.binding.robot_id != robot
        or resolved.binding.backend.implementation != backend
        or resolved.binding.task_id != task
    ):
        raise ScenarioRuntimeError(
            f"binding {binding_path} declares {resolved.binding.scenario_id!r}, "
            f"expected {robot}/{backend}/{task!r}"
        )
    if getattr(resolved.binding.recipes, recipe_field) is None:
        raise ScenarioRuntimeError(
            f"scenario {resolved.binding.scenario_id!r} declares no recipes.{recipe_field}"
        )
    reference = resolved.references[f"recipes.{recipe_field}"]
    try:
        resolved.validate_stage(stage)
    except BindingError as error:
        raise ScenarioRuntimeError(str(error)) from error
    overlay_fields: set[str] = set()
    if variant is None:
        document = _load_recipe(reference.path)
        variant_source = None
    else:
        try:
            document, variant_source = load_variant_recipe(
                reference.path, variant, project_root=project_root,
                source_roots=(resolved.root, *resolved.source_roots),
                debug_recipes=project_path(
                    Path("output") / robot / backend / task / "debug/recipes", project_root
                ),
                normalize=_normalize_recipe_paths,
                overlay_fields=overlay_fields,
            )
        except (ValueError, OSError) as error:
            raise ScenarioRuntimeError(str(error)) from error
        _check_variant_contract(document, resolved)
    selection: dict[str, Any] = {
        "mode": "scenario",
        "robot": robot,
        "backend": backend,
        "task": task,
        "scenario_id": resolved.binding.scenario_id,
        "role": role,
        "stage": stage,
        "binding": {"path": str(resolved.path), "sha256": resolved.sha256},
        "recipe": reference.record(),
    }
    if variant_source is not None:
        selection["recipe_variant"] = variant_source
    evaluation = resolved.references.get("recipes.evaluation")
    if evaluation is not None:
        selection["evaluation_recipe"] = str(evaluation.path)
    _override_profile_paths(document, resolved)
    if role == "teleop":
        teleop = dict(document.get("teleop") or {})
        teleop["task_id"] = resolved.binding.task_id
        teleop["overrides"] = dict(resolved.binding.teleop)
        document["teleop"] = teleop
        document["reset"] = {
            "enabled": resolved.binding.backend.kind == "simulation",
            "seed": seed or 0,
        }
    try:
        teacher_api = configure_simulation_scenario(document, resolved, role=role)
    except ValueError as error:
        raise ScenarioRuntimeError(str(error)) from error
    if teacher_api is not None:
        selection["teacher_api"] = teacher_api
    reset = document.get("reset")
    declared_seed = "reset.seed" in overlay_fields
    if declared_seed and isinstance(reset, dict) and reset.get("seed") is None:
        raise ScenarioRuntimeError("variant reset.seed must be an integer, not null")
    if seed is not None:
        if not isinstance(reset, dict):
            raise ScenarioRuntimeError("--seed requires a reset block")
        reset["seed"] = seed
    elif default_seed is not None and not declared_seed and isinstance(reset, dict):
        reset["seed"] = default_seed()
    return ScenarioRuntime(
        document=document,
        base_dir=reference.path.parent,
        selection=selection,
    )


def resolve_robot_teleop(
    *,
    robot: str,
    backend: str = "",
    shared_root: Path | None = None,
    project_root: Path,
    seed: int | None = None,
) -> ScenarioRuntime:
    """Resolve robot-level (task-free) teleop runtime config from ``shared/robots/<robot>/robot.yaml``."""
    root = resolve_shared_root(shared_root, project_root)
    try:
        resolved = load_robot_manifest(robot, root)
    except (BindingError, ContractError, OSError) as error:
        raise ScenarioRuntimeError(str(error)) from error
    recipe_path = resolved.recipes.get("runtime_teleop")
    if recipe_path is None:
        raise ScenarioRuntimeError(f"robot {robot!r} declares no recipes.runtime_teleop in robot.yaml")
    document = _load_recipe(recipe_path)
    document["robot_profile"] = str(resolved.profiles["robot"])
    document["observation_schema"] = str(resolved.profiles["observation"])
    document["action_schema"] = str(resolved.profiles["action"])
    teleop = dict(document.get("teleop") or {})
    teleop["config"] = str(resolved.teleop_config)
    teleop["task_id"] = "teleop"
    teleop["overrides"] = dict(resolved.manifest.teleop.overrides)
    document["teleop"] = teleop
    document["reset"] = {
        "enabled": False,
        "seed": seed or 0,
    }
    scenario_id = f"{robot}/{backend}" if backend else robot
    selection: dict[str, Any] = {
        "mode": "robot",
        "robot": robot,
        "backend": backend or None,
        "task": None,
        "scenario_id": scenario_id,
        "role": "teleop",
        "stage": "teleop",
        "binding": {"path": str(resolved.path), "sha256": resolved.sha256},
        "recipe": {"path": str(recipe_path)},
    }
    return ScenarioRuntime(
        document=document,
        base_dir=recipe_path.parent,
        selection=selection,
    )
