"""Resolve a robot/backend/task binding into one in-memory simulation backend document.

The selection is the same strict :mod:`robot_contracts.binding` load used by the
other ends.  Paths are expanded against the selected recipe directory, the
recipe's robot profile must match the binding profile. The caller can supply the
run seed before strict :class:`BackendConfig` validation.
"""

from __future__ import annotations

import os
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from robot_contracts.binding import (
    ROBOT_REFERENCE_FIELDS,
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

ROLE_RECIPES = {
    "teacher": ("simulation_teacher", "collection"),
    "policy": ("simulation_policy", "inference"),
    "teleop": ("simulation_teleop", "teleop"),
}


class ScenarioError(ValueError):
    """The robot/backend/task selection cannot produce one valid backend document."""


@dataclass(frozen=True)
class ScenarioBackend:
    """The effective backend document and its provenance."""

    document: dict[str, Any]
    base_dir: Path
    selection: dict[str, Any]

    @property
    def source(self) -> str:
        selection = self.selection
        return (
            f"scenario:{selection['robot']}/{selection['backend']}"
            f"/{selection['task']}/{selection['role']}"
        )


def resolve_shared_root(explicit: Path | None) -> Path:
    return _contracts_shared_root(explicit=explicit)


def _binding_path(shared_root: Path, robot: str, backend: str, task: str) -> Path:
    try:
        path = resolve_binding_path(shared_root, robot, backend, task)
    except BindingError as error:
        raise ScenarioError(str(error)) from error
    if not path.is_file():
        raise ScenarioError(
            f"scenario {robot}/{backend}/{task} has no binding file: {path}"
        )
    return path


def _load_recipe(path: Path) -> dict[str, Any]:
    return read_yaml_unique_mapping(path, label="backend recipe", error_cls=ScenarioError)


def _load_scenario_binding(
    robot: str, backend: str, task: str, shared_root: Path | None
) -> tuple[Path, ResolvedBinding]:
    root = resolve_shared_root(shared_root)
    binding_path = _binding_path(root, robot, backend, task)
    try:
        resolved = load_binding(binding_path, shared_root=root)
    except (BindingError, ContractError, OSError) as error:
        raise ScenarioError(str(error)) from error
    if (
        resolved.binding.robot_id != robot
        or resolved.binding.backend.implementation != backend
        or resolved.binding.task_id != task
    ):
        raise ScenarioError(
            f"binding {binding_path} declares {resolved.binding.scenario_id!r}, "
            f"expected {robot}/{backend}/{task!r}"
        )
    return root, resolved


def _select(
    *, robot: str, backend: str, task: str, role: str, shared_root: Path | None,
    variant: str | Path | None = None, project_root: Path | None = None,
    overlay_fields: set[str],
) -> tuple[dict[str, Any], Path, dict[str, Any], ResolvedBinding]:
    if role not in ROLE_RECIPES:
        raise ScenarioError("role must be 'teacher', 'policy' or 'teleop'")
    recipe_field, stage = ROLE_RECIPES[role]
    _root, resolved = _load_scenario_binding(robot, backend, task, shared_root)
    if getattr(resolved.binding.recipes, recipe_field) is None:
        raise ScenarioError(
            f"scenario {robot}/{backend}/{task} declares no recipes.{recipe_field}"
        )
    reference = resolved.references[f"recipes.{recipe_field}"]
    selection = {
        "mode": "scenario",
        "robot": robot,
        "backend": backend,
        "task": task,
        "role": role,
        "stage": stage,
        "binding": {"path": str(resolved.path), "sha256": resolved.sha256},
        "recipe": reference.record(),
    }
    baseline = _load_recipe(reference.path)
    if variant is None:
        return baseline, reference.path.parent, selection, resolved
    if project_root is None:
        project_root = Path(os.environ.get("PROJECT_ROOT") or _root.parent)
    if resolved.binding.backend.kind != "simulation":
        raise ScenarioError("backend variant requires a simulation binding")
    try:
        resolved.validate_stage(stage)
        document, variant_source = load_variant_recipe(
            reference.path, variant, project_root=project_root,
            source_roots=(resolved.root, *resolved.source_roots),
            debug_recipes=project_path(
                Path("output") / robot / backend / task / "debug/recipes", project_root
            ),
            normalize=_normalize_robot_paths,
            overlay_fields=overlay_fields,
        )
    except (BindingError, ValueError, OSError) as error:
        raise ScenarioError(str(error)) from error
    _check_variant_backend_contract(
        document, _normalize_robot_paths(baseline, reference.path.parent)
    )
    selection["scenario_id"] = resolved.binding.scenario_id
    selection["recipe_variant"] = variant_source
    return document, reference.path.parent, selection, resolved


def _normalize_robot_paths(document: dict[str, Any], directory: Path) -> dict[str, Any]:
    robot = document.get("robot")
    if isinstance(robot, dict):
        for name in ROBOT_REFERENCE_FIELDS:
            value = robot.get(name)
            if isinstance(value, str) and value:
                robot[name] = str((directory / value).resolve())
    return document


def _check_variant_backend_contract(document: dict[str, Any], baseline: dict[str, Any]) -> None:
    robot = document.get("robot")
    base = baseline.get("robot")
    if not isinstance(robot, dict) or not isinstance(base, dict):
        raise ScenarioError("backend recipe has no robot object")
    if not isinstance(robot.get("profile"), str):
        raise ScenarioError("variant robot.profile must preserve the binding profile")
    for name in ("schemas", "task_type", "task_mode"):
        if robot.get(name) != base.get(name):
            raise ScenarioError(f"variant robot.{name} differs from the binding recipe")


def resolve_robot_backend(
    *,
    robot: str,
    role: str = "teleop",
    shared_root: Path | None = None,
    seed: int | None = None,
) -> ScenarioBackend:
    """Resolve robot-level (task-free) simulation backend recipe from ``shared/robots/<robot>/robot.yaml``."""
    if role != "teleop":
        raise ScenarioError("task-free simulation backend only supports --role teleop")
    if seed is not None and (not isinstance(seed, int) or isinstance(seed, bool)):
        raise ScenarioError("seed must be an integer")
    root = resolve_shared_root(shared_root)
    try:
        resolved = load_robot_manifest(robot, root)
    except (BindingError, ContractError, OSError) as error:
        raise ScenarioError(str(error)) from error
    recipe_path = resolved.recipes.get("simulation_teleop")
    if recipe_path is None:
        raise ScenarioError(f"robot {robot!r} declares no recipes.simulation_teleop in robot.yaml")
    document = _load_recipe(recipe_path)
    base_dir = recipe_path.parent
    expected_profile = resolved.profiles["robot"]
    _check_binding_profile(document, base_dir, expected_profile)
    robot_config = document.get("robot")
    if not isinstance(robot_config, dict):
        raise ScenarioError("backend recipe has no robot object")
    for field in ROBOT_REFERENCE_FIELDS:
        value = robot_config.get(field)
        if value is None:
            continue
        if not isinstance(value, str):
            raise ScenarioError(f"robot.{field} must be a path string")
        source = (base_dir / value).resolve()
        if not source.exists():
            raise ScenarioError(f"robot.{field} is missing: {source}")
        robot_config[field] = str(source)
    run = document.get("run")
    if not isinstance(run, dict):
        run = {}
        document["run"] = run
    if seed is not None:
        run["seed"] = seed
    selection: dict[str, Any] = {
        "mode": "robot",
        "robot": robot,
        "backend": "mujoco",
        "task": None,
        "role": role,
        "stage": "teleop",
        "binding": {"path": str(resolved.path), "sha256": resolved.sha256},
        "recipe": {"path": str(recipe_path)},
    }
    return ScenarioBackend(document=document, base_dir=base_dir, selection=selection)


def resolve_scenario_viewer(
    *,
    robot: str,
    backend: str = "mujoco",
    task: str | None = None,
    shared_root: Path | None = None,
) -> ScenarioBackend:
    """Resolve the simulation recipe for the live viewer (robot-level empty table if task omitted)."""
    if task is None:
        return resolve_robot_backend(robot=robot, role="teleop", shared_root=shared_root)
    _root, resolved = _load_scenario_binding(robot, backend, task, shared_root)
    for role, (recipe_field, _) in ROLE_RECIPES.items():
        if getattr(resolved.binding.recipes, recipe_field) is not None:
            return resolve_scenario_backend(
                robot=robot, backend=backend, task=task, role=role, shared_root=shared_root
            )
    raise ScenarioError(f"scenario {robot}/{backend}/{task} declares no simulation recipe")


def resolve_scenario_backend(
    *,
    robot: str | None = None,
    backend: str | None = None,
    task: str | None = None,
    role: str = "teacher",
    shared_root: Path | None = None,
    seed: int | None = None,
    scenario: str | None = None,
    variant: str | Path | None = None,
    project_root: Path | None = None,
    default_seed: Callable[[], int] | None = None,
) -> ScenarioBackend:
    """Load a robot/backend/task recipe and return the effective backend document.

    ``scenario`` is a convenience alternative to ``robot``, ``backend`` and ``task``:
    pass ``"<robot>/<backend>/<task>"`` instead of the three separate values.
    Relative ``robot.*`` references are expanded to absolute paths so the
    document can be snapshot to the run directory and validated from there.
    """
    if scenario is not None:
        if robot is not None or backend is not None or task is not None:
            raise ScenarioError("scenario cannot be combined with robot/backend/task")
        parts = scenario.split("/")
        if len(parts) != 3 or not all(parts):
            raise ScenarioError("scenario must be '<robot>/<backend>/<task>'")
        robot, backend, task = parts
    if robot is None or backend is None or task is None:
        raise ScenarioError("robot, backend, and task are required")
    if seed is not None and (not isinstance(seed, int) or isinstance(seed, bool)):
        raise ScenarioError("seed must be an integer")
    overlay_fields: set[str] = set()
    document, base_dir, selection, resolved = _select(
        robot=robot, backend=backend, task=task, role=role, shared_root=shared_root,
        variant=variant, project_root=project_root, overlay_fields=overlay_fields,
    )
    expected_profile = resolved.references["profiles.robot"].path
    _check_binding_profile(document, base_dir, expected_profile)
    robot_config = document.get("robot")
    if not isinstance(robot_config, dict):
        raise ScenarioError("backend recipe has no robot object")
    for field in ROBOT_REFERENCE_FIELDS:
        value = robot_config.get(field)
        if value is None:
            continue
        if not isinstance(value, str):
            raise ScenarioError(f"robot.{field} must be a path string")
        source = (base_dir / value).resolve()
        if not source.exists():
            raise ScenarioError(f"robot.{field} is missing: {source}")
        robot_config[field] = str(source)
    run = document.get("run")
    if not isinstance(run, dict):
        if variant is not None:
            raise ScenarioError("variant run must be a mapping")
        run = {}
        document["run"] = run
    declared_seed = "run.seed" in overlay_fields
    if declared_seed and run.get("seed") is None:
        raise ScenarioError("variant run.seed must be an integer, not null")
    if seed is not None:
        run["seed"] = seed
    elif default_seed is not None and not declared_seed:
        run["seed"] = default_seed()
    return ScenarioBackend(document=document, base_dir=base_dir, selection=selection)


def _check_binding_profile(document: dict[str, Any], base_dir: Path, expected: Path) -> None:
    robot = document.get("robot")
    declared = None if not isinstance(robot, dict) else robot.get("profile")
    if not isinstance(declared, str):
        return
    actual = (base_dir / declared).resolve()
    if actual != expected:
        raise ScenarioError(
            f"recipe robot profile {actual} differs from binding profile {expected}"
        )
