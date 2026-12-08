"""Scenario-bound Runtime and simulation overlays without launching ROS/device work."""

from __future__ import annotations

import json
import os
import shutil
import subprocess
from pathlib import Path

import pytest
import yaml

from dual_arm_runtime import runtime_cli
from dual_arm_runtime.scenario_runtime import ScenarioRuntimeError, resolve_scenario_runtime
from robot_backend_sim.common.config.backend_config import load_backend_document
from robot_backend_sim.common.config.scenario_config import ScenarioError, resolve_scenario_backend
from robot_contracts.io import sha256_file
from scenario_fixtures import ROOT, build_scenario

TRIO = ("synthetic_sim", "mujoco", "stack")
STACK = ROOT / "shared/scenarios/marvin/mujoco/stack"


def _write(path: Path, document: dict) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(yaml.safe_dump(document, sort_keys=False), encoding="utf-8")
    return path


@pytest.fixture
def scenario(tmp_path, monkeypatch):
    root = tmp_path / "repo"
    shared = root / "shared"
    monkeypatch.setenv("PROJECT_ROOT", str(root))
    monkeypatch.setenv("SHARED_ROOT", str(shared))
    monkeypatch.setenv("DATA_ROOT", str(root / "output"))
    tree = build_scenario(shared / "scenarios/synthetic_sim/mujoco/stack")
    shutil.copytree(ROOT / "shared/common/interfaces/schemas", shared / "common/interfaces/schemas")
    binding = tree.copy()
    binding["recipes"]["runtime_policy"] = "configs/runtime/policy.yaml"
    binding["recipes"]["simulation_policy"] = "configs/simulation/backend/policy.yaml"
    tree.write(binding)
    runtime_path = tree.root / binding["recipes"]["runtime_policy"]
    runtime = yaml.safe_load((STACK / "configs/runtime/policy_rollout.yaml").read_text())
    runtime.update(
        robot_profile="../../profiles/robot.json",
        observation_schema="../../profiles/observation.json",
        action_schema="../../profiles/action.json",
        control_constraints="control.yaml", follower_config="follower.yaml",
    )
    names = [j["name"] for j in json.loads((tree.root / "profiles/robot.json").read_text())["joints"]]
    _write(runtime_path.parent / "control.yaml", {})
    _write(runtime_path.parent / "follower.yaml", {
        "joint_names": names, "target_count": 15, "max_target_deviations": [0.1] * len(names),
        "max_terminal_tail_duration_s": 1.0,
    })
    _write(runtime_path, runtime)
    backend_path = tree.root / binding["recipes"]["simulation_policy"]
    backend = yaml.safe_load((STACK / "configs/simulation/backend/backend_stack_policy.yaml").read_text())
    backend["robot"].update(
        profile="../../../profiles/robot.json", schemas=str(shared / "common/interfaces/schemas"),
        scene="scene.yaml", control="control.yaml", stream="stream.yaml",
        follower="follower.yaml", task="task.yaml",
    )
    for key in ("scene", "control", "stream", "follower", "task"):
        _write(backend_path.parent / backend["robot"][key], {})
    _write(backend_path, backend)
    return root, shared, runtime_path, backend_path


def _runtime_args(root, shared, *args):
    return [
        "--project-root", str(root), "--shared-root", str(shared),
        "--robot", TRIO[0], "--backend", TRIO[1], "--task", TRIO[2], *args,
    ]


def _backend_args(shared, *args):
    return [
        "--shared-root", str(shared), "--robot", TRIO[0], "--backend", TRIO[1],
        "--task", TRIO[2], "--role", "policy", *args,
    ]


def test_runtime_variant_has_per_layer_paths_cli_precedence_and_provenance(scenario):
    root, shared, baseline, _ = scenario
    overlay = _write(baseline.parent / "variants/faster.yaml", {
        "extends": "../policy.yaml",
        "control_constraints": "new-control.yaml",
        "policy": {"endpoint": "recipe.local:401", "jpeg_quality": 84},
        "reset": {"seed": 13},
    })
    alternate = _write(overlay.parent / "new-control.yaml", {})
    args, _ = runtime_cli._parse_arguments(_runtime_args(root, shared, "--variant", "faster"))
    config = runtime_cli._load_configuration(args)
    assert config.recipe.reset.seed == 13
    assert config.recipe.policy is not None
    assert config.recipe.policy.endpoint == "recipe.local:401"
    assert config.recipe.control_constraints == str(alternate)
    assert config.selection["recipe"]["path"] == str(baseline)
    assert config.snapshot["selection"]["recipe_variant"]["baseline"]["sha256"] == sha256_file(baseline)
    assert config.snapshot["selection"]["recipe_variant"]["variant"]["sha256"] == sha256_file(overlay)
    assert config.recipe.robot_profile.endswith("profiles/robot.json")
    args, _ = runtime_cli._parse_arguments(_runtime_args(
        root, shared, "--variant", "faster", "--seed", "37",
        "--policy-endpoint", "override.local:402", "--robot-namespace", "/override",
    ))
    overridden = runtime_cli._load_configuration(args)
    assert overridden.recipe.reset.seed == 37
    assert overridden.recipe.robot_namespace == "/override"
    assert overridden.recipe.policy.endpoint == "override.local:402"
    assert overridden.recipe.policy.jpeg_quality == 84


@pytest.mark.parametrize(
    ("key", "value"), [("robot_profile", None), ("observation_schema", "other.json"),
    ("action_schema", "elsewhere.json"), ("action_source", "teacher")],
)
def test_runtime_variant_cannot_replace_binding_or_policy_role(scenario, key, value):
    root, shared, baseline, _ = scenario
    _write(baseline.parent / "variants/bad.yaml", {"extends": "../policy.yaml", key: value})
    with pytest.raises(ScenarioRuntimeError, match=key):
        resolve_scenario_runtime(
            robot=TRIO[0], backend=TRIO[1], task=TRIO[2], role="policy",
            shared_root=shared, project_root=root, variant="bad",
        )


def test_runtime_variant_refuses_direct_or_nonpolicy_entry(scenario):
    root, shared, baseline, _ = scenario
    with pytest.raises(SystemExit):
        runtime_cli._parse_arguments(["--config", str(baseline), "--variant", "test"])
    with pytest.raises(SystemExit):
        runtime_cli._parse_arguments(_runtime_args(root, shared, "--role", "teacher", "--variant", "test"))


def test_backend_variant_resolves_debug_relative_scene_and_records_hashes(scenario, tmp_path):
    pytest.importorskip("mujoco")
    from robot_backend_sim.common.ros import backend_cli

    root, shared, _, baseline = scenario
    overlay = root / "output/synthetic_sim/mujoco/stack/debug/recipes/visual.yaml"
    variant = _write(overlay, {
        "extends": os.path.relpath(baseline, overlay.parent),
        "robot": {"scene": "visual-scene.yaml"},
        "run": {"seed": 19, "capture_hz": 15.0},
    })
    scene = _write(variant.parent / "visual-scene.yaml", {})
    args = backend_cli._parse_arguments(_backend_args(
        shared, "--variant", str(overlay.relative_to(root)), "--namespace", "/test",
        "--output-dir", str(tmp_path / "backend-run"), "--run-id", "variant-smoke",
    ))
    config, _, run_dir, logger = backend_cli._prepare_run(args)
    try:
        assert config.seed == 19
        assert config.capture_hz == 15.0
        assert config.scene_path == scene
        assert config.control_path == baseline.parent / "control.yaml"
        assert config.namespace == "/test"
        effective = yaml.safe_load((run_dir / "backend.yaml").read_text())
        assert "extends" not in effective
        assert effective["robot"]["scene"] == str(scene)
        selection = json.loads((run_dir / "selection.json").read_text())
        assert selection["scenario_id"] == "synthetic_sim/mujoco/stack"
        assert selection["recipe_variant"]["variant"]["sha256"] == sha256_file(variant)
        assert selection["recipe_variant"]["baseline"]["sha256"] == sha256_file(baseline)
    finally:
        logger.close()


def test_backend_short_variant_and_bound_fields(scenario):
    root, shared, _, base = scenario
    kwargs = dict(robot=TRIO[0], backend=TRIO[1], task=TRIO[2], role="policy",
                  shared_root=shared, project_root=root)
    _write(base.parent / "variants/ok.yaml", {"extends": "../policy.yaml", "run": {"seed": 91}})
    resolved = resolve_scenario_backend(**kwargs, variant="ok", seed=7)
    assert load_backend_document(resolved.document, resolved.source).seed == 7
    table = {"profile": str(base), "schemas": str(base.parent), "task_type": "other",
             "task_mode": "teacher"}
    for field, value in table.items():
        _write(base.parent / f"variants/{field}.yaml", {"extends": "../policy.yaml", "robot": {field: value}})
        with pytest.raises(ScenarioError, match=field):
            resolve_scenario_backend(**kwargs, variant=field)


def test_backend_variant_refuses_direct_and_robot_level_before_start(scenario):
    pytest.importorskip("mujoco")
    from robot_backend_sim.common.ros import backend_cli

    _, _, _, baseline = scenario
    for args in (["--config", str(baseline)], ["--robot", "synthetic_sim"]):
        parsed = backend_cli._parse_arguments(args + ["--variant", "bounded"])
        with pytest.raises(SystemExit, match="--variant"):
            backend_cli._validate_selection_arguments(parsed, backend_cli._target(parsed))
        result = subprocess.run(
            ["bash", str(ROOT / "simulation/mujoco/scripts/backend.sh"), *args, "--variant", "bounded"],
            capture_output=True, text=True, check=False, timeout=5,
            env={**os.environ, "PROJECT_CONTAINER": "1",
                 "PROJECT_SETUP": str(ROOT / "shared/common/tools/docker/setup.sh")},
        )
        assert result.returncode == 2
        assert "--variant requires" in result.stderr


def test_explicit_variant_can_use_binding_owned_external_source_root(scenario):
    root, shared, runtime_path, _ = scenario
    binding_path = runtime_path.parents[2] / "binding.yaml"
    binding = yaml.safe_load(binding_path.read_text())
    extension_root = shared / "owned-recipes"
    overlay = extension_root / "fast.yaml"
    _write(overlay, {
        "extends": os.path.relpath(runtime_path, overlay.parent),
        "policy": {"jpeg_quality": 84},
    })
    binding["source_roots"].append(os.path.relpath(extension_root, binding_path.parent))
    _write(binding_path, binding)
    args, _ = runtime_cli._parse_arguments(_runtime_args(
        root, shared, "--variant", str(overlay.relative_to(root)),
    ))
    config = runtime_cli._load_configuration(args)
    assert config.recipe.policy.jpeg_quality == 84
    assert config.selection["recipe_variant"]["variant"]["path"] == str(overlay)
    with pytest.raises(ScenarioRuntimeError):
        resolve_scenario_runtime(
            robot=TRIO[0], backend=TRIO[1], task=TRIO[2], role="policy",
            shared_root=shared, project_root=root, variant="fast",
        )


@pytest.mark.parametrize("seed_decl", [{}, {"seed": 0}, {"seed": None}])
@pytest.mark.parametrize("override", [None, 73])
def test_runtime_random_seed_only_for_omitted_overlay_field(scenario, monkeypatch, seed_decl, override):
    root, shared, baseline, _ = scenario
    calls = []
    monkeypatch.setattr(runtime_cli, "_random_seed", lambda: calls.append("random") or 111)
    _write(baseline.parent / "variants/norm_seed.yaml", {
        "extends": "../policy.yaml", "reset": seed_decl,
    })
    cli = ("--seed", str(override)) if override is not None else ()
    args, _ = runtime_cli._parse_arguments(_runtime_args(root, shared, "--variant", "norm_seed", *cli))
    if seed_decl and seed_decl["seed"] is None:
        with pytest.raises(SystemExit) as error:
            runtime_cli._load_configuration(args)
        assert "variant reset.seed must be an integer, not null" in str(error.value.__cause__)
        assert not calls
        return
    config = runtime_cli._load_configuration(args)
    expected = override if override is not None else seed_decl.get("seed", 111)
    assert config.recipe.reset.seed == expected
    assert calls == (["random"] if override is None and not seed_decl else [])


@pytest.mark.parametrize("seed_decl", [{"capture_hz": 15}, {"seed": 0}, {"seed": None}])
@pytest.mark.parametrize("override", [None, 73])
def test_backend_random_seed_only_for_omitted_overlay_field(scenario, tmp_path, monkeypatch, seed_decl, override):
    pytest.importorskip("mujoco")
    from robot_backend_sim.common.ros import backend_cli

    _, shared, _, baseline = scenario
    calls = []
    monkeypatch.setattr(backend_cli, "_random_seed", lambda: calls.append("random") or 111)
    _write(baseline.parent / "variants/norm_seed.yaml", {
        "extends": "../policy.yaml", "run": seed_decl,
    })
    cli = ("--seed", str(override)) if override is not None else ()
    args = backend_cli._parse_arguments(_backend_args(
        shared, "--variant", "norm_seed", "--output-dir", str(tmp_path / "backend-run"),
        "--run-id", "norm-seed", *cli,
    ))
    if "seed" in seed_decl and seed_decl["seed"] is None:
        with pytest.raises(SystemExit, match="variant run.seed must be an integer, not null"):
            backend_cli._prepare_run(args)
        assert not calls
        return
    config, _, _, logger = backend_cli._prepare_run(args)
    try:
        expected = override if override is not None else seed_decl.get("seed", 111)
        assert config.seed == expected
        assert calls == (["random"] if override is None and "seed" not in seed_decl else [])
    finally:
        logger.close()
