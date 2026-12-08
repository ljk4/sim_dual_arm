"""Validate Stage 4 TianJi pairing and timing without loading ROS or devices."""

from __future__ import annotations

import ast
from pathlib import Path

import pytest
import yaml
from robot_contracts.binding import BindingError, BindingStage, load_binding
from robot_contracts.capture_clock import sample_duration_ns
from robot_contracts.profiles import load_document, load_profile, validate_bindings
from scenario_fixtures import ROOT, SHARED

SCHEMAS = SHARED / "common/interfaces/schemas"
TIANJI = ROOT / "hardware/tianji"


def _yaml(path: Path) -> dict:
    return yaml.safe_load(path.read_text())


def _hardware_grid_ns() -> int:
    # Read the installed backend's source constant without importing rclpy.
    path = TIANJI / "src/robot_backend_hardware/common/ros_backend.py"
    tree = ast.parse(path.read_text())
    return next(
        ast.literal_eval(statement.value)
        for statement in tree.body
        if isinstance(statement, ast.Assign)
        and any(
            isinstance(target, ast.Name) and target.id == "CONTROL_GRID_NS"
            for target in statement.targets
        )
    )


@pytest.mark.parametrize("task", ["stack", "handover"])
def test_tianji_offline_policy_draft(task, tmp_path, monkeypatch):
    monkeypatch.setenv("DATA_ROOT", str(tmp_path))
    folder = SHARED / "scenarios/marvin/tianji" / task
    draft_path = folder / "configs/policy_inference_draft.yaml"
    assert not (folder / draft_path.name).exists()
    draft = _yaml(draft_path)
    draft_dir = draft_path.parent
    binding = load_binding(draft_dir / draft["binding"], shared_root=SHARED)
    peers = load_binding(
        SHARED / "scenarios/marvin/mujoco" / task / "binding.yaml", shared_root=SHARED
    )

    binding.validate_stage(BindingStage.teleop)
    # There is no inference dispatch through the binding; the artifact itself
    # is also not shaped as a Runtime or hardware backend recipe.
    assert "recipes.runtime_policy" not in binding.references
    with pytest.raises(BindingError, match="recipes.runtime_policy"):
        binding.validate_stage(BindingStage.inference)
    assert draft["status"] == "offline_draft"
    assert {"action_source", "devices", "robot_profile", "policy"}.isdisjoint(draft)
    safety = draft["safety"]
    assert safety["hardware_dispatch"] is False
    assert safety["reset_enabled"] is False
    assert safety["termination_mode"] == "finite_chunks"
    assert safety["approved_arm_velocity_rad_s"] is None
    assert safety["approved_gripper_velocity_m_s"] is None

    for name in ("profiles.robot", "profiles.observation", "profiles.action"):
        assert binding.references[name].path == peers.references[name].path
    robot_path = binding.references["profiles.robot"].path
    profile = load_profile(robot_path, SCHEMAS)
    assert profile.digest == binding.references["profiles.robot"].semantic_sha256
    assert len(profile.joint_names) == 16

    observation_path = binding.references["profiles.observation"].path
    action_path = binding.references["profiles.action"].path
    validate_bindings(profile, load_document(observation_path), load_document(action_path), SCHEMAS)
    pairing = draft["policy_pairing"]
    assert pairing["family"] == "pi05"
    service_path = (draft_dir / pairing["service_recipe"]).resolve()
    service = _yaml(service_path)
    assert service["service"]["task_id"] == pairing["task_id"] == f"marvin-{task}"
    for key, expected in (
        ("robot_profile_path", robot_path),
        ("observation_schema_path", observation_path),
        ("action_schema_path", action_path),
    ):
        assert (service_path.parent / service["model"][key]).resolve() == expected

    window = draft["inference_window"]
    assert pairing["action_period_ns"] == 33_333_333
    assert window["target_count"] == 15 <= pairing["model_chunk_size"] == 50
    duration_ns = sample_duration_ns(pairing["action_period_ns"], window["target_count"])
    assert duration_ns == window["duration_ns"] == 500_000_000
    assert window["control_grid_ns"] == _hardware_grid_ns() == 10_000_000
    assert duration_ns % window["control_grid_ns"] == 0
    assert pairing["action_period_ns"] * window["target_count"] % window["control_grid_ns"] != 0

    backend_path = binding.references["recipes.hardware_backend"].path
    backend = _yaml(backend_path)
    follower_path = (backend_path.parent / backend["follower_config"]).resolve()
    control_path = (backend_path.parent / backend["control_constraints"]).resolve()
    assert (draft_dir / window["follower_budget_source"]).resolve() == follower_path
    assert (draft_dir / safety["control_constraints"]).resolve() == control_path
    assert _yaml(follower_path)["target_count"] == 2
    for path in follower_path, control_path:
        assert tuple(_yaml(path)["joint_names"]) == profile.joint_names
    devices_path = (draft_dir / safety["backend_joint_step_guard_source"]).resolve()
    assert devices_path == TIANJI / "configs/devices.yaml"
    assert Path(backend["devices"]).name == devices_path.name
    assert _yaml(devices_path)["arms"]["max_joint_step_deg"] == 1.0
