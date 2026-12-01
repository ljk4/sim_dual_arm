"""Unit tests for robot-level teleop resolution and Real2Sim Compare HUD math/composition."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest
from robot_contracts.profiles import load_profile
from robot_contracts.project_paths import resolve_shared_root
from robot_contracts.robot_manifest import load_robot_manifest
from robot_teleop.config import load_teleop_settings
from robot_teleop.kinematics import UrdfChain

from dual_arm_runtime.runtime_config import load_runtime_configuration_document
from dual_arm_runtime.scenario_runtime import resolve_robot_teleop
from dual_arm_runtime.teleop.compare_hud import (
    _resolve_assets,
    compose_comparison_image,
    compute_state_metrics,
)


def test_resolve_robot_teleop_is_backend_agnostic() -> None:
    project_root = Path(__file__).resolve().parents[3]
    for backend in ("", "mujoco", "tianji"):
        resolved = resolve_robot_teleop(
            robot="marvin", backend=backend, project_root=project_root
        )
        cfg = load_runtime_configuration_document(
            resolved.document,
            source=resolved.source,
            base_dir=resolved.base_dir,
            project_root=project_root,
            selection=resolved.selection,
        )
        assert cfg.recipe.action_source == "teleop_gamepad"
        assert cfg.profile.robot_id == "marvin"
        assert cfg.recipe.reset.enabled is False


def test_compare_hud_resolve_assets_requires_backend_with_task() -> None:
    shared = resolve_shared_root()
    profile, settings, snap_dir, manifest_path, _ = _resolve_assets("marvin", None, None, shared)
    assert profile.robot_id == "marvin"
    assert settings.root_link
    assert snap_dir.name == "real2sim_compare"
    assert manifest_path.name == "robot.yaml"

    with pytest.raises(ValueError, match="--task requires --backend"):
        _resolve_assets("marvin", None, "stack", shared)

    profile_t, _, snap_t, binding_path, _ = _resolve_assets("marvin", "tianji", "stack", shared)
    assert profile_t.robot_id == "marvin"
    assert binding_path.name == "binding.yaml"
    assert "tianji/stack/debug/real2sim_compare" in str(snap_t)


def test_compose_comparison_image_all_modes() -> None:
    real = np.full((240, 320, 3), (200, 50, 50), dtype=np.uint8)
    sim = np.zeros((240, 320, 3), dtype=np.uint8)
    sim[60:180, 100:220] = (255, 255, 255)

    sbs = compose_comparison_image(real, sim, mode="side_by_side")
    assert sbs is not None and sbs.shape == (240, 642, 3)

    blend = compose_comparison_image(real, sim, mode="blend", alpha=0.5)
    assert blend is not None and blend.shape == (240, 320, 3)

    edge = compose_comparison_image(real, sim, mode="edge")
    assert edge is not None and edge.shape == (240, 320, 3)
    # Bright green sim edges must be drawn onto the real frame.
    assert np.any((edge[:, :, 1] == 255) & (edge[:, :, 0] == 40) & (edge[:, :, 2] == 80))

    real_only = compose_comparison_image(real, None, mode="blend")
    assert real_only is not None and real_only.shape == (240, 320, 3)


def test_compute_state_metrics_zero_and_offset() -> None:
    shared = resolve_shared_root()
    manifest = load_robot_manifest("marvin", shared)
    profile = load_profile(manifest.profiles["robot"], shared / "common/interfaces/schemas")
    settings = load_teleop_settings(manifest.teleop_config)
    chains = {
        name: UrdfChain(
            Path(settings.urdf), settings.root_link, arm.tip_link, arm.urdf_joints, arm.tcp_xyz
        )
        for name, arm in settings.arms.items()
    }
    q0 = profile.initial_positions
    zero = compute_state_metrics(q0, q0, profile.joint_names, settings, chains)
    assert zero["ready"] is True
    assert zero["overall"]["max_joint_err_deg"] == 0.0
    assert zero["overall"]["max_gripper_err_mm"] == 0.0
    assert zero["overall"]["max_tcp_pos_err_mm"] == 0.0
    assert zero["overall"]["max_tcp_rot_err_deg"] == 0.0

    q_sim = list(q0)
    q_sim[0] -= np.radians(2.0)  # left_joint1 off by +2 deg
    q_sim[7] -= 0.005  # left_gripper off by +5 mm
    diff = compute_state_metrics(q0, tuple(q_sim), profile.joint_names, settings, chains)
    assert abs(diff["arms"]["left"]["max_joint_err_deg"] - 2.0) < 0.01
    assert abs(diff["grippers"]["left"]["delta_mm"] - 5.0) < 0.05
    assert diff["arms"]["left"]["tcp_pos_err_mm"] > 1.0
    assert diff["arms"]["right"]["max_joint_err_deg"] == 0.0
