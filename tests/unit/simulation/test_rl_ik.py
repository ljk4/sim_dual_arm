"""Check semantic IK output and isolation from live physical state."""

import sys
from pathlib import Path

import numpy as np
import pytest
import mujoco

pytest.importorskip("gymnasium")
pytest.importorskip("torch")

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "simulation/mujoco/src"))
sys.path.insert(0, str(ROOT / "learning/rl/src"))

from robot_backend_sim.common.rl_env.ik import (
    CartesianAntiWindup,
    CartesianBounds,
    CartesianDeltaIK,
    PreviousCommandCartesianIK,
)
from dual_arm_rl.env_factory import EnvironmentFactory


def test_ik_preserves_live_scene_and_freezes_object_dofs():
    recipe = ROOT / "shared/scenarios/marvin/mujoco/stack/configs/simulation/backend/backend_stack_policy.yaml"
    bounds = CartesianBounds(0.0002, 0.001, 0.0001)
    with EnvironmentFactory(recipe, 8, bounds).physical() as env:
        env.reset(seed=91)
        ik = CartesianDeltaIK(env, bounds)
        live_qpos = env.scene.data.qpos.copy()
        ctrl = env.scene.data.ctrl.copy()
        action = ik.absolute_action(np.full(14, 0.5))
        np.testing.assert_array_equal(env.scene.data.qpos, live_qpos)
        np.testing.assert_array_equal(env.scene.data.ctrl, ctrl)
        assert env.scene.data.time == 0.0
        assert action.shape == (16,) and env.action_space.contains(action)
        current = np.asarray(env.task_observation.measurement.positions)
        assert np.any(np.abs(action - current) > 1e-8)
        for obj_address in env.scene.object_free_joint_qpos.values():
            np.testing.assert_allclose(ik._configuration.q[obj_address:obj_address+7],
                                       live_qpos[obj_address:obj_address+7], atol=1e-14)
        for index, joint in enumerate(env.profile.joints):
            assert abs(action[index] - current[index]) <= joint.max_velocity / env.control_hz + 1e-10
        with pytest.raises(ValueError, match="increments"):
            ik.absolute_action(np.full(14, np.nan))


def test_private_ik_handles_passive_soft_stop_without_changing_physics():
    recipe = ROOT / "shared/scenarios/marvin/mujoco/stack/configs/simulation/backend/backend_stack_policy.yaml"
    bounds = CartesianBounds(0.0002, 0.001, 0.0001)
    with EnvironmentFactory(recipe, 8, bounds).physical() as env:
        env.reset(seed=7000)
        ik = CartesianDeltaIK(env, bounds)
        random = np.random.default_rng(7000)
        for _ in range(2):
            env.step(ik.absolute_action(random.uniform(-1, 1, 14)))
        model, data = env.scene.model, env.scene.data
        assert any(model.jnt_limited[j] and data.qpos[model.jnt_qposadr[j]] < model.jnt_range[j, 0]
                   for j in range(model.njnt))
        before = [data.qpos.copy(), data.qvel.copy(), data.ctrl.copy(), model.jnt_limited.copy(), data.time]
        ik.absolute_action(random.uniform(-1, 1, 14))
        after = [data.qpos, data.qvel, data.ctrl, model.jnt_limited, data.time]
        for actual, expected in zip(after, before, strict=True):
            np.testing.assert_array_equal(actual, expected)
        active = {int(model.joint(name).dofadr[0])
                  for chain in env.scene.robot_geometry.chains for name in chain.joint_names}
        difference = np.zeros(model.nv)
        mujoco.mj_differentiatePos(model, difference, 1.0, data.qpos, ik._configuration.q)
        np.testing.assert_allclose(difference[list(set(range(model.nv)) - active)], 0, atol=1e-14)
        for chain in env.scene.robot_geometry.chains:
            for name in chain.joint_names:
                assert ik._configuration.model.joint(name).limited


def test_previous_command_encoder_uses_target_history_not_measured_width():
    recipe = ROOT / "shared/scenarios/marvin/mujoco/stack/configs/simulation/backend/backend_stack_policy.yaml"
    bounds = CartesianBounds(0.012, 0.015, 0.004)
    with EnvironmentFactory(recipe, 8, bounds).physical() as env:
        env.reset(seed=1000)
        codec = PreviousCommandCartesianIK(env, bounds, active_sides=("right",))
        codec.reset()
        initial = codec.last_commanded
        axis = env.io.joint_names.index("right_gripper_width")
        command = initial.copy()
        command[axis] -= 0.001
        np.testing.assert_allclose(codec.encode_target(command), [0, 0, 0, 0, 0, 0, -.25])
        # The physical gripper has not moved at all, but our target history has.
        repeated = codec.encode_target(command)
        np.testing.assert_array_equal(repeated, np.zeros(7))
        np.testing.assert_array_equal(env.task_observation.measurement.positions, initial)
        with pytest.raises(RuntimeError, match="independent"):
            codec.absolute_action(repeated)
        moved_left = command.copy()
        moved_left[0] += 0.01
        with pytest.raises(ValueError, match="inactive"):
            codec.encode_target(moved_left)


def test_previous_command_decoder_resets_and_accumulates_private_ik_target():
    recipe = ROOT / "shared/scenarios/marvin/mujoco/stack/configs/simulation/backend/backend_stack_policy.yaml"
    bounds = CartesianBounds(0.012, 0.015, 0.004)
    with EnvironmentFactory(recipe, 8, bounds).physical() as env:
        env.reset(seed=1000)
        codec = PreviousCommandCartesianIK(env, bounds, active_sides=("right",), substeps=4)
        codec.reset()
        initial = codec.last_commanded
        real_qpos = env.scene.data.qpos.copy()
        real_ctrl = env.scene.data.ctrl.copy()
        left = [i for i, name in enumerate(env.io.joint_names) if name.startswith("left_")]
        axis = env.io.joint_names.index("right_gripper_width")
        dt = 1.0 / env.control_hz

        previous = initial
        for _ in range(3):
            obtained = codec.absolute_action(np.array([.25, .10, -.05, 0, .10, 0, -.25]))
            for idx, spec in enumerate(env.profile.joints):
                assert abs(obtained[idx] - previous[idx]) <= spec.max_velocity * dt + 1e-8
            np.testing.assert_array_equal(obtained[left], initial[left])
            assert obtained[axis] == pytest.approx(previous[axis] - 0.001)
            previous = obtained

        gap = codec.tracking_gap["right"]
        assert gap["command_measured_translation_m"] > .005
        assert gap["command_measured_opening_m"] == pytest.approx(.003)
        assert gap["translation_m"] < .001
        assert gap["rotation_rad"] < .002
        np.testing.assert_array_equal(env.scene.data.qpos, real_qpos)
        np.testing.assert_array_equal(env.scene.data.ctrl, real_ctrl)

        with pytest.raises(ValueError, match="increments"):
            codec.absolute_action(np.full(7, np.nan))
        np.testing.assert_array_equal(codec.last_commanded, previous)
        codec.reset()
        np.testing.assert_array_equal(codec.last_commanded, initial)
        assert not codec.tracking_gap
        zero = codec.absolute_action(np.zeros(7))
        np.testing.assert_allclose(zero, initial, atol=1e-8)


def test_arm_anti_windup_projects_outward_and_preserves_inward_action(monkeypatch):
    recipe = ROOT / "shared/scenarios/marvin/mujoco/stack/configs/simulation/backend/backend_stack_policy.yaml"
    bounds = CartesianBounds(0.012, 0.015, 0.004)
    anti_windup = CartesianAntiWindup()
    with EnvironmentFactory(recipe, 8, bounds).physical() as env:
        env.reset(seed=1000)
        import mink

        # A saturated fixture: arm commands cannot move, so all residual
        # changes must come from the virtual target integrator itself.
        monkeypatch.setattr(mink, "solve_ik", lambda config, *a, **kw: np.zeros(config.model.nv))
        codec = PreviousCommandCartesianIK(env, bounds, active_sides=("right",), anti_windup=anti_windup)
        legacy = PreviousCommandCartesianIK(env, bounds, active_sides=("right",))
        codec.reset()
        legacy.reset()
        initial = codec.last_commanded
        axis = env.io.joint_names.index("right_gripper_width")
        outward = np.array([1, 0, 0, 0, 1, 0, -.25])
        for _ in range(11):
            codec.absolute_action(outward)
            legacy.absolute_action(outward)

        residual = codec.residual["right"]
        np.testing.assert_allclose(residual["translation_m"], [0.050, 0, 0], atol=1e-12)
        np.testing.assert_allclose(residual["rotation_rad"], [0, 0.15, 0], atol=1e-12)
        assert codec.anti_windup_activations == 7
        assert codec.anti_windup_counts["right"] == {"translation": 7, "rotation": 1}
        unbounded = legacy.residual["right"]
        np.testing.assert_allclose(unbounded["translation_m"], [.132, 0, 0], atol=1e-12)
        np.testing.assert_allclose(unbounded["rotation_rad"], [0, .165, 0], atol=1e-12)
        assert legacy.anti_windup_activations == 0
        assert codec.last_commanded[axis] == pytest.approx(initial[axis] - .011)
        assert codec.last_commanded[axis] == legacy.last_commanded[axis]
        assert env.task_observation.measurement.positions[axis] == initial[axis]

        codec.absolute_action(np.array([-.5, 0, 0, 0, -.5, 0, 0]))
        unwound = codec.residual["right"]
        np.testing.assert_allclose(unwound["translation_m"], [.044, 0, 0], atol=1e-12)
        np.testing.assert_allclose(unwound["rotation_rad"], [0, .1425, 0], atol=1e-12)
        assert codec.anti_windup_activations == 7
        assert codec.last_commanded[axis] == pytest.approx(initial[axis] - .011)
        codec.reset()
        reset = codec.residual["right"]
        np.testing.assert_array_equal(reset["translation_m"], np.zeros(3))
        np.testing.assert_array_equal(reset["rotation_rad"], np.zeros(3))
        assert codec.anti_windup_activations == 0
        assert codec.anti_windup_counts["right"] == {"translation": 0, "rotation": 0}
