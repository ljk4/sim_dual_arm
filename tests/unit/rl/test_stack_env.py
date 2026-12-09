"""The approved bounded Stack plan, without running a training optimizer."""

from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("gymnasium")
pytest.importorskip("mujoco")
pytest.importorskip("mink")

from robot_backend_sim.common.rl_env.ik import CartesianBounds
from robot_backend_sim.marvin.stack.rl_environment import StackEnvironmentFactory, StackReward

ROOT = Path(__file__).resolve().parents[3]
BACKEND = ROOT / (
    "shared/scenarios/marvin/mujoco/stack/configs/simulation/backend/backend_stack_policy.yaml"
)
DR = ROOT / "shared/robots/marvin/visual/dr_training.yaml"


def test_shaping_uses_signed_progress_and_real_terminal_without_reanchoring():
    factory = StackEnvironmentFactory(BACKEND, 8, CartesianBounds(0.012, 0.015, 0.004))
    with factory.raw() as env:
        env.reset(seed=1000)
        scorer = StackReward(env.evaluator.plugin.config, env.evaluator.plugin.capture_observation(env.scene))
        start = env.evaluator.plugin.capture_observation(env.scene)
        state = env.evaluator.state

        still, milestones = scorer.step(start, state, "pregrasp")
        assert still["task"] == still["potential"] == still["milestone"] == 0
        assert milestones == []

        half = replace(start, right_tcp_to_source_m=start.right_tcp_to_source_m / 2)
        advancing, _ = scorer.step(half, state, "pregrasp")
        assert 0 < advancing["potential"] < 0.5
        unchanged, _ = scorer.step(half, state, "pregrasp")
        assert unchanged["potential"] == 0
        retreating, _ = scorer.step(start, state, "pregrasp")
        assert retreating["potential"] == pytest.approx(-advancing["potential"])

        holding = replace(
            half, right_tcp_to_source_m=0.01, right_finger_source_contacts=2,
            right_finger_source_min_force_n=env.evaluator.plugin.config.gates.hold_min_force_n,
        )
        grasp, first = scorer.step(holding, state, "close")
        assert first == ["grip"] and grasp["milestone"] == pytest.approx(0.15)
        assert grasp["phi"] == pytest.approx(0.25)
        next_step, second = scorer.step(holding, state, "close")
        assert second == []
        assert next_step["potential"] == next_step["milestone"] == 0
        assert next_step["phi"] == grasp["phi"]

        failure = state.model_copy(update={"terminal": True, "succeeded": False})
        terminal, _ = scorer.step(holding, failure, "close")
        assert terminal["task"] == -1
        assert terminal["potential"] == 0  # Do not replace terminal truth with artificial zeros.
        assert terminal["phi"] == grasp["phi"]


def test_reset_fixed_left_then_only_right_action_and_truncation():
    factory = StackEnvironmentFactory(BACKEND, 1, CartesianBounds(0.012, 0.015, 0.004), DR)
    with factory() as env:
        initial, info = env.reset(seed=72000)
        env_raw = env.env
        left = [i for i, name in enumerate(env_raw.io.joint_names) if name.startswith("left_")]
        right_gripper = env_raw.io.joint_names.index("right_gripper_width")
        measured = np.asarray(env_raw.task_observation.measurement.positions)
        before = env_raw.scene.data.qpos.copy()
        np.testing.assert_allclose(env.ik.inverse_increment(measured), 0, atol=1e-10)
        np.testing.assert_array_equal(env_raw.scene.data.qpos, before)
        assert env.action_space.shape == (7,)
        assert env_raw.scene.config.domain_randomization.enabled
        assert info["collection_phase"] == "pregrasp"

        action = np.zeros(7)
        action[-1] = -0.5
        _, reward, terminated, truncated, step = env.step(action)
        np.testing.assert_array_equal(step["absolute_action"][left], measured[left])
        assert step["absolute_action"][right_gripper] == pytest.approx(measured[right_gripper] - .002)
        assert not terminated and truncated
        assert step["reward_breakdown"]["task"] == 0
        assert step["reward_breakdown"]["action_penalty"] == pytest.approx(-1e-4 * (0.25 / 7))
        assert reward == pytest.approx(sum(
            step["reward_breakdown"][key] for key in ("task", "potential", "milestone", "action_penalty")
        ))
        assert initial["privileged"].shape == (61,)
        assert env.observation_space["privileged"].shape == (61,)
        assert all("left" not in spec.name for spec in env.feature_specs)

    full_factory = StackEnvironmentFactory(
        BACKEND, 1, CartesianBounds(0.012, 0.015, 0.004), DR, observe_active_sides_only=False
    )
    with full_factory() as full_env:
        full_obs, _ = full_env.reset(seed=72000)
        assert full_obs["privileged"].shape == (96,)
