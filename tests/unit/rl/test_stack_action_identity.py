"""Check previous-command identity without fitting any policy."""

from pathlib import Path

import numpy as np
import pytest

from dual_arm_rl.bc_ppo import BCPPOPolicy
from dual_arm_rl.teacher import TeacherDeployment, checkpoint_metadata
from robot_backend_sim.common.rl_env.action_reference import (
    PREVIOUS_COMMAND,
    make_cartesian_ik,
    privileged_input,
    reset_cartesian_ik,
)
from robot_backend_sim.common.rl_env.ik import CartesianBounds
from robot_backend_sim.marvin.stack.rl_environment import (
    STACK_ACTIVE_SIDES,
    STACK_ANTI_WINDUP,
    StackEnvironmentFactory,
)


BACKEND = (
    Path(__file__).resolve().parents[3]
    / "shared/scenarios/marvin/mujoco/stack/configs/simulation/backend/backend_stack_policy.yaml"
)


def test_training_wrapper_and_deployment_share_previous_reference(tmp_path):
    bounds = CartesianBounds(0.012, 0.015, 0.004)
    factory = StackEnvironmentFactory(BACKEND, 3, bounds, action_reference=PREVIOUS_COMMAND)
    with factory() as training, factory.raw() as physical:
        obs, _ = training.reset(seed=1000)
        physical.reset(seed=1000)
        base = checkpoint_metadata(
            physical, bounds, source="untrained_identity_fixture", seed=1000,
            action_reference=PREVIOUS_COMMAND,
            active_sides=STACK_ACTIVE_SIDES,
            anti_windup=STACK_ANTI_WINDUP,
        )
        assert base["action_reference"] == PREVIOUS_COMMAND
        assert base["environment"]["observation_layout"].endswith("_previous_command_si_virtual_tcp_residual_si")
        policy = BCPPOPolicy(obs["privileged"].size, 7)
        checkpoint = tmp_path / "untrained.pt"
        policy.save(checkpoint, metadata=base)
        deployment = TeacherDeployment(checkpoint, physical)
        measured = np.array(physical.task_observation.measurement.positions)
        np.testing.assert_array_equal(training.ik.last_commanded, measured)
        np.testing.assert_array_equal(deployment.ik.last_commanded, measured)
        np.testing.assert_array_equal(obs["privileged"][-22:-6], measured)
        np.testing.assert_allclose(obs["privileged"][-6:], 0, atol=1e-12)

        latent = np.array([0, 0, 0, 0, 0, 0, -0.5], dtype=np.float64)
        prior = training.ik.last_commanded.copy()
        assert not np.array_equal(prior, training.action(latent))
        # The deployment and training adapter apply the identical codec for any fixed latent.
        np.testing.assert_array_equal(training.ik.last_commanded, deployment.ik.absolute_action(latent))
        training.reset(seed=1001)
        physical.reset(seed=1001)
        deployment.reset()
        initial = np.array(physical.task_observation.measurement.positions)
        np.testing.assert_array_equal(training.ik.last_commanded, initial)
        np.testing.assert_array_equal(deployment.ik.last_commanded, initial)

        wrong = tmp_path / "mixed.pt"
        policy.save(wrong, metadata={**base, "action_reference": "measured_position"})
        with pytest.raises(ValueError, match="environment identity"):
            TeacherDeployment(wrong, physical)

        policy.save(wrong, metadata={**base, "active_sides": "right"})
        with pytest.raises(ValueError, match="ordered string list"):
            TeacherDeployment(wrong, physical)
        policy.save(wrong, metadata={key: value for key, value in base.items() if key != "anti_windup"})
        with pytest.raises(ValueError, match="missing deployment metadata"):
            TeacherDeployment(wrong, physical)


def test_previous_command_codec_uses_explicit_arm_order_and_defaults_to_all():
    bounds = CartesianBounds(0.012, 0.015, 0.004)
    with StackEnvironmentFactory(BACKEND, 2, bounds).raw() as env:
        env.reset(seed=1000)
        default_ik = make_cartesian_ik(env, bounds, PREVIOUS_COMMAND)
        assert [chain.side for chain in default_ik.chains] == [
            chain.side for chain in env.scene.robot_geometry.chains
        ]
        ik = make_cartesian_ik(env, bounds, PREVIOUS_COMMAND, active_sides=("right", "left"))
        reset_cartesian_ik(ik)
        latent = np.zeros(ik.action_dim)
        latent[0] = 0.3
        latent[7] = -0.1
        ik.absolute_action(latent)
        residual = ik.residual
        expected = np.concatenate([
            residual[side][axis]
            for side in ("right", "left")
            for axis in ("translation_m", "rotation_rad")
        ])
        assert np.count_nonzero(expected)
        np.testing.assert_array_equal(privileged_input(ik)[-12:], expected)
