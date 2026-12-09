"""Check previous-command identity without fitting any policy."""

from pathlib import Path

import numpy as np
import pytest

from dual_arm_rl.bc_ppo import BCPPOPolicy, calibrate_initial_observations
from dual_arm_rl.teacher import TeacherDeployment, checkpoint_metadata
from robot_backend_sim.common.rl_env.action_reference import (
    PREVIOUS_COMMAND,
    make_cartesian_ik,
    privileged_feature_specs,
    privileged_input,
    reset_cartesian_ik,
    side_joint_indices,
)
from robot_backend_sim.common.rl_env.ik import CartesianBounds
from robot_backend_sim.common.rl_env.observation import PrivilegedFeatureSpec, feature_std_floors
from robot_backend_sim.marvin.stack.rl_environment import (
    STACK_ACTIVE_SIDES,
    STACK_ANTI_WINDUP,
    StackEnvironmentFactory,
)


BACKEND = (
    Path(__file__).resolve().parents[3]
    / "shared/scenarios/marvin/mujoco/stack/configs/simulation/backend/backend_stack_policy.yaml"
)
DR = Path(__file__).resolve().parents[3] / "shared/robots/marvin/visual/dr_training.yaml"


def test_training_wrapper_and_deployment_share_previous_reference(tmp_path):
    bounds = CartesianBounds(0.012, 0.015, 0.004)
    factory = StackEnvironmentFactory(BACKEND, 3, bounds, action_reference=PREVIOUS_COMMAND)
    assert factory.observe_active_sides_only is True
    with factory() as training, factory.raw() as physical:
        obs, _ = training.reset(seed=1000)
        physical.reset(seed=1000)
        specs = privileged_feature_specs(
            physical,
            PREVIOUS_COMMAND,
            active_sides=STACK_ACTIVE_SIDES,
            active_sides_only=True,
        )
        assert obs["privileged"].shape == (75,)
        assert len(specs) == 75
        assert all("left" not in spec.name for spec in specs)
        base = checkpoint_metadata(
            physical, bounds, source="untrained_identity_fixture", seed=1000,
            action_reference=PREVIOUS_COMMAND,
            active_sides=STACK_ACTIVE_SIDES,
            anti_windup=STACK_ANTI_WINDUP,
            observe_active_sides_only=True,
        )
        assert base["action_reference"] == PREVIOUS_COMMAND
        assert base["observe_active_sides_only"] is True
        assert base["environment"]["observation_layout"].endswith(
            "_previous_command_si_virtual_tcp_residual_si_active_sides_only"
        )
        assert base["environment"]["observed_sides"] == ["right"]
        assert base["environment"]["feature_names"] == [spec.name for spec in specs]
        assert base["environment"]["feature_units"] == [spec.unit for spec in specs]
        policy = BCPPOPolicy(obs["privileged"].size, 7, std_floor=feature_std_floors(specs))
        checkpoint = tmp_path / "untrained.pt"
        policy.save(checkpoint, metadata=base)
        deployment = TeacherDeployment(checkpoint, physical)
        assert deployment.policy.normalizer.frozen is True
        with pytest.raises(RuntimeError, match="frozen"):
            deployment.policy.fit_observations(obs["privileged"][None, :])

        measured = np.array(physical.task_observation.measurement.positions)
        right_indices = list(side_joint_indices(physical, STACK_ACTIVE_SIDES))
        np.testing.assert_array_equal(training.ik.last_commanded, measured)
        np.testing.assert_array_equal(deployment.ik.last_commanded, measured)
        np.testing.assert_array_equal(obs["privileged"][:8], measured[right_indices])
        np.testing.assert_array_equal(obs["privileged"][-14:-6], measured[right_indices])
        np.testing.assert_allclose(obs["privileged"][-6:], 0, atol=1e-12)
        assert deployment.predict_absolute().shape == (16,)
        deployment.reset()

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
        policy.save(
            wrong,
            metadata={key: value for key, value in base.items() if key != "observe_active_sides_only"},
        )
        with pytest.raises(ValueError, match="missing deployment metadata"):
            TeacherDeployment(wrong, physical)
        tampered_env = {
            **base["environment"],
            "feature_names": list(reversed(base["environment"]["feature_names"])),
        }
        policy.save(wrong, metadata={**base, "environment": tampered_env})
        with pytest.raises(ValueError, match="environment identity"):
            TeacherDeployment(wrong, physical)


def test_dr_initial_calibration_keeps_held_out_seeds_disjoint_and_freezes_on_load(tmp_path):
    bounds = CartesianBounds(0.012, 0.045, 0.004)
    dr_factory = StackEnvironmentFactory(
        BACKEND, 2, bounds, dr_profile=DR, action_reference=PREVIOUS_COMMAND
    )
    with dr_factory.raw() as physical:
        physical.reset(seed=72000)
        specs = privileged_feature_specs(
            physical,
            PREVIOUS_COMMAND,
            active_sides=STACK_ACTIVE_SIDES,
            active_sides_only=True,
        )
        policy = BCPPOPolicy(len(specs), 7, std_floor=feature_std_floors(specs))
        train_seeds = list(range(72000, 72008))
        held_out = (82000, 82001, 82002, 82003)
        summary = calibrate_initial_observations(
            policy, dr_factory, seeds=train_seeds, held_out_seeds=held_out
        )
        assert summary["seed_count"] == 8
        assert summary["normalizer_count"] == 8
        assert summary["pre_calibration_max_abs_z"] is None
        assert np.isfinite(summary["post_calibration_max_abs_z"])
        meta = checkpoint_metadata(
            physical,
            bounds,
            source="untrained_dr_calibrated_fixture",
            seed=72000,
            action_reference=PREVIOUS_COMMAND,
            active_sides=STACK_ACTIVE_SIDES,
            anti_windup=STACK_ANTI_WINDUP,
            observe_active_sides_only=True,
        )
        ckpt = tmp_path / "calibrated.pt"
        policy.save(ckpt, metadata=meta)
        deployment = TeacherDeployment(ckpt, physical)
        assert deployment.policy.normalizer.count == 8
        assert deployment.policy.normalizer.frozen is True
        np.testing.assert_allclose(
            deployment.policy.normalizer.std_floor.numpy(), feature_std_floors(specs)
        )
        physical.reset(seed=82000)
        deployment.reset()
        action = deployment.predict_absolute()
        assert action.shape == (16,) and np.isfinite(action).all()
        assert deployment.policy.normalizer.count == 8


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
        with pytest.raises(ValueError, match="unknown privileged feature unit"):
            feature_std_floors((PrivilegedFeatureSpec("bad", "deg"),))
