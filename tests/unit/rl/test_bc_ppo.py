"""Behavior likelihoods, normalization boundaries, and BC/PPO checkpoint identity."""

from __future__ import annotations

import numpy as np
import pytest

torch = pytest.importorskip("torch")
pytest.importorskip("torchrl")
from tensordict import TensorDict

from dual_arm_rl.ppo import PPOBudget
from dual_arm_rl.bc_ppo import BCPPOPolicy, ObservationMoments, calibrate_initial_observations


def test_bc_ppo_observation_moments_merge_clip_and_restore():
    stats = ObservationMoments(2)
    stats.observe([[1, 100], [3, 100]])
    stats.observe([[5, 100], [7, 100]])
    assert stats.count == 4 and stats.revision == 2
    torch.testing.assert_close(stats.mean, torch.tensor([4, 100], dtype=torch.float64))
    actual = stats.normalize(torch.tensor([[4.0, 101.0], [4.0 + np.sqrt(5), 100.0]]).float())
    torch.testing.assert_close(actual, torch.tensor([[0.0, 10.0], [1.0, 0.0]]))
    clone = ObservationMoments(2)
    clone.load_state_dict(stats.state_dict())
    torch.testing.assert_close(clone.normalize(torch.tensor([[3.0, 100.0]])),
                               stats.normalize(torch.tensor([[3.0, 100.0]])))


def _rollout(policy):
    current = np.arange(18, dtype=np.float32).reshape(2, 3, 3) / 5
    raw_next = torch.as_tensor(current + 0.1)
    sampled = policy.sample(current)
    sampled["next"] = TensorDict({
        "observation": raw_next,
        "reward": torch.tensor([[0.1, 0.8, -0.1], [1.2, 0.3, 0.7]]).unsqueeze(-1),
        "done": torch.zeros((2, 3, 1), dtype=torch.bool),
        "terminated": torch.zeros((2, 3, 1), dtype=torch.bool),
    }, batch_size=[2, 3])
    return sampled


def test_bc_ppo_actor_bc_critic_warmup_and_rollout_normalization(tmp_path):
    torch.set_num_threads(1)
    torch.manual_seed(1234)
    policy = BCPPOPolicy(3, 2)
    observations = np.arange(12, dtype=np.float32).reshape(4, 3) / 8
    labels = np.full((4, 2), 0.15, dtype=np.float32)
    policy.fit_observations(observations)
    assert policy.bc_loss(observations, labels) == pytest.approx(
        policy.train_bc_batch(observations, labels)
    )
    assert policy.bc_steps == 1
    sampled = policy.sample(observations)
    torch.testing.assert_close(sampled["scale"], torch.full_like(sampled["scale"], 0.10))
    budget = PPOBudget(3, updates=6, batch_size=2, time_budget_s=30)
    for iteration in range(3):
        rollout = _rollout(policy)
        before = rollout.clone()
        current_count = policy.normalizer.count
        metrics = policy.update(rollout, budget)
        assert metrics["critic_only"] == (iteration < 2)
        assert metrics["critic_l1_change"] > 0
        assert (metrics["actor_l1_change"] > 0) == (iteration >= 2)
        assert metrics["critic_optimizer_steps"] == (iteration + 1) * 6
        assert metrics["actor_optimizer_steps"] == (0 if iteration < 2 else 6)
        assert metrics["normalizer_count"] == current_count + 6
        assert metrics["minibatches_per_epoch"] == 3 and metrics["completed_epochs"] == 2
        torch.testing.assert_close(rollout, before)
        with pytest.raises(ValueError, match="normalization revision"):
            policy.update(rollout, budget)
    assert torch.all((policy.sample(observations)["scale"] >= 0.05))
    assert torch.all((policy.sample(observations)["scale"] <= 0.15))
    path = tmp_path / "stack.pt"
    policy.save(path, metadata={"policy_source": "unit_test"})
    loaded, metadata = BCPPOPolicy.load(path)
    assert metadata == {"policy_source": "unit_test"}
    assert loaded.ppo_rounds == 3 and loaded.actor_optimizer_steps == 6 and loaded.bc_steps == 1
    np.testing.assert_array_equal(loaded.deterministic(observations), policy.deterministic(observations))


def test_observation_moments_per_dim_floor_freeze_and_calibration_guards():
    moments = ObservationMoments(3, std_floor=[0.01, 0.001, 0.1])
    moments.observe([[0.0, 0.0, 0.0], [0.0, 0.0, 0.0]])
    z = moments.z_scores(torch.tensor([[0.02, 0.005, 0.3]], dtype=torch.float32))
    torch.testing.assert_close(z, torch.tensor([[2.0, 5.0, 3.0]]))
    moments.freeze()
    with pytest.raises(RuntimeError, match="frozen"):
        moments.observe([[1.0, 1.0, 1.0]])
    with pytest.raises(ValueError, match="length-2"):
        ObservationMoments(2, std_floor=[0.01, 0.01, 0.01])
    with pytest.raises(ValueError, match="strictly positive"):
        ObservationMoments(2, std_floor=[0.01, 0.0])

    class _FakeEnv:
        def __enter__(self):
            return self

        def __exit__(self, *args):
            return False

        def reset(self, *, seed=None):
            return {"privileged": np.array([float(seed), seed * 0.5, 1.0])}, {}

    policy = BCPPOPolicy(3, 2, std_floor=[0.01, 0.001, 0.1])
    with pytest.raises(ValueError, match="nonempty"):
        calibrate_initial_observations(policy, _FakeEnv, seeds=[])
    with pytest.raises(ValueError, match="unique"):
        calibrate_initial_observations(policy, _FakeEnv, seeds=[1, 1])
    with pytest.raises(ValueError, match="non-negative integer"):
        calibrate_initial_observations(policy, _FakeEnv, seeds=[True])
    with pytest.raises(ValueError, match="disjoint from held-out"):
        calibrate_initial_observations(policy, _FakeEnv, seeds=[10, 11], held_out_seeds=[11, 12])

    summary = calibrate_initial_observations(
        policy, _FakeEnv, seeds=[10, 12, 14], held_out_seeds=[20, 21]
    )
    assert summary["normalizer_count"] == 3
    assert summary["zero_variance_dims"] == 1
    assert summary["pre_calibration_max_abs_z"] is None
    assert np.isfinite(summary["post_calibration_max_abs_z"])

    policy.freeze_normalizer()
    with pytest.raises(RuntimeError, match="frozen"):
        calibrate_initial_observations(policy, _FakeEnv, seeds=[30])
