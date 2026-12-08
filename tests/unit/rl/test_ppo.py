"""Stochastic policy, real PPO updates and optimizer checkpoint continuation."""

from contextlib import closing
from pathlib import Path
import sys
import time

import numpy as np
import pytest

torch = pytest.importorskip("torch")
pytest.importorskip("torchrl")
from tensordict import TensorDict

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "learning/rl/src"))

from dual_arm_rl.ppo import PPOBudget, PrivilegedPPO, collect_rollout


def test_rollout_sampling_is_random_and_seed_reproducible():
    policy = PrivilegedPPO(6, 4)
    observation = np.zeros((2, 6), dtype=np.float32)
    torch.manual_seed(81)
    first = policy.sample(observation)["action"].clone()
    second = policy.sample(observation)["action"]
    assert not torch.equal(first, second)
    torch.manual_seed(81)
    torch.testing.assert_close(first, policy.sample(observation)["action"], rtol=0, atol=0)
    np.testing.assert_array_equal(policy.deterministic(observation), policy.deterministic(observation))


def test_checkpoint_restores_optimizer_and_continues_updates(tmp_path):
    torch.set_num_threads(1)
    policy = PrivilegedPPO(6, 4)
    transitions = []
    for step in range(4):
        current = np.full((2, 6), step / 10, dtype=np.float32)
        td = policy.sample(current)
        td["next"] = TensorDict({
            "observation": torch.as_tensor(current + 0.1),
            "reward": torch.full((2, 1), step / 10),
            "done": torch.full((2, 1), step == 3),
            "terminated": torch.zeros((2, 1), dtype=torch.bool),
        }, batch_size=[2])
        transitions.append(td)
    rollout = torch.stack(transitions, dim=1)
    policy.environment_steps = 8
    report = policy.update(rollout, PPOBudget(4, 2, 8, 20))
    assert report["actor_l1_change"] > 0 and report["critic_l1_change"] > 0
    checkpoint = tmp_path / "teacher.pt"
    policy.save(checkpoint, metadata={"policy_source": "unit_test"})
    loaded, metadata = PrivilegedPPO.load(checkpoint)
    assert loaded.optimizer_steps == 2 and loaded.environment_steps == 8
    assert metadata["policy_source"] == "unit_test"
    for key, state in policy.optimizer.state_dict()["state"].items():
        for name, value in state.items():
            torch.testing.assert_close(value, loaded.optimizer.state_dict()["state"][key][name], rtol=0, atol=0)
    assert loaded.update(rollout, PPOBudget(4, 1, 8, 20))["optimizer_steps"] == 3


@pytest.mark.parametrize("parallel", [False, True], ids=["sync", "spawn"])
def test_vector_rollout_preserves_boundary_observations_and_gae(parallel):
    """Masked reset consumes no action; only truncation bootstraps the final state."""
    gym = pytest.importorskip("gymnasium")
    from gymnasium.vector import AutoresetMode

    from robot_backend_sim.common.rl_env.vector import make_vector_env

    class BoundaryEnv(gym.Env):
        observation_space = gym.spaces.Dict({
            "privileged": gym.spaces.Box(-10, 10, shape=(3,), dtype=np.float32),
        })
        action_space = gym.spaces.Box(-1, 1, shape=(1,), dtype=np.float64)

        def __init__(self, lane, limit, terminates):
            self.lane = lane
            self.limit = limit
            self.terminates = terminates
            self.episode = -1
            self.steps_taken = 0
            self.boundary = True

        def observation(self):
            return {"privileged": np.array([self.lane, self.episode, self.tick], dtype=np.float32)}

        def reset(self, *, seed=None, options=None):
            super().reset(seed=seed)
            self.episode += 1
            self.tick = 0
            self.boundary = False
            return self.observation(), {}

        def step(self, action):
            assert not self.boundary
            assert self.action_space.contains(action)
            self.tick += 1
            self.steps_taken += 1
            self.boundary = self.tick == self.limit
            reward = float(100 * self.lane + 10 * self.episode + self.tick)
            return (
                self.observation(),
                reward,
                self.boundary and self.terminates,
                self.boundary and not self.terminates,
                {},
            )

    policy = PrivilegedPPO(3, 1)
    factories = [lambda: BoundaryEnv(0, 2, True), lambda: BoundaryEnv(1, 3, False)]
    with closing(make_vector_env(factories, parallel=parallel)) as vector:
        assert vector.metadata["autoreset_mode"] is AutoresetMode.NEXT_STEP
        rollout = collect_rollout(vector, policy, steps=5, seed=92, deadline=time.monotonic() + 20)
        assert vector.get_attr("steps_taken") == (5, 5)
        assert vector.get_attr("episode") == (2, 1)

    assert policy.environment_steps == 10
    expected_current = torch.tensor([
        [[0, 0, 0], [0, 0, 1], [0, 1, 0], [0, 1, 1], [0, 2, 0]],
        [[1, 0, 0], [1, 0, 1], [1, 0, 2], [1, 1, 0], [1, 1, 1]],
    ], dtype=torch.float32)
    expected_next = expected_current.clone()
    expected_next[..., 2] += 1
    done = torch.tensor([[False, True, False, True, False], [False, False, True, False, False]])
    terminated = done.clone()
    terminated[1] = False
    reward = torch.tensor([[1, 2, 11, 12, 21], [101, 102, 103, 111, 112]], dtype=torch.float32)
    torch.testing.assert_close(rollout["observation"], expected_current)
    torch.testing.assert_close(rollout["next", "observation"], expected_next)
    torch.testing.assert_close(rollout["next", "reward"].squeeze(-1), reward)
    torch.testing.assert_close(rollout["next", "done"].squeeze(-1), done)
    torch.testing.assert_close(rollout["next", "terminated"].squeeze(-1), terminated)

    with torch.no_grad():
        current_value = policy.critic(TensorDict({"observation": expected_current}, [2, 5]))
        next_value = policy.critic(TensorDict({"observation": expected_next}, [2, 5]))
        v = current_value["state_value"].squeeze(-1)
        v_next = next_value["state_value"].squeeze(-1)
        # An independent recurrence: termination masks the bootstrap; either
        # boundary cuts the advantage trace so the reset episode stays separate.
        delta = reward + 0.99 * v_next * ~terminated - v
        expected = torch.empty_like(delta)
        carry = torch.zeros(2)
        for step in reversed(range(5)):
            carry = delta[:, step] + 0.99 * 0.95 * carry * ~done[:, step]
            expected[:, step] = carry
        policy.advantage(rollout)
    torch.testing.assert_close(rollout["advantage"].squeeze(-1), expected, atol=5e-5, rtol=1e-6)
    torch.testing.assert_close(rollout["value_target"].squeeze(-1), expected + v, atol=5e-5, rtol=1e-6)
