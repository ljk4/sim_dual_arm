"""Bounded TorchRL PPO updates over named TensorDict rollout fields."""

from __future__ import annotations

from dataclasses import asdict, dataclass
from pathlib import Path
import time

import numpy as np
import torch
from tensordict import TensorDict
from tensordict.nn import InteractionType, NormalParamExtractor, TensorDictModule
from torch import nn
from torchrl.modules import ProbabilisticActor, TanhNormal
from torchrl.objectives import ClipPPOLoss
from torchrl.objectives.value import GAE


@dataclass(frozen=True, slots=True)
class PPOBudget:
    """Explicit finite rollout, minibatch and optimization budget."""

    rollout_steps: int
    updates: int
    batch_size: int
    time_budget_s: float
    learning_rate: float = 3e-4

    def __post_init__(self) -> None:
        if min(self.rollout_steps, self.updates, self.batch_size) <= 0 or self.time_budget_s <= 0:
            raise ValueError("PPO budgets must be positive")


class PrivilegedPPO:
    """Small actor/critic with real optimization and complete local checkpointing."""

    def __init__(self, observation_dim: int, action_dim: int, *, learning_rate: float = 3e-4) -> None:
        self.observation_dim = observation_dim
        self.action_dim = action_dim
        self.learning_rate = learning_rate
        actor_module = TensorDictModule(
            nn.Sequential(nn.Linear(observation_dim, 64), nn.Tanh(), nn.Linear(64, action_dim * 2), NormalParamExtractor()),
            in_keys=["observation"], out_keys=["loc", "scale"],
        )
        self.actor = ProbabilisticActor(
            actor_module, in_keys=["loc", "scale"], distribution_class=TanhNormal,
            return_log_prob=True, default_interaction_type=InteractionType.RANDOM,
        )
        self.critic = TensorDictModule(
            nn.Sequential(nn.Linear(observation_dim, 64), nn.Tanh(), nn.Linear(64, 1)),
            in_keys=["observation"], out_keys=["state_value"],
        )
        self.loss_module = ClipPPOLoss(self.actor, self.critic, entropy_bonus=True,
                                       entropy_coeff=0.01, critic_coeff=1.0, normalize_advantage=True)
        self.advantage = GAE(gamma=0.99, lmbda=0.95, value_network=self.critic)
        self.optimizer = torch.optim.Adam(self.loss_module.parameters(), lr=learning_rate)
        self.optimizer_steps = 0
        self.environment_steps = 0

    def sample(self, observations: np.ndarray) -> TensorDict:
        """Sample rollout actions and freeze their behavior-policy log probability."""
        td = TensorDict({"observation": torch.as_tensor(observations, dtype=torch.float32)},
                        batch_size=list(observations.shape[:-1]))
        with torch.no_grad():
            return self.actor(td)

    def deterministic(self, observations: np.ndarray) -> np.ndarray:
        """Use the squashed Gaussian location for reproducible teacher deployment."""
        td = TensorDict({"observation": torch.as_tensor(observations, dtype=torch.float32)},
                        batch_size=list(observations.shape[:-1]))
        with torch.no_grad():
            distribution = self.actor.get_dist(td)
            return distribution.deterministic_sample.cpu().numpy()

    def update(self, rollout: TensorDict, budget: PPOBudget) -> dict:
        """Optimize a fixed number of minibatches; fail on non-finite loss/gradient."""
        started = time.monotonic()
        with torch.no_grad():
            self.advantage(rollout)
        flat = rollout.reshape(-1)
        if budget.batch_size > flat.numel():
            raise ValueError("batch size exceeds collected real transitions")
        before = {name: parameter.detach().clone() for name, parameter in self.loss_module.named_parameters()}
        metrics = []
        for _ in range(budget.updates):
            if time.monotonic() - started >= budget.time_budget_s:
                raise TimeoutError("PPO optimization time budget exceeded")
            batch = flat[torch.randperm(flat.numel())[:budget.batch_size]]
            losses = self.loss_module(batch)
            loss = sum(value for key, value in losses.items() if key.startswith("loss_"))
            if not torch.isfinite(loss):
                raise FloatingPointError("non-finite PPO loss")
            self.optimizer.zero_grad()
            loss.backward()
            gradient = torch.nn.utils.clip_grad_norm_(self.loss_module.parameters(), max_norm=1.0, error_if_nonfinite=True)
            self.optimizer.step()
            self.optimizer_steps += 1
            metrics.append({"loss": float(loss.detach()), "gradient_norm": float(gradient)})
        changes = {name: float((parameter.detach() - before[name]).abs().sum())
                   for name, parameter in self.loss_module.named_parameters()}
        delta = sum(changes.values())
        if not np.isfinite(delta) or delta <= 0:
            raise RuntimeError("PPO optimizer did not change parameters")
        actor_delta = sum(value for name, value in changes.items() if name.startswith("actor_network_params"))
        critic_delta = sum(value for name, value in changes.items() if name.startswith("critic_network_params"))
        if min(actor_delta, critic_delta) <= 0:
            raise RuntimeError("both actor and critic must actually update")
        return {"updates": metrics, "parameter_l1_change": delta, "optimizer_steps": self.optimizer_steps,
                "actor_l1_change": actor_delta, "critic_l1_change": critic_delta,
                "environment_steps": self.environment_steps, "budget": asdict(budget)}

    def save(self, path: Path, *, metadata: dict) -> None:
        """Save model, optimizer, exact step counts and deployment identity together."""
        torch.save({
            "observation_dim": self.observation_dim, "action_dim": self.action_dim,
            "learning_rate": self.learning_rate, "model": self.loss_module.state_dict(),
            "optimizer": self.optimizer.state_dict(), "optimizer_steps": self.optimizer_steps,
            "environment_steps": self.environment_steps, "metadata": metadata,
            "torch_rng_state": torch.get_rng_state(),
        }, path)

    @classmethod
    def load(cls, path: Path) -> tuple[PrivilegedPPO, dict]:
        """Load only local tensors and primitive metadata without network access."""
        checkpoint = torch.load(path, map_location="cpu", weights_only=True)
        policy = cls(checkpoint["observation_dim"], checkpoint["action_dim"], learning_rate=checkpoint["learning_rate"])
        policy.loss_module.load_state_dict(checkpoint["model"])
        policy.optimizer.load_state_dict(checkpoint["optimizer"])
        policy.optimizer_steps = checkpoint["optimizer_steps"]
        policy.environment_steps = checkpoint["environment_steps"]
        torch.set_rng_state(checkpoint["torch_rng_state"])
        return policy, checkpoint["metadata"]


def collect_rollout(env, policy: PrivilegedPPO, *, steps: int, seed: int, deadline: float) -> TensorDict:
    """Collect real vector transitions, resetting terminal lanes without fake steps."""
    observation, _ = env.reset(seed=seed)
    transitions = []
    for _ in range(steps):
        if time.monotonic() >= deadline:
            raise TimeoutError("rollout time budget exceeded")
        sampled = policy.sample(observation["privileged"])
        following, reward, terminated, truncated, _ = env.step(sampled["action"].numpy().astype(np.float64))
        done = terminated | truncated
        sampled["next"] = TensorDict({
            "observation": torch.as_tensor(following["privileged"], dtype=torch.float32),
            "reward": torch.as_tensor(reward, dtype=torch.float32).unsqueeze(-1),
            "done": torch.as_tensor(done).unsqueeze(-1),
            "terminated": torch.as_tensor(terminated).unsqueeze(-1),
        }, batch_size=[env.num_envs])
        transitions.append(sampled)
        policy.environment_steps += env.num_envs
        observation = following
        if done.any():
            observation, _ = env.reset(options={"reset_mask": done})
    return torch.stack(transitions, dim=1)
