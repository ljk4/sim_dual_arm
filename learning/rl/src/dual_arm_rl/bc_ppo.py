"""BC warm-start, frozen rollout normalization, and bounded PPO updates."""

from __future__ import annotations

from collections.abc import Callable, Sequence
from dataclasses import asdict
import math
from pathlib import Path
import time
from typing import Any

import numpy as np
import torch
from tensordict import TensorDict
from tensordict.nn import InteractionType, TensorDictModule
from torch import nn
from torchrl.modules import ProbabilisticActor, TanhNormal
from torchrl.objectives import ClipPPOLoss
from torchrl.objectives.value import GAE

from dual_arm_rl.ppo import PPOBudget


class ObservationMoments:
    """Merge population moments in float64 and normalize in float32."""

    def __init__(
        self,
        width: int,
        *,
        std_floor: float | Sequence[float] | np.ndarray | torch.Tensor = 1e-3,
    ) -> None:
        self.count = 0
        self.revision = 0
        self.frozen = False
        self.mean = torch.zeros(width, dtype=torch.float64)
        self.m2 = torch.zeros_like(self.mean)
        floor_tensor = torch.as_tensor(std_floor, device="cpu", dtype=torch.float64)
        if floor_tensor.ndim == 0:
            floor_tensor = floor_tensor.expand(width).clone()
        elif floor_tensor.ndim != 1 or floor_tensor.shape[0] != width:
            raise ValueError(f"std_floor must be scalar or length-{width} vector")
        else:
            floor_tensor = floor_tensor.clone()
        if not torch.isfinite(floor_tensor).all() or (floor_tensor <= 0).any():
            raise ValueError("std_floor entries must be finite and strictly positive")
        self.std_floor = floor_tensor

    def freeze(self) -> None:
        """Disallow subsequent moment updates (for evaluation and collection)."""
        self.frozen = True

    def observe(self, observations: np.ndarray | torch.Tensor) -> None:
        if self.frozen:
            raise RuntimeError("cannot update frozen observation normalizer")
        values = torch.as_tensor(observations, device="cpu", dtype=torch.float64)
        if values.ndim < 2 or values.shape[-1] != self.mean.numel():
            raise ValueError("normalizer observations must be batches of the declared width")
        flat = values.reshape(-1, values.shape[-1])
        if not len(flat) or not torch.isfinite(flat).all():
            raise ValueError("normalizer observations must be nonempty and finite")
        batch_mean = flat.mean(dim=0)
        batch_m2 = (flat - batch_mean).square().sum(dim=0)
        new_count = self.count + len(flat)
        delta = batch_mean - self.mean
        self.m2 += batch_m2 + delta.square() * (self.count * len(flat) / new_count)
        self.mean += delta * (len(flat) / new_count)
        self.count = new_count
        self.revision += 1

    def sample_std(self) -> torch.Tensor:
        """Return unfloored float64 population standard deviation."""
        if not self.count:
            return torch.zeros_like(self.mean)
        return (self.m2 / self.count).clamp_min(0).sqrt()

    def z_scores(self, observations: torch.Tensor) -> torch.Tensor:
        """Return unclipped standardized observations using current moments."""
        if not self.count:
            return observations
        std = torch.maximum(self.sample_std(), self.std_floor)
        return (observations - self.mean.to(observations)) / std.to(observations)

    def normalize(self, observations: torch.Tensor) -> torch.Tensor:
        return self.z_scores(observations).clamp(-10, 10)

    def state_dict(self) -> dict:
        return {
            "count": self.count, "revision": self.revision,
            "mean": self.mean.clone(), "m2": self.m2.clone(),
            "std_floor": self.std_floor.clone(),
        }

    def load_state_dict(self, data: dict) -> None:
        if self.frozen:
            raise RuntimeError("cannot overwrite frozen observation normalizer")
        floor = torch.as_tensor(data["std_floor"], device="cpu", dtype=torch.float64)
        if floor.shape != self.std_floor.shape or not torch.isfinite(floor).all() or (floor <= 0).any():
            raise ValueError("checkpoint std_floor has invalid shape or non-positive values")
        self.count, self.revision = data["count"], data["revision"]
        self.mean.copy_(data["mean"])
        self.m2.copy_(data["m2"])
        self.std_floor.copy_(floor)


class _BehaviorClonedActor(nn.Module):
    def __init__(self, observation_dim: int, action_dim: int) -> None:
        super().__init__()
        self.trunk = _mlp(observation_dim)
        self.location = nn.Linear(128, action_dim)
        self.scale_logits = nn.Linear(128, action_dim)
        nn.init.zeros_(self.scale_logits.weight)
        nn.init.zeros_(self.scale_logits.bias)

    def forward(self, observation: torch.Tensor) -> tuple[torch.Tensor, torch.Tensor]:
        activation = self.trunk(observation)
        return self.location(activation), 0.05 + 0.10 * self.scale_logits(activation).sigmoid()


def _mlp(observation_dim: int) -> nn.Sequential:
    return nn.Sequential(nn.Linear(observation_dim, 128), nn.Tanh(), nn.Linear(128, 128), nn.Tanh())


class BCPPOPolicy:
    """One BC/PPO policy with a fixed normalization snapshot per rollout."""

    checkpoint_kind = "bc_ppo"
    actor_lr = 2.5e-5
    critic_lr = 3e-4
    entropy_coefficient = 1e-3
    critic_warmup_rounds = 2

    def __init__(
        self,
        observation_dim: int,
        action_dim: int,
        *,
        device: str | torch.device = "cpu",
        bc_learning_rate: float = 3e-4,
        std_floor: float | Sequence[float] | np.ndarray | torch.Tensor = 1e-3,
    ) -> None:
        self.observation_dim = observation_dim
        self.action_dim = action_dim
        self.device = torch.device(device)
        self.bc_learning_rate = bc_learning_rate
        self.normalizer = ObservationMoments(observation_dim, std_floor=std_floor)
        actor = TensorDictModule(
            _BehaviorClonedActor(observation_dim, action_dim),
            in_keys=["observation"], out_keys=["loc", "scale"],
        )
        self.actor = ProbabilisticActor(
            actor, in_keys=["loc", "scale"], distribution_class=TanhNormal,
            return_log_prob=True, default_interaction_type=InteractionType.RANDOM,
        ).to(self.device)
        self.critic = TensorDictModule(
            nn.Sequential(_mlp(observation_dim), nn.Linear(128, 1)),
            in_keys=["observation"], out_keys=["state_value"],
        ).to(self.device)
        self.loss_module = ClipPPOLoss(
            self.actor, self.critic, entropy_bonus=True, entropy_coeff=self.entropy_coefficient,
            critic_coeff=1.0, normalize_advantage=True,
        ).to(self.device)
        self.advantage = GAE(gamma=0.99, lmbda=0.95, value_network=self.critic).to(self.device)
        self.actor_parameters = tuple(self.loss_module.actor_network_params.parameters())
        self.critic_parameters = tuple(self.loss_module.critic_network_params.parameters())
        self.optimizer = torch.optim.Adam([
            {"params": self.actor_parameters, "lr": self.actor_lr},
            {"params": self.critic_parameters, "lr": self.critic_lr},
        ])
        self.bc_optimizer = torch.optim.Adam(self.actor_parameters, lr=bc_learning_rate)
        self.bc_steps = 0
        self.optimizer_steps = 0
        self.actor_optimizer_steps = 0
        self.critic_optimizer_steps = 0
        self.environment_steps = 0
        self.ppo_rounds = 0

    def fit_observations(self, observations: np.ndarray | torch.Tensor) -> None:
        """Bootstrap mergeable moments from raw training observations only."""
        self.normalizer.observe(observations)

    def freeze_normalizer(self) -> None:
        """Freeze running observation moments for read-only evaluation or collection."""
        self.normalizer.freeze()

    def _inputs(self, observations: np.ndarray | torch.Tensor) -> tuple[TensorDict, torch.Tensor]:
        raw = torch.as_tensor(observations, device=self.device, dtype=torch.float32)
        normalized = self.normalizer.normalize(raw)
        return TensorDict({"observation": normalized}, batch_size=raw.shape[:-1]), raw

    @torch.no_grad()
    def sample(self, observations: np.ndarray) -> TensorDict:
        sample, raw = self._inputs(observations)
        sample = self.actor(sample)
        sample["raw_observation"] = raw.clone()
        sample["normalizer_revision"] = torch.full(
            sample.batch_size, self.normalizer.revision, device=self.device, dtype=torch.int64
        )
        return sample.cpu()

    @torch.no_grad()
    def deterministic(self, observations: np.ndarray) -> np.ndarray:
        sample, _ = self._inputs(observations)
        return self.actor.get_dist(sample).deterministic_sample.cpu().numpy()

    @torch.no_grad()
    def bc_loss(
        self, observations: np.ndarray | torch.Tensor, actions: np.ndarray | torch.Tensor
    ) -> float:
        return float(self._bc_loss(observations, actions))

    def _bc_loss(
        self, observations: np.ndarray | torch.Tensor, actions: np.ndarray | torch.Tensor
    ) -> torch.Tensor:
        sample, _ = self._inputs(observations)
        target = torch.as_tensor(actions, device=self.device, dtype=torch.float32)
        prediction = self.actor.get_dist(sample).deterministic_sample
        if prediction.shape != target.shape:
            raise ValueError("BC action label shape differs from actor action shape")
        loss = nn.functional.mse_loss(prediction, target)
        if not torch.isfinite(loss):
            raise FloatingPointError("non-finite BC loss")
        return loss

    def train_bc_batch(
        self, observations: np.ndarray | torch.Tensor, actions: np.ndarray | torch.Tensor
    ) -> float:
        """Fit the actor's squashed deterministic output to normalized action labels."""
        loss = self._bc_loss(observations, actions)
        self.bc_optimizer.zero_grad(set_to_none=True)
        loss.backward()
        nn.utils.clip_grad_norm_(self.actor_parameters, 1.0, error_if_nonfinite=True)
        self.bc_optimizer.step()
        self.bc_steps += 1
        return float(loss.detach())

    def update(
        self, rollout: TensorDict, budget: PPOBudget, *, deadline: float | None = None
    ) -> dict:
        """Update against the recorded behavior log probability and frozen moments."""
        update_deadline = time.monotonic() + budget.time_budget_s
        if deadline is not None:
            update_deadline = min(update_deadline, deadline)
        if time.monotonic() >= update_deadline:
            raise TimeoutError("PPO optimization time budget exceeded")
        if not (rollout["normalizer_revision"] == self.normalizer.revision).all():
            raise ValueError("rollout normalization revision changed before PPO update")
        if budget.batch_size < 2 or rollout.numel() % budget.batch_size:
            raise ValueError("minibatch size must be >=2 and divide the collected transitions")
        batches_per_epoch = rollout.numel() // budget.batch_size
        if not batches_per_epoch:
            raise ValueError("minibatch exceeds collected transitions")
        # Clone to preserve the raw next states and behavior log probabilities in the rollout.
        batch_data = rollout.to(self.device).clone()
        batch_data["next", "observation"] = self.normalizer.normalize(
            batch_data["next", "observation"]
        )
        with torch.no_grad():
            self.advantage(batch_data)
        flat = batch_data.reshape(-1)
        critic_only = self.ppo_rounds < self.critic_warmup_rounds
        active = self.critic_parameters if critic_only else (
            *self.actor_parameters, *self.critic_parameters,
        )
        actor_before = tuple(parameter.detach().clone() for parameter in self.actor_parameters)
        critic_before = tuple(parameter.detach().clone() for parameter in self.critic_parameters)
        metrics = []
        for update in range(budget.updates):
            if time.monotonic() >= update_deadline:
                raise TimeoutError("PPO optimization time budget exceeded")
            batch_index = update % batches_per_epoch
            if batch_index == 0:
                permutation = torch.randperm(flat.numel(), device=self.device)
            offset = batch_index * budget.batch_size
            indices = permutation[offset : offset + budget.batch_size]
            losses = self.loss_module(flat[indices])
            loss = losses["loss_critic"] if critic_only else sum(
                value for key, value in losses.items() if key.startswith("loss_")
            )
            if not torch.isfinite(loss):
                raise FloatingPointError("non-finite PPO loss")
            self.optimizer.zero_grad(set_to_none=True)
            loss.backward()
            gradient = nn.utils.clip_grad_norm_(active, 1.0, error_if_nonfinite=True)
            self.optimizer.step()
            self.optimizer_steps += 1
            self.critic_optimizer_steps += 1
            if not critic_only:
                self.actor_optimizer_steps += 1
            metrics.append({"loss": float(loss.detach()), "gradient_norm": float(gradient)})
        actor_change = self._change(self.actor_parameters, actor_before)
        critic_change = self._change(self.critic_parameters, critic_before)
        if critic_only and actor_change != 0.0:
            raise RuntimeError("critic-only round modified actor parameters")
        self.ppo_rounds += 1
        self.fit_observations(rollout["raw_observation"])
        return {
            "updates": metrics, "critic_only": critic_only, "ppo_round": self.ppo_rounds,
            "optimizer_steps": self.optimizer_steps, "environment_steps": self.environment_steps,
            "actor_optimizer_steps": self.actor_optimizer_steps,
            "critic_optimizer_steps": self.critic_optimizer_steps,
            "actor_l1_change": actor_change, "critic_l1_change": critic_change,
            "normalizer_count": self.normalizer.count,
            "minibatches_per_epoch": batches_per_epoch,
            "completed_epochs": budget.updates // batches_per_epoch,
            "budget": asdict(budget),
        }

    @staticmethod
    def _change(parameters: tuple, before: tuple) -> float:
        return math.fsum(float((parameter.detach() - old).abs().sum())
                         for parameter, old in zip(parameters, before, strict=True))

    def save(self, path: Path, *, metadata: dict) -> None:
        counters = {
            name: getattr(self, name) for name in (
                "bc_steps", "optimizer_steps", "actor_optimizer_steps", "critic_optimizer_steps",
                "environment_steps", "ppo_rounds",
            )
        }
        torch.save({
            "policy_kind": self.checkpoint_kind, "observation_dim": self.observation_dim,
            "action_dim": self.action_dim, "bc_learning_rate": self.bc_learning_rate,
            "model": self.loss_module.state_dict(), "optimizer": self.optimizer.state_dict(),
            "bc_optimizer": self.bc_optimizer.state_dict(), "normalizer": self.normalizer.state_dict(),
            "metadata": metadata, "torch_rng_state": torch.get_rng_state(),
            "cuda_rng_state": torch.cuda.get_rng_state(self.device) if self.device.type == "cuda" else None,
            **counters,
        }, path)

    @classmethod
    def load(
        cls, path: Path, *, device: str | torch.device = "cpu"
    ) -> tuple[BCPPOPolicy, dict]:
        return cls.from_checkpoint(torch.load(path, map_location="cpu", weights_only=True), device=device)

    @classmethod
    def from_checkpoint(
        cls, checkpoint: dict, *, device: str | torch.device = "cpu"
    ) -> tuple[BCPPOPolicy, dict]:
        """Restore an already decoded, local checkpoint payload."""
        if checkpoint.get("policy_kind") != cls.checkpoint_kind:
            raise ValueError("checkpoint is not a BC/PPO policy")
        policy = cls(
            checkpoint["observation_dim"], checkpoint["action_dim"], device=device,
            bc_learning_rate=checkpoint["bc_learning_rate"],
        )
        policy.loss_module.load_state_dict(checkpoint["model"])
        policy.optimizer.load_state_dict(checkpoint["optimizer"])
        policy.bc_optimizer.load_state_dict(checkpoint["bc_optimizer"])
        policy.normalizer.load_state_dict(checkpoint["normalizer"])
        for key in (
            "bc_steps", "optimizer_steps", "actor_optimizer_steps", "critic_optimizer_steps",
            "environment_steps", "ppo_rounds",
        ):
            setattr(policy, key, checkpoint[key])
        torch.set_rng_state(checkpoint["torch_rng_state"])
        if policy.device.type == "cuda" and checkpoint["cuda_rng_state"] is not None:
            torch.cuda.set_rng_state(checkpoint["cuda_rng_state"], policy.device)
        return policy, checkpoint["metadata"]


def _validate_seed_list(values: Sequence[int], label: str) -> list[int]:
    validated: list[int] = []
    for item in values:
        if isinstance(item, bool) or not isinstance(item, int) or item < 0:
            raise ValueError(f"{label} must contain non-negative integer seeds")
        validated.append(item)
    return validated


def calibrate_initial_observations(
    policy: BCPPOPolicy,
    env_factory: Callable[[], Any],
    *,
    seeds: Sequence[int],
    held_out_seeds: Sequence[int] = (),
) -> dict[str, Any]:
    """Calibrate running observation moments using independent training-seed resets only."""
    if policy.normalizer.frozen:
        raise RuntimeError("cannot calibrate a frozen observation normalizer")
    train_seeds = _validate_seed_list(seeds, "seeds")
    if not train_seeds:
        raise ValueError("calibration seeds must be nonempty")
    if len(set(train_seeds)) != len(train_seeds):
        raise ValueError("calibration seeds must be unique")
    held_out = set(_validate_seed_list(held_out_seeds, "held_out_seeds"))
    overlap = sorted(set(train_seeds) & held_out)
    if overlap:
        raise ValueError(f"calibration seeds must be disjoint from held-out seeds: {overlap}")

    samples: list[np.ndarray] = []
    with env_factory() as env:
        for seed in train_seeds:
            observation, _ = env.reset(seed=seed)
            vector = np.asarray(observation["privileged"], dtype=np.float64)
            if vector.shape != (policy.observation_dim,) or not np.isfinite(vector).all():
                raise ValueError(
                    f"calibration reset seed {seed} produced invalid privileged vector shape {vector.shape}"
                )
            samples.append(vector)
    batch = np.stack(samples, axis=0)
    batch_tensor = torch.as_tensor(batch, dtype=torch.float32)
    pre_max_abs_z = (
        float(policy.normalizer.z_scores(batch_tensor).abs().max())
        if policy.normalizer.count > 0
        else None
    )
    policy.fit_observations(batch)
    post_max_abs_z = float(policy.normalizer.z_scores(batch_tensor).abs().max())
    sample_std = policy.normalizer.sample_std()
    return {
        "seeds": train_seeds,
        "seed_count": len(train_seeds),
        "held_out_seed_count": len(held_out),
        "normalizer_count": policy.normalizer.count,
        "normalizer_revision": policy.normalizer.revision,
        "pre_calibration_max_abs_z": pre_max_abs_z,
        "post_calibration_max_abs_z": post_max_abs_z,
        "min_std": float(sample_std.min()),
        "max_std": float(sample_std.max()),
        "zero_variance_dims": int((sample_std == 0).sum()),
    }
