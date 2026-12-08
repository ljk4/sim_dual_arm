"""Lightweight spawn-safe simulation factories without learning imports."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np
from robot_contracts.profiles import load_profile

from robot_backend_sim.common.config.backend_config import load_backend_config
from robot_backend_sim.common.config.scene_loader import load_scene_config_for
from robot_backend_sim.common.rl_env import RLEnv, StepOutcome
from robot_backend_sim.common.rl_env.ik import CartesianActionWrapper, CartesianBounds


def mechanism_reward(previous, current, action) -> StepOutcome:
    """Exercise PPO with a motion penalty; never assert task completion."""
    del current
    error = action - np.asarray(previous.measurement.positions)
    return StepOutcome(reward=-float(np.square(error).sum()))


@dataclass(frozen=True, slots=True)
class EnvironmentFactory:
    """Spawn-safe factory; each worker compiles and owns its physical scene."""

    backend_recipe: Path
    max_episode_steps: int
    bounds: CartesianBounds

    def physical(self) -> RLEnv:
        """Resolve existing recipes in memory without generated intermediate files."""
        backend = load_backend_config(self.backend_recipe)
        profile = load_profile(backend.profile_path, backend.schemas_path)
        return RLEnv(
            load_scene_config_for(backend.scene_path), profile,
            control_hz=backend.run.capture_hz, max_episode_steps=self.max_episode_steps,
            transition=mechanism_reward,
        )

    def __call__(self):
        return CartesianActionWrapper(self.physical(), self.bounds)
