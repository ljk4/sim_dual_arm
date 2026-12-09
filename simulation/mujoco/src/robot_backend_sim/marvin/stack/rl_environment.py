"""Stack RL environment and reward based on measured task evidence."""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

import gymnasium as gym
import numpy as np
from gymnasium import spaces
from robot_contracts.profiles import load_profile
from robot_contracts.task_state import TaskState

from robot_backend_sim.common.config.backend_config import load_backend_config
from robot_backend_sim.common.rl_env.action_reference import (
    MEASURED_POSITION,
    PREVIOUS_COMMAND,
    make_cartesian_ik,
    privileged_feature_specs,
    privileged_input,
    reset_cartesian_ik,
)
from robot_backend_sim.common.rl_env.environment import (
    RLEnv,
    configured_scene_for,
    start_without_repositioning,
)
from robot_backend_sim.common.rl_env.ik import CartesianAntiWindup, CartesianBounds
from robot_backend_sim.common.rl_env.task_evaluation import TaskEvaluator
from robot_backend_sim.marvin.stack.config import StackTaskConfig
from robot_backend_sim.marvin.stack.evaluator import TaskObservation

STACK_ACTIVE_SIDES = ("right",)
STACK_ANTI_WINDUP = CartesianAntiWindup(translation_m=0.050, rotation_rad=0.15)
_SUPPORT = (
    "source_on_target_height",
    "source_xy_inside_target",
    "source_target_vertical_contact",
    "target_on_table",
    "source_not_on_table",
)


class StackReward:
    """Four measured subgoals with continuous, signed within-stage progress."""

    def __init__(self, config: StackTaskConfig, initial: TaskObservation) -> None:
        self._config = config
        self._source_z = initial.source.center[2]
        self._stage = 0
        self._level = 0.25
        self._anchor = 0.0
        self._events: set[str] = set()
        self._origin_error = self._error(initial, holding=False)
        self._potential = 0.0

    def _error(self, obs: TaskObservation, *, holding: bool) -> float:
        source, target = obs.source.center, obs.target.center
        if self._stage == 0:
            radius = (
                math.hypot(*self._config.source_half_extents_m)
                + self._config.gates.gripper_position_tolerance_m
            )
            return max(0.0, obs.right_tcp_to_source_m - radius)
        if self._stage == 1:
            required = self._config.gates.lift_height_m
            height = source[2] - self._source_z if holding else 0.0
            return max(0.0, required - height)
        if self._stage == 2:
            # Euclidean distance leaves room for signed progress before the
            # evaluator confirms the target-local support footprint. A cube
            # drifting unheld cannot accrue positive carrying progress.
            distance = math.dist(source[:2], target[:2])
            error = max(0.0, distance - self._config.gates.place_xy_tolerance_m)
            return error if holding else max(self._origin_error, error)
        z_goal = target[2] + self._config.source_half_extents_m[2] + self._config.target_half_extents_m[2]
        height_error = max(0.0, abs(source[2] - z_goal) - self._config.success.support_height_tolerance_m)
        xy_error = max(
            0.0, math.dist(source[:2], target[:2]) - self._config.gates.place_xy_tolerance_m
        )
        return math.hypot(xy_error, height_error)

    def step(self, obs: TaskObservation, state: TaskState, measured_phase: str | None) -> tuple[dict[str, float], list[str]]:
        gates, success = self._config.gates, self._config.success
        holding = (
            obs.right_finger_source_contacts >= 2
            and obs.right_finger_source_min_force_n >= gates.hold_min_force_n
        )
        conditions = {item["name"]: item["passed"] for item in state.metric("conditions", ())}
        grasped = holding and obs.right_finger_source_max_speed_m_s <= gates.finger_max_speed_m_s
        lifted = (
            holding
            and obs.source.center[2] - self._source_z >= gates.lift_height_m
            and obs.source_table_normal_force_n <= success.max_source_table_normal_force_n
        )
        supported = all(conditions.get(name, False) for name in _SUPPORT)
        released = (
            supported
            and obs.finger_contact_count == 0 and obs.right_finger_source_contacts == 0
            and obs.right_gripper_opening_m >= gates.release_opening_m
        )
        fresh: list[str] = []
        # A prerequisite must already have physical evidence; never repeat an award.
        for name, measured, prerequisite in (
            ("grip", grasped, None), ("lift", lifted, "grip"),
            ("support", supported, "lift"), ("release", released, "support"),
        ):
            if measured and name not in self._events and (
                prerequisite is None or prerequisite in self._events
            ):
                self._events.add(name)
                fresh.append(name)

        old_phi = self._potential
        error = self._error(obs, holding=holding)
        denominator = max(self._origin_error, success.support_height_tolerance_m)
        progress = (self._origin_error - error) / denominator
        self._potential = float(np.clip(self._anchor + self._level * progress, 0, (self._stage + 1) / 4))
        next_stage = self._stage
        if self._stage == 0 and "grip" in self._events:
            next_stage = 1
        elif self._stage == 1 and "lift" in self._events:
            next_stage = 2
        elif self._stage == 2 and (
            measured_phase in {"lower", "open", "retreat", "stable"}
            or (holding and conditions.get("source_xy_inside_target", False))
        ):
            next_stage = 3
        if next_stage != self._stage:
            # Measure the old stage at this observation and carry its exact value
            # forward. Re-anchoring the next stage itself adds no reward.
            self._stage = next_stage
            self._anchor = self._potential
            self._level = (self._stage + 1) / 4 - self._anchor
            self._origin_error = self._error(obs, holding=holding)

        breakdown = {
            "task": 1.0 if state.succeeded else -1.0 if state.terminal else 0.0,
            "potential": 2.0 * (self._potential - old_phi),
            "milestone": 0.15 * len(fresh),
            "action_penalty": 0.0,  # Filled only when an actual latent action exists.
            "phi": self._potential,
        }
        return breakdown, fresh


class StackAbsoluteEnv(RLEnv):
    """Original evaluator/absolute-SI plant with optional training-only rewards."""

    def __init__(self, factory: StackEnvironmentFactory, *, shaping: bool) -> None:
        backend = load_backend_config(factory.backend_recipe)
        if backend.robot.task_type != "stack":
            raise ValueError("StackEnvironmentFactory requires the Stack task recipe")
        profile = load_profile(backend.profile_path, backend.schemas_path)
        super().__init__(
            configured_scene_for(backend, dr_profile=factory.dr_profile), profile,
            control_hz=backend.run.capture_hz, max_episode_steps=factory.max_episode_steps,
        )
        self.evaluator = TaskEvaluator(self, backend)
        self.configure_task(
            transition=self.evaluator.transition,
            physics_observer=self.evaluator.tick,
        )
        self._shaping_enabled = shaping

    def reset(self, *, seed: int | None = None, options: dict | None = None):
        observation, info = super().reset(seed=seed, options=options)
        start_without_repositioning(self, self.evaluator, seed=info["seed"], episode_id=info["episode_id"])
        if self._shaping_enabled:
            self._reward = StackReward(
                self.evaluator.plugin.config, self.evaluator.plugin.capture_observation(self.scene)
            )
        return observation, {**info, "collection_phase": self.evaluator.collection_phase}

    def step(self, action: np.ndarray):
        observation, reward, terminated, truncated, info = super().step(action)
        state = self.evaluator.state
        phase = self.evaluator.collection_phase
        info = {
            **info, "collection_phase": phase, "task_succeeded": state.succeeded,
            "task_terminal": state.terminal, "task_failure_reason": state.failure_reason,
        }
        if self._shaping_enabled:
            measured = self.evaluator.plugin.capture_observation(self.scene)
            breakdown, new_events = self._reward.step(measured, state, phase)
            reward = breakdown["task"] + breakdown["potential"] + breakdown["milestone"]
            info = {**info, "reward_breakdown": breakdown, "reward_events": ",".join(new_events)}
        return observation, reward, terminated, truncated, info


class _StackPolicyEnv(gym.ActionWrapper):
    def __init__(
        self,
        env: StackAbsoluteEnv,
        bounds: CartesianBounds,
        action_reference: str,
        *,
        observe_active_sides_only: bool = True,
    ) -> None:
        super().__init__(env)
        self.action_reference = action_reference
        self.observe_active_sides_only = observe_active_sides_only
        self.ik = make_cartesian_ik(
            env, bounds, action_reference, active_sides=STACK_ACTIVE_SIDES,
            anti_windup=STACK_ANTI_WINDUP if action_reference == PREVIOUS_COMMAND else None,
        )
        self.feature_specs = privileged_feature_specs(
            env,
            action_reference,
            active_sides=STACK_ACTIVE_SIDES,
            active_sides_only=observe_active_sides_only,
        )
        self.action_space = spaces.Box(-1.0, 1.0, (self.ik.action_dim,), dtype=np.float64)
        observation_fields = dict(env.observation_space.spaces)
        observation_fields["privileged"] = spaces.Box(
            -np.inf, np.inf, (len(self.feature_specs),), dtype=np.float64
        )
        self.observation_space = spaces.Dict(observation_fields)

    def _policy_observation(self, observation: dict) -> dict:
        if self.action_reference == PREVIOUS_COMMAND or self.observe_active_sides_only:
            return {
                **observation,
                "privileged": privileged_input(
                    self.ik, active_sides_only=self.observe_active_sides_only
                ),
            }
        return observation

    def reset(self, *, seed: int | None = None, options: dict | None = None):
        observation, info = self.env.reset(seed=seed, options=options)
        reset_cartesian_ik(self.ik)
        return self._policy_observation(observation), info

    def action(self, action: np.ndarray) -> np.ndarray:
        return self.ik.absolute_action(action)

    def step(self, action: np.ndarray):
        absolute = self.action(action)
        observation, reward, terminated, truncated, info = self.env.step(absolute)
        penalty = -1e-4 * float(np.mean(np.square(action)))
        return self._policy_observation(observation), reward + penalty, terminated, truncated, {
            **info,
            "reward_breakdown": {**info["reward_breakdown"], "action_penalty": penalty},
            "absolute_action": absolute,
        }


@dataclass(frozen=True, slots=True)
class StackEnvironmentFactory:
    """Spawn-safe factory that shares the collector's scene and DR resolver."""

    backend_recipe: Path
    max_episode_steps: int
    bounds: CartesianBounds
    dr_profile: Path | None = None
    action_reference: str = MEASURED_POSITION
    observe_active_sides_only: bool = True

    def raw(self, *, shaping: bool = False) -> StackAbsoluteEnv:
        return StackAbsoluteEnv(self, shaping=shaping)

    def __call__(self) -> gym.Env:
        return _StackPolicyEnv(
            self.raw(shaping=True),
            self.bounds,
            self.action_reference,
            observe_active_sides_only=self.observe_active_sides_only,
        )
