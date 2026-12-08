"""Gymnasium lifecycle over the existing physical scene and servo I/O."""

from __future__ import annotations

import math
from collections.abc import Callable, Mapping
from dataclasses import dataclass, field
from pathlib import Path
from typing import TYPE_CHECKING, Any

import gymnasium as gym
import mujoco
import numpy as np
from gymnasium import spaces
from robot_contracts.capture_clock import CaptureClock
from robot_contracts.models import RobotProfile
from robot_contracts.validation import read_unique_yaml

from robot_backend_sim.common.config.scene_loader import SceneConfigLike, load_scene_config_for
from robot_backend_sim.common.physics.robot_adapters import build_io_for, build_scene_for
from robot_backend_sim.common.physics.robot_io import validate_targets
from robot_backend_sim.common.rl_env.observation import TaskObservation, capture_task_observation

if TYPE_CHECKING:
    from robot_backend_sim.common.config.backend_config import BackendConfig
    from robot_backend_sim.common.rl_env.task_evaluation import TaskEvaluator


@dataclass(frozen=True, slots=True)
class StepOutcome:
    """Task-owned reward/termination; the common environment invents no success."""

    reward: float = 0.0
    terminated: bool = False
    info: Mapping[str, Any] = field(default_factory=dict)


class RLEnv(gym.Env):
    """Absolute-SI actions with optional RGB and explicit task-owned rewards.

    Each instance owns its model, data and servo history. The task callback
    receives the exact observation used by the actor/critic. Existing task
    evaluators and their lifecycle remain owned by their task plugins.
    """

    metadata = {"render_modes": ["rgb_array"]}

    def __init__(
        self,
        scene_config: Any,
        profile: RobotProfile,
        *,
        control_hz: float,
        max_episode_steps: int,
        transition: Callable[[TaskObservation, TaskObservation, np.ndarray], StepOutcome] | None = None,
        render_mode: str | None = None,
        task_text: str = "",
        visibility_targets: Mapping[str, tuple[int, int]] | None = None,
        physics_observer: Callable[[], None] | None = None,
    ) -> None:
        if not math.isfinite(control_hz) or control_hz <= 0 or max_episode_steps <= 0:
            raise ValueError("control_hz and max_episode_steps must be positive")
        if render_mode not in (None, "rgb_array"):
            raise ValueError("render_mode must be None or rgb_array")
        self.scene = build_scene_for(scene_config)
        self.io = build_io_for(self.scene, profile)
        self.profile = profile
        self.control_hz = control_hz
        self.max_episode_steps = max_episode_steps
        self.render_mode = render_mode
        self.task_text = task_text
        self._done = True
        self.configure_task(
            transition=transition,
            physics_observer=physics_observer,
            visibility_targets=visibility_targets,
        )
        self._renderer = None
        self._images: Mapping[str, np.ndarray] = {}
        self._visibility: dict[str, dict[str, int]] = {}
        self._step_ns = round(float(self.scene.model.opt.timestep) * 1e9)
        if control_hz * self._step_ns > 1e9:
            raise ValueError("control rate exceeds the physical step rate")
        self._episode_count = 0
        self._steps = 0
        self._physics_steps = 0
        self._observation: TaskObservation | None = None
        joints = profile.joints
        self.action_space = spaces.Box(
            np.asarray([j.minimum for j in joints]),
            np.asarray([j.maximum for j in joints]),
            dtype=np.float64,
        )
        # Shape comes from the actual semantic objects and chains, never a task name.
        initial = capture_task_observation(self.scene, self.io, 0)
        def unbounded(n: int) -> spaces.Box:
            return spaces.Box(-np.inf, np.inf, shape=(n,), dtype=np.float64)
        observation_spaces = {
            "state": unbounded(len(joints)),
            "velocity": unbounded(len(joints)),
            "privileged": unbounded(initial.privileged_vector().size),
        }
        if render_mode:
            observation_spaces["images"] = spaces.Dict({
                camera.name: spaces.Box(0, 255, (camera.height, camera.width, 3), dtype=np.uint8)
                for camera in profile.cameras
            })
        self.observation_space = spaces.Dict(observation_spaces)

    def configure_task(
        self,
        *,
        transition: Callable[[TaskObservation, TaskObservation, np.ndarray], StepOutcome] | None,
        physics_observer: Callable[[], None] | None,
        visibility_targets: Mapping[str, tuple[int, int]] | None = None,
    ) -> None:
        """Install task hooks before reset, so frame zero uses the same visibility targets."""
        if not self._done:
            raise RuntimeError("configure task hooks between episodes, before reset")
        self._transition = transition
        self.physics_observer = physics_observer
        self._visibility_targets = None if visibility_targets is None else dict(visibility_targets)

    @property
    def task_observation(self) -> TaskObservation:
        """Return the current immutable task facts, after reset or step."""
        if self._observation is None:
            raise RuntimeError("reset must precede observation access")
        return self._observation

    def reset(self, *, seed: int | None = None, options: dict | None = None):
        """Restore nominal physics and let the scene apply its seeded DR."""
        super().reset(seed=seed)
        options = {} if options is None else options
        if set(options) - {"object_offsets"}:
            raise ValueError("supported reset option: object_offsets (world xyz and rotvec SI)")
        self._seed = int(seed if seed is not None else self.np_random.integers(0, 2**31))
        self.scene.reset(self._seed)
        for name, offset in options.get("object_offsets", {}).items():
            vector = np.asarray(offset, dtype=np.float64)
            if name not in self.scene.object_free_joint_qpos or vector.shape != (6,) or not np.isfinite(vector).all():
                raise ValueError("object offset requires a declared object and six finite SI values")
            address = self.scene.object_free_joint_qpos[name]
            self.scene.data.qpos[address:address + 3] += vector[:3]
            angle = float(np.linalg.norm(vector[3:]))
            if angle > 0:
                delta = np.empty(4)
                result = np.empty(4)
                mujoco.mju_axisAngle2Quat(delta, vector[3:] / angle, angle)
                mujoco.mju_mulQuat(result, delta, self.scene.data.qpos[address + 3:address + 7])
                self.scene.data.qpos[address + 3:address + 7] = result
        mujoco.mj_forward(self.scene.model, self.scene.data)
        self._episode_count += 1
        self._episode_id = f"{self._seed}:{self._episode_count}"
        self._steps = self._physics_steps = 0
        self._capture_clock = CaptureClock(self.control_hz)
        self._done = False
        self._observation = capture_task_observation(self.scene, self.io, 0)
        return self._observe(), self._info()

    def step(self, action: np.ndarray):
        """Advance to the first physical tick due on the shared capture clock."""
        if self._done:
            raise RuntimeError("reset is required before stepping a finished episode")
        targets = validate_targets(action, self.profile.joints)
        previous = self.task_observation
        self._steps += 1
        while not self._capture_clock.due(self._physics_steps * self._step_ns):
            self.io.apply_targets(targets)
            mujoco.mj_step(self.scene.model, self.scene.data)
            self._physics_steps += 1
            self.scene.data.time = self._physics_steps * self._step_ns / 1e9
            mujoco.mj_forward(self.scene.model, self.scene.data)
            if self.physics_observer is not None:
                self.physics_observer()
        self._capture_clock.advance(self._physics_steps * self._step_ns)
        self._observation = capture_task_observation(self.scene, self.io, self._steps)
        outcome = (
            StepOutcome() if self._transition is None
            else self._transition(previous, self.task_observation, np.asarray(targets))
        )
        if not math.isfinite(outcome.reward):
            raise ValueError("task reward must be finite")
        truncated = self._steps >= self.max_episode_steps
        self._done = outcome.terminated or truncated
        observation = self._observe()
        info = {**dict(outcome.info), **self._info()}
        return observation, float(outcome.reward), bool(outcome.terminated), truncated, info

    def _info(self) -> dict[str, Any]:
        return {
            "seed": self._seed,
            "episode_id": self._episode_id,
            "step": self._steps,
            "sim_time_ns": self.task_observation.measurement.sim_time_ns,
            "sample_time_ns": round(self._steps * 1e9 / self.control_hz),
            "visibility": {camera: dict(objects) for camera, objects in self._visibility.items()},
        }

    def _observe(self) -> dict[str, Any]:
        facts = self.task_observation
        self._observed_positions = np.asarray(
            self.scene.capture_positions(facts.measurement.positions, self._steps), dtype=np.float64,
        )
        result = {
            "state": self._observed_positions.copy(),
            "velocity": np.asarray(facts.measurement.velocities, dtype=np.float64),
            "privileged": facts.privileged_vector(),
        }
        if self.render_mode:
            result["images"] = dict(self.render())
        return result

    def deployment_observation(self) -> dict[str, Any]:
        """Expose only RGB, joint positions and language, without privileged truth."""
        return {
            "state": self._observed_positions.copy(),
            "images": {name: image.copy() for name, image in self._images.items()},
            "task_text": self.task_text,
        }

    def set_external_wrenches(self, wrenches: Mapping[str, tuple[float, ...]]) -> None:
        """Replace world-frame [force N, torque Nm] on declared task objects.

        An empty mapping clears the disturbance. Scene reset also clears it.
        The caller supplies its measured or explicitly chosen perturbations.
        """
        validated = []
        for name, wrench in wrenches.items():
            value = np.asarray(wrench, dtype=np.float64)
            if name not in self.scene.contact_object_names or value.shape != (6,) or not np.isfinite(value).all():
                raise ValueError("wrench requires a declared object and six finite SI values")
            validated.append((self.scene.model.body(name).id, value))
        self.scene.data.xfrc_applied[:] = 0.0
        for body_id, value in validated:
            self.scene.data.xfrc_applied[body_id] = value

    def render(self) -> Mapping[str, np.ndarray]:
        """Render the current capture through the existing background compositor."""
        if self.render_mode is None:
            raise RuntimeError("RGB rendering was not enabled")
        from robot_backend_sim.common.render.rendering import SceneRenderer, capture_snapshot

        if self._renderer is None:
            camera = self.profile.cameras[0]
            self._renderer = SceneRenderer(
                self.scene.model, self.io.camera_names, width=camera.width, height=camera.height,
                background=self.scene.render_background,
            )
        snapshot = capture_snapshot(
            self.scene.model, self.scene.data, background_seed=self.scene.background_seed,
        )
        self._images, self._visibility = self._renderer.render_capture(snapshot, self._visibility_targets)
        return self._images

    def close(self) -> None:
        """Release this environment's renderer only."""
        if self._renderer is not None:
            self._renderer.close()
            self._renderer = None


def configured_scene_for(
    backend: BackendConfig,
    *,
    dr_profile: Path | None = None,
    background_config: Path | None = None,
) -> SceneConfigLike:
    """Load the same scene and DR recipe for training, evaluation and collection."""
    scene = load_scene_config_for(backend.scene_path)
    if dr_profile is not None:
        dr = type(scene.domain_randomization).model_validate(read_unique_yaml(dr_profile))
        textures = tuple(str((dr_profile.parent / value).resolve()) for value in dr.visual.table_textures)
        dr = dr.model_copy(update={"visual": dr.visual.model_copy(update={"table_textures": textures})})
        scene = scene.model_copy(update={"domain_randomization": dr})
    if background_config is not None:
        from robot_backend_sim.common.render.background import BackgroundConfig

        document = read_unique_yaml(background_config)
        background = BackgroundConfig.model_validate(document)
        views = {
            name: view.model_copy(update={
                "image": str((background_config.parent / view.image).resolve()),
                "image_pool": tuple(str((background_config.parent / value).resolve()) for value in view.image_pool),
            }) for name, view in background.views.items()
        }
        # Capture uses composition without writing masks into another run's directory.
        scene = scene.model_copy(update={"background": background.model_copy(update={"views": views, "mask_directory": None})})
    return scene


def start_without_repositioning(env: RLEnv, evaluator: TaskEvaluator, *, seed: int, episode_id: str) -> None:
    """Reject a task start that would invalidate the already rendered frame zero."""
    initial_qpos = env.scene.data.qpos.copy()
    evaluator.start(seed=seed, episode_id=episode_id)
    if not np.array_equal(initial_qpos, env.scene.data.qpos):
        raise RuntimeError("task start changed qpos after rendering frame zero")
