"""Run the unchanged task-plugin evaluation lifecycle without ROS or motion stepping."""

from __future__ import annotations

import time

import mujoco
from robot_contracts.io import canonical_sha256

from robot_backend_sim.common.config.motion_config import load_control_config
from robot_backend_sim.common.config.stream_config import load_stream_config
from robot_backend_sim.common.control.control import ControlSession
from robot_backend_sim.common.rl_env.environment import RLEnv, StepOutcome
from robot_backend_sim.common.tasks.registry import create_task_plugin


class TaskEvaluator:
    """Observe every physical tick using the same plugin as the ROS backend.

    The control session supplies the real lease/context and prepare/start
    invariants. RLEnv alone steps physics; this session never steps or writes
    a second actuator reference.
    """

    def __init__(self, env: RLEnv, backend) -> None:
        self.env = env
        self.backend = backend
        self.plugin = create_task_plugin(
            env.scene.config.robot.assembly, backend.robot.task_type,
            task_path=backend.task_path, task_mode="inference", scene_config=env.scene.config,
        )
        self.plugin.bind_scene(env.scene)
        self.collection_phase: str | None = None
        self.collection_phase_events: list[dict[str, str | int]] = []
        self.targets = {
            name: (int(env.scene.model.geom(geom).id), int(mujoco.mjtObj.mjOBJ_GEOM))
            for name, geom in self.plugin.segmentation_geoms(env.scene.model).items()
        }

    @property
    def state(self):
        return self.plugin.state

    def start(self, *, seed: int, episode_id: str) -> None:
        """Prepare and start actual evaluation, rather than ticking an IDLE task."""
        self.plugin.reset("RL_EPISODE_RESET")
        control = load_control_config(self.backend.control_path)
        self.controller = ControlSession(
            self.env.scene, self.env.io, control,
            stream_config=load_stream_config(self.backend.stream_path),
            initial_positions=self.env.io.measure().positions,
        )
        self.context = self.controller.context.model_copy(update={"episode_id": episode_id, "control_epoch": 1})
        now = time.monotonic_ns()
        self.lease = self.controller.acquire(self.context, "rl-teacher", 10_000_000_000, now)
        self._renewed_ns = now
        digest = canonical_sha256({"episode_id": episode_id, "seed": seed})
        snapshot = self.plugin.prepare_snapshot(
            scene=self.env.scene, controller=self.controller, context=self.context,
            lease_id=self.lease, request_id=f"prepare-{episode_id}", content_digest=digest,
            episode_id=episode_id, seed=seed, capture_seq=0, sim_time_ns=0,
            now=now, reset_seed=seed,
        )
        plan = self.plugin.build_plan(
            snapshot, model=self.env.scene.model, profile=self.env.profile,
            control_config=control, kinematics_config=None, deadline=time.monotonic() + 10,
        )
        prepared = self.plugin.commit_prepare(
            scene=self.env.scene, controller=self.controller, snapshot=snapshot, plan=plan,
            request_id=f"prepare-{episode_id}", content_digest=digest,
            context=self.context, lease_id=self.lease, now=time.monotonic_ns(),
        )
        self.plugin.start(
            controller=self.controller, context=self.context, lease_id=self.lease,
            request_id=f"start-{episode_id}", content_digest=digest,
            plan_digest=prepared.plan_digest, task_epoch=prepared.task_epoch,
            episode_id=episode_id, sim_time_ns=0, wall_ns=time.monotonic_ns(), command_id="",
        )

        # This capability is optional: tasks with no physical phase evidence
        # remain ineligible rather than borrowing the scripted Teacher phases.
        factory = getattr(self.plugin, "collection_phase_tracker", None)
        self._phase_tracker = None
        self.collection_phase = None
        self.collection_phase_events.clear()
        if factory is not None:
            initial = self.plugin.capture_observation(self.env.scene)
            self._phase_tracker = factory(initial)
            self._record_phase(self._phase_tracker.phase, self.env.task_observation.measurement.sim_time_ns)

    def _record_phase(self, phase: str, sim_time_ns: int) -> None:
        if phase != self.collection_phase:
            self.collection_phase = phase
            self.collection_phase_events.append({"phase": phase, "sim_time_ns": sim_time_ns})

    def tick(self) -> None:
        """Capture and tick at the original physical rate, preserving evaluator semantics."""
        now = time.monotonic_ns()
        if now - self._renewed_ns >= 1_000_000_000:
            self.controller.renew(self.context, self.lease, 10_000_000_000, now)
            self._renewed_ns = now
        observation = self.plugin.capture_observation(self.env.scene)
        state = self.plugin.tick(observation, now)
        if self._phase_tracker is not None and state.phase in {"RUNNING", "SUCCEEDED"}:
            self._record_phase(self._phase_tracker(observation, state), state.sample_time_ns)

    def transition(self, previous, current, action) -> StepOutcome:
        """Preserve sparse recorded-success rewards and original terminal facts."""
        del previous, current, action
        state = self.state
        return StepOutcome(float(state.succeeded), state.terminal)
