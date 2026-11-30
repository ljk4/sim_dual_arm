"""Teleoperation segments over the same bounded follower and episode recorder."""

from __future__ import annotations

import copy
import time

import numpy as np
from robot_contracts.episodes import (
    RuntimeOutcome,
    RuntimeResult,
    TaskOutcome,
    TaskResult,
)
from robot_contracts.models import ContractError
from robot_teleop.config import TeleopSettings
from robot_teleop.controller import TeleopController

from dual_arm_runtime.chunk_stream import ContinuousStreamRunner
from dual_arm_runtime.runtime_config import control_limits, follower_limits
from dual_arm_runtime.simulation.options import MAX_CHUNKS, STREAM_CHUNK_SIZE
from dual_arm_runtime.target_source import Prediction


class TeleopPaused(Exception):
    """The independent safety worker is stopping this command segment."""


class TeleopTargetSource:
    """Generate absolute targets on the existing 50 ms action grid.

    Each submission selects two future points.  A speculative horizon is used
    only to satisfy the common source contract; only the selected two steps
    advance the persistent virtual target.
    """

    chunk_size = STREAM_CHUNK_SIZE
    max_chunks = MAX_CHUNKS
    predict_deadline_s = 1.0
    poll_interval_s = 0.005
    termination_mode = "teleop"
    prefetch_lead_ns = 200_000_000

    def __init__(self, runner: object, adapter: object) -> None:
        self.runner, self.adapter = runner, adapter
        configuration = runner.configuration
        options = configuration.recipe.teleop
        self.action_period_ns = options.action_period_ns
        self.target_count = configuration.recipe.follower.target_count
        self.initial_lead_ns = options.initial_lead_ns
        self.total_sim_deadline_ns = options.task_sim_budget_ns
        self.total_wall_deadline_s = options.total_wall_deadline_s
        self.controller = TeleopController(
            TeleopSettings(**configuration.teleop_settings),
            configuration.profile,
            control_limits(configuration),
        )
        self._started = False

    def begin(self, context: object, episode_id: str, task_id: str) -> None:
        return None

    def predict(
        self, observation: object, chunk_index: int, request_id: str, *, handoff_time_ns: int = 0
    ) -> Prediction:
        if self.adapter.pause.is_set():
            raise TeleopPaused()
        measured = tuple(observation.state.payload.joints.position)
        initializing = not self._started
        if not self._started:
            self.controller.reset(measured)
            if self.adapter.gripper_targets is not None:
                self.controller.gripper_targets = dict(self.adapter.gripper_targets)
            self._started = True
        if getattr(self, "anchor", None) is not None:
            self.controller.q = np.array(self.anchor.reference.positions, dtype=float)
            self.controller.v = np.array(self.anchor.reference.velocities, dtype=float)
            if initializing and self.adapter.gripper_targets is None:
                self.controller.gripper_targets = {
                    name: float(self.controller.q[index])
                    for name, index in self.controller.grippers.items()
                }
        state, arm, speed, gripper = self.adapter.motion()
        if not state.enabled:
            raise TeleopPaused()
        times = tuple((index + 1) * self.action_period_ns for index in range(self.chunk_size))
        selected = [
            index
            for index, relative in enumerate(times)
            if observation.stamp_ns + relative > handoff_time_ns
        ][: self.target_count]
        if len(selected) != self.target_count:
            raise ContractError("INSUFFICIENT_HORIZON")
        speculative = copy.deepcopy(self.controller)
        positions = []
        for index in range(self.chunk_size):
            if index < selected[0]:
                positions.append(tuple(float(value) for value in speculative.q))
                continue
            if index > selected[-1]:
                positions.append(positions[-1])
                continue
            command = speculative.step(
                measured,
                state.twist,
                arm,
                fine=state.fine,
                speed_scale=speed,
                gripper_toggle=gripper and index == selected[0],
            )
            positions.append(command.positions)
            if index == selected[-1]:
                self.controller = copy.deepcopy(speculative)
                if command.constrained or command.singular_value < 0.01:
                    self.adapter.rumble(0.08, 0.1)
        return Prediction(
            context=observation.context,
            observation_id=observation.observation_id,
            joint_names=self.runner.configuration.profile.joint_names,
            times_from_observation_ns=times,
            positions=tuple(positions),
            target_count=self.chunk_size,
        )

    def task_terminal(self) -> tuple:
        return "", "", None

    def finish(self) -> None:
        return None


class TeleopStreamRunner(ContinuousStreamRunner):
    def _kind(self) -> str:
        return "teleop_gamepad"

    def _check_stop(self) -> None:
        if self.source.adapter.pause.is_set():
            raise TeleopPaused()
        super()._check_stop()

    def _acquire_chunk_prediction(
        self, chunk_index, anchor, first_observation, simulation_deadline
    ):
        self.source.anchor = anchor
        return super()._acquire_chunk_prediction(
            chunk_index, anchor, first_observation, simulation_deadline
        )

    def _run_chunk(self, chunk_index, observation, anchor, prediction):
        previous = self.chunks
        super()._run_chunk(chunk_index, observation, anchor, prediction)
        if self.chunks > previous:
            with self.source.adapter.lock:
                self.source.adapter.gripper_targets = dict(self.source.controller.gripper_targets)


def run_teleop(runner: object, episode_id: str, context: object, task_id: str) -> None:
    """Run one user-started episode; a Deadman pause keeps its lease and recorder."""
    adapter = runner.io.teleop
    options = runner.configuration.recipe.teleop
    deadline = time.monotonic() + options.total_wall_deadline_s
    segment = 0
    try:
        while not runner.stop_requested.is_set():
            if time.monotonic() > deadline:
                raise ContractError("TELEOP_WALL_TIMEOUT")
            if adapter.discard_requested:
                raise ContractError("TELEOP_ESTOP" if adapter.state.estop else "TELEOP_DISCARDED")
            if adapter.stop_error:
                raise ContractError("TELEOP_STOP_FAILED", adapter.stop_error)
            if adapter.finish_requested:
                runner.task_result = TaskResult(TaskOutcome.SUCCEEDED, "TASK_SUCCEEDED")
                runner.managed_runtime = RuntimeResult(RuntimeOutcome.STOPPED, "TASK_SUCCEEDED")
                break
            if not adapter.begin_segment():
                runner.stop_requested.wait(0.05)
                continue
            segment += 1
            source = TeleopTargetSource(runner, adapter)
            stream = TeleopStreamRunner(
                runner.configuration,
                context,
                episode_id,
                task_id,
                runner.io,
                runner.control,
                source,
                follower_limits(runner.configuration, control_limits(runner.configuration)),
                stop_requested=runner.stop_requested,
                log=runner.log,
            )
            stream.command_id = f"{episode_id}-teleop-{segment}"
            stream.command_seq = segment
            runner.register_command(stream.command_id)
            try:
                stream.run()
            except TeleopPaused:
                pass
            finally:
                with adapter.lock:
                    adapter.request_pause("TELEOP_SEGMENT_END")
                if not adapter.stopped.wait(runner.configuration.recipe.control.stop_timeout_s):
                    raise ContractError("TELEOP_STOP_TIMEOUT")
                # A submit already in flight can be acknowledged after the watchdog
                # Stop. Fence it with a second real Stop after the submit worker exits.
                runner.control.stop_episode(adapter.pause_reason or "TELEOP_SEGMENT_END")
                runner.io.wait_stop_settled(
                    runner.sent_command_ids, runner.configuration.recipe.control.stop_timeout_s
                )
                adapter.end_segment()
                source.finish()
            if adapter.pause_reason in {"JOY_TIMEOUT", "INVALID_JOY", "ARM_SWITCH"}:
                with adapter.lock:
                    adapter.input.invalidate()
    finally:
        with adapter.lock:
            adapter.request_pause("TELEOP_EPISODE_END")
        if not adapter.stopped.wait(runner.configuration.recipe.control.stop_timeout_s):
            runner.append_fault("TELEOP_STOP_TIMEOUT")
