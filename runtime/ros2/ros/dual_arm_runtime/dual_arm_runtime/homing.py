"""Run a bounded return over the normal leased follower stream."""

from __future__ import annotations

import math
import time
import uuid
from collections.abc import Sequence
from typing import TYPE_CHECKING

from robot_contracts.action_chunks import ChunkAnchor
from robot_contracts.capture_clock import sample_duration_ns
from robot_contracts.models import ContractError, RunContext, Target
from robot_contracts.stream_request import REQUEST_STREAM_FIRST, REQUEST_STREAM_NEXT, StreamRequest, Trajectory
from robot_contracts.trajectory.constants import POSITION_ATOL, VELOCITY_ATOL
from robot_contracts.trajectory.follower_reference import FollowerValidationLimits
from robot_contracts.trajectory.spline import ReferencePlan
from robot_trajectory.sampling import sample_reference_interval
from robot_trajectory.transition_retiming import retime_rest_to_rest

from dual_arm_runtime.observation import ExactObservation
from dual_arm_runtime.robot_control_client import FirstFollowerRejected
from dual_arm_runtime.simulation.options import MAX_CHUNKS

if TYPE_CHECKING:
    from dual_arm_runtime.episode_runner_io import EpisodeLifecycle

_IDLE = {"READY", "IDLE", "COMPLETED", "STOPPED"}
_TRANSITIONAL = {"ACCEPTED", "RUNNING", "SETTLING", "STOPPING"}
_ACTIVE = {"READY", "ACCEPTED", "RUNNING"}
_ANCHOR_NOT_READY = {"STREAM_PENDING_EXISTS", "STREAM_NOT_STARTED"}


def _guard(runner: EpisodeLifecycle, context: RunContext, lease_id: str) -> None:
    if runner.shutdown_pending or runner.stop_requested.is_set() or runner.failure_reason:
        raise ContractError("EPISODE_STOPPED", "homing stopped")
    if (
        not lease_id
        or runner.control.lease_id != lease_id
        or runner.control.lease_context != context
    ):
        raise ContractError("STALE_CONTEXT", "homing requires its original active lease")


def _tolerances(runner: EpisodeLifecycle, key: str) -> tuple[float, ...]:
    values = runner.configuration.control_document.get(key)
    names = runner.configuration.profile.joint_names
    if (
        not isinstance(values, list)
        or len(values) != len(names)
        or any(
            isinstance(value, bool)
            or not isinstance(value, int | float)
            or not math.isfinite(value)
            or value <= 0
            for value in values
        )
    ):
        raise ContractError("SCHEMA_MISMATCH", f"homing requires valid control {key}")
    return tuple(float(value) for value in values)


def _within(values: Sequence[float], expected: Sequence[float], limits: Sequence[float]) -> bool:
    return len(values) == len(expected) and all(
        abs(a - b) <= limit
        for a, b, limit in zip(values, expected, limits, strict=True)
    )


def _state(
    runner: EpisodeLifecycle,
    context: RunContext,
    lease_id: str,
    *,
    after_id: int = 0,
    not_before_ns: int = 0,
    active: bool = False,
) -> ExactObservation:
    _guard(runner, context, lease_id)
    config = runner.configuration
    deadline = time.monotonic() + config.recipe.observation.wall_arrival_timeout_s
    last_transitional = ""
    while True:
        _guard(runner, context, lease_id)
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            if last_transitional:
                raise ContractError(
                    "HOMING_UNSAFE",
                    f"homing feedback stayed in transitional status {last_transitional!r}",
                )
            raise ContractError(
                "STALE_OBSERVATION", "no capture at or after the homing feedback boundary"
            )
        obs = runner.io.wait_observation(after_id, remaining, runner.stop_requested)
        _guard(runner, context, lease_id)
        if obs.stamp_ns < not_before_ns:
            after_id = obs.observation_id
            continue
        state = obs.state.payload
        if obs.context != context or state.fault_reason:
            raise ContractError(
                "HOMING_UNSAFE",
                f"homing needs fresh healthy feedback (status={state.status!r}, fault={state.fault_reason!r})",
            )
        # ControlEvent terminal confirmation can arrive between 30 Hz captures,
        # leaving latest_state_stamp() on the preceding SETTLING/STOPPING frame.
        if not active and state.status in _TRANSITIONAL:
            last_transitional = state.status
            after_id = obs.observation_id
            continue
        if state.status not in (_ACTIVE if active else _IDLE):
            raise ContractError(
                "HOMING_UNSAFE",
                f"homing needs fresh healthy feedback (status={state.status!r})",
            )
        break
    if tuple(state.joints.name) != config.profile.joint_names:
        raise ContractError("SCHEMA_MISMATCH", "homing state joint order differs")
    if len(state.joints.position) != len(config.profile.joints) or any(
        not math.isfinite(value) for value in (*state.joints.position, *state.joints.velocity)
    ):
        raise ContractError("HOMING_UNSAFE", "homing state is incomplete or non-finite")
    return obs


def _check_motion(
    runner: EpisodeLifecycle, context: RunContext, lease_id: str, observation: ExactObservation
) -> None:
    _guard(runner, context, lease_id)
    limits = runner.configuration.recipe.observation
    age = runner.io.robot_time_ns() - observation.stamp_ns
    wall_age = time.monotonic_ns() - observation.state.wall_arrival_ns
    if not 0 <= age <= limits.max_age_ns or wall_age > limits.wall_arrival_timeout_s * 1e9:
        raise ContractError("STALE_OBSERVATION", "homing feedback expired before submit")


def _anchor(
    runner: EpisodeLifecycle, context: RunContext, lease_id: str, predecessor: int
) -> ChunkAnchor:
    config = runner.configuration.recipe
    deadline = time.monotonic() + config.command_timeout_s
    while True:
        _guard(runner, context, lease_id)
        try:
            anchor = runner.control.get_anchor(context)
        except ContractError as error:
            if predecessor == 0 or error.reason not in _ANCHOR_NOT_READY:
                raise
            if time.monotonic() >= deadline:
                raise ContractError("HOMING_ANCHOR_TIMEOUT", "missing fixed successor anchor") from error
            runner.stop_requested.wait(config.control.poll_interval_s)
            continue
        if anchor.predecessor_seq != predecessor:
            raise ContractError("HOMING_ANCHOR_MISMATCH", "unexpected predecessor")
        return anchor


def _stage(
    runner: EpisodeLifecycle,
    context: RunContext,
    lease_id: str,
    command_seq: int,
    stage: str,
    targets_by_axis: dict[str, float],
    limits: FollowerValidationLimits,
    block_ns: int,
    target_times_ns: tuple[int, ...],
) -> int:
    config = runner.configuration
    pos_tolerance = _tolerances(runner, "position_tolerances")
    vel_tolerance = _tolerances(runner, "velocity_tolerances")
    # A camera-complete observation can lag RobotState across the settle boundary.
    observation = _state(runner, context, lease_id, not_before_ns=runner.io.robot_time_ns())
    anchor = _anchor(runner, context, lease_id, 0)
    start = anchor.reference.positions
    zeros = (0.0,) * len(start)
    joints = observation.state.payload.joints
    if (
        not _within(anchor.reference.velocities, zeros, (VELOCITY_ATOL,) * len(start))
        or not _within(joints.position, start, pos_tolerance)
        or not _within(joints.velocity, zeros, vel_tolerance)
    ):
        raise ContractError("HOMING_UNSAFE", "hold anchor is not at rest near the measured state")
    goal = tuple(targets_by_axis.get(name, p) for name, p in zip(config.profile.joint_names, start, strict=True))
    if start == goal:
        return 0
    homing = config.recipe.homing
    # The interpolation error versus raw linear label chords is at most a*h²/8.
    # Also cap acceleration by that deviation budget before admitting any block.
    max_step_ns = max(b - a for a, b in zip((0, *target_times_ns[:-1]), target_times_ns, strict=True))
    acceleration = tuple(
        min(value * homing.accel_scale, 8.0 * deviation / (max_step_ns / 1e9)**2)
        for value, deviation in zip(limits.max_accelerations, limits.max_target_deviations, strict=True)
    )
    velocity = tuple(joint.max_velocity * homing.velocity_scale for joint in config.profile.joints)
    try:
        transition = retime_rest_to_rest(
            start, goal, velocity, acceleration, block_ns, max_blocks=MAX_CHUNKS
        )
    except ValueError as error:
        raise ContractError("HOMING_INFEASIBLE", str(error)) from error

    command_id = f"homing-{stage}-{uuid.uuid4()}"
    stream_id = anchor.stream_id
    runner.emit("homing.stage_started", fields={"stage": stage, "blocks": transition.block_count})
    runner.register_command(command_id)
    for index in range(transition.block_count):
        if index:
            anchor = _anchor(runner, context, lease_id, index)
            if anchor.stream_id != stream_id or anchor.start_backend_time_ns != expected_handoff:
                raise ContractError("HOMING_ANCHOR_MISMATCH", "handoff is not continuous")
            observation = _state(
                runner, context, lease_id,
                after_id=observation.observation_id, not_before_ns=expected_handoff - block_ns,
                active=True,
            )
        segment = transition.segment(index)
        if (
            not _within(anchor.reference.positions, segment.c0, (POSITION_ATOL,) * len(start))
            or not _within(anchor.reference.velocities, segment.c1, (VELOCITY_ATOL,) * len(start))
        ):
            raise ContractError("HOMING_ANCHOR_MISMATCH", "backend hold or handoff differs")
        final = index == transition.block_count - 1
        # Match the backend's exact incoming boundary (the analytical segment
        # can differ by a floating-point ulp across a chunk handoff).
        plan = ReferencePlan(config.profile.joint_names, (
            segment.model_copy(update={"c0": anchor.reference.positions, "c1": anchor.reference.velocities}),
        ))
        lead = anchor.start_backend_time_ns - observation.stamp_ns
        if lead <= 0:
            raise ContractError("HOMING_ANCHOR_MISMATCH", "handoff does not follow fresh feedback")
        targets = tuple(
            Target(lead + offset, goal if final and offset == block_ns
                   else sample_reference_interval(plan, offset).positions)
            for offset in target_times_ns
        )
        backend_now = runner.io.robot_time_ns()
        accept_before = backend_now + config.recipe.command_acceptance_ns
        request = StreamRequest(
            trajectory=Trajectory(
                context, lease_id, command_id, command_seq, observation.observation_id,
                accept_before,
                config.profile.joint_names, targets,
            ),
            kind=REQUEST_STREAM_NEXT if index else REQUEST_STREAM_FIRST,
            anchor=anchor,
            observation_time_ns=observation.stamp_ns,
            target_count=limits.target_count,
            settle_at_end=final,
        )
        def check_fresh_observation() -> None:
            _check_motion(runner, context, lease_id, observation)

        check_fresh_observation()
        runner.emit("homing.block_ready", fields={
            "stage": stage, "block": index + 1, "observation_id": observation.observation_id,
            "observation_ns": observation.stamp_ns, "publish_now_ns": backend_now,
            "anchor_ns": anchor.start_backend_time_ns, "accept_before_ns": accept_before,
        })
        runner.io.publish_command(request, backend_now)
        try:
            result = runner.control.submit_follower(
                request, plan=plan, before_send=check_fresh_observation
            )
        except FirstFollowerRejected:
            if not index:
                runner.unregister_command(command_id)
            raise
        runner.io.record_execution(result.execution)
        runner.io.record_follower_reference(result.reference)
        expected_handoff = anchor.start_backend_time_ns + block_ns
    terminal = runner.io.wait_terminal(
        command_id, config.recipe.control.terminal_timeout_s, runner.stop_requested
    )
    _guard(runner, context, lease_id)
    if (
        terminal.phase != "COMPLETED"
        or not _within(terminal.reference_positions, goal, (POSITION_ATOL,) * len(start))
        or not _within(terminal.reference_velocities, zeros, (VELOCITY_ATOL,) * len(start))
        or not _within(terminal.measured_positions, goal, pos_tolerance)
        or not _within(terminal.measured_velocities, zeros, vel_tolerance)
    ):
        raise ContractError("HOMING_NOT_SETTLED", terminal.stop_reason or terminal.reason)
    runner.io.wait_stop_settled((command_id,), config.recipe.control.stop_timeout_s)
    _guard(runner, context, lease_id)
    runner.emit("homing.stage_completed", fields={"stage": stage, "blocks": transition.block_count})
    return transition.block_count


def run_homing(runner: EpisodeLifecycle, context: RunContext, *, first_command_seq: int = 1) -> None:
    """Execute separately settled gripper/arm stages; faults always abort to hold."""
    config = runner.configuration
    recipe = config.recipe
    if recipe.action_source != "policy" or recipe.policy is None:
        raise ContractError("HOMING_UNSAFE", "homing requires a policy recipe")
    lease_id = runner.control.lease_id
    _guard(runner, context, lease_id)
    limits = runner.control.follower_validation_limits
    if limits is None or not limits.duration_grid_ns:
        raise ContractError("HOMING_INFEASIBLE", "missing negotiated follower grid")
    grid = limits.duration_grid_ns
    ticks, remainder = divmod(
        sample_duration_ns(recipe.policy.action_period_ns, limits.target_count), grid
    )
    block_ns = ticks * grid
    if remainder or ticks < limits.target_count or block_ns > limits.max_terminal_tail_duration_ns:
        raise ContractError("HOMING_INFEASIBLE", "follower window cannot fit on the negotiated grid")
    times = tuple(grid * (i * ticks // limits.target_count) for i in range(1, limits.target_count + 1))
    settings = recipe.homing
    grippers = set(settings.gripper_axes(config.profile))
    target = settings.target_positions(config.profile)
    arm = {name: value for name, value in zip(config.profile.joint_names, target, strict=True)
           if name not in grippers}
    stages = [("arm", arm)]
    if settings.gripper_policy == "open_before":
        stages.insert(0, ("gripper", settings.gripper_openings))
    elif settings.gripper_policy == "open_after":
        stages.append(("gripper", settings.gripper_openings))
    for seq, (stage, stage_targets) in enumerate(stages, first_command_seq):
        _stage(runner, context, lease_id, seq, stage, stage_targets, limits, block_ns, times)
