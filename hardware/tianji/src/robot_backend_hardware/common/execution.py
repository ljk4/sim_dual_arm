"""Robot-independent lease and follower execution for a hardware I/O port.

The owner thread calls ``tick``; ROS services only perform bounded admission
under ``lock``. Physical device access remains in the port and owner thread.
"""

from __future__ import annotations

import math
import threading
import uuid
from collections import deque
from dataclasses import dataclass

from robot_contracts.action_chunks import ChunkAnchor
from robot_contracts.control import (
    check_generation,
    check_lease_context,
    validate_lease_duration,
    validate_owner,
)
from robot_contracts.execution_feedback import (
    ControlEvent,
    ExecutionFeedback,
    StreamChunkStatus,
)
from robot_contracts.models import ContractError
from robot_contracts.trajectory.spline import ReferenceSample
from robot_trajectory.braking import plan_braking
from robot_trajectory.follower import prepare_submitted_follower
from robot_trajectory.follower_reference import (
    applied_follower_sample,
    follower_reference_from_prepared,
)


@dataclass
class _Block:
    record: object
    phase: str = "ACCEPTED"
    started: int | None = None
    finished: int | None = None
    started_wall: int | None = None
    finished_wall: int | None = None


class HardwareExecution:
    """Validate the same submitted reference that the Runtime records as its action."""

    def __init__(
        self,
        profile,
        context,
        limits,
        control,
        initial_positions,
        *,
        stream,
        test_only=False,
        position_hold_axes=None,
        stop_velocity_tolerances=None,
    ):
        count = len(profile.joints)
        if (
            tuple(control["joint_names"]) != profile.joint_names
            or limits.joint_names != profile.joint_names
        ):
            raise ValueError("hardware control/follower joint order differs from profile")
        for name in ("max_accelerations", "position_tolerances", "velocity_tolerances"):
            values = control[name]
            if len(values) != count or any(
                not math.isfinite(value) or value <= 0 for value in values
            ):
                raise ValueError(f"positive finite {name} must match the joint count")
        for name in (
            "stable_duration_s",
            "settle_timeout_s",
            "stop_wall_timeout_s",
        ):
            if not math.isfinite(control[name]) or control[name] <= 0:
                raise ValueError(f"{name} must be finite and positive")
        if control["stable_duration_s"] >= min(
            control["settle_timeout_s"], control["stop_wall_timeout_s"]
        ):
            raise ValueError("stop and settling budgets must leave time to observe stability")
        self.profile, self.generation, self.context = profile, context, context
        self.limits, self.control, self.test_only = limits, control, test_only
        self.lock = threading.RLock()
        self.lease_id, self.owner, self.lease_until = "", "", 0
        self.reference = ReferenceSample(
            tuple(initial_positions), (0.0,) * len(profile.joints), (0.0,) * len(profile.joints)
        )
        self.measured, self.velocities = tuple(initial_positions), (0.0,) * len(profile.joints)
        self.now = self.wall = self.applied_at = 0
        self.capture_times = deque(maxlen=128)
        self.published_captures = deque(maxlen=128)
        self.sequence = self.motion_seq = self.event_seq = 0
        self.active = self.pending = None
        self.anchor = None
        self.blocks, self.commands = {}, {}
        self.events, self.references = deque(), deque()
        self.command = None
        self.phase, self.reason, self.stop_reason = "", "", ""
        self.accepted = self.accepted_wall = 0
        self.started = self.started_wall = self.finished = self.finished_wall = None
        self.brake = None
        self.brake_at = self.brake_wall = 0
        self.stable_at = None
        self.fault = ""
        self.position_hold_axes = (
            tuple(range(len(profile.joints)))
            if position_hold_axes is None
            else tuple(position_hold_axes)
        )
        self.stop_velocity_tolerances = (
            tuple(control["velocity_tolerances"])
            if stop_velocity_tolerances is None
            else tuple(stop_velocity_tolerances)
        )
        self.initial_lead_ns = round(stream["initial_lead_s"] * 1e9)
        self.min_lead_ns = round(stream["min_lead_s"] * 1e9)
        self.max_observation_age_ns = round(stream["max_observation_age_s"] * 1e9)
        self.tracking_timeout_ns = round(stream["tracking_timeout_s"] * 1e9)
        if (
            not 0 < self.min_lead_ns <= self.initial_lead_ns
            or min(self.max_observation_age_ns, self.tracking_timeout_ns) <= 0
        ):
            raise ValueError(
                "hardware stream timings must be positive and admission lead must fit initial lead"
            )
        self.tracking_since = None

    def acquire(self, context, owner, duration, now_wall):
        with self.lock:
            check_generation(context, self.generation)
            validate_owner(owner)
            validate_lease_duration(duration)
            if self.fault:
                raise ContractError("HARDWARE_FAULT", self.fault)
            if self.lease_id:
                raise ContractError("CONTROL_BUSY")
            if self.brake is not None or not context.episode_id or context.control_epoch <= 0:
                raise ContractError("INVALID_CONTEXT")
            self.context, self.owner = context, owner
            self.commands.clear()
            self.blocks.clear()
            self.capture_times.clear()
            self.published_captures.clear()
            self.command, self.phase = None, ""
            self.tracking_since = None
            self.lease_id = uuid.uuid4().hex
            self.lease_until, self.sequence = now_wall + duration, 0
            return self.lease_id

    def _lease(self, context, lease_id, wall):
        check_lease_context(context, self.context)
        if not self.lease_id or lease_id != self.lease_id or wall > self.lease_until:
            raise ContractError("LEASE_EXPIRED")

    def renew(self, context, lease_id, duration, wall):
        with self.lock:
            self._lease(context, lease_id, wall)
            self.lease_until = wall + validate_lease_duration(duration)

    def release(self, context, lease_id, wall):
        with self.lock:
            self._lease(context, lease_id, wall)
            self.stop("CONTROL_RELEASED")
            self.lease_id = self.owner = ""

    def capture(self, sequence, stamp):
        with self.lock:
            self.published_captures.append((sequence, stamp))

    def observe(self, context, observation_id, state_seq, stamp, camera_names, frame_seqs):
        """Bind a Runtime observation identity to a capture this owner published."""
        with self.lock:
            if context != self.context:
                return
            if (
                (state_seq, stamp) not in self.published_captures
                or tuple(camera_names) != self.profile.camera_names
                or tuple(frame_seqs) != (state_seq,) * len(self.profile.cameras)
            ):
                raise ContractError("INVALID_OBSERVATION_INDEX")
            prior = dict(self.capture_times).get(observation_id)
            if prior is not None and prior != stamp:
                raise ContractError("OBSERVATION_ID_CONFLICT")
            self.capture_times.append((observation_id, stamp))

    def get_anchor(self, context, lease_id, wall, start=None):
        with self.lock:
            self._lease(context, lease_id, wall)
            if self.fault:
                raise ContractError("HARDWARE_FAULT", self.fault)
            if self.brake is not None:
                raise ContractError("STREAM_NOT_STARTED")
            if self.pending is not None:
                raise ContractError("STREAM_PENDING_EXISTS")
            if self.active is not None:
                block = self.active
                if block.started is None:
                    raise ContractError("STREAM_NOT_STARTED")
                record = block.record
                if start is not None and start != record.end_backend_time_ns:
                    raise ContractError("STREAM_ANCHOR_MISMATCH")
                sample = ReferenceSample(
                    record.actual_terminal_positions,
                    record.actual_terminal_velocities,
                    record.actual_terminal_accelerations,
                )
                return ChunkAnchor(
                    record.anchor.stream_id,
                    record.chunk_seq,
                    record.end_backend_time_ns,
                    sample,
                    self.profile.digest,
                )
            if self.anchor is None:
                grid = self.limits.duration_grid_ns
                at = (
                    ((self.now + self.initial_lead_ns + grid - 1) // grid) * grid
                    if start is None
                    else start
                )
                if at <= self.now:
                    raise ContractError("CHUNK_EXPIRED")
                self.anchor = ChunkAnchor(
                    uuid.uuid4().hex, 0, at, self.reference, self.profile.digest
                )
            if start is not None and start != self.anchor.start_backend_time_ns:
                raise ContractError("STREAM_ANCHOR_MISMATCH")
            return self.anchor

    def submit(self, request, plan, wall):
        # Numerical validation is independent of device I/O and does not hold
        # the execution lock while checking spline extrema.
        prepared = prepare_submitted_follower(request, plan, self.profile, self.limits)
        with self.lock:
            trajectory = request.trajectory
            self._lease(trajectory.context, trajectory.lease_id, wall)
            key = (trajectory.command_id, request.anchor.seq)
            if key in self.blocks:
                block = self.blocks[key]
                if block.record.request != request or block.record.plan != plan:
                    raise ContractError("COMMAND_ID_CONFLICT")
                return (
                    self.query(trajectory.context, trajectory.command_id),
                    self.chunk(block),
                    block.record,
                )
            if self.fault or self.brake is not None:
                raise ContractError("CONTROL_BUSY")
            if (
                self.now > trajectory.accept_before_ns
                or self.now > request.anchor.start_backend_time_ns - self.min_lead_ns
            ):
                raise ContractError("CHUNK_EXPIRED")
            if (
                dict(self.capture_times).get(trajectory.observation_id)
                != request.observation_time_ns
                or self.now - request.observation_time_ns > self.max_observation_age_ns
            ):
                raise ContractError("STALE_OBSERVATION")
            if trajectory.joint_names != self.profile.joint_names:
                raise ContractError("SCHEMA_MISMATCH")
            first = request.anchor.predecessor_seq == 0
            if first:
                if (
                    self.active is not None
                    or self.pending is not None
                    or request.anchor != self.anchor
                ):
                    raise ContractError("STREAM_ANCHOR_MISMATCH")
                if trajectory.command_seq <= self.sequence:
                    raise ContractError("COMMAND_OUT_OF_ORDER")
                if len(self.commands) >= 128:
                    raise ContractError("COMMAND_HISTORY_FULL")
                self.sequence, self.motion_seq = trajectory.command_seq, self.motion_seq + 1
                self.command, self.phase = trajectory, "ACCEPTED"
                self.accepted, self.accepted_wall = self.now, wall
                self.started = self.started_wall = self.finished = self.finished_wall = None
                self.reason = self.stop_reason = ""
            else:
                if (
                    self.command is None
                    or trajectory.command_id != self.command.command_id
                    or trajectory.command_seq != self.command.command_seq
                ):
                    raise ContractError("STREAM_ANCHOR_MISMATCH")
                expected = self.get_anchor(trajectory.context, trajectory.lease_id, wall)
                if request.anchor != expected:
                    raise ContractError("STREAM_ANCHOR_MISMATCH")
            record = follower_reference_from_prepared(
                prepared,
                request,
                motion_seq=self.motion_seq,
                accepted_backend_time_ns=self.now,
                accepted_wall_time_ns=wall,
            )
            block = _Block(record)
            self.blocks[key] = block
            if first:
                self.active = block
                self.anchor = None
                self._event(block, "ACCEPTED", chunk=False)
            else:
                self.pending = block
            self.references.append(record)
            self._event(block, "ACCEPTED", chunk=True)
            execution = self.feedback()
            self.commands[trajectory.command_id] = execution
            return execution, self.chunk(block), record

    def _event(self, block, phase, *, chunk, reason="", at=None):
        identity = block.record.request.trajectory if chunk else self.command
        self.event_seq += 1
        self.events.append(
            ControlEvent(
                identity.context,
                self.event_seq,
                identity.command_id,
                identity.command_seq,
                identity.observation_id,
                chunk,
                block.record.chunk_seq if chunk else None,
                phase,
                reason,
                self.now if at is None else at,
            )
        )

    def chunk(self, block):
        r = block.record
        return StreamChunkStatus(
            r.context,
            r.command_id,
            r.command_seq,
            r.chunk_seq,
            r.request.trajectory.observation_id,
            block.phase,
            self.stop_reason,
            r.accepted_backend_time_ns,
            r.accepted_wall_time_ns,
            block.started is not None,
            block.started,
            block.started_wall,
            block.finished is not None,
            block.finished,
            block.finished_wall,
        )

    def stop(self, reason):
        with self.lock:
            self.anchor = None  # invalidate FIRST requests already in flight
            if self.command is None or self.phase in {
                "COMPLETED",
                "CANCELED",
                "FAILED",
                "STOPPING",
            }:
                return
            self.stop_reason, self.phase = reason, "STOPPING"
            self.tracking_since = None
            self.brake = plan_braking(
                self.reference.positions,
                self.reference.velocities,
                self.profile.joints,
                self.limits.max_accelerations,
            )
            self.brake_at, self.brake_wall, self.stable_at = self.now, self.wall, None
            self._event(self.active, "STOPPING", chunk=False, reason=reason)
            for block in (self.active, self.pending):
                if block is not None and block.finished is None:
                    block.phase, block.finished, block.finished_wall = (
                        "CANCELED",
                        self.now,
                        self.wall,
                    )
                    self._event(block, "CANCELED", chunk=True, reason=reason)
            self.pending = None

    def tick(self, now, wall, measured, velocities):
        """Advance the accepted reference and return the actual SI command to apply."""
        with self.lock:
            self.now, self.wall, self.measured, self.velocities = (
                now,
                wall,
                tuple(measured),
                tuple(velocities),
            )
            self.applied_at = now
            if self.active is not None and self.active.started is not None and self.brake is None:
                outside = any(
                    abs(self.reference.positions[index] - measured[index])
                    > self.control["position_tolerances"][index]
                    for index in self.position_hold_axes
                )
                self.tracking_since = (
                    now
                    if outside and self.tracking_since is None
                    else self.tracking_since
                    if outside
                    else None
                )
                if (
                    self.tracking_since is not None
                    and now - self.tracking_since >= self.tracking_timeout_ns
                ):
                    raise ContractError("TRACKING_TIMEOUT")
            if self.lease_id and wall > self.lease_until:
                self.stop("LEASE_EXPIRED")
                self.lease_id = self.owner = ""
            if self.brake is not None:
                elapsed = now - self.brake_at
                self.reference = self.brake.sample(elapsed)
                if elapsed >= self.brake.duration_ns:
                    stable = all(
                        abs(value) <= tolerance
                        for value, tolerance in zip(
                            velocities, self.stop_velocity_tolerances, strict=True
                        )
                    )
                    stable &= all(
                        abs(self.reference.positions[index] - measured[index])
                        <= self.control["position_tolerances"][index]
                        for index in self.position_hold_axes
                    )
                    self.stable_at = (
                        now
                        if stable and self.stable_at is None
                        else self.stable_at
                        if stable
                        else None
                    )
                    if self.stable_at is not None and now - self.stable_at >= round(
                        self.control["stable_duration_s"] * 1e9
                    ):
                        self.phase, self.finished, self.finished_wall = "CANCELED", now, wall
                        self._event(self.active, "CANCELED", chunk=False, reason=self.stop_reason)
                        self.commands[self.command.command_id] = self.feedback()
                        self.brake = self.active = None
                if (
                    wall - self.brake_wall > round(self.control["stop_wall_timeout_s"] * 1e9)
                    and self.brake is not None
                ):
                    raise ContractError("STOP_TIMEOUT")
            elif self.active is not None:
                block = self.active
                if self.pending is not None and now >= self.pending.record.start_backend_time_ns:
                    block.phase = "RETIRED"
                    block.finished, block.finished_wall = (
                        self.pending.record.start_backend_time_ns,
                        wall,
                    )
                    self._event(block, "RETIRED", chunk=True, at=block.finished)
                    self.active, self.pending = self.pending, None
                    block = self.active
                record = block.record
                if now >= record.start_backend_time_ns and block.started is None:
                    block.phase, block.started, block.started_wall = (
                        "STARTED",
                        record.start_backend_time_ns,
                        wall,
                    )
                    self._event(block, "STARTED", chunk=True, at=block.started)
                    if self.started is None:
                        self.started, self.started_wall, self.phase = block.started, wall, "STARTED"
                        self._event(block, "STARTED", chunk=False, at=block.started)
                if now >= record.end_backend_time_ns:
                    if record.is_final:
                        sample = applied_follower_sample(
                            record, record.end_backend_time_ns, self.profile
                        )
                        self.reference = ReferenceSample(
                            sample.applied_positions,
                            sample.sampled_velocities,
                            sample.sampled_accelerations,
                        )
                        stable = all(
                            abs(value) <= tolerance
                            for value, tolerance in zip(
                                velocities, self.control["velocity_tolerances"], strict=True
                            )
                        )
                        stable &= all(
                            abs(ref - value) <= tolerance
                            for ref, value, tolerance in zip(
                                self.reference.positions,
                                measured,
                                self.control["position_tolerances"],
                                strict=True,
                            )
                        )
                        self.stable_at = (
                            now
                            if stable and self.stable_at is None
                            else self.stable_at
                            if stable
                            else None
                        )
                        if self.stable_at is not None and now - self.stable_at >= round(
                            self.control["stable_duration_s"] * 1e9
                        ):
                            block.phase, block.finished, block.finished_wall = "RETIRED", now, wall
                            self._event(block, "RETIRED", chunk=True)
                            self.phase, self.finished, self.finished_wall = "COMPLETED", now, wall
                            self._event(block, "COMPLETED", chunk=False)
                            self.commands[self.command.command_id] = self.feedback()
                            self.active = None
                        elif now - record.end_backend_time_ns > round(
                            self.control["settle_timeout_s"] * 1e9
                        ):
                            raise ContractError("TRACKING_TIMEOUT")
                    else:
                        self.stop("STREAM_STARVED")
                elif now >= record.start_backend_time_ns:
                    sample = applied_follower_sample(record, now, self.profile)
                    self.reference = ReferenceSample(
                        sample.applied_positions,
                        sample.sampled_velocities,
                        sample.sampled_accelerations,
                    )
            self.applied_at = now
            if self.command is not None and self.phase not in {"CANCELED", "FAILED", "COMPLETED"}:
                self.commands[self.command.command_id] = self.feedback()
            return self.reference.positions

    def fail(self, reason):
        """Latch an I/O fault; the caller also invokes the physical stop path."""
        with self.lock:
            self.fault = reason
            if self.phase in {"COMPLETED", "CANCELED", "FAILED"}:
                return
            self.stop(reason)
            if self.command is not None:
                self.phase, self.reason = "FAILED", reason
                self.finished, self.finished_wall = self.now, self.wall
                self._event(self.active, "FAILED", chunk=False, reason=reason)
                self.commands[self.command.command_id] = self.feedback()
            self.active = self.pending = self.brake = self.anchor = None

    def feedback(self):
        c, r = self.command, self.reference
        if c is None:
            return None
        frozen = self.commands.get(c.command_id)
        if frozen is not None and frozen.phase in {"COMPLETED", "CANCELED", "FAILED"}:
            return frozen
        block = self.active
        chunk_seq = (
            block.record.chunk_seq if block is not None else self.commands[c.command_id].chunk_seq
        )
        terminal = self.phase in {"CANCELED", "COMPLETED", "FAILED"}
        return ExecutionFeedback(
            context=c.context,
            command_id=c.command_id,
            command_seq=c.command_seq,
            observation_id=c.observation_id,
            phase=self.phase,
            reason=self.reason,
            stop_reason=self.stop_reason,
            motion_seq=self.motion_seq,
            stream_id=block.record.anchor.stream_id
            if block
            else self.commands[c.command_id].stream_id,
            chunk_seq=chunk_seq,
            accepted_backend_time_ns=self.accepted,
            accepted_wall_time_ns=self.accepted_wall,
            has_started=self.started is not None,
            started_backend_time_ns=self.started,
            started_wall_time_ns=self.started_wall,
            has_finished=terminal,
            finished_backend_time_ns=self.finished if terminal else None,
            finished_wall_time_ns=self.finished_wall if terminal else None,
            motion_phase="FAILED"
            if self.phase == "FAILED"
            else "STOPPED"
            if terminal
            else "STOPPING"
            if self.brake
            else "RUNNING",
            reference_application_backend_time_ns=self.applied_at,
            measurement_backend_time_ns=self.now,
            reference_elapsed_ns=max(0, self.now - (self.started or self.now)),
            stable_for_ns=0 if self.stable_at is None else self.now - self.stable_at,
            joint_names=self.profile.joint_names,
            reference_positions=r.positions,
            reference_velocities=r.velocities,
            reference_accelerations=r.accelerations,
            measured_positions=self.measured,
            measured_velocities=self.velocities,
            position_errors=tuple(a - b for a, b in zip(r.positions, self.measured, strict=True)),
            velocity_errors=tuple(
                a - b for a, b in zip(r.velocities, self.velocities, strict=True)
            ),
            reference_kind="BRAKE"
            if self.brake
            else "CHUNK"
            if self.active and self.active.started
            else "HOLD",
            tracking_quality="HOLD"
            if terminal
            else "OUTSIDE_TOLERANCE"
            if self.tracking_since is not None
            else "FOLLOWING",
            tracking_violation_ns=0
            if self.tracking_since is None
            else self.now - self.tracking_since,
            grippers=(),
        )

    def query(self, context, command_id):
        with self.lock:
            check_generation(context, self.generation)
            execution = self.commands.get(command_id)
            if execution is None or execution.context != context:
                raise ContractError("RESULT_EXPIRED")
            return execution
