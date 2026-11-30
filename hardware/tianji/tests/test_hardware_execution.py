"""Offline admission, lease and stop semantics for the hardware executor."""

from dataclasses import dataclass
from pathlib import Path

import pytest
import yaml
from robot_backend_hardware.common.execution import HardwareExecution
from robot_contracts.models import ContractError, RunContext, Target
from robot_contracts.profiles import load_profile
from robot_contracts.stream_request import (
    REQUEST_STREAM_FIRST,
    REQUEST_STREAM_NEXT,
    StreamRequest,
    Trajectory,
)
from robot_contracts.trajectory.follower_reference import FollowerValidationLimits
from robot_contracts.trajectory.spline import CubicSegment, ReferencePlan
from robot_trajectory.trajectory_generation import generate_follower_plan

NS = 1_000_000_000
ROOT = Path(__file__).resolve().parents[3]
SHARED = ROOT / "shared"


@dataclass
class FakeClock:
    backend: int = NS
    wall: int = 10 * NS

    def advance(self, duration):
        self.backend += duration
        self.wall += duration


@dataclass
class ExecutionHarness:
    execution: HardwareExecution
    context: RunContext
    clock: FakeClock
    lease: str

    def tick(self, duration=0, *, positions=None, velocities=None):
        self.clock.advance(duration)
        execution = self.execution
        measured = execution.reference.positions if positions is None else positions
        speeds = (0.0,) * len(measured) if velocities is None else velocities
        return execution.tick(self.clock.backend, self.clock.wall, measured, speeds)

    def publish_observation(self, observation_id, stamp=None):
        execution = self.execution
        state_seq = 100 + observation_id
        at = self.clock.backend if stamp is None else stamp
        execution.capture(state_seq, at)
        execution.observe(
            self.context,
            observation_id,
            state_seq,
            at,
            execution.profile.camera_names,
            (state_seq,) * len(execution.profile.cameras),
        )

    def request(
        self,
        *,
        observation_id=1,
        anchor=None,
        command_id="teleop-episode",
        delta=0.002,
        final=False,
    ):
        execution, clock = self.execution, self.clock
        self.publish_observation(observation_id)
        if anchor is None:
            anchor = execution.get_anchor(self.context, self.lease, clock.wall)
        targets = []
        for index in (1, 2):
            positions = list(anchor.reference.positions)
            positions[0] += delta * index / 2
            relative = anchor.start_backend_time_ns - clock.backend + index * 50_000_000
            targets.append(Target(relative, tuple(positions)))
        request = StreamRequest(
            trajectory=Trajectory(
                context=self.context,
                lease_id=self.lease,
                command_id=command_id,
                command_seq=1,
                observation_id=observation_id,
                accept_before_ns=anchor.start_backend_time_ns - 1,
                joint_names=execution.profile.joint_names,
                targets=tuple(targets),
            ),
            kind=REQUEST_STREAM_NEXT if anchor.predecessor_seq else REQUEST_STREAM_FIRST,
            anchor=anchor,
            observation_time_ns=clock.backend,
            target_count=execution.limits.target_count,
            settle_at_end=final,
        )
        plan = generate_follower_plan(request, execution.profile, execution.limits)
        return request, plan

    def start(self):
        request, plan = self.request()
        receipt = self.execution.submit(request, plan, self.clock.wall)
        self.tick(request.anchor.start_backend_time_ns - self.clock.backend)
        return request, plan, receipt

    def finish_stop(self):
        execution = self.execution
        assert execution.brake is not None
        hold = execution.brake.hold_positions
        remaining = execution.brake_at + execution.brake.duration_ns - self.clock.backend
        self.tick(max(0, remaining), positions=hold)
        stable_ns = round(execution.control["stable_duration_s"] * NS)
        self.tick(stable_ns + 1, positions=hold)
        assert execution.phase == "CANCELED"
        assert execution.brake is None


@pytest.fixture
def harness():
    profile = load_profile(
        SHARED / "scenarios/marvin/mujoco/stack/profiles/robot/profile.json",
        SHARED / "common/interfaces/schemas",
    )
    control_root = SHARED / "robots/marvin/profiles/control"
    control = yaml.safe_load((control_root / "marvin_control.yaml").read_text())
    follower = yaml.safe_load((control_root / "marvin_follower_teleop.yaml").read_text())
    stream = yaml.safe_load((control_root / "marvin_stream_teleop.yaml").read_text())
    limits = FollowerValidationLimits(
        joint_names=tuple(follower["joint_names"]),
        max_accelerations=tuple(control["max_accelerations"]),
        max_target_deviations=tuple(follower["max_target_deviations"]),
        target_count=follower["target_count"],
        max_terminal_tail_duration_ns=round(follower["max_terminal_tail_duration_s"] * NS),
        duration_grid_ns=2_000_000,
    )
    generation = RunContext(profile.robot_id, profile.digest, "fake-hardware", "fake-monotonic", 0)
    context = RunContext(
        profile.robot_id,
        profile.digest,
        "fake-hardware",
        "fake-monotonic",
        0,
        episode_id="teleop-pilot",
        control_epoch=1,
    )
    clock = FakeClock()
    execution = HardwareExecution(
        profile,
        generation,
        limits,
        control,
        profile.initial_positions,
        stream=stream,
        test_only=True,
    )
    execution.tick(
        clock.backend, clock.wall, profile.initial_positions, (0.0,) * len(profile.joints)
    )
    lease = execution.acquire(context, "offline-gamepad", 2 * NS, clock.wall)
    return ExecutionHarness(execution, context, clock, lease)


def test_real_configuration_and_two_prediction_receipt(harness):
    execution = harness.execution
    assert execution.limits.target_count == 2
    assert execution.profile.joint_names == execution.limits.joint_names
    assert len(execution.profile.joints) == 16
    request, plan = harness.request()
    receipt, chunk, reference = execution.submit(request, plan, harness.clock.wall)
    assert receipt.phase == "ACCEPTED"
    assert receipt.observation_id == request.trajectory.observation_id
    assert chunk.phase == "ACCEPTED"
    assert chunk.chunk_seq == 1
    assert reference.request == request
    assert reference.plan == plan
    assert tuple(execution.references) == (reference,)


def test_acquire_renew_and_expired_lease_stop(harness):
    execution = harness.execution
    with pytest.raises(ContractError, match="CONTROL_BUSY"):
        execution.acquire(harness.context, "second-owner", NS, harness.clock.wall)
    harness.start()
    execution.renew(harness.context, harness.lease, NS, harness.clock.wall)
    expiry = execution.lease_until
    harness.tick(expiry - harness.clock.wall + 1)
    assert execution.lease_id == ""
    assert execution.phase == "STOPPING"
    assert execution.stop_reason == "LEASE_EXPIRED"
    with pytest.raises(ContractError, match="LEASE_EXPIRED"):
        execution.renew(harness.context, harness.lease, NS, harness.clock.wall)
    harness.finish_stop()


def test_holding_object_does_not_require_gripper_to_reach_closed_target(harness):
    execution = harness.execution
    execution.position_hold_axes = (*range(7), *range(8, 15))
    harness.start()
    execution.stop("DEADMAN_RELEASED")
    positions = list(execution.brake.hold_positions)
    positions[7] = 0.04
    harness.tick(execution.brake.duration_ns, positions=tuple(positions))
    harness.tick(round(execution.control["stable_duration_s"] * NS) + 1, positions=tuple(positions))
    assert execution.phase == "CANCELED"
    assert execution.query(harness.context, "teleop-episode").grippers == ()


def test_moving_gripper_cannot_be_reported_stopped_while_holding_object(harness):
    execution = harness.execution
    execution.position_hold_axes = (*range(7), *range(8, 15))
    limits = list(execution.stop_velocity_tolerances)
    limits[7] = 0.006
    execution.stop_velocity_tolerances = tuple(limits)
    harness.start()
    execution.stop("DEADMAN_RELEASED")
    positions = list(execution.brake.hold_positions)
    positions[7] = 0.04
    velocity = [0.0] * len(positions)
    velocity[7] = 0.02
    harness.tick(
        execution.brake.duration_ns, positions=tuple(positions), velocities=tuple(velocity)
    )
    harness.tick(
        round(execution.control["stable_duration_s"] * NS) + 1,
        positions=tuple(positions),
        velocities=tuple(velocity),
    )
    assert execution.phase == "STOPPING"
    harness.tick(1, positions=tuple(positions))
    harness.tick(round(execution.control["stable_duration_s"] * NS) + 1, positions=tuple(positions))
    assert execution.phase == "CANCELED"


def test_submit_is_idempotent_and_rejects_conflicting_identity(harness):
    execution = harness.execution
    request, plan = harness.request()
    first = execution.submit(request, plan, harness.clock.wall)
    event_count = len(execution.events)
    assert execution.submit(request, plan, harness.clock.wall) == first
    assert len(execution.events) == event_count
    assert len(execution.references) == 1
    conflicting_trajectory = request.trajectory.model_copy(
        update={"accept_before_ns": request.trajectory.accept_before_ns + 1}
    )
    conflicting = request.model_copy(update={"trajectory": conflicting_trajectory})
    with pytest.raises(ContractError, match="COMMAND_ID_CONFLICT"):
        execution.submit(conflicting, plan, harness.clock.wall)


def test_successor_retires_first_and_keeps_overall_observation_identity(harness):
    execution = harness.execution
    first, _, _ = harness.start()
    assert execution.phase == "STARTED"
    anchor = execution.get_anchor(harness.context, harness.lease, harness.clock.wall)
    successor, plan = harness.request(observation_id=2, anchor=anchor)
    _, chunk, _ = execution.submit(successor, plan, harness.clock.wall)
    assert chunk.chunk_seq == 2
    harness.tick(anchor.start_backend_time_ns - harness.clock.backend)
    first_block = execution.blocks[(first.trajectory.command_id, 1)]
    assert first_block.phase == "RETIRED"
    assert execution.chunk(first_block).phase == "RETIRED"
    assert execution.active.record.chunk_seq == 2
    execution.stop("DEADMAN_RELEASED")
    harness.finish_stop()
    overall = [event for event in execution.events if not event.is_chunk]
    assert [event.phase for event in overall] == ["ACCEPTED", "STARTED", "STOPPING", "CANCELED"]
    assert all(event.observation_id == 1 for event in overall)
    assert all(event.command_id == first.trajectory.command_id for event in overall)
    chunk_events = [event for event in execution.events if event.is_chunk]
    assert any(event.phase == "RETIRED" and event.chunk_seq == 1 for event in chunk_events)
    assert all(event.observation_id == event.chunk_seq for event in chunk_events)


def test_stop_invalidates_issued_first_anchor_and_rejects_late_submit(harness):
    execution = harness.execution
    request, plan = harness.request()
    execution.stop("DEADMAN_RELEASED")
    assert execution.anchor is None
    with pytest.raises(ContractError, match="STREAM_ANCHOR_MISMATCH"):
        execution.submit(request, plan, harness.clock.wall)
    assert execution.command is None
    assert not execution.references


def test_query_preserves_terminal_snapshot_after_further_ticks(harness):
    execution = harness.execution
    request, _, _ = harness.start()
    execution.stop("OPERATOR_DISCARD")
    harness.finish_stop()
    terminal = execution.query(harness.context, request.trajectory.command_id)
    assert terminal.phase == "CANCELED"
    assert terminal.has_finished
    changed = list(execution.measured)
    changed[0] += 0.001
    harness.tick(10_000_000, positions=tuple(changed))
    assert execution.query(harness.context, request.trajectory.command_id) is terminal
    assert terminal.stop_reason == "OPERATOR_DISCARD"
    assert terminal.measured_positions != tuple(changed)


@pytest.mark.parametrize("capture_kind", ["unrecorded", "too_old", "wrong_id"])
def test_rejects_missing_stale_or_mismatched_capture(harness, capture_kind):
    execution = harness.execution
    request, plan = harness.request()
    if capture_kind == "unrecorded":
        execution.capture_times.clear()
    elif capture_kind == "wrong_id":
        execution.capture_times.clear()
        harness.publish_observation(99, request.observation_time_ns)
    else:
        old_stamp = harness.clock.backend - 600_000_000
        shifted_targets = tuple(
            Target(target.time_ns + 600_000_000, target.positions)
            for target in request.trajectory.targets
        )
        request = request.model_copy(
            update={
                "observation_time_ns": old_stamp,
                "trajectory": request.trajectory.model_copy(update={"targets": shifted_targets}),
            }
        )
        execution.capture_times.clear()
        harness.publish_observation(1, old_stamp)
        plan = generate_follower_plan(request, execution.profile, execution.limits)
    with pytest.raises(ContractError, match="STALE_OBSERVATION"):
        execution.submit(request, plan, harness.clock.wall)
    assert not execution.references


def test_rejects_out_of_bounds_submitted_coefficients(harness):
    execution = harness.execution
    request, plan = harness.request()
    segment = plan.segments[0]
    outside = list(segment.c0)
    outside[0] = execution.profile.joints[0].maximum + 1.0
    invalid_segment = CubicSegment(
        segment.duration_ns, tuple(outside), segment.c1, segment.c2, segment.c3
    )
    invalid = ReferencePlan(plan.joint_names, (invalid_segment, *plan.segments[1:]))
    with pytest.raises(ContractError):
        execution.submit(request, invalid, harness.clock.wall)
    assert execution.command is None
    assert not execution.references


def test_fail_while_idle_latches_fault_without_fabricating_command(harness):
    execution = harness.execution
    execution.fail("CAMERA_STALE")
    assert execution.fault == "CAMERA_STALE"
    assert execution.command is None
    assert execution.active is None
    assert not execution.events
    with pytest.raises(ContractError, match="HARDWARE_FAULT"):
        execution.get_anchor(harness.context, harness.lease, harness.clock.wall)


def test_fail_after_normal_stop_does_not_crash_or_rewrite_terminal_result(harness):
    execution = harness.execution
    request, _, _ = harness.start()
    execution.stop("DEADMAN_RELEASED")
    harness.finish_stop()
    terminal = execution.query(harness.context, request.trajectory.command_id)
    execution.fail("CAMERA_STALE")
    assert execution.fault == "CAMERA_STALE"
    assert execution.active is None
    assert execution.brake is None
    assert execution.query(harness.context, request.trajectory.command_id) is terminal


def test_final_block_completes_only_after_measured_stability(harness):
    execution = harness.execution
    request, plan = harness.request(final=True)
    _, _, record = execution.submit(request, plan, harness.clock.wall)
    harness.tick(request.anchor.start_backend_time_ns - harness.clock.backend)
    hold = record.actual_terminal_positions
    moving = (0.2,) * len(hold)
    harness.tick(
        record.end_backend_time_ns - harness.clock.backend, positions=hold, velocities=moving
    )
    assert execution.phase == "STARTED"
    assert execution.stable_at is None
    harness.tick(10_000_000, positions=hold)
    assert execution.phase == "STARTED"
    harness.tick(round(execution.control["stable_duration_s"] * NS) + 1, positions=hold)
    result = execution.query(harness.context, request.trajectory.command_id)
    assert result.phase == "COMPLETED"
    assert result.has_finished
    assert result.stop_reason == ""
    block = execution.blocks[(request.trajectory.command_id, 1)]
    assert block.phase == "RETIRED"
    assert execution.active is None
    assert execution.brake is None
    assert [event.phase for event in execution.events if not event.is_chunk] == [
        "ACCEPTED",
        "STARTED",
        "COMPLETED",
    ]


def test_new_lease_clears_previous_episode_history_and_capture_identities(harness):
    execution = harness.execution
    request, _, _ = harness.start()
    execution.stop("OPERATOR_DISCARD")
    harness.finish_stop()
    execution.release(harness.context, harness.lease, harness.clock.wall)
    new_context = harness.context.model_copy(
        update={"episode_id": "teleop-pilot-2", "control_epoch": 2}
    )
    new_lease = execution.acquire(new_context, "offline-gamepad", 2 * NS, harness.clock.wall)
    assert new_lease != harness.lease
    assert execution.context == new_context
    assert execution.command is None
    assert execution.sequence == 0
    assert not execution.blocks
    assert not execution.commands
    assert not execution.capture_times
    assert not execution.published_captures
    with pytest.raises(ContractError, match="RESULT_EXPIRED"):
        execution.query(harness.context, request.trajectory.command_id)
    harness.context, harness.lease = new_context, new_lease
    second_request, second_plan = harness.request()
    result, _, _ = execution.submit(second_request, second_plan, harness.clock.wall)
    assert result.phase == "ACCEPTED"
    assert result.context == new_context
