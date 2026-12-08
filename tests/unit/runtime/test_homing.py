"""Homing runs through the real follower math and a fake leased transport."""

from __future__ import annotations

import threading
import time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from robot_contracts.action_chunks import ChunkAnchor
from robot_contracts.models import ContractError, RunContext
from robot_contracts.stream_request import REQUEST_STREAM_FIRST, REQUEST_STREAM_NEXT
from robot_contracts.trajectory.spline import ReferenceSample
from robot_trajectory.follower import prepare_submitted_follower
from robot_trajectory.sampling import sample_reference_interval

pytest.importorskip("rclpy")
pytest.importorskip("robot_api_msgs")

from dual_arm_runtime.homing import run_homing  # noqa: E402
from dual_arm_runtime.observation import CapturedPayload, ExactObservation  # noqa: E402
from dual_arm_runtime.runtime_config import (  # noqa: E402
    control_limits,
    follower_limits,
    load_runtime_configuration,
)

ROOT = Path(__file__).resolve().parents[3]
CONFIG = ROOT / "tests/fixtures/simulation/policy_unit.yaml"


class FakeHomingTransport:
    def __init__(self, config, *, grid, fault_at=None, fault="BACKEND_ESTOP"):
        self.profile = config.profile
        self.context = RunContext(self.profile.robot_id, self.profile.digest, "fake", "fake", 0, "fake", 1)
        self.lease_context = self.context
        self.lease_id = "lease"
        self.follower_validation_limits = follower_limits(config, control_limits(config)).model_copy(
            update={"duration_grid_ns": grid}
        )
        self.anchor = None
        self.blocks = []
        self.acked_stages = []
        self.now = 1_000_000_000
        self.position = self.profile.initial_positions
        self.fault_at = fault_at
        self.fault = fault
        self.delayed_capture_ns = 0
        self.delayed_ids = []
        self.buffered_running_state = None
        self.inject_buffered_running = False
        self.inject_same_stamp_settling = False
        self.settling_skipped_id = None
        self.stuck_status = ""
        self.wait_stop_settled = Mock()
        self.publish_command = Mock()
        self.record_execution = Mock()
        self.record_follower_reference = Mock()

    def robot_time_ns(self):
        return self.now

    def get_anchor(self, context):
        assert context == self.context
        if self.anchor is None:
            self.anchor = ChunkAnchor(
                f"stage-{len(self.acked_stages)}", 0, self.now + 200_000_000,
                ReferenceSample(self.position, (0.0,) * len(self.position), (0.0,) * len(self.position)),
                self.profile.digest,
            )
        return self.anchor

    def wait_observation(self, after, _timeout, _stop):
        if self.fault_at == len(self.blocks):
            if self.fault == "LEASE_LOST":
                self.lease_id = ""
            if self.fault == "SIGINT":
                self.runner.shutdown_pending = True
        message = SimpleNamespace(
            fault_reason="E_STOP" if self.fault_at == len(self.blocks) and self.fault == "BACKEND_ESTOP" else "",
            status="READY",
            joints=SimpleNamespace(
                name=self.profile.joint_names, position=self.position, velocity=(0.0,) * len(self.position)
            ),
        )
        wall = time.monotonic_ns()
        if self.fault_at == len(self.blocks) and self.fault == "STALE_CAPTURE":
            wall -= 60_000_000_000
        stamp = self.now
        if self.inject_buffered_running and self.acked_stages and self.buffered_running_state is None:
            stamp -= self.follower_validation_limits.duration_grid_ns
            message.status = "RUNNING"
            self.buffered_running_state = (after + 1, self.now)
        if self.inject_same_stamp_settling and self.acked_stages and self.settling_skipped_id is None:
            # Terminal event arrived between 30 Hz captures: latest_state_stamp()
            # still equals the pre-COMPLETED SETTLING capture's timestamp.
            message.status = "SETTLING"
            self.settling_skipped_id = after + 1
        if self.stuck_status:
            message.status = self.stuck_status
            time.sleep(0.01)
        if self.blocks and self.delayed_capture_ns and len(self.delayed_ids) < len(self.blocks):
            # Some in-flight complete captures predate the new active block even
            # though they have a larger observation_id than the prior command.
            stamp -= self.delayed_capture_ns
            self.delayed_ids.append(after + 1)
        state = CapturedPayload(self.context, after + 1, stamp, wall, message)
        return ExactObservation(self.context, after + 1, state, {})

    def submit_follower(self, request, *, plan, before_send):
        before_send()
        limits = self.follower_validation_limits
        prepared = prepare_submitted_follower(request, plan, self.profile, limits)
        self.blocks.append((request, plan, prepared))
        self.position = prepared.actual_terminal_positions
        self.anchor = ChunkAnchor(
            request.anchor.stream_id, prepared.seq, prepared.end_backend_time_ns,
            sample_reference_interval(plan, plan.duration_ns), self.profile.digest,
        )
        self.now = prepared.start_backend_time_ns
        return SimpleNamespace(execution=None, reference=None)

    def wait_terminal(self, command_id, _timeout, _stop):
        self.acked_stages.append(command_id)
        self.now = self.anchor.start_backend_time_ns
        self.anchor = None
        return SimpleNamespace(
            phase="COMPLETED", reference_positions=self.position, measured_positions=self.position,
            reference_velocities=(0.0,) * len(self.position),
            measured_velocities=(0.0,) * len(self.position),
        )


def _runner(*, grid=2_000_000, gripper="keep", fault_at=None, fault="BACKEND_ESTOP"):
    config = load_runtime_configuration(CONFIG, ROOT)
    goal = list(config.profile.initial_positions)
    goal[0] += 0.5
    gripper_axis = next(joint for joint in config.profile.joints if joint.unit == "m")
    gripper_index = config.profile.joint_names.index(gripper_axis.name)
    open_to = gripper_axis.minimum + 0.25 * (gripper_axis.maximum - gripper_axis.minimum)
    goal[gripper_index] = open_to
    settings = config.recipe.homing.model_copy(update={
        "target": tuple(goal), "gripper_policy": gripper,
        "gripper_openings": {} if gripper == "keep" else {gripper_axis.name: open_to},
    })
    policy = config.recipe.policy.model_copy(update={"action_period_ns": 33_333_333})
    recipe = config.recipe.model_copy(update={"homing": settings, "policy": policy})
    config = config.model_copy(update={"recipe": recipe})
    transport = FakeHomingTransport(config, grid=grid, fault_at=fault_at, fault=fault)
    runner = SimpleNamespace(
        configuration=config, control=transport, io=transport, failure_reason="",
        stop_requested=threading.Event(), shutdown_pending=False, register_command=Mock(),
        unregister_command=Mock(), emit=Mock(),
    )
    transport.runner = runner
    return transport, runner, gripper_index


@pytest.mark.parametrize("grid", (2_000_000, 10_000_000))
@pytest.mark.parametrize("gripper", ("keep", "open_before", "open_after"))
def test_long_return_admits_continuous_grid_blocks_and_separate_gripper(grid, gripper):
    transport, runner, gripper_index = _runner(grid=grid, gripper=gripper)
    run_homing(runner, transport.context, first_command_seq=5)
    ids = transport.acked_stages
    assert len(ids) == (1 if gripper == "keep" else 2)
    arm = next(command for command in ids if command.startswith("homing-arm-"))
    if gripper != "keep":
        assert ids.index(arm) == (1 if gripper == "open_before" else 0)
    for seq, command_id in enumerate(ids, 5):
        blocks = [block for block in transport.blocks if block[0].trajectory.command_id == command_id]
        assert blocks[0][0].kind == REQUEST_STREAM_FIRST
        assert blocks[-1][0].settle_at_end
        assert all(request.kind == REQUEST_STREAM_NEXT for request, _, _ in blocks[1:])
        if command_id == arm:
            assert len(blocks) > 1
        for index, (request, plan, prepared) in enumerate(blocks):
            assert request.trajectory.command_seq == seq
            assert plan.duration_ns % grid == 0
            assert request.target_count == transport.follower_validation_limits.target_count
            for axis, extreme in enumerate(prepared.extremes.joints):
                config = runner.configuration
                assert extreme.maximum_velocity <= config.profile.joints[axis].max_velocity * .2 + 1e-9
                assert extreme.maximum_acceleration <= control_limits(config)[axis] * .2 + 1e-9
            if index:
                prior = blocks[index - 1][2]
                assert request.anchor.start_backend_time_ns == prior.end_backend_time_ns
                assert request.anchor.reference.positions == prior.actual_terminal_positions
                assert plan.segments[0].c1 == prior.actual_terminal_velocities
        assert blocks[-1][2].actual_terminal_velocities == pytest.approx(
            (0.0,) * len(transport.position), abs=1e-9
        )
        if command_id == arm:
            assert blocks[-1][2].actual_terminal_positions[gripper_index] == pytest.approx(
                blocks[0][0].anchor.reference.positions[gripper_index]
            )
    assert transport.wait_stop_settled.call_count == len(ids)


@pytest.mark.parametrize("fault", ["SIGINT", "LEASE_LOST", "BACKEND_ESTOP", "STALE_CAPTURE"])
@pytest.mark.parametrize("fault_at", [0, 1])
def test_fault_before_first_or_midstream_prevents_next_submit(fault, fault_at):
    transport, runner, _ = _runner(fault_at=fault_at, fault=fault)
    with pytest.raises(ContractError, match="EPISODE_STOPPED|STALE_CONTEXT|HOMING_UNSAFE|STALE_OBSERVATION"):
        run_homing(runner, transport.context)
    assert len(transport.blocks) == fault_at
    assert transport.publish_command.call_count == fault_at


def test_successor_ignores_newer_ids_that_predate_active_block():
    transport, runner, _ = _runner()
    transport.delayed_capture_ns = 100_000_000
    run_homing(runner, transport.context)
    assert transport.delayed_ids
    assert len(transport.blocks) > 2
    for prior, current in zip(transport.blocks, transport.blocks[1:]):
        request = current[0]
        assert request.observation_time_ns >= prior[0].anchor.start_backend_time_ns
        assert request.trajectory.observation_id not in transport.delayed_ids


def test_stage_ignores_buffered_running_observation_after_previous_stage_settles():
    transport, runner, _ = _runner(gripper="open_before")
    transport.inject_buffered_running = True
    run_homing(runner, transport.context)
    assert transport.buffered_running_state is not None
    stale_id, settled_ns = transport.buffered_running_state
    next_stage = next(
        request for request, _, _ in transport.blocks
        if request.trajectory.command_id == transport.acked_stages[1]
    )
    assert next_stage.trajectory.observation_id > stale_id
    assert next_stage.observation_time_ns >= settled_ns


def test_stage_waits_past_same_stamp_settling_capture_after_terminal():
    transport, runner, _ = _runner(gripper="open_before")
    transport.inject_same_stamp_settling = True
    run_homing(runner, transport.context)
    assert transport.settling_skipped_id is not None
    next_stage = next(
        request for request, _, _ in transport.blocks
        if request.trajectory.command_id == transport.acked_stages[1]
    )
    assert next_stage.trajectory.observation_id > transport.settling_skipped_id


def test_stage_rejects_stuck_transitional_status_on_timeout():
    transport, runner, _ = _runner(gripper="keep")
    obs_cfg = runner.configuration.recipe.observation.model_copy(update={"wall_arrival_timeout_s": 0.05})
    recipe = runner.configuration.recipe.model_copy(update={"observation": obs_cfg})
    runner.configuration = runner.configuration.model_copy(update={"recipe": recipe})
    transport.stuck_status = "SETTLING"
    with pytest.raises(ContractError, match="HOMING_UNSAFE"):
        run_homing(runner, transport.context)
    assert not transport.blocks
