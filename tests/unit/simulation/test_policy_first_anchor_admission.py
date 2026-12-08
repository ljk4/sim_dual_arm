"""Policy startup latency must retain the real bounded-follower admission rules."""

import threading
from types import SimpleNamespace

import pytest
from dual_arm_runtime.chunk_stream import PolicyStreamRunner
from dual_arm_runtime.policy_client import PolicyObservation, PolicyPrediction
from dual_arm_runtime.runtime_config import follower_limits
from robot_backend_sim.common.config.stream_config import load_stream_config
from robot_backend_sim.common.motion.motion_math import (
    compute_active_chunk_anchor,
    compute_idle_chunk_anchor,
    validate_first_chunk,
)
from robot_backend_sim.common.motion.motion_types import Phase
from robot_contracts.capture_clock import sample_duration_ns
from robot_contracts.models import ContractError, RunContext
from robot_trajectory.follower import prepare_submitted_follower
from robot_trajectory.stream_schedule import boundary_rejection
from robot_trajectory.trajectory_generation import generate_follower_plan
from test_policy_stream import _IO, MODEL_DIGEST, ROOT, policy_configuration

PERIOD_NS = 33_333_333
GRID_NS = 2_000_000
CAPTURE_ORIGIN_NS = 1_000_000_000
STREAM_CONFIG = ROOT / "shared/scenarios/marvin/mujoco/stack/profiles/control/marvin_stream.yaml"


@pytest.fixture(autouse=True)
def _isolate_observation_codec(monkeypatch):
    """Keep this admission test independent of protobuf and camera wire encoding."""

    def domain_observation(exact, profile, policy, _required_camera_names):
        joints = exact.state.payload.joints
        return PolicyObservation(
            observation_id=exact.observation_id,
            reference_robot_time_ns=exact.stamp_ns,
            state_seq=exact.state_seq,
            joint_names=profile.joint_names,
            positions=tuple(joints.position),
            velocities=tuple(joints.velocity),
            cameras=(),
            task_id=policy.task_id,
            task_text=policy.task_text,
        )

    monkeypatch.setattr("dual_arm_runtime.chunk_stream.observation_from_exact", domain_observation)


class _AdmissionIO(_IO):
    """Advance a virtual backend clock while keeping captures on the 30 Hz grid."""

    def __init__(self, profile, context):
        super().__init__(profile, context, period_ns=PERIOD_NS)
        self.now_ns = CAPTURE_ORIGIN_NS
        self.capture_index = 0

    def robot_time_ns(self):
        return self.now_ns

    def wait_observation(self, after, timeout, stop):
        while CAPTURE_ORIGIN_NS + sample_duration_ns(PERIOD_NS, self.capture_index) < self.now_ns:
            self.capture_index += 1
        stamp = CAPTURE_ORIGIN_NS + sample_duration_ns(PERIOD_NS, self.capture_index)
        self.capture_index += 1
        observation = super().wait_observation(after, timeout, stop)
        observation.stamp_ns = stamp
        self.now_ns = stamp
        return observation


class _DelayedClient:
    """Model RPC latency through virtual time, without sleeps or a remote service."""

    session_id = "session-1"

    def __init__(self, policy, profile, io, delays_ns):
        self.policy = policy
        self.profile = profile
        self.required_camera_names = profile.camera_names
        self.io = io
        self.delays_ns = iter(delays_ns)
        self.calls = 0

    def predict(self, context, session_id, request_id, observation, deadline_s=None):
        delay_ns = next(self.delays_ns)
        self.io.now_ns += delay_ns
        self.calls += 1
        return PolicyPrediction(
            session_id,
            request_id,
            context,
            observation.observation_id,
            MODEL_DIGEST,
            self.profile.joint_names,
            tuple(
                (index + 1) * self.policy.action_period_ns
                for index in range(self.policy.chunk_size)
            ),
            (tuple(observation.positions),) * self.policy.chunk_size,
            delay_ns,
        )


class _AdmissionControl:
    """Use production first/successor admission with an explicitly advanced clock."""

    lease_id = "lease-1"

    def __init__(self, configuration, io, limits, *, submit_delay_ns=2_000_000):
        self.profile = configuration.profile
        self.io = io
        self.limits = limits
        self.stream = load_stream_config(STREAM_CONFIG)
        self.submit_delay_ns = submit_delay_ns
        self.previews = []
        self.accepted = []
        self.accepted_at = []

    def get_anchor(self, context, start_backend_time_ns=None):
        if not self.accepted:
            anchor = compute_idle_chunk_anchor(
                instance_id="backend",
                motion_seq=0,
                hold_positions=self.profile.initial_positions,
                profile_digest=self.profile.digest,
                now_sim_ns=self.io.now_ns,
                stream_config=self.stream,
                step_ns=GRID_NS,
                start_backend_time_ns=start_backend_time_ns,
            )
        else:
            active = self.accepted[-1]
            # Apply the queued block at its fixed start before exposing its successor.
            self.io.now_ns = max(self.io.now_ns, active.start_backend_time_ns)
            anchor = compute_active_chunk_anchor(
                SimpleNamespace(active=active, pending=None, stream_id=active.anchor.stream_id),
                Phase.RUNNING,
                start_backend_time_ns,
                self.profile.digest,
            )
        self.previews.append(anchor)
        return anchor

    def prepare(self, request):
        plan = generate_follower_plan(request, self.profile, self.limits)
        return prepare_submitted_follower(request, plan, self.profile, self.limits)

    def validate_first(self, prepared, now_ns):
        validate_first_chunk(
            prepared,
            phase=Phase.IDLE,
            instance_id="backend",
            motion_seq=0,
            stream_config=self.stream,
            step_ns=GRID_NS,
            now_sim_ns=now_ns,
            hold_positions=self.profile.initial_positions,
            profile_digest=self.profile.digest,
            profile_joints=self.profile.joints,
            max_accelerations=self.limits.max_accelerations,
        )

    def submit_follower(self, request):
        prepared = self.prepare(request)
        self.io.now_ns += self.submit_delay_ns
        if not self.accepted:
            self.validate_first(prepared, self.io.now_ns)
        else:
            previous = self.accepted[-1]
            reason, _ = boundary_rejection(
                previous,
                prepared,
                stream_id=previous.anchor.stream_id,
                profile_digest=self.profile.digest,
                joints=self.profile.joints,
                max_accelerations=self.limits.max_accelerations,
                now_sim_ns=self.io.now_ns,
                min_lead_ns=self.stream.min_lead_ns,
                max_observation_age_ns=self.stream.max_observation_age_ns,
                step_ns=GRID_NS,
            )
            if reason is not None:
                raise ContractError(reason, "successor admission rejected")
        self.accepted.append(prepared)
        self.accepted_at.append(self.io.now_ns)
        return SimpleNamespace(
            reference=SimpleNamespace(
                chunk_seq=prepared.seq,
                accepted_backend_time_ns=self.io.now_ns,
                accepted_wall_time_ns=1,
                request=request,
            ),
            execution=SimpleNamespace(phase="STARTED"),
            queried=False,
            submit_attempts=1,
        )


def _admission_runner(tmp_path, delays_ns, *, submit_delay_ns=2_000_000):
    configuration = policy_configuration(tmp_path, settle_ns=0)
    recipe = configuration.recipe
    policy = recipe.policy.model_copy(
        update={
            "action_period_ns": PERIOD_NS,
            "chunk_size": 50,
            "max_chunks": len(delays_ns),
            "async_inference": False,
            "prefetch_lead_ns": 200_000_000,
        }
    )
    follower = recipe.follower.model_copy(
        update={
            "target_count": 30,
            "duration_grid_ns": GRID_NS,
        }
    )
    configuration = configuration.model_copy(
        update={
            "recipe": recipe.model_copy(update={"policy": policy, "follower": follower}),
        }
    )
    profile = configuration.profile
    context = RunContext("marvin", profile.digest, "backend", "sim", 1, "episode", 1)
    io = _AdmissionIO(profile, context)
    limits = follower_limits(configuration, configuration.control_document["max_accelerations"])
    control = _AdmissionControl(configuration, io, limits, submit_delay_ns=submit_delay_ns)
    client = _DelayedClient(policy, profile, io, delays_ns)
    runner = PolicyStreamRunner(
        configuration,
        context,
        "episode",
        "task",
        io,
        control,
        client,
        limits,
        stop_requested=threading.Event(),
        clock=lambda: 0.0,
    )
    return runner, io, control, client


@pytest.mark.parametrize("delay_ns", [200_000_000, 210_000_000])
def test_first_policy_anchor_is_refreshed_after_delayed_prediction(tmp_path, delay_ns):
    runner, io, control, client = _admission_runner(tmp_path, [delay_ns])
    runner.source.begin(runner.context, runner.episode_id, runner.task_id)
    observation = io.wait_observation(0, 2.0, threading.Event())
    original_anchor = control.get_anchor(runner.context)
    _, prediction = runner._acquire_chunk_prediction(
        1, original_anchor, observation, runner._simulation_deadline(original_anchor)
    )
    original_request, _ = runner._request(
        observation, original_anchor, prediction, 1, "old-first", final=True
    )
    original_plan = control.prepare(original_request)
    with pytest.raises(ContractError) as caught:
        control.validate_first(original_plan, io.now_ns + control.submit_delay_ns)
    assert caught.value.reason == "CHUNK_LATE"

    runner._run_chunk(1, observation, original_anchor, prediction)

    assert client.calls == runner.chunks == len(control.accepted) == 1
    refreshed = control.previews[-1]
    assert refreshed.stream_id == original_anchor.stream_id
    assert refreshed.predecessor_seq == original_anchor.predecessor_seq == 0
    assert refreshed.start_backend_time_ns > original_anchor.start_backend_time_ns
    assert control.accepted[0].window.observation_time_ns == observation.stamp_ns
    assert control.accepted[0].window.observation_id == observation.observation_id
    assert control.accepted[0].window.target_count == 30
    assert len(io.commands[0].trajectory.targets) == 50
    assert control.accepted_at[0] <= refreshed.start_backend_time_ns - control.stream.min_lead_ns


def test_first_admission_still_closes_one_nanosecond_after_minimum_lead(tmp_path):
    runner, io, control, _ = _admission_runner(tmp_path, [0])
    runner.run()
    prepared = control.accepted[0]
    deadline_ns = prepared.start_backend_time_ns - control.stream.min_lead_ns
    control.validate_first(prepared, deadline_ns)
    with pytest.raises(ContractError) as caught:
        control.validate_first(prepared, deadline_ns + 1)
    assert caught.value.reason == "CHUNK_LATE"


@pytest.mark.parametrize(
    ("delay_ns", "submit_delay_ns", "reason"),
    [
        (460_000_000, 2_000_000, "INSUFFICIENT_HORIZON"),
        (300_000_000, 210_000_000, "OBSERVATION_STALE"),
    ],
)
def test_refreshed_first_anchor_preserves_horizon_and_observation_age_rejection(
    tmp_path, delay_ns, submit_delay_ns, reason
):
    runner, _, control, _ = _admission_runner(tmp_path, [delay_ns], submit_delay_ns=submit_delay_ns)
    with pytest.raises(ContractError) as caught:
        runner.run()
    assert caught.value.reason == reason
    assert runner.chunks == 0
    assert control.accepted == []


def test_only_first_anchor_refreshes_and_three_chunks_keep_fixed_successor_handoffs(tmp_path):
    runner, _, control, client = _admission_runner(tmp_path, [210_000_000, 20_000_000, 20_000_000])
    runner.run()

    assert runner.chunks == client.calls == len(control.accepted) == 3
    assert len(control.previews) == 4
    assert [anchor.predecessor_seq for anchor in control.previews] == [0, 0, 1, 2]
    assert [chunk.seq for chunk in control.accepted] == [1, 2, 3]
    for previous, successor in zip(control.accepted, control.accepted[1:], strict=False):
        assert successor.start_backend_time_ns == previous.end_backend_time_ns
        assert successor.anchor.reference == previous.sample_at(previous.end_backend_time_ns)
    assert all(chunk.window.target_count == 30 for chunk in control.accepted)
    assert all(
        accepted_ns <= chunk.start_backend_time_ns - control.stream.min_lead_ns
        for chunk, accepted_ns in zip(control.accepted, control.accepted_at, strict=True)
    )
