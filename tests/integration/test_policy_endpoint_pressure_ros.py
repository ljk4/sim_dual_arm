"""Real localhost gRPC + DDS Runtime limits against an in-memory SI port."""

from __future__ import annotations

import json
import multiprocessing
import os
import sys
import time
import uuid
from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict
from pathlib import Path

import pytest
import yaml

pytest.importorskip("rclpy")
pytest.importorskip("grpc")
pytest.importorskip("dual_arm_policy.policy_pb2_grpc")

import grpc  # noqa: E402
import rclpy  # noqa: E402
from dual_arm_policy import policy_pb2_grpc  # noqa: E402
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from robot_api_msgs.srv import AcquireControl, ReleaseControl  # noqa: E402
from robot_ros_support.conversions import context_message, duration  # noqa: E402

from test_teleop_hardware_ros import FakePort, FakeRuntimeRecipe  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tests/fakes/policy"))

from dual_arm_runtime.runtime_config import (  # noqa: E402
    control_limits, follower_limits, load_runtime_configuration_document,
)
from dual_arm_runtime.runtime_node import RuntimeNode  # noqa: E402
from fake_provider import FakeProvider, load_fake_config  # noqa: E402
from policy_serving.server import PolicyServicer  # noqa: E402
from policy_serving.service import PolicyService  # noqa: E402
from robot_backend_hardware.common.execution import HardwareExecution  # noqa: E402
from robot_backend_hardware.common.ros_backend import CONTROL_GRID_NS, HardwareBackendNode  # noqa: E402
from robot_contracts.models import RunContext  # noqa: E402

RECIPE = ROOT / "tests/fixtures/simulation/policy_unit.yaml"
FAKE = ROOT / "tests/fakes/policy/fake_policy.yaml"
STREAM = ROOT / "shared/scenarios/marvin/mujoco/stack/profiles/control/marvin_stream.yaml"
DEADLINE_S = 0.35


class TracedPort(FakePort):
    """Log actual fake-port application separately from received policy tuples."""

    def __init__(self, profile):
        super().__init__(profile)
        self.applied = []
        self.measured = []

    def apply(self, q):
        super().apply(q)
        self.applied.append([time.monotonic_ns(), list(q)])

    def read(self):
        q, v = super().read()
        self.measured.append([time.monotonic_ns(), list(q), list(v)])
        return q, v


def _configuration(namespace, endpoint, case):
    document = yaml.safe_load(RECIPE.read_text())
    document["robot_namespace"] = namespace
    document["reset"]["enabled"] = False
    document["observation"]["reliable"] = True
    document["policy"].update(
        endpoint=endpoint, max_chunks=1 if case == "delay_ok" else 2, startup_settle_sim_ns=0,
        predict_deadline_s=DEADLINE_S, image_encoding="JPEG_RGB8",
    )
    configuration = load_runtime_configuration_document(
        document, source=str(RECIPE), base_dir=RECIPE.parent, project_root=ROOT,
    )
    return configuration.model_copy(
        update={"recipe": FakeRuntimeRecipe(**configuration.recipe.__dict__)}
    )


def _backend(namespace, endpoint, case, stop, ready, artifact):
    node = executor = execution = port = None
    error = ""
    try:
        settings = _configuration(namespace, endpoint, case)
        profile = settings.profile
        context = RunContext(profile.robot_id, profile.digest, uuid.uuid4().hex, "fake-pressure-clock", 0)
        limits = follower_limits(settings, control_limits(settings)).model_copy(
            update={"duration_grid_ns": CONTROL_GRID_NS}
        )
        execution = HardwareExecution(
            profile, context, limits, settings.control_document, profile.initial_positions,
            stream=yaml.safe_load(STREAM.read_text()), test_only=True,
        )
        port = TracedPort(profile)
        rclpy.init()
        node = HardwareBackendNode(execution, port, namespace)
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        ready.set()
        while not stop.is_set():
            executor.spin_once(timeout_sec=0.01)
    except Exception as exc:
        error = repr(exc)
    finally:
        if executor is not None:
            executor.shutdown(timeout_sec=5)
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if execution is not None:
            commands = {key: value.phase for key, value in execution.commands.items()}
        else:
            commands = {}
        artifact.write_text(json.dumps({
            "test_only": True, "source": "in_memory_si_port", "clock": "monotonic_ns",
            "error": error, "fault": None if execution is None else execution.fault,
            "commands": commands,
            "applied": [] if port is None else port.applied,
            "measured": [] if port is None else port.measured,
            "emergency_stop": False if port is None else port.stopped,
        }))


class PressureServicer(PolicyServicer):
    def __init__(self, conf, adapter, fault):
        super().__init__(PolicyService(conf, adapter), conf)
        self.fault = fault
        self.trace = []

    def Predict(self, request, context):
        index = len(self.trace)
        event = {"index": index, "start_ns": time.monotonic_ns(), "request_id": request.request_id}
        self.trace.append(event)
        try:
            if self.fault == "timeout_after_first" and index >= 1:
                event["injected_delay_s"] = 0.48
                time.sleep(0.48)
            elif self.fault in ("delay_ok", "oob_first") or index >= 1:
                event["injected_delay_s"] = 0.045
                time.sleep(0.045)
            response = super().Predict(request, context)
            if self.fault == "oob_first" or (self.fault == "oob_after_first" and index >= 1):
                value = self.config.joint_upper_bounds[0] + 1.0
                response.action.targets[0].positions[0] = value
                event["injected_out_of_bounds_rad"] = value
            return response
        finally:
            event["finish_ns"] = time.monotonic_ns()


class RuntimeTrace:
    def __init__(self):
        self.events = []

    def emit(self, event, *, context=None, fields=None, reason=None, **_):
        self.events.append({
            "event": event, "monotonic_ns": time.monotonic_ns(), "reason": reason,
            "context": asdict(context) if context is not None else None,
            "fields": fields or {},
        })
        return True

    def check_health(self):
        return None


def _wait(executor, predicate, timeout=12.0):
    until = time.monotonic() + timeout
    while not predicate() and time.monotonic() < until:
        executor.spin_once(timeout_sec=0.01)
    return bool(predicate())


def _summary_logs(episode):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from robot_api_msgs.msg import ControlEvent, ExecutionFeedback

    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(episode / "recording"), storage_id="mcap"),
        rosbag2_py.ConverterOptions("", ""),
    )
    brakes, references = [], []
    submitted = 0
    try:
        while reader.has_next():
            topic, raw, wall = reader.read_next()
            if topic == "/runtime/commands":
                submitted += 1
            elif topic.endswith("/control_events"):
                item = deserialize_message(raw, ControlEvent)
                if not item.is_chunk and item.phase in ("STOPPING", "CANCELED", "COMPLETED"):
                    brakes.append({
                        "phase": item.phase, "backend_time_ns": item.backend_time_ns,
                        "recorded_at_ns": wall, "reason": item.reason,
                    })
            elif topic.endswith("/execution_feedback"):
                item = deserialize_message(raw, ExecutionFeedback)
                references.append({
                    "phase": item.phase, "kind": item.reference_kind, "reason": item.stop_reason,
                    "backend_time_ns": item.measurement_backend_time_ns,
                    "positions": list(item.reference_positions),
                    "velocities": list(item.reference_velocities),
                    "measured": list(item.measured_positions), "recorded_at_ns": wall,
                })
    finally:
        reader.close()
    return submitted, brakes, references


@pytest.mark.parametrize("case", ["delay_ok", "oob_first", "timeout_after_first", "oob_after_first"])
def test_policy_endpoint_pressure(case, tmp_path):
    supplied = os.environ.get("M4_PRESSURE_ROOT")
    artifact = Path(supplied) / case if supplied else tmp_path / case
    artifact.mkdir(parents=True, exist_ok=False)
    conf, fake = load_fake_config(FAKE)
    servicer = PressureServicer(conf, FakeProvider(conf, fake), case)
    server = grpc.server(ThreadPoolExecutor(max_workers=4))
    policy_pb2_grpc.add_PolicyServiceServicer_to_server(servicer, server)
    port_number = server.add_insecure_port("127.0.0.1:0")
    assert port_number
    endpoint = f"127.0.0.1:{port_number}"
    server.start()

    namespace = f"/pressure_{uuid.uuid4().hex[:8]}"
    context = multiprocessing.get_context("spawn")
    stop, ready = context.Event(), context.Event()
    process = context.Process(
        target=_backend, args=(namespace, endpoint, case, stop, ready, artifact / "fake_port.json"),
    )
    process.start()
    runtime = monitor = executor = None
    manifest = {}
    runtime_trace = RuntimeTrace()
    contention = None
    acquired_after = None
    failure = None
    try:
        assert ready.wait(10), "fake port never ready"
        rclpy.init()
        configuration = _configuration(namespace, endpoint, case)
        runtime = RuntimeNode(
            configuration, artifact, True, log=runtime_trace, run_id=f"pressure-{case}",
            initial_episode_id=f"pressure-{case}", episode_output=artifact / "episode",
        )
        monitor = Node(f"pressure_observer_{uuid.uuid4().hex[:8]}")
        acquire = monitor.create_client(AcquireControl, namespace + "/acquire_control")
        release = monitor.create_client(ReleaseControl, namespace + "/release_control")
        executor = MultiThreadedExecutor(num_threads=4)
        executor.add_node(runtime)
        executor.add_node(monitor)
        assert _wait(executor, lambda: bool(servicer.trace) or runtime.done.is_set())
        if servicer.trace:
            run_context = runtime._episode.context
            assert run_context is not None
            request = AcquireControl.Request(
                context=context_message(run_context), owner_id="pressure-contender",
                duration=duration(1_000_000_000),
            )
            competing = acquire.call_async(request)
            assert _wait(executor, competing.done, 3)
            reply = competing.result()
            contention = {"success": reply.success, "reason": reply.reason}
        assert _wait(executor, runtime.done.is_set), runtime.shutdown_details()
        failure = runtime.failure_reason
        if servicer.trace:
            renew = acquire.call_async(request)
            assert _wait(executor, renew.done, 3)
            reply = renew.result()
            acquired_after = {"success": reply.success, "reason": reply.reason}
            if reply.success:
                returned = release.call_async(
                    ReleaseControl.Request(context=request.context, lease_id=reply.lease_id)
                )
                assert _wait(executor, returned.done, 3)
                assert returned.result().success
        manifest = json.loads((artifact / "episode/manifest.json").read_text())
    finally:
        if runtime is not None and not runtime.done.is_set():
            runtime.request_shutdown("TEST_END")
            if executor is not None:
                _wait(executor, runtime.done.is_set, 7)
        if executor is not None:
            executor.shutdown(timeout_sec=5)
        if runtime is not None:
            runtime.destroy_node()
        if monitor is not None:
            monitor.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        stop.set()
        process.join(timeout=5)
        if process.is_alive():
            process.terminate()
            process.join(timeout=3)
        server.stop(0.5).wait(timeout=1)
        (artifact / "rpc_trace.json").write_text(json.dumps(servicer.trace, indent=2))
        (artifact / "runtime_trace.json").write_text(json.dumps(runtime_trace.events, indent=2))

    submitted, brakes, references = _summary_logs(artifact / "episode")
    meter = json.loads((artifact / "fake_port.json").read_text())
    initial = tuple(configuration.profile.initial_positions)
    intervals = {"rad": [], "m": []}
    for _, q in meter["applied"]:
        for value, base, joint in zip(q, initial, configuration.profile.joints, strict=True):
            assert joint.minimum <= value <= joint.maximum
            intervals[joint.unit].append(abs(value - base))
    max_motion = max(max(intervals["rad"]), max(intervals["m"]))
    terminal = next((row for row in reversed(references) if row["phase"] in {
        "COMPLETED", "CANCELED",
    }), None)
    stopped_error = max(
        abs(a - b) for a, b in zip(terminal["positions"], meter["measured"][-1][1], strict=True)
    ) if terminal else None
    summary = {
        "test_only": True, "endpoint": "isolated local gRPC fault injection; no physical control",
        "case": case, "predict_deadline_s": DEADLINE_S,
        "runtime": manifest["runtime"], "failure": failure,
        "lease_contention": contention, "lease_reacquired_after_runtime": acquired_after,
        "submitted_or_recorded_command_messages": submitted, "terminal_events": brakes,
        "execution_feedback": references,
        "max_applied_delta_from_initial": {unit: max(values) for unit, values in intervals.items()},
        "final_fake_state_vs_terminal_reference_max_axis_si": stopped_error,
        "runtime_predict_rpc": [
            event for event in runtime_trace.events
            if event["event"] in {"policy.rpc.completed", "policy.rpc.failed"}
            and event["fields"].get("rpc") == "Predict"
        ],
    }
    (artifact / "summary.json").write_text(json.dumps(summary, indent=2))
    assert not meter["error"] and not meter["fault"], summary
    assert manifest["test_only"] and manifest["recording"]["complete"]
    assert contention and not contention["success"] and "CONTROL_BUSY" in contention["reason"]
    assert acquired_after and acquired_after["success"]
    if case == "delay_ok":
        assert not failure, summary
        assert submitted == 1 and max_motion > 0, summary
    elif case == "oob_first":
        assert "POLICY_ACTION_MISMATCH" in failure and "outside the robot joint range" in failure
        assert submitted == 0 and max_motion == 0
    else:
        reason = "POLICY_RPC_DEADLINE_EXCEEDED" if case.startswith("timeout") else "POLICY_ACTION_MISMATCH"
        assert reason in failure, summary
        assert submitted == 1 and max_motion > 0, summary
        assert any(row["kind"] == "BRAKE" and row["phase"] == "STOPPING" for row in references), summary
        assert stopped_error is not None and stopped_error < 1e-6, summary
        assert any(row["phase"] == "STOPPING" for row in brakes), summary
        assert any(row["phase"] == "CANCELED" for row in references), summary
        final = next(row for row in reversed(references) if row["phase"] == "CANCELED")
        assert max(abs(v) for v in final["velocities"]) < 1e-8
        assert max(abs(a - b) for a, b in zip(final["positions"], final["measured"], strict=True)) < 1e-6


def test_interactive_runtime_reuses_transport_and_homes_on_the_leased_follower(tmp_path):
    """Two completed policy sessions and a multi-block return, on a fake SI port only."""
    endpoint_config, fake = load_fake_config(FAKE)
    provider = FakeProvider(endpoint_config, fake)
    servicer = PressureServicer(endpoint_config, provider, "delay_ok")
    server = grpc.server(ThreadPoolExecutor(max_workers=4))
    policy_pb2_grpc.add_PolicyServiceServicer_to_server(servicer, server)
    endpoint = f"127.0.0.1:{server.add_insecure_port('127.0.0.1:0')}"
    server.start()
    namespace = f"/return_{uuid.uuid4().hex[:8]}"
    context = multiprocessing.get_context("spawn")
    stop, ready = context.Event(), context.Event()
    backend = context.Process(
        target=_backend, args=(namespace, endpoint, "delay_ok", stop, ready, tmp_path / "port.json")
    )
    backend.start()
    runtime = executor = None
    trace = RuntimeTrace()
    try:
        assert ready.wait(10), "fake port never ready"
        rclpy.init()
        configuration = _configuration(namespace, endpoint, "delay_ok")
        goal = list(configuration.profile.initial_positions)
        goal[0] += 0.2
        homing = configuration.recipe.homing.model_copy(update={
            "on_start": True, "on_finish": True, "target": tuple(goal), "velocity_scale": 0.12,
        })
        recipe = configuration.recipe.model_copy(update={
            "homing": homing,
            "recording": type(configuration.recipe.recording)(mode="off"),
        })
        configuration = configuration.model_copy(update={"recipe": recipe})
        runtime = RuntimeNode(configuration, tmp_path / "episodes", False, log=trace,
                              retain_policy_connection=True)
        executor = MultiThreadedExecutor(num_threads=4)
        executor.add_node(runtime)

        first = runtime.start_episode()
        assert _wait(executor, lambda: runtime.done.is_set() and not runtime.worker_alive(), 25)
        if runtime.failure_reason:
            pytest.fail(runtime.failure_reason + "\n" + "\n".join(
                str((event["event"], event["reason"], event["fields"])) for event in trace.events
            ), pytrace=False)
        connection = runtime._episode.policy_connection
        assert connection is not None and not connection.session_id
        second = runtime.start_episode()
        assert _wait(executor, lambda: runtime.done.is_set() and not runtime.worker_alive(), 25)
        if runtime.failure_reason:
            pytest.fail(runtime.failure_reason + "\n" + "\n".join(
                str((event["event"], event["reason"], event["fields"])) for event in trace.events
            ), pytrace=False)
        assert runtime._episode.policy_connection is connection

        assert first != second
        assert len(set(provider.closed)) == 2
        states = [event for event in trace.events if event["event"] == "homing.stage_completed"]
        assert len(states) >= 3  # At least first startup and both post-policy returns.
        assert any(event["fields"]["blocks"] > 1 for event in states)
        for episode_id in (first, second):
            files = sorted(path.name for path in (tmp_path / "episodes" / episode_id).iterdir())
            assert files == ["summary.json", "task_result.json"]
    finally:
        if runtime is not None and runtime.worker_alive():
            runtime.request_shutdown("SIGTERM")
            if executor is not None:
                _wait(executor, lambda: not runtime.worker_alive(), 12)
        if executor is not None:
            executor.shutdown(timeout_sec=5)
        if runtime is not None:
            runtime.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        stop.set()
        backend.join(12)
        if backend.is_alive():
            backend.terminate()
            backend.join(4)
        server.stop(0).wait(5)
    port = json.loads((tmp_path / "port.json").read_text())
    assert port["test_only"] and not port["fault"] and not port["error"]
    assert port["applied"][-1][1][0] == pytest.approx(goal[0], abs=1e-8)
