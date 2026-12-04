"""Real DDS/MCAP teleop lifecycle against a test-only SI hardware I/O port."""

from __future__ import annotations

import json
import multiprocessing
import sys
import threading
import time
import uuid
from pathlib import Path
from queue import Empty

import numpy as np
import pytest
import yaml

pytest.importorskip("rclpy")
import rclpy
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import Joy

ROOT = Path(__file__).resolve().parents[2]
for source in (
    "hardware/tianji/src",
    "runtime/ros2/ros/dual_arm_runtime",
    "shared/common/python/contracts/src",
    "shared/common/python/ros_support/src",
    "shared/common/python/run_logging/src",
    "shared/common/python/trajectory/src",
    "shared/common/python/teleop/src",
):
    sys.path.insert(0, str(ROOT / source))

from dual_arm_runtime.runtime_config import (  # noqa: E402
    RuntimeRecipe,
    control_limits,
    follower_limits,
    load_runtime_configuration_document,
)
from dual_arm_runtime.runtime_node import RuntimeNode  # noqa: E402
from dual_arm_runtime.scenario_runtime import resolve_scenario_runtime  # noqa: E402
from dual_arm_runtime.teleop.export import export_teleop_episode  # noqa: E402
from robot_backend_hardware.common.execution import HardwareExecution  # noqa: E402
from robot_backend_hardware.common.ros_backend import CONTROL_GRID_NS, HardwareBackendNode  # noqa: E402
from robot_contracts.models import RunContext  # noqa: E402


class FakePort:
    """Immediate reference tracking; it proves transport, never physical response."""

    capture_hz = 30

    def __init__(self, profile):
        self.profile = profile
        self.q = np.array(profile.initial_positions)
        self.previous = self.q.copy()
        self.at = time.monotonic()
        self.lock = threading.Lock()
        self.closed = self.stopped = False

    def read(self):
        with self.lock:
            now = time.monotonic()
            velocity = (self.q - self.previous) / max(1e-6, now - self.at)
            self.previous, self.at = self.q.copy(), now
            return tuple(self.q), tuple(velocity)

    def apply(self, q):
        with self.lock:
            self.q = np.array(q)

    def capture(self, *, allow_wait=False):
        frames = {}
        for camera in self.profile.cameras:
            focal = camera.width * 0.625
            camera_matrix = [
                [focal, 0.0, camera.width / 2.0],
                [0.0, focal, camera.height / 2.0],
                [0.0, 0.0, 1.0],
            ]
            frames[camera.name] = (
                np.full((camera.height, camera.width, 3), 80, dtype=np.uint8),
                {"camera_matrix": camera_matrix},
                time.monotonic(),
                round(time.monotonic() * 1000),
            )
        return frames

    def emergency_stop(self):
        self.stopped = True

    def close(self):
        self.closed = True


class FakeRuntimeRecipe(RuntimeRecipe):
    @property
    def test_only(self):
        return True


def load_test_configuration(namespace):
    """Resolve the identical test binding in the two deployment processes."""
    resolved = resolve_scenario_runtime(
        robot="marvin",
        backend="tianji",
        task="stack",
        role="teleop",
        shared_root=ROOT / "shared",
        project_root=ROOT,
    )
    document = resolved.document
    document["robot_namespace"] = namespace
    configuration = load_runtime_configuration_document(
        document,
        source=resolved.source,
        base_dir=resolved.base_dir,
        project_root=ROOT,
        selection=resolved.selection,
    )
    return configuration.model_copy(
        update={"recipe": FakeRuntimeRecipe(**configuration.recipe.__dict__)}
    )


def run_fake_hardware_backend(namespace, ready, stop, results):
    """Use the real separate-process deployment with only a fake device port."""
    backend = executor = execution = port = None
    error = ""
    try:
        configuration = load_test_configuration(namespace)
        profile = configuration.profile
        context = RunContext(
            profile.robot_id, profile.digest, uuid.uuid4().hex, "test-hardware-monotonic", 0
        )
        stream_path = ROOT / "shared/robots/marvin/profiles/control/marvin_stream_teleop.yaml"
        execution = HardwareExecution(
            profile,
            context,
            follower_limits(configuration, control_limits(configuration)).model_copy(
                update={"duration_grid_ns": CONTROL_GRID_NS}
            ),
            configuration.control_document,
            profile.initial_positions,
            stream=yaml.safe_load(stream_path.read_text()),
            test_only=True,
        )
        port = FakePort(profile)
        rclpy.init()
        backend = HardwareBackendNode(execution, port, namespace)
        executor = SingleThreadedExecutor()
        executor.add_node(backend)
        ready.set()
        while not stop.is_set():
            executor.spin_once(timeout_sec=0.01)
    except Exception as exception:
        error = repr(exception)
    finally:
        if executor is not None:
            executor.shutdown(timeout_sec=5)
        if backend is not None:
            backend.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        results.put(
            {
                "error": error,
                "commands": {}
                if execution is None
                else {key: value.phase for key, value in execution.commands.items()},
                "fault": "" if execution is None else execution.fault,
                "closed": port is not None and port.closed,
                "stopped": port is not None and port.stopped,
            }
        )


@pytest.mark.parametrize("pause_method", ("release", "timeout"))
def test_fake_hardware_teleop_pause_resume_and_human_acceptance(tmp_path, pause_method):
    namespace = "/teleop_hardware_" + uuid.uuid4().hex[:8]
    configuration = load_test_configuration(namespace)
    process_context = multiprocessing.get_context("spawn")
    ready, stop = process_context.Event(), process_context.Event()
    results = process_context.Queue()
    process = process_context.Process(
        target=run_fake_hardware_backend, args=(namespace, ready, stop, results)
    )
    runtime = joy_node = executor = None
    backend_result = None
    process.start()
    try:
        deadline = time.monotonic() + 15
        while not ready.wait(timeout=0.05) and process.is_alive() and time.monotonic() < deadline:
            pass
        assert ready.is_set(), "fake hardware backend did not become ready"
        rclpy.init()
        runtime = RuntimeNode(
            configuration,
            tmp_path,
            False,
            run_id="teleop-hardware-test",
            initial_episode_id="teleop-hardware-test",
            episode_output=tmp_path / "raw",
        )
        joy_node = Node("teleop_hardware_test_input")
        publisher = joy_node.create_publisher(Joy, "/teleop/joy", 10)
        executor = MultiThreadedExecutor(num_threads=4)
        for node in (runtime, joy_node):
            executor.add_node(node)

        def send(seconds, axes=None, buttons=None):
            deadline = time.monotonic() + seconds
            publish_at = 0.0
            while time.monotonic() < deadline:
                if time.monotonic() >= publish_at:
                    publisher.publish(Joy(axes=axes or [0.0] * 6, buttons=buttons or [0] * 16))
                    publish_at = time.monotonic() + 0.02
                executor.spin_once(timeout_sec=0.005)

        send(1.0)
        start = [0] * 16
        start[6] = 1
        send(0.15, buttons=start)
        send(0.8)
        motion = [0.0] * 6
        motion[4], motion[1] = -1.0, 0.25
        send(1.2, axes=motion)
        if pause_method == "timeout":
            until = time.monotonic() + 0.8
            while time.monotonic() < until:
                executor.spin_once(timeout_sec=0.005)
            assert runtime.teleop.pause.is_set()
            assert len(runtime._terminal_execution) == 1
            assert next(iter(runtime._terminal_execution.values())).phase == "CANCELED"
            send(0.2, axes=motion)  # held Deadman after reconnect cannot rearm
            assert len(runtime._expected_requests) == 1
            send(0.2)
        else:
            send(0.8)
        motion[1] = -0.2
        send(1.0, axes=motion)
        send(0.8)
        send(0.15, buttons=start)
        until = time.monotonic() + 8.0
        while not runtime.done.is_set() and time.monotonic() < until:
            send(0.05)
        assert runtime.done.is_set(), runtime.shutdown_details()
        assert not runtime.failure_reason, runtime.failure_reason
        assert len(runtime._terminal_execution) == 2
        assert all(value.phase == "CANCELED" for value in runtime._terminal_execution.values())
        manifest = json.loads((tmp_path / "raw/manifest.json").read_text())
        result = json.loads((tmp_path / "raw/task_result.json").read_text())
        assert manifest["recording"]["complete"] is True
        assert manifest["test_only"] is True
        assert manifest["control_source"] == "teleop_gamepad"
        assert result["evaluation_source"] == "human"
        assert result["human_accepted"] is True
        quality = export_teleop_episode(tmp_path / "raw", tmp_path / "export")
        assert quality["qualified"], quality
        labels = json.loads((tmp_path / "export/labels.json").read_text())["labels"]
        assert any(row["is_active"] for row in labels)
        assert any(not row["is_active"] for row in labels)
        assert len({row["command_id"] for row in labels}) == 2
        assert all(
            right["observation_backend_time_ns"] == left["label_backend_time_ns"]
            for left, right in zip(labels, labels[1:], strict=False)
        )
        assert {row["observation_period_ns"] for row in labels} == {30_000_000, 40_000_000}
    finally:
        if runtime is not None:
            runtime.request_shutdown("TEST_END")
            until = time.monotonic() + 15
            while executor is not None and runtime.worker_alive() and time.monotonic() < until:
                executor.spin_once(timeout_sec=0.01)
        if executor is not None:
            executor.shutdown(timeout_sec=5)
        for node in (runtime, joy_node):
            if node is not None:
                node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        stop.set()
        process.join(timeout=8)
        if process.is_alive():
            process.terminate()
            process.join(timeout=3)
        if process.is_alive():
            process.kill()
            process.join(timeout=3)
        try:
            backend_result = results.get(timeout=2)
        except Empty:
            backend_result = {
                "error": f"backend exited with {process.exitcode} without reporting results"
            }
        finally:
            results.close()
            results.join_thread()
            process.close()
    assert backend_result is not None
    assert backend_result["error"] == "", backend_result
    assert backend_result["fault"] == "", backend_result
    assert len(backend_result["commands"]) == 2
    assert all(phase == "CANCELED" for phase in backend_result["commands"].values())
    assert backend_result["closed"] and backend_result["stopped"]
