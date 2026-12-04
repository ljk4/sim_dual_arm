"""Partial failures must not skip physical stop or ROS resource teardown."""

import sys
import threading
from types import SimpleNamespace

import pytest
from rclpy.node import Node
from robot_backend_hardware.common.ros_backend import HardwareBackendNode
from robot_backend_hardware.tianji import backend
from robot_backend_hardware.tianji.robot_io import TianJiRobotIO


def action(calls, name, error=None):
    """Build a fake resource operation that can fail after recording its attempt."""

    def invoke(*args, **kwargs):
        calls.append(name)
        if error is not None:
            raise error

    return invoke


@pytest.mark.parametrize("owner_alive", [False, True])
def test_node_shutdown_attempts_close_and_ros_destroy_when_stop_raises(monkeypatch, owner_alive):
    calls = []
    stop_error = RuntimeError("APEX soft stop failed")
    close_error = RuntimeError("device cleanup failed")
    node = object.__new__(HardwareBackendNode)
    node._closing = threading.Event()
    node.worker = SimpleNamespace(join=action(calls, "join"), is_alive=lambda: owner_alive)
    node.port = SimpleNamespace(
        emergency_stop=action(calls, "stop", stop_error),
        close=action(calls, "close", close_error),
    )
    monkeypatch.setattr(Node, "destroy_node", action(calls, "ros-destroy"))
    with pytest.raises(RuntimeError) as caught:
        node.destroy_node()
    assert calls == ["join", "stop", "close", "ros-destroy"]
    assert node._closing.is_set()
    if owner_alive:
        assert str(caught.value) == "hardware owner did not stop before ROS teardown"
    else:
        assert caught.value is stop_error


@pytest.mark.parametrize("join_failure", [False, True])
def test_io_close_attempts_all_device_groups_after_cleanup_failure(join_failure):
    calls = []
    join_error = RuntimeError("serial worker join failed")
    camera_error = RuntimeError("camera close failed")
    port = object.__new__(TianJiRobotIO)
    port._closing = threading.Event()
    port._threads = [
        SimpleNamespace(join=action(calls, "join-left", join_error if join_failure else None)),
        SimpleNamespace(join=action(calls, "join-right")),
    ]
    port.devices = SimpleNamespace(
        cameras=SimpleNamespace(stop_all=action(calls, "cameras", camera_error)),
        grippers={
            "left": SimpleNamespace(
                stop=action(calls, "left-gripper", RuntimeError("serial close"))
            ),
            "right": SimpleNamespace(stop=action(calls, "right-gripper")),
        },
        arms=SimpleNamespace(stop=action(calls, "arms", RuntimeError("APEX disconnect"))),
    )
    with pytest.raises(RuntimeError) as caught:
        port.close()
    assert caught.value is (join_error if join_failure else camera_error)
    assert calls == ["join-left", "join-right", "cameras", "left-gripper", "right-gripper", "arms"]
    assert port._closing.is_set()


def prepare_backend_main(
    monkeypatch, tmp_path, calls, *, start_error=None, spin_error=None, stop_limit_error=None
):
    """Replace main's device and ROS boundaries; configuration stays in memory."""
    profile = SimpleNamespace(
        robot_id="fake-robot",
        digest="fake-profile",
        joint_names=("joint",),
        initial_positions=(0.0,),
    )
    recipe = {
        "robot_profile": "profile.json",
        "control_constraints": "control.yaml",
        "follower_config": "follower.yaml",
        "stream": "stream.yaml",
        "devices": "devices.yaml",
    }
    documents = {
        "recipe.yaml": recipe,
        "control.yaml": {"joint_names": ["joint"], "max_accelerations": [1.0]},
        "follower.yaml": {
            "joint_names": ["joint"],
            "max_target_deviations": [0.01],
            "target_count": 2,
            "max_terminal_tail_duration_s": 1.0,
        },
        "stream.yaml": {},
    }
    monkeypatch.setattr(
        sys, "argv", ["backend", "--config", str(tmp_path / "recipe.yaml"), "--enable-motion"]
    )
    monkeypatch.setattr(backend, "resolve_shared_root", lambda _path: tmp_path / "shared")
    monkeypatch.setattr(
        backend, "read_yaml_unique_mapping", lambda path, **kwargs: documents[path.name]
    )
    monkeypatch.setattr(backend, "load_profile", lambda *args: profile)
    monkeypatch.setattr(backend, "load_config", lambda *args: object())
    monkeypatch.setattr(backend, "container_data_root", lambda: tmp_path)
    monkeypatch.setattr(backend, "logs_root", lambda *args: tmp_path / "logs")
    monkeypatch.setattr(backend.logging, "basicConfig", lambda **kwargs: None)
    monkeypatch.setattr(backend, "RotatingFileHandler", lambda *args, **kwargs: None)
    def stop_limits(_control):
        calls.append("stop-velocity-limits")
        if stop_limit_error is not None:
            raise stop_limit_error
        return (0.01,)

    port = SimpleNamespace(
        capture_hz=30,
        position_hold_axes=(0,),
        stop_velocity_limits=stop_limits,
        start=action(calls, "port-start", start_error),
        read=lambda: ((0.0,), (0.0,)),
        close=action(calls, "port-close", RuntimeError("close after startup failure")),
    )
    monkeypatch.setattr(backend, "TianJiRobotIO", lambda *args, **kwargs: port)
    monkeypatch.setattr(backend, "HardwareExecution", lambda *args, **kwargs: SimpleNamespace())
    node = SimpleNamespace(destroy_node=action(calls, "node-destroy", RuntimeError("node cleanup")))
    monkeypatch.setattr(backend, "HardwareBackendNode", lambda *args, **kwargs: node)
    executor = SimpleNamespace(
        add_node=action(calls, "add-node"),
        spin=action(calls, "spin", spin_error),
        shutdown=action(calls, "executor-shutdown", RuntimeError("executor cleanup")),
    )
    monkeypatch.setattr(backend, "SingleThreadedExecutor", lambda: executor)
    monkeypatch.setattr(backend.rclpy, "init", action(calls, "ros-init"))
    monkeypatch.setattr(backend.rclpy, "ok", lambda: True)
    monkeypatch.setattr(
        backend.rclpy, "shutdown", action(calls, "ros-shutdown", RuntimeError("ROS cleanup"))
    )


def test_main_keeps_startup_error_and_closes_port_and_ros(monkeypatch, tmp_path, capsys):
    calls = []
    original = RuntimeError("camera startup failed")
    prepare_backend_main(monkeypatch, tmp_path, calls, start_error=original)
    with pytest.raises(RuntimeError) as caught:
        backend.main()
    assert caught.value is original
    assert "Timing: command=100Hz | capture=30Hz" in capsys.readouterr().out
    assert calls == ["stop-velocity-limits", "port-start", "port-close", "ros-shutdown"]


def test_main_keeps_spin_error_after_all_teardown_operations_fail(monkeypatch, tmp_path):
    calls = []
    original = RuntimeError("ROS spin failed")
    prepare_backend_main(monkeypatch, tmp_path, calls, spin_error=original)
    with pytest.raises(RuntimeError) as caught:
        backend.main()
    assert caught.value is original
    assert calls[-3:] == ["executor-shutdown", "node-destroy", "ros-shutdown"]


def test_main_reports_first_cleanup_error_after_normal_interrupt(monkeypatch, tmp_path):
    calls = []
    prepare_backend_main(monkeypatch, tmp_path, calls, spin_error=KeyboardInterrupt())
    with pytest.raises(RuntimeError, match="executor cleanup"):
        backend.main()
    assert calls[-3:] == ["executor-shutdown", "node-destroy", "ros-shutdown"]


@pytest.mark.parametrize("speed", [0.0, -0.001, float("nan"), float("inf"), -float("inf")])
def test_tianji_rejects_invalid_finger_stop_speed(speed):
    port = object.__new__(TianJiRobotIO)
    control = {"velocity_tolerances": [0.08] * 16, "finger_velocity_max_m_s": speed}
    with pytest.raises(ValueError, match="finger_velocity_max_m_s must be finite and positive"):
        port.stop_velocity_limits(control)


def test_tianji_finger_stop_speed_only_tightens_the_two_jaw_axes():
    port = object.__new__(TianJiRobotIO)
    control = {"velocity_tolerances": [0.08] * 16, "finger_velocity_max_m_s": 0.003}
    result = port.stop_velocity_limits(control)
    assert result[7] == pytest.approx(0.006)
    assert result[15] == pytest.approx(0.006)
    assert all(value == 0.08 for index, value in enumerate(result) if index not in (7, 15))
    assert control["velocity_tolerances"] == [0.08] * 16


def test_main_validates_stop_limits_before_starting_any_device(monkeypatch, tmp_path):
    calls = []
    original = ValueError("invalid finger stop speed")
    prepare_backend_main(monkeypatch, tmp_path, calls, stop_limit_error=original)
    with pytest.raises(ValueError) as caught:
        backend.main()
    assert caught.value is original
    assert calls == ["stop-velocity-limits"]
