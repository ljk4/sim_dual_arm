"""Offline tests for TianJi --read-only safety and serial port utilities."""

from __future__ import annotations

from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock

import numpy as np
import pytest
from robot_contracts.models import ContractError, RobotProfile
from robot_contracts.profiles import load_profile
from robot_contracts.project_paths import resolve_shared_root

from robot_backend_hardware.tianji.config import load_config
from robot_backend_hardware.tianji.grippers.serial_ports import list_serial_ports
from robot_backend_hardware.tianji.robot_io import TianJiRobotIO


def _make_fake_devices(profile: RobotProfile) -> SimpleNamespace:
    arms = MagicMock()
    arms.is_healthy.return_value = True
    arms.poll_state.return_value = {
        "leftarm_state_joint_pos": np.degrees([0.088013, -0.561975, -0.246452, -1.334527, 0.15308, 0.007286, -0.156659]),
        "rightarm_state_joint_pos": np.degrees([0.271126, -0.612881, -0.344131, -1.24314, 0.148576, -0.215144, -0.120503]),
    }
    grippers = {}
    for side in ("left", "right"):
        g = MagicMock()
        g.service_step.return_value = {f"{side}arm_gripper_state_pos": np.array([0.09])}
        grippers[side] = g

    streams = []
    for camera in profile.cameras:
        stream = MagicMock()
        stream.name = camera.name
        seq = {"n": 0}

        def _get(s=seq, shape=(camera.height, camera.width, 3)):
            import time

            s["n"] += 1
            return np.zeros(shape, dtype=np.uint8), s["n"], time.monotonic()

        stream.get_frame_with_meta.side_effect = _get
        stream.get_intrinsics.return_value = {"camera_matrix": np.eye(3).tolist()}
        streams.append(stream)

    cameras = MagicMock()
    cameras.start_all.return_value = {s.name: True for s in streams}
    cameras._streams = streams
    return SimpleNamespace(arms=arms, grippers=grippers, cameras=cameras)


def test_read_only_robot_io_never_enables_or_sends_commands(monkeypatch: pytest.MonkeyPatch) -> None:
    shared = resolve_shared_root()
    profile = load_profile(
        shared / "robots/marvin/profiles/robot/profile.json",
        shared / "common/interfaces/schemas",
    )
    settings = load_config(Path(__file__).resolve().parents[1] / "configs/devices.yaml")
    fake = _make_fake_devices(profile)
    def build_fake(_cfg, *, read_only):
        assert read_only is True
        return fake

    monkeypatch.setattr("robot_backend_hardware.tianji.robot_io.build_devices", build_fake)

    port = TianJiRobotIO(settings, profile, read_only=True)
    port.start()
    try:
        fake.arms.set_motion_mode.assert_not_called()
        q, _v = port.read()
        assert len(q) == 16
        port.apply(q)
        fake.arms.send_cmd.assert_not_called()
        for g in fake.grippers.values():
            g.send_cmd.assert_not_called()
        port.emergency_stop()
        fake.arms.set_motion_mode.assert_not_called()
    finally:
        port.close()


def test_list_serial_ports_returns_list() -> None:
    entries = list_serial_ports()
    assert isinstance(entries, list)
    for item in entries:
        assert set(item) == {"device", "usb_port", "serial_number"}


def test_read_only_backend_node_rejects_control_services() -> None:
    from robot_backend_hardware.common.ros_backend import HardwareBackendNode

    node = object.__new__(HardwareBackendNode)
    node._read_only = True
    for method in (node.acquire, node.renew, node.release, node.stop, node.anchor, node.submit):
        with pytest.raises(ContractError) as exc_info:
            method(SimpleNamespace(), SimpleNamespace())
        assert exc_info.value.reason == "READ_ONLY_BACKEND"
