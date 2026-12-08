"""Offline actuator transport audit; simulated register responses are not hardware evidence."""

from __future__ import annotations

import sys
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from robot_contracts.profiles import load_profile
from robot_contracts.project_paths import resolve_shared_root

from robot_backend_hardware.tianji import apex_sdk, arms, assembly, robot_io
from robot_backend_hardware.tianji.config import load_config
from robot_backend_hardware.tianji.types import CommandSpace, MotionMode


class UnexpectedActuatorWrite(AssertionError):
    """Only the known transport-write violation is eligible for a strict xfail."""


class FakeSerial:
    is_open = True

    def close(self):
        self.is_open = False


class FakeModbus:
    def __init__(self, port):
        self.port = port
        self.serial = FakeSerial()
        self.events = []
        self.enabled = False

    def read_registers(self, addr, count, functioncode):
        assert functioncode == 3
        self.events.append(("read", addr, self.enabled))
        if addr == 0x060D:
            return [0, 3000]  # Fixture returns valid feedback even when disabled.
        if addr == 0x0601:
            return [0, 1]
        return [0] * count

    def write_register(self, addr, value, functioncode):
        assert functioncode == 6
        self.events.append(("write", addr, value))
        if addr == 0x0100:
            self.enabled = bool(value)

    def write_registers(self, addr, values):
        self.events.append(("write", addr, tuple(values)))


class FakeApex:
    def __init__(self, positions, faulted):
        self.realtime = self
        self.closed = False
        self.writes = []
        self.frames = [
            {
                "arm": f"arm_{side}",
                "robotState": 1,
                "faultLatched": faulted and side == "left",
                "jointState": {"positions": np.degrees(q).tolist()},
            }
            for side, q in zip(("left", "right"), positions, strict=True)
        ]

    def add_listener(self, callback):
        self.listener = callback
        for index, frame in enumerate(self.frames):
            callback({**frame, "armId": index})

    def latest_arm_raw(self, arm_id):
        return self.frames[arm_id]

    def enable(self, arm):
        self.writes.append(("enable", arm))

    def disable(self, arm):
        self.writes.append(("disable", arm))

    def close(self):
        self.closed = True


class FakeCamera:
    def __init__(self, camera):
        self.name = camera.name
        self.frame = np.zeros((camera.height, camera.width, 3), dtype=np.uint8)
        self.seq = 0

    def get_frame_with_meta(self):
        self.seq += 1
        return self.frame, self.seq, time.monotonic()

    def get_intrinsics(self):
        return {}


@pytest.fixture
def actuator_harness(monkeypatch):
    ports = {}

    def instrument(port, _slave_id):
        assert port.startswith("/dev/fake-")
        assert port not in ports
        bus = ports[port] = FakeModbus(port)
        return bus

    monkeypatch.setitem(
        sys.modules, "minimalmodbus", SimpleNamespace(Instrument=instrument, MODE_RTU="rtu")
    )
    monkeypatch.setitem(sys.modules, "serial", SimpleNamespace(PARITY_NONE="N"))
    monkeypatch.setattr(arms.ApexRobotActuator, "_check_udp_port_free", lambda _self: None)

    shared = resolve_shared_root()
    profile = load_profile(
        shared / "robots/marvin/profiles/robot/profile.json",
        shared / "common/interfaces/schemas",
    )
    settings = load_config(Path(__file__).resolve().parents[1] / "configs/devices.yaml")

    port_names = {
        settings.grippers.left.port: "/dev/fake-left",
        settings.grippers.right.port: "/dev/fake-right",
    }
    monkeypatch.setattr(assembly, "resolve_serial_port", lambda port, *_: port_names[port])
    monkeypatch.setattr(
        assembly, "MultiCameraCapture",
        lambda configs: SimpleNamespace(
            _streams=[FakeCamera(camera) for camera in configs],
            start_all=lambda: {camera.name: True for camera in configs},
            stop_all=lambda: None,
        ),
    )

    def create(*, enable_on_start=None, faulted=False, read_only=True):
        q = profile.initial_positions
        apex = FakeApex((q[:7], q[8:15]), faulted)
        monkeypatch.setattr(apex_sdk, "ApexClient", lambda *_a, **_kw: apex)
        configured = settings
        if enable_on_start is not None:
            configured = settings.model_copy(update={
                "arms": settings.arms.model_copy(update={"enable_on_start": enable_on_start})
            })
        return robot_io.TianJiRobotIO(configured, profile, read_only=read_only), apex

    return create, ports


def _require_zero_writes(writes):
    if writes:
        raise UnexpectedActuatorWrite(f"read-only transport emitted {writes!r}")


def test_read_only_gripper_lifecycle_has_zero_modbus_writes(actuator_harness):
    create, ports = actuator_harness
    io, apex = create()
    try:
        io.start()
        q, _ = io.read()
        assert q[7] == pytest.approx(0.06)
        assert q[15] == pytest.approx(0.06)
        io.apply(q)
        io.emergency_stop()
    finally:
        io.close()
    assert apex.closed and not apex.writes
    assert len(ports) == 2
    for bus in ports.values():
        assert not bus.serial.is_open
        assert any(event[:2] == ("read", 0x060D) for event in bus.events)
    _require_zero_writes({
        port: writes
        for port, bus in ports.items()
        if (writes := [event for event in bus.events if event[0] == "write"])
    })


def test_read_only_arm_lifecycle_overrides_enable_on_start(actuator_harness):
    create, _ = actuator_harness
    io, apex = create(enable_on_start=True)
    try:
        io.start()
        q, _ = io.read()
        assert len(q) == 16
        io.apply(q)
        io.emergency_stop()
        assert io.devices.arms.get_motion_mode().mode == MotionMode.TRAJECTORY
    finally:
        io.close()
    assert apex.closed
    _require_zero_writes(apex.writes)


def test_90c_read_path_decodes_opening_from_disabled_transport(actuator_harness):
    create, ports = actuator_harness
    io, _ = create()
    gripper = io.devices.grippers["left"]
    try:
        gripper.start()
        state = gripper.service_step()
        assert state["leftarm_gripper_state_pos"][0] == pytest.approx(0.06)
    finally:
        gripper.stop()
    bus = ports["/dev/fake-left"]
    assert ("read", 0x060D, False) in bus.events
    assert not bus.enabled and not bus.serial.is_open
    _require_zero_writes([event for event in bus.events if event[0] == "write"])


def test_apex_read_only_latches_fault_and_rejects_actuation(actuator_harness):
    create, _ = actuator_harness
    io, apex = create(faulted=True)
    arm = io.devices.arms
    try:
        arm.start()
        arm.poll_state()
        assert set(arm.faulted_arms()) == {"arm_left"}
        assert not arm.is_healthy()
        with pytest.raises(RuntimeError, match="APEX state is unhealthy"):
            io.read()
        io.apply(io.profile.initial_positions)
        io.emergency_stop()
        for action in (
            arm.clear_faults,
            lambda: arm.send_cmd({"leftarm_cmd_joint_pos": np.ones(7)}),
            lambda: arm.set_motion_mode(MotionMode.ONLINE_TRACKING, CommandSpace.JOINT),
        ):
            with pytest.raises(RuntimeError, match="read.only"):
                action()
        assert arm.get_motion_mode().mode == MotionMode.TRAJECTORY
    finally:
        arm.stop()
    assert apex.closed
    _require_zero_writes(apex.writes)


def test_writable_apex_fault_recovery_positive_control(actuator_harness, monkeypatch):
    create, _ = actuator_harness
    io, apex = create(faulted=True, read_only=False)
    arm = io.devices.arms
    # The fake fault stays latched; verify the existing writable retry path.
    monkeypatch.setattr(arms, "time", SimpleNamespace(monotonic=time.monotonic, sleep=lambda _: None))
    monkeypatch.setattr(arm, "_wait_fresh_fault_state", lambda side: arm.faulted_arms()[side])
    try:
        arm.start()
        arm.poll_state()
        with pytest.raises(RuntimeError, match="故障未能清除"):
            arm.set_motion_mode(MotionMode.ONLINE_TRACKING, CommandSpace.JOINT)
        assert apex.writes == [("disable", "arm_left"), ("enable", "arm_left")] * 3
    finally:
        arm.stop()
    assert apex.closed


def test_read_only_gripper_direct_actuation_is_rejected(actuator_harness):
    create, ports = actuator_harness
    io, _ = create()
    gripper = io.devices.grippers["left"]
    try:
        gripper.start()
        for action in (
            gripper.enable,
            gripper.disable,
            lambda: gripper.set(None),
            lambda: gripper.send_cmd({"leftarm_gripper_cmd_pos": np.array([0.06])}),
        ):
            with pytest.raises(PermissionError, match="read.only"):
                action()
    finally:
        gripper.stop()
    _require_zero_writes([
        event for event in ports["/dev/fake-left"].events if event[0] == "write"
    ])



def test_read_only_missing_gripper_sample_invalidates_cached_opening(actuator_harness):
    create, _ = actuator_harness
    io, apex = create()
    try:
        io.devices.arms.start()
        io._grippers = {
            side: (0.06, time.monotonic()) for side in ("left", "right")
        }

        def missing_sample():
            # Let the service loop process exactly one failed poll.
            io._closing.set()
            return {}

        io._service_gripper("left", SimpleNamespace(service_step=missing_sample))
        with pytest.raises(RuntimeError, match="stale left joint/gripper feedback"):
            io.read()
    finally:
        io.close()
    _require_zero_writes(apex.writes)
