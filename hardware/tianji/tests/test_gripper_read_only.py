"""Exercise the gripper's actuator boundary using fake Modbus registers only."""

from __future__ import annotations

import sys
from types import SimpleNamespace

import numpy as np
import pytest

from robot_backend_hardware.common.gripper import GripperCommand
from robot_backend_hardware.tianji.grippers.changingtek_90c import Changingtek90C


class RecordingBus:
    def __init__(self):
        self.serial = SimpleNamespace(is_open=False, open=self.open, close=self.close)
        self.events = []
        self.position = [0, 3000]

    def open(self):
        self.events.append("open")
        self.serial.is_open = True

    def close(self):
        self.events.append("close")
        self.serial.is_open = False

    def read_registers(self, address, count, *, functioncode):
        assert functioncode == 3
        assert self.clear_buffers_before_each_transaction
        self.events.append(("read", address))
        if address == 0x060D:
            if self.position is None:
                raise TimeoutError("missing current feedback")
            return self.position
        if address == 0x0601:
            return [0, 1]
        return [0] * count

    def write_register(self, *args, **kwargs):
        self.events.append("write")

    def write_registers(self, *args, **kwargs):
        self.events.append("write")


@pytest.fixture
def readonly_gripper(monkeypatch):
    bus = RecordingBus()
    monkeypatch.setitem(
        sys.modules,
        "minimalmodbus",
        SimpleNamespace(Instrument=lambda *_: bus, MODE_RTU="rtu"),
    )
    monkeypatch.setitem(sys.modules, "serial", SimpleNamespace(PARITY_NONE="N"))
    return Changingtek90C(read_only=True, invert_stroke=True), bus


def test_read_only_lifecycle_reads_but_never_writes(readonly_gripper):
    gripper, bus = readonly_gripper
    gripper.start()
    assert gripper.is_healthy()
    assert gripper.service_step()["gripper_90c_gripper_state_pos"][0] == pytest.approx(0.06)
    assert gripper.read_alarm() == 0
    for action in (
        gripper.enable,
        gripper.disable,
        lambda: gripper.send_cmd({"gripper_90c_gripper_cmd_pos": np.array([0.02])}),
        lambda: gripper.set(GripperCommand(position_mm=20.0)),
        lambda: gripper._w1(0x0100, 1),
        lambda: gripper._wn(0x0102, [0] * 7),
    ):
        with pytest.raises(PermissionError, match="read-only"):
            action()
    gripper.stop()
    gripper.stop()
    assert not gripper.is_healthy()
    assert bus.events[0] == "open"
    assert bus.events[-1] == "close"
    assert "write" not in bus.events


@pytest.mark.parametrize("position", [None, [], [0, 9001], [0, -1]])
def test_read_only_start_disconnects_without_valid_feedback(readonly_gripper, position):
    gripper, bus = readonly_gripper
    bus.position = position
    gripper.start()
    assert not gripper.is_healthy()
    assert gripper.service_step() == {}
    with pytest.raises(OSError, match="disconnected"):
        gripper.read_alarm()
    assert bus.events == ["open", ("read", 0x060D), "close"]


def test_read_only_does_not_reuse_last_good_sample(readonly_gripper):
    gripper, bus = readonly_gripper
    gripper.start()
    assert gripper.service_step()
    bus.position = None
    assert gripper.service_step() == {}
    gripper.stop()
    assert "write" not in bus.events
