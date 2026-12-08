"""APEX observation-mode tests with no controller or sockets."""

from __future__ import annotations

import time
from unittest.mock import Mock

import numpy as np
import pytest

from robot_backend_hardware.tianji import apex_sdk
from robot_backend_hardware.tianji.arms import ApexRobotActuator
from robot_backend_hardware.tianji.types import CommandSpace, MotionMode


def _observation_client():
    client = Mock()
    frames = [
        {
            "armId": index,
            "arm": f"arm_{side}",
            "jointState": {"positions": [0.0] * 7},
        }
        for index, side in enumerate(("left", "right"))
    ]
    client.realtime.add_listener.side_effect = lambda callback: [
        callback(frame) for frame in frames
    ]
    client.realtime.latest_arm_raw.side_effect = frames.__getitem__
    return client, frames


def _check_only_observation_calls(client):
    names = {call[0] for call in client.mock_calls}
    assert names <= {"realtime.add_listener", "realtime.latest_arm_raw", "close"}


@pytest.fixture
def observer(monkeypatch):
    client, frames = _observation_client()
    monkeypatch.setattr(apex_sdk, "ApexClient", Mock(return_value=client))
    monkeypatch.setattr(ApexRobotActuator, "_check_udp_port_free", lambda _self: None)
    arm = ApexRobotActuator(read_only=True, enable_on_start=True, auto_clear_fault=True)
    arm.start()
    yield arm, client, frames
    arm.stop()
    _check_only_observation_calls(client)


def test_read_only_rejects_every_public_actuator_command(observer):
    arm, _, frames = observer
    assert not arm.supports_pose_motion
    assert set(arm.poll_state()) == {"leftarm_state_joint_pos", "rightarm_state_joint_pos"}
    frames[0]["faultLatched"] = True
    assert arm.poll_state() == {}
    assert not arm.is_healthy()
    assert set(arm.faulted_arms()) == {"arm_left"}
    operations = (
        lambda: arm.send_cmd({"leftarm_cmd_joint_pos": np.zeros(7)}),
        lambda: arm.set_motion_mode(MotionMode.ONLINE_TRACKING, CommandSpace.JOINT),
        lambda: arm.set_motion_mode(MotionMode.TRAJECTORY),
        lambda: arm.move_to_pose(joint_positions={"left": [0.0] * 7}),
        arm.clear_faults,
    )
    for operation in operations:
        with pytest.raises(RuntimeError, match="read-only"):
            operation()
    assert arm.get_motion_mode().mode == MotionMode.TRAJECTORY


@pytest.mark.parametrize("bad_feedback", ["stale", "unstamped", "short", "nonfinite", "missing"])
def test_observer_never_recovers_stream_or_returns_invalid_joints(observer, bad_feedback):
    arm, _, frames = observer
    if bad_feedback == "stale":
        arm._rt_last_update[0] = time.monotonic() - 10
    elif bad_feedback == "unstamped":
        arm._rt_last_update.pop(0)
    elif bad_feedback == "short":
        frames[0]["jointState"]["positions"] = [0.0] * 6
    elif bad_feedback == "nonfinite":
        frames[0]["jointState"]["positions"][0] = float("nan")
    else:
        del frames[0]["jointState"]
    assert arm.poll_state() == {}


def test_observer_retries_failed_connection_without_enable(monkeypatch):
    client, _ = _observation_client()
    connect = Mock(side_effect=[OSError("offline fixture"), client])
    monkeypatch.setattr(apex_sdk, "ApexClient", connect)
    monkeypatch.setattr(ApexRobotActuator, "_check_udp_port_free", lambda _self: None)
    arm = ApexRobotActuator(read_only=True, enable_on_start=True)
    arm.start()
    try:
        assert arm.poll_state() == {}  # Retry establishes only the observation session.
        assert set(arm.poll_state()) == {"leftarm_state_joint_pos", "rightarm_state_joint_pos"}
        assert connect.call_count == 2
    finally:
        arm.stop()
    assert client.close.call_count == 1
    _check_only_observation_calls(client)
