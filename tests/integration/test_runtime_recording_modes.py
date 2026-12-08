"""Exercise recording modes offline with synthetic observations and a real MCAP writer."""

import json
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

pytest.importorskip("rclpy")
pytest.importorskip("rosbag2_py")

from builtin_interfaces.msg import Time
from robot_api_msgs.msg import CameraFrame, ObservationIndex
from robot_contracts.models import ContractError, RunContext
from robot_ros_support.conversions import context_message

from dual_arm_runtime.offline.export.export_episode import main as export_episode_cli
from dual_arm_runtime.recording import EpisodeRecorder
from dual_arm_runtime.recording_queue import RecordingSettings
from dual_arm_runtime.runtime_callbacks import RuntimeCallbacks
from dual_arm_runtime.runtime_node import RuntimeNode

ROOT = Path(__file__).resolve().parents[2]
SCHEMAS = ROOT / "shared/common/interfaces/schemas"
CAMERA_TOPIC = "/robot/cameras/test_camera/frame"
OBSERVATION_TOPIC = "/runtime/observation_index"
CAPTURE_NS = 1_000_000_000
SNAPSHOT = {"profile_hash": "profile", "observation_hash": "obs", "action_hash": "action"}


@pytest.mark.parametrize("mode", ["full", "telemetry_only", "off"])
def test_recording_topics_and_producer_do_not_change_camera_acquisition(mode):
    context = RunContext("robot", "profile", "node", "clock", 0)
    node = SimpleNamespace(
        _recipe=SimpleNamespace(recording=RecordingSettings(mode=mode)),
        _root="/robot",
        info_topic="/robot/info",
        _follower_limits=None,
        _task_client=None,
        _camera_topics={"test_camera": CAMERA_TOPIC},
        teleop=None,
        _episode=Mock(context=context),
        _buffer=Mock(),
        notify=Mock(),
    )
    topics = RuntimeNode.record_topics(node)
    assert (CAMERA_TOPIC in topics) == (mode == "full")
    assert OBSERVATION_TOPIC in topics

    message = CameraFrame(context=context_message(context), frame_seq=1)
    message.image.header.stamp = Time(sec=1)
    message.image.data = b"\x00\x01\x02"
    callbacks = RuntimeCallbacks(node)
    callbacks.validate_frame = Mock()
    callbacks.on_frame("test_camera", message)
    node._buffer.add.assert_called_once()
    node.notify.assert_called_once()
    if mode == "full":
        node._episode.record.assert_called_once_with(CAMERA_TOPIC, message, CAPTURE_NS)
    else:
        node._episode.record.assert_not_called()


def test_telemetry_writes_audited_mcap_and_export_refuses_before_decoding(tmp_path, capsys):
    recorder = EpisodeRecorder(
        tmp_path,
        "telemetry",
        SNAPSHOT,
        SCHEMAS,
        {OBSERVATION_TOPIC: "robot_api_msgs/msg/ObservationIndex"},
        RecordingSettings(mode="telemetry_only"),
        run_id="test-run",
        source="synthetic",
        test_only=True,
    )
    recorder.append(OBSERVATION_TOPIC, ObservationIndex(observation_id=1), CAPTURE_NS)
    directory = recorder.finish()

    manifest = json.loads((directory / "manifest.json").read_text())
    assert manifest["recording"] == {
        "mode": "telemetry_only",
        "complete": True,
        "failure_reason": "",
    }
    assert manifest["message_counts"] == {OBSERVATION_TOPIC: 1}
    assert list((directory / "recording").glob("*.mcap"))
    campaign = tmp_path / "campaign.yaml"
    campaign.write_text("{}\n", encoding="utf-8")
    exported = tmp_path / "export"
    assert export_episode_cli([
        "--campaign-config", str(campaign),
        "--episode-dir", str(directory),
        "--out", str(exported),
    ]) == 2
    assert "telemetry_only recording has no camera frames and cannot be exported" in capsys.readouterr().err
    assert not exported.exists()


def test_off_recorder_refuses_without_creating_directories(tmp_path):
    output = tmp_path / "episodes"
    with pytest.raises(ContractError, match="off mode"):
        EpisodeRecorder(
            output, "off", SNAPSHOT, SCHEMAS, {}, RecordingSettings(mode="off"),
            run_id="test-run", source="synthetic", test_only=True,
        )
    assert not output.exists()
