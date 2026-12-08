"""Synthetic, offline MCAP → Runtime export fixture for the cross-container pilot."""

from __future__ import annotations

import json
import os
from pathlib import Path

import pytest

pytest.importorskip("rclpy")
pytest.importorskip("rosbag2_py")

from builtin_interfaces.msg import Time  # noqa: E402
from PIL import Image  # noqa: E402
from robot_api_msgs.msg import (  # noqa: E402
    BackendInfo,
    CameraFrame,
    ExecutionFeedback,
    ObservationIndex,
    RobotState,
)
from robot_contracts.episodes import RuntimeOutcome, RuntimeResult, TaskOutcome, TaskResult  # noqa: E402
from robot_contracts.models import RunContext  # noqa: E402
from robot_ros_support.conversions import context_message  # noqa: E402
from std_msgs.msg import String  # noqa: E402

from dual_arm_runtime.offline.export.export_episode import main as export_episode_cli  # noqa: E402
from dual_arm_runtime.recording import EpisodeRecorder  # noqa: E402
from dual_arm_runtime.runtime_config import load_runtime_configuration_document  # noqa: E402
from dual_arm_runtime.scenario_runtime import resolve_scenario_runtime  # noqa: E402
from dual_arm_runtime.teleop.export import export_teleop_episode  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]
NAMESPACE = "/robot"
CAPTURE_NS = (1_000_000_000, 1_030_000_000, 1_060_000_000, 1_100_000_000, 1_130_000_000)
CONTROL_GRID_NS = 10_000_000


def _stamp(value: int) -> Time:
    secs, ns = divmod(value, 1_000_000_000)
    return Time(sec=secs, nanosec=ns)


def _write_json(path: Path, document: dict) -> None:
    path.write_text(json.dumps(document, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def _configuration():
    resolved = resolve_scenario_runtime(
        robot="marvin", backend="tianji", task="stack", role="teleop",
        shared_root=ROOT / "shared", project_root=ROOT,
    )
    document = {**resolved.document, "robot_namespace": NAMESPACE}
    return load_runtime_configuration_document(
        document, source=resolved.source, base_dir=resolved.base_dir, project_root=ROOT,
        selection=resolved.selection,
    )


def _feedback(context, joint_names, positions, measured, when, *, terminal):
    zero = [0.0] * len(joint_names)
    velocities = zero if terminal else [0.02, *zero[1:]]
    return ExecutionFeedback(
        context=context, command_id="synthetic-m2-command", command_seq=1, observation_id=1,
        stream_id="synthetic-m2-stream", chunk_seq=1, motion_seq=1,
        phase="CANCELED" if terminal else "STARTED",
        reason="STOP_REQUESTED" if terminal else "", stop_reason="DEADMAN" if terminal else "",
        motion_phase="STOPPED" if terminal else "RUNNING",
        reference_kind="HOLD" if terminal else "CHUNK",
        tracking_quality="HOLD" if terminal else "FOLLOWING",
        accepted_backend_time_ns=CAPTURE_NS[0], accepted_wall_time_ns=CAPTURE_NS[0],
        has_started=True, started_backend_time_ns=CAPTURE_NS[0], started_wall_time_ns=CAPTURE_NS[0],
        has_finished=terminal, finished_backend_time_ns=when if terminal else 0,
        finished_wall_time_ns=when if terminal else 0,
        reference_application_backend_time_ns=when, measurement_backend_time_ns=when,
        reference_elapsed_ns=when - CAPTURE_NS[0], joint_names=list(joint_names),
        reference_positions=positions, reference_velocities=velocities, reference_accelerations=zero,
        measured_positions=measured, measured_velocities=zero,
        position_errors=[r - q for r, q in zip(positions, measured, strict=True)],
        velocity_errors=velocities,
    )


def _activity(at, active, *, finish_requested=False):
    return String(data=json.dumps({
        "backend_time_ns": at,
        "is_active": active,
        "arm": "left",
        "input_fresh": True,
        "recording": True,
        "finish_requested": finish_requested,
    }))


def _episode(configuration, pilot, episode_number):
    profile = configuration.profile
    cameras = list(profile.camera_names)
    expected_shape = {camera.name: (camera.width, camera.height) for camera in profile.cameras}
    assert len(cameras) == 3 and set(expected_shape.values()) == {(640, 480)}
    episode_id = f"attempt-{episode_number:04d}"
    fixture_seed = 48000 + episode_number
    attempt = pilot / episode_id
    raw, exported = attempt / "raw", attempt / "export"
    context = RunContext(
        profile.robot_id, profile.digest, "synthetic-m2-backend", "synthetic-100hz", 0,
        episode_id=episode_id, control_epoch=1,
    )
    ros_context = context_message(context)
    snapshot = {
        **configuration.snapshot,
        "source": "hardware", "run_id": "synthetic-mcap-m2", "test_only": True,
        "task_id": "stack", "run_context": context.canonical_dict(),
        "reset_used": False, "reset_seed": fixture_seed,
    }
    frame_topics = {camera: f"{NAMESPACE}/cameras/{camera}/frame" for camera in cameras}
    topics = {
        f"{NAMESPACE}/info": "robot_api_msgs/msg/BackendInfo",
        f"{NAMESPACE}/state": "robot_api_msgs/msg/RobotState",
        f"{NAMESPACE}/execution_feedback": "robot_api_msgs/msg/ExecutionFeedback",
        "/runtime/observation_index": "robot_api_msgs/msg/ObservationIndex",
        "/runtime/teleop_state": "std_msgs/msg/String",
        **{topic: "robot_api_msgs/msg/CameraFrame" for topic in frame_topics.values()},
    }
    baseline = list(profile.initial_positions)
    observations, actions = [], []
    for index in range(len(CAPTURE_NS)):
        changed = episode_number * 0.005 + index * 0.0002
        observations.append([baseline[0] + changed, *baseline[1:]])
        if 0 < index < len(CAPTURE_NS) - 1:
            actions.append([baseline[0] + changed + 0.012, *baseline[1:]])
    actions.append(actions[-1][:])  # No feedback at last boundary; must reuse the terminal hold.
    rgb = {
        camera: [
            [40 + episode_number * 15, 50 + camera_index * 30, 100 + frame_index * 17]
            for frame_index in range(len(CAPTURE_NS))
        ]
        for camera_index, camera in enumerate(cameras)
    }
    recorder = EpisodeRecorder(
        pilot, episode_id, snapshot, configuration.schema_root, topics,
        run_id=snapshot["run_id"], source="hardware", test_only=True, episode_directory=raw,
    )
    recorder.append(
        f"{NAMESPACE}/info",
        BackendInfo(
            context=ros_context, backend_kind="hardware", ready=True, test_only=True,
            control_grid_ns=CONTROL_GRID_NS, joint_names=list(profile.joint_names),
            camera_names=cameras,
        ),
        CAPTURE_NS[0] - CONTROL_GRID_NS,
    )
    for index, at in enumerate(CAPTURE_NS):
        seq = index + 1
        if index in {0, 2, 4}:
            recorder.append("/runtime/teleop_state", _activity(at, index == 0, finish_requested=index == 4), at)
        state = RobotState(context=ros_context, state_seq=seq, stamp=_stamp(at), status="READY")
        state.joints.name = list(profile.joint_names)
        state.joints.position = observations[index]
        state.joints.velocity = [0.0] * len(profile.joint_names)
        state.joints.header.stamp = state.stamp
        recorder.append(f"{NAMESPACE}/state", state, at)
        for camera in cameras:
            width, height = expected_shape[camera]
            frame = CameraFrame(context=ros_context, frame_seq=seq)
            frame.image.header.stamp = state.stamp
            frame.image.height = height
            frame.image.width = width
            frame.image.encoding = "rgb8"
            frame.image.step = width * 3
            frame.image.data = bytes(rgb[camera][index]) * (width * height)
            recorder.append(frame_topics[camera], frame, at)
        recorder.append(
            "/runtime/observation_index",
            ObservationIndex(
                context=ros_context, observation_id=seq, state_seq=seq, camera_names=cameras,
                frame_seqs=[seq] * len(cameras), reference_time=state.stamp,
            ),
            at,
        )
        if 0 < index < len(CAPTURE_NS) - 1:
            recorder.append(
                f"{NAMESPACE}/execution_feedback",
                _feedback(
                    ros_context, profile.joint_names, actions[index - 1], observations[index], at,
                    terminal=index == 3,
                ),
                at,
            )
    committed = recorder.finish(
        runtime=RuntimeResult(RuntimeOutcome.STOPPED, "TASK_SUCCEEDED"),
        task_result=TaskResult(TaskOutcome.SUCCEEDED, "TASK_SUCCEEDED"),
    )
    assert committed == raw and list((raw / "recording").glob("*.mcap"))
    manifest = json.loads((raw / "manifest.json").read_text())
    assert manifest["test_only"]
    assert manifest["recording"] == {"mode": "full", "complete": True, "failure_reason": ""}
    assert manifest["runtime"] == {"outcome": "stopped", "reason": "TASK_SUCCEEDED"}
    assert manifest["message_counts"][f"{NAMESPACE}/execution_feedback"] == 3
    assert [manifest["message_counts"][topic] for topic in frame_topics.values()] == [
        len(CAPTURE_NS)
    ] * 3

    quality = export_teleop_episode(raw, exported)
    assert quality["qualified"], quality
    assert quality["visibility_qualified"] is None
    labels = json.loads((exported / "labels.json").read_text())
    assert labels["test_only"] and labels["camera_order"] == cameras
    assert labels["seed"] == fixture_seed
    assert labels["summary"]["control_grid_ns"] == CONTROL_GRID_NS
    assert not labels["summary"]["phase_observations"]
    rows = labels["labels"]
    assert len(rows) == len(CAPTURE_NS) - 1
    for index, row in enumerate(rows):
        assert row["capture_source"] == "observation_index"
        assert row["observation_backend_time_ns"] == CAPTURE_NS[index]
        assert row["label_backend_time_ns"] == CAPTURE_NS[index + 1]
        assert row["measured_positions"] == observations[index]
        assert row["applied_positions"] == actions[index] != observations[index]
        assert row["reference_source"] == "execution_feedback"
        assert row["is_active"] == (index < 2)
        assert row["done"] is (index == len(rows) - 1)
        assert not any("contact_force" in key or key == "task_phase" for key in row)
        for camera in cameras:
            with Image.open(exported / row["rgb"][camera]["path"]) as image:
                assert image.mode == "RGB" and image.size == expected_shape[camera]
                assert list(image.getpixel((320, 240))) == rgb[camera][index]
    assert rows[-2]["applied_positions"] == rows[-1]["applied_positions"]
    return {
        "episode_id": episode_id,
        "seed": fixture_seed,
        "source": exported.relative_to(pilot).as_posix(),
        "raw": raw.relative_to(pilot).as_posix(),
        "observation_backend_time_ns": CAPTURE_NS[:-1],
        "label_backend_time_ns": CAPTURE_NS[1:],
        "measured_positions": observations[:-1],
        "applied_positions": actions,
        "rgb": {camera: pixels[:-1] for camera, pixels in rgb.items()},
        "is_active": [True, True, False, False],
        "done": [False, False, False, True],
        "test_only": True,
        "action_source": "teleop_gamepad",
    }


def test_generate_teleop_mcap_export_pilot(tmp_path):
    supplied = os.environ.get("M2_PILOT_ROOT")
    pilot = Path(supplied) if supplied else tmp_path / "pilot"
    pilot.mkdir(parents=True, exist_ok=True)
    assert not any(pilot.iterdir()), f"fixture destination must be empty: {pilot}"
    configuration = _configuration()
    facts = {
        "fixture": "synthetic_offline_m2",
        "test_only": True,
        "camera_order": list(configuration.profile.camera_names),
        "resolution": [640, 480],
        "observation_capture_hz": 30,
        "control_grid_ns": CONTROL_GRID_NS,
        "episodes": [_episode(configuration, pilot, number) for number in (1, 2)],
    }
    second = facts["episodes"][1]
    record_export = pilot / second["source"]
    offline_export = record_export.parent / "export-offline-cli"
    campaign = ROOT / "shared/scenarios/marvin/mujoco/stack/configs/runtime/stack_campaign.yaml"
    assert export_episode_cli([
        "--campaign-config", str(campaign),
        "--episode-dir", str(pilot / second["raw"]),
        "--out", str(offline_export),
        "--max-labels", "4096",
    ]) == 0
    files = sorted(path.relative_to(record_export) for path in record_export.rglob("*") if path.is_file())
    assert files == sorted(path.relative_to(offline_export) for path in offline_export.rglob("*") if path.is_file())
    for relative in files:
        assert (record_export / relative).read_bytes() == (offline_export / relative).read_bytes()
    facts["offline_cli_byte_parity"] = {
        "episode_id": second["episode_id"],
        "source": offline_export.relative_to(pilot).as_posix(),
        "files": len(files),
    }
    _write_json(pilot / "expected.json", facts)
