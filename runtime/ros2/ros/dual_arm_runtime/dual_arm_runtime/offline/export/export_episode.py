#!/usr/bin/env python3
"""Auditable, bounded export of one recorded episode."""

from __future__ import annotations

import argparse
import json
import os
import sys
from bisect import bisect_right
from pathlib import Path
from typing import Any

import yaml

_PROJECT = Path(os.environ.get("PROJECT_ROOT") or Path(__file__).resolve().parents[7])

from robot_contracts.models import RobotProfile  # noqa: E402
from robot_contracts.project_paths import project_path  # noqa: E402

from dual_arm_runtime.offline.collection.campaign_ledger import CampaignError  # noqa: E402
from dual_arm_runtime.offline.export.export_media import write_images  # noqa: E402
from robot_dataset_io.quality import (  # noqa: E402
    chunk_gate_metadata,
    parse_log_events,
    phase_observations,
    quality_summary,
)
from dual_arm_runtime.offline.export.label_export import (  # noqa: E402
    EXPECTED_OBSERVATION_PERIOD_NS,
    AppliedBlock,
    BrakeInterval,
    ObservationFact,
    RawPrediction,
    build_labels,
)


def _json(path: Path, value: object) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def _stamp_ns(value: object) -> int:
    return int(getattr(value, "sec", 0)) * 1_000_000_000 + int(getattr(value, "nanosec", 0))


def _consume_index(message: object, metadata: dict[str, Any]) -> None:
    metadata["indices"][int(message.state_seq)] = message
    if not metadata["camera_names"]:
        metadata["camera_names"] = tuple(message.camera_names)


def _consume_state(message: object, metadata: dict[str, Any]) -> None:
    metadata["states"][int(message.state_seq)] = message


def _consume_frame(topic: str, message: object, metadata: dict[str, Any]) -> None:
    from robot_contracts.models import ContractError

    camera = topic.split("/")[-2]
    image = message.image
    if image.encoding != "rgb8" or image.step != int(image.width) * 3:
        raise ContractError(
            "LABEL_EXPORT_RGB",
            f"{camera} frame {message.frame_seq} is not packed rgb8",
        )
    key = (camera, int(message.frame_seq))
    frames = metadata["frames"]
    if key not in frames:
        frames[key] = message
        return
    previous = frames[key]
    if _stamp_ns(previous.image.header.stamp) != _stamp_ns(image.header.stamp) or bytes(
        previous.image.data
    ) != bytes(image.data):
        raise ContractError(
            "LABEL_EXPORT_CAPTURE",
            f"duplicate capture has different pixels: {camera}/{key[1]}",
        )


def _consume_command(message: object, metadata: dict[str, Any]) -> None:
    from robot_contracts.stream_request import StreamRequest
    from robot_ros_support.stream_conversions import stream_command_from_message

    request = stream_command_from_message(message)
    if not isinstance(request, StreamRequest) or request.anchor is None:
        return
    key = int(request.trajectory.observation_id)
    targets = request.trajectory.targets
    metadata["requests"].setdefault(
        key,
        (
            request.trajectory.command_id,
            request.anchor.predecessor_seq + 1,
            tuple(int(target.time_ns) for target in targets),
            tuple(tuple(float(value) for value in target.positions) for target in targets),
        ),
    )


def _consume_reference(message: object, metadata: dict[str, Any]) -> None:
    from robot_ros_support.follower_conversions import follower_reference_from_message

    record = follower_reference_from_message(message)
    metadata["references"][(record.command_id, record.chunk_seq)] = record


def _consume_event(message: object, metadata: dict[str, Any]) -> None:
    from robot_ros_support.stream_conversions import control_event_from_message

    event = control_event_from_message(message)
    if not event.is_chunk and event.phase == "STOPPING":
        metadata["brakes"].append(BrakeInterval(int(event.backend_time_ns), (1 << 63) - 1))
    if event.is_chunk and event.chunk_seq is not None:
        key = (event.command_id, int(event.chunk_seq))
        phases = metadata["chunk_events"].setdefault(key, {})
        if event.phase in {"STARTED", "RETIRED", "CANCELED", "REJECTED"}:
            phases.setdefault(event.phase, int(event.backend_time_ns))


def _consume_feedback(message: object, metadata: dict[str, Any]) -> None:
    from robot_ros_support.stream_conversions import execution_feedback_from_message

    execution = execution_feedback_from_message(message)
    metadata.setdefault("executions", []).append(execution)
    if execution.reference_kind != "BRAKE":
        return
    start = (
        int(execution.reference_application_backend_time_ns)
        if execution.reference_application_backend_time_ns > 0
        else int(execution.measurement_backend_time_ns)
    )
    end = (
        int(execution.finished_backend_time_ns)
        if execution.has_finished and execution.finished_backend_time_ns is not None
        else int(execution.measurement_backend_time_ns)
    )
    if end > start:
        metadata["brakes"].append(BrakeInterval(start, end))


def _consume_message(
    topic: str,
    message: object,
    root: str,
    metadata: dict[str, Any],
) -> None:
    if topic == "/runtime/teleop_state":
        import json

        value = json.loads(message.data)
        metadata.setdefault("activities", []).append((int(value["backend_time_ns"]), value))
    elif topic == "/runtime/observation_index":
        _consume_index(message, metadata)
    elif topic == f"{root}/info":
        metadata["control_grid_ns"] = int(message.control_grid_ns)
    elif topic == f"{root}/state":
        _consume_state(message, metadata)
    elif topic.startswith(f"{root}/cameras/") and topic.endswith("/frame"):
        _consume_frame(topic, message, metadata)
    elif topic == "/runtime/commands":
        _consume_command(message, metadata)
    elif topic == f"{root}/follower_references":
        _consume_reference(message, metadata)
    elif topic == f"{root}/control_events":
        _consume_event(message, metadata)
    elif topic == f"{root}/execution_feedback":
        _consume_feedback(message, metadata)
    elif topic == f"{root}/task_state":
        metadata.setdefault("task_states", []).append(message)


def _read_metadata(recording: Path, root: str) -> dict[str, Any]:
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    from dual_arm_runtime.offline.export.follower_definition import (
        require_current_follower_reference_definition,
    )

    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(recording), storage_id="mcap"),
        rosbag2_py.ConverterOptions("", ""),
    )
    try:
        required = {
            "/runtime/teleop_state",
            f"{root}/info",
            f"{root}/state",
            f"{root}/follower_references",
            f"{root}/control_events",
            f"{root}/execution_feedback",
            f"{root}/task_state",
            "/runtime/commands",
            "/runtime/observation_index",
        }
        topics = reader.get_all_topics_and_types()
        topic_types = {item.name: item.type for item in topics}
        require_current_follower_reference_definition(reader, topic_types, rosbag2_py)
        types = {
            item.name: get_message(item.type)
            for item in topics
            if item.name in required
            or (item.name.startswith(root + "/cameras/") and item.name.endswith("/frame"))
        }
        metadata: dict[str, Any] = {
            "states": {},
            "frames": {},
            "indices": {},
            "requests": {},
            "references": {},
            "chunk_events": {},
            "brakes": [],
            "executions": [],
            "activities": [],
            "task_states": [],
            "camera_names": (),
        }
        while reader.has_next():
            topic, payload, _ = reader.read_next()
            if topic not in types:
                continue
            message = deserialize_message(payload, types[topic])
            _consume_message(topic, message, root, metadata)
        if not metadata["camera_names"]:
            from robot_contracts.models import ContractError

            raise ContractError("LABEL_EXPORT_CAPTURE", "no camera names in observation index")
        return metadata
    finally:
        reader.close()


def _attach_task_outcomes(rows: list[dict], facts: list, episode_id: str) -> None:
    """Align recorded terminal facts to transitions; reward a success crossing once."""
    facts = sorted(
        (fact for fact in facts if fact.context.episode_id == episode_id),
        key=lambda fact: _stamp_ns(fact.sample_time),
    )
    times = [_stamp_ns(fact.sample_time) for fact in facts]
    terminal_times = {}
    for fact, stamp in zip(facts, times, strict=True):
        if fact.terminal:
            terminal_times.setdefault(fact.task_epoch, stamp)
    for row in rows:
        index = bisect_right(times, row["label_backend_time_ns"]) - 1
        if index < 0:
            continue
        fact = facts[index]
        stamp = times[index]
        row["task_state_sample_backend_time_ns"] = stamp
        row["done"] = bool(fact.terminal)
        terminal_time = terminal_times.get(fact.task_epoch, -1)
        row["reward"] = float(
            fact.terminal
            and fact.succeeded
            and row["observation_backend_time_ns"] < terminal_time <= row["label_backend_time_ns"]
        )


def _attach_contact_forces(rows: list[dict], events: list[dict]) -> None:
    """Join pad forces to the exact observed capture, independently of action labels."""
    import numpy as np
    from robot_contracts.contact_force import CONTACT_FORCE_SHAPE

    forces = {}
    for event in events:
        if event.get("event") != "backend.observation.contact_force":
            continue
        key = (int(event["fields"]["capture_seq"]), int(event["sim_time_ns"]))
        value = np.asarray(json.loads(event["fields"]["contact_force_json"]), dtype=np.float64)
        if value.shape != CONTACT_FORCE_SHAPE or not np.isfinite(value).all():
            raise ValueError("recorded contact force must be a finite four-finger XYZ matrix")
        if key in forces:
            raise ValueError("duplicate contact-force capture identity")
        forces[key] = value.tolist()
    if not forces:
        return
    for row in rows:
        key = (row["state_seq"], row["observation_backend_time_ns"])
        if key not in forces:
            raise ValueError(f"contact force is missing for observed capture {key}")
        row["contact_force"] = forces[key]
        row["contact_force_backend_time_ns"] = key[1]


def _observations(
    metadata: dict[str, Any], camera_names: tuple[str, ...]
) -> tuple[list[ObservationFact], dict[int, int], dict[int, tuple[int, ...]]]:
    observations: list[ObservationFact] = []
    times: dict[int, int] = {}
    frame_map: dict[int, tuple[int, ...]] = {}
    for state_seq in sorted(metadata["states"]):
        state = metadata["states"][state_seq]
        stamp_ns = _stamp_ns(state.stamp)
        if not camera_names:
            continue
        sequences = []
        complete = True
        for camera in camera_names:
            frame = metadata["frames"].get((camera, state_seq))
            if frame is None or _stamp_ns(frame.image.header.stamp) != stamp_ns:
                complete = False
                break
            sequences.append(state_seq)
        if not complete:
            continue
        index = metadata["indices"].get(state_seq)
        if (
            index is not None
            and _stamp_ns(index.reference_time) == stamp_ns
            and tuple(int(value) for value in index.frame_seqs) == tuple(sequences)
        ):
            observation_id = state_seq
            source = "observation_index"
        else:
            observation_id = state_seq
            source = "state_rebuild" if index is None else "state_rebuild_index_mismatch"
        observations.append(
            ObservationFact(
                observation_id=observation_id,
                backend_time_ns=stamp_ns,
                state_seq=state_seq,
                measured_positions=tuple(float(value) for value in state.joints.position),
                measured_velocities=tuple(float(value) for value in state.joints.velocity),
                frame_seqs=tuple(sequences),
                source=source,
            )
        )
        times[observation_id] = stamp_ns
        frame_map[observation_id] = tuple(sequences)
    if len({item.observation_id for item in observations}) != len(observations):
        from robot_contracts.models import ContractError

        raise ContractError("LABEL_EXPORT_CAPTURE", "rebuilt observation IDs collide")
    return observations, times, frame_map


def _raw_predictions(
    metadata: dict[str, Any], index_time: dict[int, int]
) -> dict[int, RawPrediction]:
    raw_by_chunk: dict[int, RawPrediction] = {}
    for source_observation_id, (
        command_id,
        chunk_seq,
        times_from_observation_ns,
        positions,
    ) in sorted(metadata["requests"].items()):
        reference = metadata["references"].get((command_id, chunk_seq))
        source_time = (
            reference.request.observation_time_ns
            if reference is not None
            else index_time.get(source_observation_id, 0)
        )
        raw_by_chunk.setdefault(
            chunk_seq,
            RawPrediction(
                chunk_seq=chunk_seq,
                command_id=command_id,
                source_observation_id=source_observation_id,
                source_observation_time_ns=source_time,
                times_from_observation_ns=times_from_observation_ns,
                positions=positions,
            ),
        )
    return raw_by_chunk


def _applied_blocks(metadata: dict[str, Any]) -> list[AppliedBlock]:
    blocks: list[AppliedBlock] = []
    for (command_id, chunk_seq), reference in sorted(
        metadata["references"].items(),
        key=lambda item: getattr(
            item[1], "start_backend_time_ns", getattr(item[1], "start_sim_time_ns", 0)
        ),
    ):
        events = metadata["chunk_events"].get((command_id, chunk_seq), {})
        canceled = None
        if "CANCELED" in events or "REJECTED" in events:
            canceled = min(
                value for key, value in events.items() if key in {"CANCELED", "REJECTED"}
            )
        start_ns = int(
            getattr(
                reference,
                "start_backend_time_ns",
                getattr(reference, "start_sim_time_ns", 0),
            )
        )
        end_ns = int(
            getattr(
                reference,
                "end_backend_time_ns",
                getattr(reference, "end_sim_time_ns", 0),
            )
        )
        blocks.append(
            AppliedBlock(
                chunk_seq=chunk_seq,
                command_id=command_id,
                start_backend_time_ns=start_ns,
                end_backend_time_ns=end_ns,
                started_backend_time_ns=events.get("STARTED"),
                retired_backend_time_ns=events.get("RETIRED"),
                canceled_backend_time_ns=canceled,
                reference=reference,
            )
        )
    return blocks


def _build(
    metadata: dict[str, Any],
    camera_names: tuple[str, ...],
    runtime_events: list[dict[str, Any]],
    max_labels: int,
    profile: RobotProfile,
    phases: list[str] | None = None,
    period_ns: int = EXPECTED_OBSERVATION_PERIOD_NS,
) -> tuple[
    list[dict[str, Any]],
    list[RawPrediction],
    dict[str, Any],
    dict[int, int],
    dict[int, tuple[int, ...]],
]:
    observations, times, frame_map = _observations(metadata, camera_names)
    index_time = {
        int(message.observation_id): _stamp_ns(message.reference_time)
        for message in metadata["indices"].values()
    }
    raw_by_chunk = _raw_predictions(metadata, index_time)
    blocks = _applied_blocks(metadata)
    rows, summary = build_labels(
        observations,
        blocks,
        metadata["brakes"],
        raw_by_chunk,
        max_labels=max_labels,
        profile=profile,
        lead_ns=period_ns,
        expected_period_ns=period_ns,
        control_grid_ns=metadata.get("control_grid_ns") or 1,
    )
    gate_by_chunk = chunk_gate_metadata(runtime_events)
    if gate_by_chunk:
        for row in rows:
            chunk_seq = row.get("chunk_seq")
            if isinstance(chunk_seq, int) and chunk_seq in gate_by_chunk:
                phase_val, gate_val = gate_by_chunk[chunk_seq]
                if phase_val is not None:
                    row["phase"] = phase_val
                if gate_val is not None:
                    row["gate_state"] = gate_val
    summary["phase_observations"] = phase_observations(
        runtime_events,
        {item.observation_id: item.backend_time_ns for item in observations},
        phases,
    )
    return rows, list(raw_by_chunk.values()), summary, times, frame_map


def _load_episode(
    episode: Path,
) -> tuple[dict[str, Any], dict[str, Any], RobotProfile, dict, str, dict]:
    from robot_contracts.episodes import manifest_schema_path
    from robot_contracts.profiles import profile_from_document, validate_document

    manifest = json.loads((episode / "manifest.json").read_text(encoding="utf-8"))
    schema_root = project_path("shared/common/interfaces/schemas", _PROJECT)
    validate_document(manifest, manifest_schema_path(schema_root))
    if manifest["recording"].get("mode") == "telemetry_only":
        raise ValueError("telemetry_only recording has no camera frames and cannot be exported")
    if not manifest["recording"]["complete"]:
        raise ValueError(manifest["recording"]["failure_reason"])
    configuration = manifest.get("configuration", {})
    profile = profile_from_document(configuration["profile"], schema_root)
    if profile.digest != manifest["robot_profile_hash"]:
        raise ValueError("recorded profile snapshot does not match the manifest")
    recipe = configuration.get("recipe", {})
    root = str(recipe.get("robot_namespace", "/robot")).rstrip("/")
    return manifest, configuration, profile, recipe, root, configuration["run_context"]


def _runtime_events(
    args: argparse.Namespace, episode: Path, context: dict[str, Any]
) -> list[dict[str, Any]]:
    return [
        event
        for event in parse_log_events(list(args.runtime_log) or [episode / "log"])
        if event.get("episode_id") == context["episode_id"]
        and event.get("clock_epoch") == context["clock_epoch"]
    ]


def _camera_sizes(configuration: dict[str, Any]) -> dict[str, tuple[int, int]]:
    result: dict[str, tuple[int, int]] = {}
    for camera in configuration.get("profile", {}).get("cameras", []):
        if isinstance(camera, dict) and camera.get("name"):
            result[str(camera["name"])] = (int(camera["width"]), int(camera["height"]))
    return result


def _backend_events(args: argparse.Namespace, episode: Path, context: dict) -> list[dict]:
    return [
        event
        for event in parse_log_events(
            list(args.backend_log) or sorted(episode.rglob("backend*.log*"))
        )
        if event.get("episode_id") == context["episode_id"]
        and event.get("clock_epoch") == context["clock_epoch"]
    ]


def _quality(
    args: argparse.Namespace,
    episode: Path,
    context: dict[str, Any],
    summary: dict[str, Any],
    times: dict[int, int],
    recipe: dict[str, Any],
    campaign: dict[str, Any],
    backend_events: list[dict],
) -> dict[str, Any]:
    return quality_summary(
        backend_events,
        summary["phase_observations"],
        times,
        dict(campaign.get("quality") or {}),
        action_source=str(recipe.get("action_source", "")),
    )


def policy_quality(rows: list[dict[str, Any]], summary: dict[str, Any]) -> dict[str, Any]:
    """Check capture/reference integrity for policy rollouts without Teacher phases."""
    failures: list[str] = []
    if not rows:
        failures.append("no executed policy labels")
    rejected = summary.get("rejected") if isinstance(summary.get("rejected"), dict) else {}
    if rejected.get("missing_reference") or rejected.get("non_uniform_observation_period"):
        failures.append("missing policy reference or non-uniform capture samples")
    return {
        "qualified": not failures,
        "failure_reasons": failures,
        "quality_source": "policy_capture_and_reference",
        "visibility_qualified": None,
        "visibility_source": "policy_rollout",
    }


def _trajectory_flags(
    rows: list[dict[str, Any]],
    camera_names: tuple[str, ...],
    quality: dict[str, Any],
) -> None:
    continuous = bool(rows) and all(
        right["observation_backend_time_ns"] - left["observation_backend_time_ns"]
        == left["observation_period_ns"]
        for left, right in zip(rows, rows[1:], strict=False)
    )
    complete_rgb = bool(rows) and all(set(row["rgb"]) == set(camera_names) for row in rows)
    quality.setdefault("visibility_qualified", quality["qualified"])
    quality["trajectory_qualified"] = continuous and complete_rgb
    quality["qualified"] = quality["qualified"] and quality["trajectory_qualified"]
    if not quality["trajectory_qualified"]:
        quality["failure_reasons"].append(
            "training labels or RGB do not form a continuous capture segment"
        )


def _write_documents(
    out: Path,
    manifest: dict[str, Any],
    profile: RobotProfile,
    configuration: dict[str, Any],
    recipe: dict[str, Any],
    rows: list[dict[str, Any]],
    raw: list[RawPrediction],
    camera_names: tuple[str, ...],
    summary: dict[str, Any],
    quality: dict[str, Any],
) -> None:
    _json(
        out / "labels.json",
        {
            "episode_id": manifest["episode_id"],
            "robot_profile_hash": profile.digest,
            "seed": configuration["reset_seed"],
            "camera_order": list(camera_names),
            "action_source": recipe.get("action_source"),
            "test_only": bool(manifest.get("test_only", False)),
            "ee_pose_representation": (
                "urdf_fk_xyz_rotvec_in_root" if recipe.get("teleop") else None
            ),
            "task": manifest.get("task"),
            "runtime": manifest.get("runtime"),
            "recording": manifest.get("recording"),
            "summary": summary,
            "labels": rows,
        },
    )
    _json(
        out / "raw_predictions.json",
        {
            "predictions": [
                {
                    "chunk_seq": item.chunk_seq,
                    "command_id": item.command_id,
                    "source_observation_id": item.source_observation_id,
                    "source_observation_time_ns": item.source_observation_time_ns,
                    "times_from_observation_ns": list(item.times_from_observation_ns),
                    "positions": [list(point) for point in item.positions],
                }
                for item in raw
            ],
        },
    )
    _json(out / "quality.json", quality)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--episode-dir", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument(
        "--campaign-config",
        type=Path,
        default=None,
        help="campaign recipe used for quality rules (conflicts with --robot/--backend/--task)",
    )
    parser.add_argument("--robot")
    parser.add_argument("--backend")
    parser.add_argument("--task")
    parser.add_argument("--shared-root", type=Path)
    parser.add_argument("--runtime-log", type=Path, action="append", default=[])
    parser.add_argument("--backend-log", type=Path, action="append", default=[])
    parser.add_argument(
        "--max-labels",
        type=int,
        default=None,
        help="override the campaign export.max_labels bound",
    )
    args = parser.parse_args(argv)
    from dual_arm_runtime.offline.collection.scenario_selection import campaign_config_path

    has_scenario = any(value is not None for value in (args.robot, args.backend, args.task))
    if has_scenario and args.campaign_config is not None:
        print(
            json.dumps(
                {"error": "--robot/--backend/--task cannot be combined with --campaign-config"}
            ),
            file=sys.stderr,
        )
        return 2
    if not has_scenario and args.campaign_config is None:
        print(
            json.dumps(
                {"error": "one of --robot/--backend/--task or --campaign-config is required"}
            ),
            file=sys.stderr,
        )
        return 2
    if has_scenario and not (args.robot and args.backend and args.task):
        print(
            json.dumps({"error": "--robot, --backend, and --task must be passed together"}),
            file=sys.stderr,
        )
        return 2
    try:
        args.campaign_config = campaign_config_path(
            campaign_config=args.campaign_config,
            robot=args.robot,
            backend=args.backend,
            task=args.task,
            shared_root=args.shared_root,
            project_root=_PROJECT,
        )
    except CampaignError as error:
        print(json.dumps({"error": str(error)}), file=sys.stderr)
        return 2
    campaign = yaml.safe_load(args.campaign_config.read_text(encoding="utf-8"))
    export = campaign.get("export") if isinstance(campaign.get("export"), dict) else {}
    max_labels = args.max_labels
    if max_labels is None:
        max_labels = int(export.get("max_labels", 700))
    quality_rules = campaign.get("quality") if isinstance(campaign.get("quality"), dict) else {}
    phases = quality_rules.get("phases")
    phases = [str(value) for value in phases] if isinstance(phases, list) else None
    episode = args.episode_dir.resolve()
    out = args.out.resolve()
    try:
        manifest, configuration, profile, recipe, root, context = _load_episode(episode)
    except ValueError as error:
        print(json.dumps({"error": str(error)}), file=sys.stderr)
        return 2
    metadata = _read_metadata(episode / "recording", root)
    camera_names = metadata["camera_names"]
    action_source = str(recipe.get("action_source", ""))
    teleop = action_source == "teleop_gamepad"
    if teleop:
        from dual_arm_runtime.teleop.export import add_ee_pose_columns, build_teleop_labels

        observations, times, frame_map = _observations(metadata, camera_names)
        rows, raw, summary = build_teleop_labels(
            observations,
            metadata["executions"],
            metadata["activities"],
            profile=profile,
            max_labels=max_labels,
            period_ns=int(
                recipe.get("observation", {}).get(
                    "capture_period_ns", EXPECTED_OBSERVATION_PERIOD_NS
                )
            ),
            control_grid_ns=metadata.get("control_grid_ns") or 1,
        )
        add_ee_pose_columns(rows, configuration["teleop_settings"], profile.joint_names)
    else:
        rows, raw, summary, times, frame_map = _build(
            metadata,
            camera_names,
            _runtime_events(args, episode, context),
            max_labels,
            profile,
            phases,
            period_ns=int(
                recipe.get(action_source, {}).get(
                    "action_period_ns", EXPECTED_OBSERVATION_PERIOD_NS
                )
            ),
        )
    if not teleop:
        _attach_task_outcomes(rows, metadata.get("task_states", []), manifest["episode_id"])
    backend_events = _backend_events(args, episode, context)
    _attach_contact_forces(rows, backend_events)
    rgb_index = write_images(
        metadata["frames"],
        out,
        camera_names,
        rows,
        frame_map,
        _camera_sizes(configuration),
    )
    for index, row in enumerate(rows):
        row["rgb"] = rgb_index.get(index, {})
    if teleop:
        from dual_arm_runtime.teleop.export import finalize_teleop_labels

        quality = finalize_teleop_labels(rows, summary, metadata, manifest)
    elif action_source == "policy":
        quality = policy_quality(rows, summary)
    else:
        quality = _quality(args, episode, context, summary, times, recipe, campaign, backend_events)
    _trajectory_flags(rows, camera_names, quality)
    _write_documents(
        out,
        manifest,
        profile,
        configuration,
        recipe,
        rows,
        raw,
        camera_names,
        summary,
        quality,
    )
    print(
        json.dumps(
            {
                "labels": summary["labels"],
                "quality_qualified": quality["qualified"],
                "max_labels": max_labels,
            }
        )
    )
    return 0 if rows else 1


if __name__ == "__main__":
    raise SystemExit(main())
