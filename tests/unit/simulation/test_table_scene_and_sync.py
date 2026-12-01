"""Unit tests for Marvin empty-table scene, RobotIO.sync_positions, and task-free resolution."""

from __future__ import annotations

import math

from robot_contracts.profiles import load_profile
from robot_backend_sim.common.config.backend_config import load_backend_document
from robot_backend_sim.common.config.motion_config import load_control_config
from robot_backend_sim.common.config.scenario_config import (
    resolve_robot_backend,
    resolve_scenario_viewer,
)
from robot_backend_sim.common.config.scene_loader import load_scene_config_for
from robot_backend_sim.common.config.stream_config import load_stream_config
from robot_backend_sim.common.control.control import ControlSession
from robot_backend_sim.common.physics.robot_adapters import build_io_for, build_scene_for


def test_robot_level_empty_table_scene_and_sync_positions() -> None:
    resolved = resolve_robot_backend(robot="marvin", role="teleop")
    config = load_backend_document(resolved.document, resolved.source)
    assert config.task_path is None
    assert config.task_type is None

    viewer_resolved = resolve_scenario_viewer(robot="marvin")
    viewer_cfg = load_backend_document(viewer_resolved.document, viewer_resolved.source)
    assert viewer_cfg.scene_path == config.scene_path

    scene_cfg = load_scene_config_for(config.scene_path)
    scene = build_scene_for(scene_cfg)
    assert scene.contact_object_names == ()
    assert scene.support_body_names == ("table",)

    profile = load_profile(config.profile_path, config.schemas_path)
    io = build_io_for(scene, profile, velocity_feedforward=True)

    target = [
        0.2, -0.5, -0.3, -1.2, 0.25, 0.1, -0.05, 0.042,
        -0.25, -0.6, 0.4, -1.1, -0.2, 0.15, 0.08, 0.018,
    ]
    synced = io.sync_positions(target)
    measurement = io.measure()
    for expected, actual in zip(synced, measurement.positions, strict=True):
        assert math.isclose(expected, actual, abs_tol=1e-4)

    control_cfg = load_control_config(config.control_path)
    stream_cfg = load_stream_config(config.stream_path)
    session = ControlSession(
        scene, io, control_cfg, stream_config=stream_cfg, initial_positions=synced
    )
    assert session.hold_reference() == synced
    assert session.context.clock_epoch == 0

    shifted = [v + (0.05 if i not in (7, 15) else 0.01) for i, v in enumerate(synced)]
    new_ctx = session.sync_positions(tuple(shifted), seed=0, wall_ns=1_000_000_000)
    assert new_ctx.clock_epoch == 1
    for expected, actual in zip(shifted, io.measure().positions, strict=True):
        assert math.isclose(expected, actual, abs_tol=1e-4)
