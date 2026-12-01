"""Unit tests for robot-level (task-free) manifest loading."""

from __future__ import annotations

from pathlib import Path

import pytest
from robot_contracts.binding import BindingError
from robot_contracts.project_paths import resolve_shared_root
from robot_contracts.robot_manifest import load_robot_manifest


def test_load_marvin_robot_manifest() -> None:
    shared = resolve_shared_root()
    resolved = load_robot_manifest("marvin", shared)
    assert resolved.manifest.robot_id == "marvin"
    assert resolved.profiles["robot"].is_file()
    assert resolved.profiles["observation"].is_file()
    assert resolved.profiles["action"].is_file()
    assert resolved.recipes["simulation_teleop"].is_file()
    assert resolved.recipes["hardware_backend"].is_file()
    assert resolved.recipes["runtime_teleop"].is_file()
    assert resolved.teleop_config.is_file()


def test_missing_robot_manifest_raises() -> None:
    shared = resolve_shared_root()
    with pytest.raises(BindingError):
        load_robot_manifest("nonexistent_robot", shared)
