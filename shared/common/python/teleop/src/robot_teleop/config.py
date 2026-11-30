"""Strict robot-owned teleoperation settings, expressed in SI units."""

from __future__ import annotations

from pathlib import Path
from typing import Annotated

from pydantic import BeforeValidator, Field, model_validator
from robot_contracts.io import read_yaml_unique_mapping
from robot_contracts.validation import (
    NonEmptyStr,
    PositiveFloat,
    StrictFloat,
    StrictMappingModel,
    as_tuple,
)

Vector3 = Annotated[tuple[StrictFloat, StrictFloat, StrictFloat], BeforeValidator(as_tuple)]
Names = Annotated[tuple[NonEmptyStr, ...], BeforeValidator(as_tuple), Field(min_length=1)]


class ArmSettings(StrictMappingModel):
    joints: Names
    urdf_joints: Names
    tip_link: NonEmptyStr
    tcp_xyz: Vector3
    gripper_joint: NonEmptyStr
    workspace_min: Vector3
    workspace_max: Vector3

    @model_validator(mode="after")
    def _arm(self) -> ArmSettings:
        if len(self.joints) != len(self.urdf_joints):
            raise ValueError("public and URDF joint lists must have equal length")
        if len(set(self.joints)) != len(self.joints) or len(set(self.urdf_joints)) != len(
            self.urdf_joints
        ):
            raise ValueError("arm joint names must be unique")
        if any(lo >= hi for lo, hi in zip(self.workspace_min, self.workspace_max, strict=True)):
            raise ValueError("workspace bounds must be strictly ordered")
        return self


class GamepadMapping(StrictMappingModel):
    """SDL game_controller_node indices; trigger pressed values are negative."""

    translation_axes: Annotated[tuple[int, int, int], BeforeValidator(as_tuple)] = (1, 0, 3)
    translation_signs: Vector3 = (1.0, 1.0, 1.0)
    rotation_axes: Annotated[tuple[int, int, int], BeforeValidator(as_tuple)] = (0, 1, 2)
    rotation_signs: Vector3 = (-1.0, 1.0, 1.0)
    deadman_axis: Annotated[int, Field(ge=0)] = 4
    deadman_sign: StrictFloat = -1.0
    deadman_threshold: Annotated[StrictFloat, Field(gt=0, le=1)] = 0.6
    gripper_axis: Annotated[int, Field(ge=0)] = 5
    gripper_sign: StrictFloat = -1.0
    gripper_threshold: Annotated[StrictFloat, Field(gt=0, le=1)] = 0.6
    orientation_button: Annotated[int, Field(ge=0)] = 10
    arm_button: Annotated[int, Field(ge=0)] = 9
    fine_button: Annotated[int, Field(ge=0)] = 8
    start_button: Annotated[int, Field(ge=0)] = 6
    discard_button: Annotated[int, Field(ge=0)] = 4
    speed_up_button: Annotated[int, Field(ge=0)] = 11
    speed_down_button: Annotated[int, Field(ge=0)] = 12
    estop_buttons: Annotated[tuple[int, int], BeforeValidator(as_tuple)] = (2, 3)

    @model_validator(mode="after")
    def _indices(self) -> GamepadMapping:
        if any(
            index < 0
            for index in (*self.translation_axes, *self.rotation_axes, *self.estop_buttons)
        ):
            raise ValueError("gamepad indices must be nonnegative")
        if len(set(self.translation_axes)) != 3 or len(set(self.rotation_axes)) != 3:
            raise ValueError("each translation/rotation axis list must contain distinct indices")
        if len(set(self.estop_buttons)) != 2:
            raise ValueError("soft stop requires two distinct buttons")
        if any(
            abs(value) != 1.0
            for value in (
                *self.translation_signs,
                *self.rotation_signs,
                self.deadman_sign,
                self.gripper_sign,
            )
        ):
            raise ValueError("axis signs must be -1 or +1")
        return self


class TeleopSettings(StrictMappingModel):
    urdf: NonEmptyStr
    root_link: NonEmptyStr
    arms: dict[str, ArmSettings]
    active_arm: NonEmptyStr
    input_frame_rpy: Vector3 = (0.0, 0.0, 0.0)
    linear_speed_m_s: PositiveFloat
    angular_speed_rad_s: PositiveFloat
    fine_scale: Annotated[StrictFloat, Field(gt=0, le=1)]
    deadzone: Annotated[StrictFloat, Field(ge=0, lt=1)]
    filter_time_s: PositiveFloat
    input_timeout_s: PositiveFloat
    max_position_error_m: PositiveFloat
    max_rotation_error_rad: PositiveFloat
    damping: PositiveFloat
    position_gain: PositiveFloat
    rotation_gain: PositiveFloat
    nullspace_gain: Annotated[StrictFloat, Field(ge=0)]
    max_joint_step_rad: PositiveFloat
    gripper_deadband_m: PositiveFloat
    mapping: GamepadMapping = GamepadMapping()

    @model_validator(mode="after")
    def _settings(self) -> TeleopSettings:
        if self.active_arm not in self.arms:
            raise ValueError("active_arm must name a configured arm")
        all_joints = [
            name for arm in self.arms.values() for name in (*arm.joints, arm.gripper_joint)
        ]
        if len(set(all_joints)) != len(all_joints):
            raise ValueError("arms must own distinct joints")
        return self


def load_teleop_settings(path: Path, overrides: dict[str, object] | None = None) -> TeleopSettings:
    """Load the one robot configuration and apply explicit scenario overrides."""
    document = read_yaml_unique_mapping(path, label="teleop settings", error_cls=ValueError)
    allowed = {
        "active_arm",
        "input_frame_rpy",
        "linear_speed_m_s",
        "angular_speed_rad_s",
        "fine_scale",
    }
    if overrides and set(overrides) - allowed:
        raise ValueError(f"unsupported teleop overrides: {sorted(set(overrides) - allowed)}")
    document.update(overrides or {})
    document["urdf"] = str((path.parent / document["urdf"]).resolve())
    return TeleopSettings(**document)
