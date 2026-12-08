"""Typed recipes for dataset source selection and ordered export transforms."""

from pathlib import Path
from typing import Annotated, Literal

from pydantic import BeforeValidator, Field
from robot_contracts.validation import NonNegativeFloat, NonEmptyStr, PositiveFloat, StrictMappingModel, as_tuple


class DatasetSource(StrictMappingModel):
    select: Path
    profile: Path | None = None
    source_domain: Literal["sim", "real"] = "sim"


class CameraSubset(StrictMappingModel):
    type: Literal["camera_subset"]
    cameras: Annotated[tuple[NonEmptyStr, ...], BeforeValidator(as_tuple), Field(min_length=1)]


class TrimStatic(StrictMappingModel):
    type: Literal["trim_static_physical"]
    velocity_threshold_si: dict[str, NonNegativeFloat]
    position_threshold_si: dict[str, NonNegativeFloat]
    min_frames: Annotated[int, Field(strict=True, ge=3)] = 3


class UniformDownsample(StrictMappingModel):
    type: Literal["temporal_resample"]
    mode: Literal["uniform_downsample"]
    stride: Annotated[int, Field(strict=True, ge=2)]


STEP_CONSTRAINTS_DESCRIPTION = (
    "Dataset step-limit mapping {max_step_si: {<axis>: <positive SI displacement>}}, "
    "inline or in a YAML file. This is not a controller acceleration/tolerance file."
)


class StepConstraints(StrictMappingModel):
    """Per-axis displacement limits for adjacent retained dataset anchors."""

    max_step_si: Annotated[
        dict[str, PositiveFloat],
        Field(min_length=1, description="Exactly one positive displacement (rad or m) per profile axis."),
    ]


def _constraint_path(value: object) -> object:
    return Path(value) if isinstance(value, str) and value.strip() else value


class AdaptiveSlow(StrictMappingModel):
    type: Literal["temporal_resample"]
    mode: Literal["adaptive_slow"]
    stride: Annotated[int, Field(strict=True, ge=2)]
    velocity_threshold_si: dict[str, NonNegativeFloat]
    control_constraints: Annotated[
        Path | StepConstraints,
        BeforeValidator(_constraint_path),
        Field(description=STEP_CONSTRAINTS_DESCRIPTION),
    ]


class DebounceAxis(StrictMappingModel):
    axis: NonEmptyStr
    deadband_si: NonNegativeFloat
    min_frames: Annotated[int, Field(strict=True, ge=2)]


class ActionAlign(StrictMappingModel):
    type: Literal["action_align"]
    action_lead_ns: Annotated[
        int,
        Field(
            strict=True, ge=1, le=10_000_000_000,
            description="Exact offset on the recorded clock; no tick rounding or label interpolation.",
        ),
    ]
    gripper_debounce: Annotated[tuple[DebounceAxis, ...], BeforeValidator(as_tuple)] = ()


Transform = CameraSubset | TrimStatic | UniformDownsample | AdaptiveSlow | ActionAlign
