"""Single strict Policy service configuration and deployment contract."""

from __future__ import annotations

from dataclasses import asdict
from pathlib import Path
from typing import Annotated, Any, ClassVar, Literal

from pydantic import BeforeValidator, Field, field_validator, model_validator
from robot_contracts import validation as rv
from robot_run_logging import LogSettings


class PolicyConfigError(rv.StrictMappingError):
    """One actionable configuration or contract rejection."""


OptionalSha = Annotated[str, Field(strict=True, pattern=r"^(?:[0-9a-f]{64})?$")]
FloatVector = Annotated[
    tuple[rv.StrictFloat, ...], BeforeValidator(rv.as_tuple), Field(min_length=1)
]
NameTuple = Annotated[tuple[rv.SafeIdStr, ...], BeforeValidator(rv.as_tuple), Field(min_length=1)]


class CameraMask(rv.StrictMappingModel):
    camera_name: rv.SafeIdStr
    mode: Literal["zero", "mean", "noise"]
    seed: rv.NonNegativeInt | None = None

    @model_validator(mode="after")
    def _noise_seed(self) -> CameraMask:
        if (self.mode == "noise") != (self.seed is not None):
            raise rv.contract_error("seed", "an explicit seed is required for noise and only used there")
        return self


class PreprocessConfig(rv.StrictMappingModel):
    mask_cameras: Annotated[tuple[CameraMask, ...], BeforeValidator(rv.as_tuple)] = ()


class TemporalEnsembleStep(rv.StrictMappingModel):
    type: Literal["temporal_ensemble"]
    coeff: Annotated[rv.StrictFloat, Field(ge=0.0, le=1.0)]


class BoundaryBlendStep(rv.StrictMappingModel):
    type: Literal["boundary_blend"]
    steps: rv.PositiveInt


class LowpassEmaStep(rv.StrictMappingModel):
    type: Literal["lowpass_ema"]
    alpha: Annotated[rv.PositiveFloat, Field(le=1.0)]
    joint_names: Annotated[tuple[rv.SafeIdStr, ...], BeforeValidator(rv.as_tuple)] = ()


class GripperHysteresisStep(rv.StrictMappingModel):
    type: Literal["gripper_hysteresis"]
    joint_names: NameTuple
    close_threshold: rv.StrictFloat
    open_threshold: rv.StrictFloat
    close_target: rv.StrictFloat
    open_target: rv.StrictFloat

    @model_validator(mode="after")
    def _levels(self) -> GripperHysteresisStep:
        if not self.close_target <= self.close_threshold < self.open_threshold <= self.open_target:
            raise rv.contract_error(
                "gripper_hysteresis",
                "requires close_target <= close_threshold < open_threshold <= open_target",
            )
        return self


class DeltaClampStep(rv.StrictMappingModel):
    type: Literal["delta_clamp"]
    joint_names: NameTuple
    max_step_si: dict[rv.SafeIdStr, rv.PositiveFloat]

    @model_validator(mode="after")
    def _limits(self) -> DeltaClampStep:
        if set(self.joint_names) != set(self.max_step_si):
            raise rv.contract_error("max_step_si", "requires exactly one SI step limit for each joint_names entry")
        return self


PostprocessStep = Annotated[
    TemporalEnsembleStep | BoundaryBlendStep | LowpassEmaStep | GripperHysteresisStep | DeltaClampStep,
    Field(discriminator="type"),
]


class PolicyServiceConfig(rv.StrictMappingModel):
    _config_error: ClassVar[type[ValueError]] = PolicyConfigError

    bind_address: rv.NonEmptyStr
    port: Annotated[int, Field(strict=True, ge=0, le=65535)]
    max_workers: Annotated[rv.PositiveInt, Field(le=256)]
    max_message_bytes: Annotated[rv.PositiveInt, Field(ge=1024, le=256 * 1024 * 1024)]
    max_sessions: rv.PositiveInt
    max_open_requests: rv.PositiveInt
    max_request_cache: rv.PositiveInt
    predict_deadline_s: rv.PositiveFloat
    open_deadline_s: rv.PositiveFloat
    close_deadline_s: rv.PositiveFloat
    test_only: bool
    policy_family: rv.SafeIdStr
    model_bundle_digest: OptionalSha = ""
    processor_digest: OptionalSha = ""
    observation_schema_hash: OptionalSha = ""
    action_schema_hash: OptionalSha = ""
    robot_profile_hash: OptionalSha = ""
    joint_names: NameTuple
    joint_lower_bounds: FloatVector
    joint_upper_bounds: FloatVector
    action_joint_names: NameTuple
    camera_names: NameTuple
    camera_width: Annotated[rv.PositiveInt, Field(le=4096)]
    camera_height: Annotated[rv.PositiveInt, Field(le=4096)]
    action_period_ns: Annotated[rv.PositiveInt, Field(le=10_000_000_000)]
    chunk_size: Annotated[rv.PositiveInt, Field(le=4096)]
    task_id: rv.NonEmptyStr
    task_text: rv.NonEmptyStr
    command_space: rv.NonEmptyStr
    logging: LogSettings = Field(default_factory=LogSettings)
    model_path: Path | None = None
    robot_profile_path: Path | None = None
    observation_schema_path: Path | None = None
    action_schema_path: Path | None = None
    device: rv.NonEmptyStr = "cpu"
    require_formal: bool = True
    max_prediction_corrections: dict[str, rv.NonNegativeFloat] = Field(default_factory=dict)
    soft_prediction_corrections: dict[str, rv.NonNegativeFloat] = Field(default_factory=dict)
    max_consecutive_soft_overruns: Annotated[int, Field(strict=True, ge=0, le=10)] = 0
    preprocess: PreprocessConfig = Field(default_factory=PreprocessConfig)
    postprocess: Annotated[tuple[PostprocessStep, ...], BeforeValidator(rv.as_tuple)] = ()

    @field_validator("logging", mode="before")
    @classmethod
    def _log_settings(cls, value: object) -> object:
        return value if isinstance(value, LogSettings) else LogSettings(**(value or {}))

    @model_validator(mode="after")
    def _service_contract(self) -> PolicyServiceConfig:
        state_dim = len(self.joint_names)
        if len(self.joint_lower_bounds) != state_dim or len(self.joint_upper_bounds) != state_dim:
            raise rv.contract_error("joint_lower_bounds", "must match joint_names length")
        if self.action_joint_names != self.joint_names:
            raise rv.contract_error("action_joint_names", "must match the complete joint order")
        if self.command_space != "joint_position":
            raise rv.contract_error("command_space", "must be joint_position")
        unknown = set(self.max_prediction_corrections) - set(self.joint_names)
        if unknown:
            raise rv.contract_error(
                "max_prediction_corrections", f"unknown axes: {sorted(unknown)}"
            )
        unknown_soft = set(self.soft_prediction_corrections) - set(self.joint_names)
        if unknown_soft:
            raise rv.contract_error(
                "soft_prediction_corrections", f"unknown axes: {sorted(unknown_soft)}"
            )
        for axis, soft_limit in self.soft_prediction_corrections.items():
            hard_quota = self.max_prediction_corrections.get(axis, 0.0)
            if soft_limit < hard_quota:
                raise rv.contract_error(
                    "soft_prediction_corrections",
                    f"{axis}: soft limit {soft_limit:g} must be >= "
                    f"max_prediction_corrections {hard_quota:g}",
                )
        if len(set(self.camera_names)) != len(self.camera_names):
            raise rv.contract_error("camera_names", "camera names must be unique")
        masks = tuple(mask.camera_name for mask in self.preprocess.mask_cameras)
        if len(set(masks)) != len(masks) or not set(masks) <= set(self.camera_names):
            raise rv.contract_error("preprocess.mask_cameras", "requires unique cameras from the model")
        if sum(isinstance(step, TemporalEnsembleStep) for step in self.postprocess) > 1:
            raise rv.contract_error(
                "postprocess", "temporal_ensemble may appear at most once for unambiguous prediction diagnostics"
            )
        for index, step in enumerate(self.postprocess):
            location = f"postprocess.{index}"
            if isinstance(step, BoundaryBlendStep) and step.steps > self.chunk_size:
                raise rv.contract_error(f"{location}.steps", "must not exceed chunk_size")
            if isinstance(step, (LowpassEmaStep, GripperHysteresisStep, DeltaClampStep)):
                axes = step.joint_names
                if len(set(axes)) != len(axes) or not set(axes) <= set(self.action_joint_names):
                    raise rv.contract_error(f"{location}.joint_names", "requires unique action axes")
            if isinstance(step, GripperHysteresisStep):
                for axis in step.joint_names:
                    pos = self.action_joint_names.index(axis)
                    if not (
                        self.joint_lower_bounds[pos] <= step.close_target
                        and step.open_target <= self.joint_upper_bounds[pos]
                    ):
                        raise rv.contract_error(location, f"{axis}: gripper targets exceed hard limits")
        return self

    @property
    def chunk_duration_ns(self) -> int:
        return self.chunk_size * self.action_period_ns

    def to_document(self) -> dict[str, Any]:
        document = self.model_dump(mode="json", exclude={"logging"})
        document["logging"] = asdict(self.logging)
        return document


def parse_policy_config(document: object) -> PolicyServiceConfig:
    return rv.validate_config_model(PolicyServiceConfig, document, "<config>", PolicyConfigError)
