"""Single strict Policy service configuration and deployment contract."""

from __future__ import annotations

from dataclasses import asdict
from pathlib import Path
from typing import Annotated, Any, ClassVar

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
    temporal_ensemble_coeff: rv.StrictFloat | None = None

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
        if self.temporal_ensemble_coeff is not None and not (
            0.0 <= self.temporal_ensemble_coeff <= 1.0
        ):
            raise rv.contract_error("temporal_ensemble_coeff", "must be in [0, 1]")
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
