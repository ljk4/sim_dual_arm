"""Resolve learning model metadata into the public serving contract."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

from policy_serving.config import PolicyConfigError, PolicyServiceConfig
from robot_contracts import validation as rv
from robot_contracts.io import canonical_sha256 as _canonical
from robot_contracts.io import sha256_file
from robot_contracts.models import ContractError, RobotProfile

from .config import ConfigError, load_yaml_mapping

_MODEL_KEYS = (
    "model_path",
    "robot_profile_path",
    "observation_schema_path",
    "action_schema_path",
    "device",
    "require_formal",
    "max_prediction_corrections",
    "soft_prediction_corrections",
    "max_consecutive_soft_overruns",
    "preprocess",
    "postprocess",
)


_MODEL_PATH_KEYS = (
    "model_path",
    "robot_profile_path",
    "observation_schema_path",
    "action_schema_path",
)
_SERVICE_KEYS = frozenset(
    {
        "bind_address",
        "port",
        "max_workers",
        "max_message_bytes",
        "max_sessions",
        "max_open_requests",
        "max_request_cache",
        "predict_deadline_s",
        "open_deadline_s",
        "close_deadline_s",
        "test_only",
        "task_id",
        "task_text",
    }
)


def normalize_policy_recipe(document: dict, directory: Path) -> dict:
    """Resolve recognised model paths in the file that actually declared them."""
    model = document.get("model")
    if not isinstance(model, dict):
        return document
    model = dict(model)
    for key in _MODEL_PATH_KEYS:
        value = model.get(key)
        if isinstance(value, str) and value:
            model[key] = str((directory / value).resolve())
    return {**document, "model": model}


def read_policy_recipe(path: str | Path) -> dict:
    try:
        return load_yaml_mapping(path)
    except ConfigError as error:
        raise PolicyConfigError(error.source, error.field, error.message) from error


def load_policy_config(path: str | Path, **overrides: object) -> PolicyServiceConfig:
    return parse_policy_recipe(read_policy_recipe(path), path, **overrides)


def parse_policy_recipe(
    document: dict, path: str | Path, *, strict: bool = False, **overrides: object
) -> PolicyServiceConfig:
    service, model = document.get("service"), document.get("model", {})
    if not isinstance(service, dict) or not isinstance(model, dict):
        raise PolicyConfigError(str(path), "service/model", "must be mappings")
    if "temporal_ensemble_coeff" in model:
        raise PolicyConfigError(
            str(path), "model.temporal_ensemble_coeff", "use model.postprocess with type temporal_ensemble"
        )
    if strict:
        for section, unknown in (
            ("recipe", document.keys() - {"model", "service", "logging"}),
            ("model", model.keys() - set(_MODEL_KEYS)),
            ("service", service.keys() - _SERVICE_KEYS),
        ):
            if unknown:
                raise PolicyConfigError(
                    str(path), section, f"unknown fields: {sorted(map(str, unknown))}"
                )
        for key in _MODEL_PATH_KEYS:
            if (
                key in model
                and model[key] is not None
                and (not isinstance(model[key], str) or not model[key])
            ):
                raise PolicyConfigError(
                    str(path), f"model.{key}", "must be a nonempty path or null"
                )
    values = {key: model[key] for key in _MODEL_KEYS if key in model} | dict(service)
    values |= {"logging": document.get("logging", {}), "command_space": "joint_position"}
    values.update({key: value for key, value in overrides.items() if value is not None})
    base = Path(path).resolve().parent
    for key in _MODEL_PATH_KEYS:
        if values.get(key) is not None:
            values[key] = Path(base, values[key]).resolve()
    if values.get("model_path") is not None:
        if values.get("robot_profile_path") is None or values.get("test_only"):
            raise PolicyConfigError(str(path), "robot_profile_path", "required")
        values.update(resolve_policy_contract(values))
    return rv.validate_config_model(PolicyServiceConfig, values, str(path), PolicyConfigError)


def resolve_policy_contract(values: dict[str, Any]) -> dict[str, Any]:
    from .training.bundle import ModelError, read_model_metadata, resolve_model_path

    formal = bool(values.get("require_formal", True))
    try:
        model_file = resolve_model_path(values["model_path"])
        model_file, metadata = read_model_metadata(model_file)
    except ModelError as error:
        raise PolicyConfigError("<model>", str(error)) from error
    _check(
        not (formal and metadata.get("synthetic") == "true"),
        "synthetic model cannot deploy a formal policy",
    )
    try:
        family = metadata["policy"]
        model_config = json.loads(metadata[f"{family}_config_json"])
        observation_schema = json.loads(metadata["observation_schema_json"])
        action_schema = json.loads(metadata["action_schema_json"])
    except (KeyError, json.JSONDecodeError) as error:
        raise PolicyConfigError("<model>", f"model metadata is incomplete: {error}") from error

    profile_document = _read_json(Path(values["robot_profile_path"]))
    semantic = _canonical(profile_document)
    _check(profile_document.get("test_only") is False, "profile must be a formal RobotProfile")
    try:
        profile = RobotProfile.validate_dict(profile_document)
    except ContractError as error:
        raise PolicyConfigError("<profile>", str(error)) from error
    names = profile.joint_names
    cameras = observation_schema.get("cameras")
    _check(isinstance(cameras, (list, tuple)), "model observation schema lacks the camera name list")
    try:
        required = profile.select_cameras(cameras)
    except ValueError as error:
        raise PolicyConfigError("<model>", str(error)) from error
    state_dim = len(names)
    units = tuple(joint.unit for joint in profile.joints)
    _check(
        tuple(observation_schema.get("state_names", ())) == names
        and tuple(action_schema.get("names", ())) == names
        and tuple(observation_schema.get("state_units", ())) == units
        and tuple(action_schema.get("units", ())) == units,
        "model joint order/physical units differ from the RobotProfile",
    )
    width, height = required[0].width, required[0].height
    _check(
        all((camera.width, camera.height) == (width, height) for camera in required),
        "required profile cameras must share identical RGB dimensions",
    )
    chunk_size = int(action_schema["chunk_size"])
    period_ns = int(action_schema["action_lead_ns"])
    _check(
        model_config.get("chunk_size") == chunk_size
        and model_config.get("n_action_steps") == chunk_size
        and model_config.get("temporal_ensemble_coeff") is None,
        f"{family} config must use chunk_size {chunk_size} "
        "and disable internal temporal ensembling",
    )
    _check(
        observation_schema.get("state_dim") == state_dim
        and (observation_schema.get("image_width"), observation_schema.get("image_height"))
        == (width, height),
        "model observation schema differs from the RobotProfile joints/cameras/resolution",
    )
    _check(
        action_schema.get("dim") == state_dim and action_schema.get("chunk_size") == chunk_size,
        "model action schema differs from the RobotProfile joint count or chunk size",
    )
    observation = _read_json(Path(values["observation_schema_path"]))
    action = _read_json(Path(values["action_schema_path"]))
    _check(
        tuple(action.get("joint_names", ())) == names
        and action.get("command_space") == "joint_position",
        "action_schema: joint order/command space differs",
    )
    _check(
        tuple(observation.get("joint_names", ())) == names,
        "observation_schema: joint order differs",
    )

    _check(
        tuple(observation.get("camera_names", ())) == profile.camera_names,
        "observation_schema: camera order differs from full RobotProfile",
    )

    model_digest = sha256_file(model_file)
    processors = {
        "preprocessor": json.loads(metadata["preprocessor_config_json"]),
        "postprocessor": json.loads(metadata["postprocessor_config_json"]),
    }
    if family == "pi05":
        processors["stats"] = json.loads(metadata["stats_json"])
    processor_digest = _canonical(processors)
    return {
        "policy_family": family,
        "model_bundle_digest": model_digest,
        "processor_digest": processor_digest,
        "observation_schema_hash": _canonical(observation),
        "action_schema_hash": _canonical(action),
        "robot_profile_hash": semantic,
        "joint_names": names,
        "joint_lower_bounds": tuple(joint.minimum for joint in profile.joints),
        "joint_upper_bounds": tuple(joint.maximum for joint in profile.joints),
        "action_joint_names": names,
        "camera_names": tuple(camera.name for camera in required),
        "camera_width": width,
        "camera_height": height,
        "action_period_ns": period_ns,
        "chunk_size": chunk_size,
    }


def _check(condition: object, message: str) -> None:
    if not condition:
        raise PolicyConfigError("<model>", message)


def _read_json(path: Path) -> dict[str, Any]:
    try:
        value = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as error:
        raise PolicyConfigError(str(path), "cannot read JSON", str(error)) from error
    if not isinstance(value, dict):
        raise PolicyConfigError(str(path), "expected a JSON object")
    return value
