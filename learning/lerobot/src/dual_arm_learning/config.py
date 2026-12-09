"""Strict, ROS-free YAML configuration for conversion and ACT training."""

from __future__ import annotations

import copy
import json
import re
from pathlib import Path
from typing import Annotated, Any, Literal

from pydantic import AliasPath, BeforeValidator, Field, PrivateAttr, model_validator
from robot_contracts.io import canonical_sha256, sha256_file
from robot_contracts.project_paths import DEFAULT_DATASET_NAME, dataset_name, project_path
from robot_contracts.validation import (
    NonEmptyStr,
    NonNegativeFloat,
    NonNegativeInt,
    PositiveFloat,
    PositiveInt,
    SafeIdStr,
    StrictFloat,
    StrictMappingModel,
    UniqueKeyError,
    as_tuple,
    contract_error,
    read_unique_yaml,
    validate_config_model,
)
from robot_contracts.validation import (
    StrictMappingError as ConfigError,
)

from .dataset_recipe import DatasetSource, Transform
from .training.versioning import CheckpointExports, validate_tag

__all__ = [
    "CheckpointSpec",
    "ConfigError",
    "DatasetConfig",
    "LoggingSpec",
    "ModeSpec",
    "ModelSpec",
    "TrainingConfig",
    "VisualAugmentationSpec",
    "load_dataset_config",
    "load_training_config",
    "load_yaml_mapping",
    "parse_dataset_config",
    "parse_training_config",
]

PNG_SHA = re.compile(r"^[0-9a-f]{64}$")
OptionalSha = Annotated[str, Field(strict=True, pattern=r"^(?:[0-9a-f]{64})?$")]
PINNED_REVISION = "7e241bd630a3719a56157a497ce5d08f244784f1"


def load_yaml_mapping(path: str | Path) -> dict[str, Any]:
    source = Path(path)
    try:
        document = read_unique_yaml(source)
    except UniqueKeyError as error:
        raise ConfigError(error.source, error.field, error.message) from error
    if not isinstance(document, dict):
        raise ConfigError(str(source), "<root>", "must be an object")
    for key in document:
        if not isinstance(key, str):
            raise ConfigError(str(source), "<root>", "keys must be strings")
    return document


def episodes_before(value: object) -> object:
    if value == "all":
        return None
    return tuple(value) if isinstance(value, list) else value


def unknown(block: object, allowed: set[str], prefix: str) -> None:
    if isinstance(block, dict):
        for key in block:
            if key not in allowed:
                raise contract_error(f"{prefix}.{key}", "unknown key")


Episodes = Annotated[
    tuple[Annotated[int, Field(strict=True, ge=0, le=9999)], ...] | None,
    BeforeValidator(episodes_before),
]
CameraNames = Annotated[tuple[NonEmptyStr, ...], BeforeValidator(as_tuple), Field(min_length=1)]


class ModelSpec(StrictMappingModel):
    vision_backbone: Literal["resnet18"] = "resnet18"
    dim_model: PositiveInt = 256
    n_heads: PositiveInt = 8
    dim_feedforward: PositiveInt = 1024
    n_encoder_layers: PositiveInt = 4
    n_decoder_layers: PositiveInt = 1
    use_vae: bool = True
    latent_dim: PositiveInt = 4
    n_vae_encoder_layers: PositiveInt = 4
    dropout: Annotated[NonNegativeFloat, Field(le=0.9)] = 0.1
    kl_weight: NonNegativeFloat = 10.0
    pretrained_backbone_weights: str | None = None
    weights_path: Path = Field(validation_alias="weights_path")
    weights_sha256: OptionalSha = Field(default="", validation_alias="weights_sha256")

    @model_validator(mode="before")
    @classmethod
    def _weights(cls, data: object) -> object:
        if not isinstance(data, dict):
            return data
        data = dict(data)
        weights = data.pop("weights", None)
        if isinstance(weights, dict):
            unknown(weights, {"path", "sha256"}, "model.weights")
            data["weights_path"] = weights.get("path")
            data["weights_sha256"] = weights.get("sha256", "")
        return data

    @model_validator(mode="after")
    def _local_weights(self) -> ModelSpec:
        if self.pretrained_backbone_weights is not None:
            raise contract_error("pretrained_backbone_weights", "must be null")
        return self


class ModeSpec(StrictMappingModel):
    steps: Annotated[PositiveInt, Field(le=1_000_000)]
    split: Literal["train", "validation"]
    episodes: Episodes
    validation: bool

    @model_validator(mode="after")
    def _episodes_unique(self) -> ModeSpec:
        if self.episodes is not None and len(set(self.episodes)) != len(self.episodes):
            raise contract_error("episodes", "must be unique")
        return self


class CheckpointSpec(CheckpointExports):
    root: Path


class LoggingSpec(StrictMappingModel):
    root: Path
    component: SafeIdStr
    queue_capacity: Annotated[PositiveInt, Field(le=65536)]
    max_event_bytes: Annotated[PositiveInt, Field(ge=1024, le=2**24)]
    max_file_bytes: Annotated[PositiveInt, Field(ge=1024, le=2**30)]
    max_total_bytes: Annotated[PositiveInt, Field(ge=1024, le=2**34)]
    close_timeout_s: Annotated[PositiveFloat, Field(ge=0.1)]
    flush_interval_s: Annotated[PositiveFloat, Field(ge=0.01)]
    console: bool


class VisualAugmentationSpec(StrictMappingModel):
    """Spatial-preserving photometric, blur, noise and single-camera dropout settings."""

    enabled: bool = False
    brightness: Annotated[NonNegativeFloat, Field(le=0.9)] = 0.15
    contrast: Annotated[NonNegativeFloat, Field(le=0.9)] = 0.15
    saturation: Annotated[NonNegativeFloat, Field(le=0.9)] = 0.15
    hue: Annotated[NonNegativeFloat, Field(le=0.5)] = 0.03
    noise_std: Annotated[NonNegativeFloat, Field(le=0.5)] = 0.02
    blur_prob: Annotated[NonNegativeFloat, Field(le=1.0)] = 0.3
    camera_dropout_prob: Annotated[NonNegativeFloat, Field(le=1.0)] = 0.10


class DatasetConfig(StrictMappingModel):
    """Conversion contract and feature source for one learning data root."""

    project_root: Path = Path(".")
    fps: Annotated[int, Field(strict=True, ge=1, le=1000)]
    chunk_size: Annotated[int, Field(strict=True, ge=1, le=4096)]
    action_lead_ns: Annotated[int, Field(strict=True, ge=1, le=10_000_000_000)]
    state_dim: Annotated[int, Field(strict=True, ge=1, le=256)]
    camera_names: CameraNames
    camera_width: Annotated[int, Field(strict=True, ge=1, le=4096)]
    camera_height: Annotated[int, Field(strict=True, ge=1, le=4096)]
    task_text: NonEmptyStr
    profile_path: Path = Field(validation_alias="profile")
    kinematics_path: Path = Field(validation_alias="kinematics")
    dataset_name: NonEmptyStr = DEFAULT_DATASET_NAME
    sources: Annotated[tuple[DatasetSource, ...], BeforeValidator(as_tuple), Field(min_length=1)]
    transforms: Annotated[tuple[Transform, ...], BeforeValidator(as_tuple)] = ()
    max_episodes: Annotated[int, Field(strict=True, ge=2)] | None = None
    apply_transforms_to_validation: bool = False
    split_seed: NonNegativeInt = 0
    pinned_validation_ids: Annotated[tuple[NonEmptyStr, ...], BeforeValidator(as_tuple)] = ()
    output_root: Path
    cache_root: Path
    attempt_export_glob: NonEmptyStr
    verify_png_pixels: bool
    require_quality: bool
    validation_percent: Annotated[StrictFloat, Field(gt=0.0, lt=100.0)]
    lerobot_source_revision: NonEmptyStr = Field(
        validation_alias=AliasPath("lerobot", "source_revision")
    )
    lerobot_source_archive_sha256: OptionalSha = Field(
        default="", validation_alias=AliasPath("lerobot", "source_archive_sha256")
    )
    image_writer_threads: Annotated[int, Field(strict=True, ge=0, le=64)] = Field(
        validation_alias=AliasPath("lerobot", "image_writer_threads")
    )

    @model_validator(mode="before")
    @classmethod
    def _paths(cls, data: object) -> object:
        return dataset_before(data)

    @model_validator(mode="after")
    def _contract(self) -> DatasetConfig:
        dataset_after(self)
        return self

    @property
    def select_path(self) -> Path:
        return self.sources[0].select

    def feature_spec(self, *, contact_force: bool = False) -> dict[str, dict[str, object]]:
        return feature_spec(self, contact_force=contact_force)


class TrainingConfig(StrictMappingModel):
    tag: Annotated[str, BeforeValidator(validate_tag)] | None = None
    _recipe_sha256: str | None = PrivateAttr(default=None)
    project_root: Path
    source: Path
    mode: NonEmptyStr
    seed: Annotated[NonNegativeInt, Field(le=2**31 - 1)]
    device: NonEmptyStr
    cache_root: Path
    dataset_config_path: Path = Field(validation_alias=AliasPath("data", "config"))
    data_root: Path = Field(validation_alias=AliasPath("data", "root"))
    selected_dataset_name: str | None = None
    manifest_name: NonEmptyStr = Field(validation_alias=AliasPath("data", "manifest"))
    train_dir: NonEmptyStr = Field(validation_alias=AliasPath("data", "train_dir"))
    validation_dir: NonEmptyStr = Field(validation_alias=AliasPath("data", "validation_dir"))
    sample_filter: Path | None = Field(
        default=None, validation_alias=AliasPath("data", "sample_filter")
    )
    batch_size: Annotated[PositiveInt, Field(le=256)] = Field(
        validation_alias=AliasPath("training", "batch_size")
    )
    gradient_accumulation_steps: Annotated[PositiveInt, Field(le=256)] = Field(
        default=1, validation_alias=AliasPath("training", "gradient_accumulation_steps")
    )
    num_workers: Annotated[NonNegativeInt, Field(le=32)] = Field(
        default=4, validation_alias=AliasPath("training", "num_workers")
    )
    pin_memory: bool = Field(default=True, validation_alias=AliasPath("training", "pin_memory"))
    prefetch_factor: Annotated[PositiveInt, Field(le=32)] = Field(
        default=2, validation_alias=AliasPath("training", "prefetch_factor")
    )
    use_amp: bool = Field(default=True, validation_alias=AliasPath("training", "use_amp"))
    amp_dtype: Literal["bfloat16", "float16"] = Field(
        default="bfloat16", validation_alias=AliasPath("training", "amp_dtype")
    )
    lr: Annotated[PositiveFloat, Field(ge=1e-12)] = Field(
        validation_alias=AliasPath("training", "lr")
    )
    lr_backbone: Annotated[PositiveFloat, Field(ge=1e-12)] | None = Field(
        default=None, validation_alias=AliasPath("training", "lr_backbone")
    )
    weight_decay: NonNegativeFloat = Field(validation_alias=AliasPath("training", "weight_decay"))
    grad_clip_norm: NonNegativeFloat = Field(
        validation_alias=AliasPath("training", "grad_clip_norm")
    )
    log_every_steps: Annotated[PositiveInt, Field(le=1_000_000)] = Field(
        validation_alias=AliasPath("training", "log_every_steps")
    )
    val_every_steps: Annotated[PositiveInt, Field(le=1_000_000)] = Field(
        validation_alias=AliasPath("training", "val_every_steps")
    )
    val_batches: Annotated[PositiveInt, Field(le=10000)] = Field(
        validation_alias=AliasPath("training", "val_batches")
    )
    deterministic: bool = Field(validation_alias=AliasPath("training", "deterministic"))
    visual_augmentation: VisualAugmentationSpec = Field(
        default_factory=VisualAugmentationSpec,
        validation_alias=AliasPath("training", "visual_augmentation"),
    )
    modes: dict[str, ModeSpec]
    model: ModelSpec
    checkpoint: CheckpointSpec
    logging: LoggingSpec
    dataset: DatasetConfig

    @model_validator(mode="before")
    @classmethod
    def _paths(cls, data: object) -> object:
        return training_before(data)

    @model_validator(mode="after")
    def _training(self) -> TrainingConfig:
        training_after(self)
        return self

    mode_spec = property(lambda self: self.modes[self.mode])

    @property
    def sha256(self) -> str:
        return self._recipe_sha256 or sha256_file(self.source)

    def to_document(self) -> dict[str, object]:
        return self.model_dump(mode="json")


def _recipe_path(value: object, directory: Path, root: Path) -> object:
    if not isinstance(value, str) or not value.strip():
        return value
    path = Path(value)
    if path.is_absolute() or path.parts[:1] in {("shared",), ("output",), ("third_party",)}:
        return str(project_path(path, root))
    return str((directory / path).resolve())


def normalize_recipe_paths(
    document: dict[str, Any],
    directory: Path,
    root: Path,
    *,
    fields: tuple[tuple[str, ...], ...],
) -> dict[str, Any]:
    """Normalize only declared path fields, preserving explicit null and malformed types."""
    values = copy.deepcopy(document)
    for field in fields:
        block = values
        for section in field[:-1]:
            child = block.get(section)
            if not isinstance(child, dict):
                break
            block = child
        else:
            name = field[-1]
            if name in block:
                block[name] = _recipe_path(block[name], directory, root)
    return values


def normalize_dataset_recipe(
    document: dict[str, Any], directory: Path, root: Path
) -> dict[str, Any]:
    values = normalize_recipe_paths(
        document, directory, root,
        fields=tuple((key,) for key in ("profile", "kinematics", "output_root", "cache_root")),
    )
    if isinstance(values.get("sources"), list):
        values["sources"] = [
            normalize_recipe_paths(value, directory, root, fields=(("select",), ("profile",)))
            if isinstance(value, dict) else value
            for value in values["sources"]
        ]
    if isinstance(values.get("transforms"), list):
        values["transforms"] = [
            normalize_recipe_paths(value, directory, root, fields=(("control_constraints",),))
            if isinstance(value, dict) else value
            for value in values["transforms"]
        ]
    return values


def normalize_act_recipe(
    document: dict[str, Any], directory: Path, root: Path
) -> dict[str, Any]:
    return normalize_recipe_paths(
        document, directory, root,
        fields=(
            ("data", "config"), ("data", "root"), ("data", "sample_filter"),
            ("cache_root",), ("checkpoint", "root"), ("logging", "root"),
            ("model", "weights", "path"),
        ),
    )


def dataset_before(data: object) -> object:
    if not isinstance(data, dict):
        return data
    data = dict(data)
    root = data.get("project_root", Path("."))
    for name in ("profile", "kinematics", "output_root", "cache_root"):
        if isinstance(data.get(name), str) and data[name].strip():
            data[name] = project_path(data[name], root)
    for block, fields in (("sources", ("select", "profile")), ("transforms", ("control_constraints",))):
        if isinstance(data.get(block), (list, tuple)):
            data[block] = [
                {
                    key: project_path(value, root)
                    if key in fields and isinstance(value, str) and value.strip() else value
                    for key, value in entry.items()
                } if isinstance(entry, dict) else entry
                for entry in data[block]
            ]
    lerobot = data.get("lerobot")
    unknown(
        lerobot,
        {
            "source_revision",
            "source_archive_sha256",
            "image_writer_threads",
        },
        "lerobot",
    )
    return data


def dataset_after(config: DatasetConfig) -> None:
    try:
        dataset_name(config.dataset_name)
    except ValueError as error:
        raise contract_error("dataset_name", str(error)) from error
    if any(not identity.strip() for identity in config.pinned_validation_ids):
        raise contract_error("pinned_validation_ids", "recording IDs must not be blank")
    if len(set(config.pinned_validation_ids)) != len(config.pinned_validation_ids):
        raise contract_error("pinned_validation_ids", "duplicate recording ID")
    if len(set(config.camera_names)) != len(config.camera_names):
        raise contract_error("camera_names", "must be unique")
    if config.lerobot_source_revision != PINNED_REVISION:
        raise contract_error("lerobot.source_revision", "must be the pinned revision")
    if config.lerobot_source_archive_sha256:
        binding = project_path("learning/lerobot/docker/learning-source.json", config.project_root)
        if binding.is_file():
            declared = json.loads(binding.read_text(encoding="utf-8")).get("archive_sha256")
            if declared and config.lerobot_source_archive_sha256 != declared:
                raise contract_error(
                    "lerobot.source_archive_sha256", "differs from the source binding"
                )
    if config.attempt_export_glob.count("*") > 1 or not config.attempt_export_glob.endswith(
        "export"
    ):
        raise contract_error("attempt_export_glob", "must be a bounded glob ending in export")


def training_before(data: object) -> object:
    if not isinstance(data, dict):
        return data
    data = dict(data)
    root = data.get("project_root", Path("."))
    block = data.get("data")
    if isinstance(block, dict):
        block = dict(block)
        for key in ("config", "root"):
            if isinstance(block.get(key), str) and block[key].strip():
                block[key] = project_path(block[key], root)
        if isinstance(block.get("sample_filter"), str) and block["sample_filter"].strip():
            block["sample_filter"] = project_path(block["sample_filter"], root)
        unknown(
            block,
            {
                "config",
                "root",
                "manifest",
                "train_dir",
                "validation_dir",
                "sample_filter",
            },
            "data",
        )
        data["data"] = block
    unknown(
        data.get("training"),
        {
            "batch_size",
            "gradient_accumulation_steps",
            "num_workers",
            "pin_memory",
            "prefetch_factor",
            "use_amp",
            "amp_dtype",
            "lr",
            "lr_backbone",
            "weight_decay",
            "grad_clip_norm",
            "log_every_steps",
            "val_every_steps",
            "val_batches",
            "deterministic",
            "visual_augmentation",
        },
        "training",
    )
    model = data.get("model")
    if isinstance(model, dict):
        model = dict(model)
        weights = model.get("weights")
        if isinstance(weights, dict) and isinstance(weights.get("path"), str) and weights["path"].strip():
            model["weights"] = {**weights, "path": project_path(weights["path"], root)}
        data["model"] = model
    if isinstance(data.get("cache_root"), str) and data["cache_root"].strip():
        data["cache_root"] = project_path(data["cache_root"], root)
    for section, keys in (
        ("checkpoint", ("root",)),
        ("logging", ("root",)),
    ):
        block = data.get(section)
        if isinstance(block, dict):
            block = dict(block)
            for key in keys:
                if isinstance(block.get(key), str) and block[key].strip():
                    block[key] = project_path(block[key], root)
            data[section] = block
    return data


def training_after(config) -> None:
    if set(config.modes) != {"smoke", "overfit", "full"}:
        raise contract_error("modes", "must define smoke, overfit and full")
    if config.mode not in config.modes:
        raise contract_error("mode", "must be one of the configured modes")
    full = config.modes["full"]
    if full.episodes is not None:
        raise contract_error("modes.full.episodes", "must use every configured training episode")
    if not full.validation or full.split != "train":
        raise contract_error("modes.full", "must validate on the independent validation split")
    if config.lr_backbone is not None and config.lr_backbone > config.lr:
        raise contract_error("training.lr_backbone", "must not exceed training.lr")


def feature_spec(config, *, contact_force: bool = False) -> dict[str, dict[str, object]]:
    from robot_teleop.config import load_teleop_settings

    arm_count = len(load_teleop_settings(config.kinematics_path).arms)
    features: dict[str, dict[str, object]] = {
        "observation.state": {"dtype": "float32", "shape": (config.state_dim,)},
        "observation.velocity": {"dtype": "float32", "shape": (config.state_dim,)},
        "observation.ee_pose": {"dtype": "float32", "shape": (arm_count * 6,)},
        "reward": {"dtype": "float32", "shape": (1,)},
        "done": {"dtype": "bool", "shape": (1,)},
        "task": {"dtype": "string", "shape": (1,)},
        "action": {"dtype": "float32", "shape": (config.state_dim,)},
        "observation.backend_time_ns": {"dtype": "int64", "shape": (1,)},
        "action.backend_time_ns": {"dtype": "int64", "shape": (1,)},
        "source.episode_index": {"dtype": "int64", "shape": (1,)},
        "source.seed": {"dtype": "int64", "shape": (1,)},
    }
    if contact_force:
        from robot_contracts.contact_force import CONTACT_FORCE_SHAPE

        features["observation.contact_force"] = {
            "dtype": "float32",
            "shape": CONTACT_FORCE_SHAPE,
            "names": ["finger", "axis"],
        }
    for camera in config.camera_names:
        features[f"observation.images.{camera}"] = {
            "dtype": "image",
            "shape": (config.camera_height, config.camera_width, 3),
        }
    return features


def parse_dataset_config(document: object, project_root: str | Path) -> DatasetConfig:
    root = Path(project_root).resolve()
    if not isinstance(document, dict):
        raise ConfigError("<dataset>", "<root>", "must be a mapping")
    return validate_config_model(
        DatasetConfig, {**document, "project_root": root}, "<dataset>", ConfigError
    )


def load_dataset_config(
    path: str | Path,
    project_root: str | Path,
) -> DatasetConfig:
    return parse_dataset_config(load_yaml_mapping(path), project_root)


def _dataset_config_path(document: dict) -> object:
    block = document.get("data")
    if isinstance(block, dict) and "config" in block:
        return block["config"]
    return document.get("dataset_config_path")


def parse_training_config(
    document: object, *, project_root: str | Path, source: str | Path, expanded: bool = False
) -> TrainingConfig:
    root = Path(project_root).resolve()
    if not isinstance(document, dict):
        raise ConfigError(str(source), "<root>", "must be a mapping")
    dataset_path = _dataset_config_path(document)
    if not isinstance(dataset_path, (str, Path)) or not str(dataset_path).strip():
        raise ConfigError(str(source), "data.config", "must be a dataset recipe path")
    dataset = parse_dataset_config(load_yaml_mapping(project_path(dataset_path, root)), root)
    value = copy.deepcopy(document)
    value.update({"project_root": root, "source": Path(source), "dataset": dataset})
    config = validate_config_model(TrainingConfig, value, source, ConfigError)
    if expanded:
        config._recipe_sha256 = canonical_sha256(document)
    return config


def load_training_config(
    path: str | Path,
    project_root: str | Path,
) -> TrainingConfig:
    return parse_training_config(load_yaml_mapping(path), project_root=project_root, source=path)
