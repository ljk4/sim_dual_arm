"""Robot-level Marvin + calibrated empty table scene (no task props)."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path
from types import MappingProxyType
from typing import Annotated, Literal

import mujoco
from pydantic import BeforeValidator, Field, model_validator
from robot_contracts.validation import (
    StrictMappingError,
    StrictMappingModel,
    UniqueKeyError,
    as_tuple,
    read_unique_yaml,
    validate_config_model,
)

from robot_backend_sim.common.config.camera_config import CameraConfig
from robot_backend_sim.common.physics.assets import robot_model_path
from robot_backend_sim.common.physics.scene_container import SceneBuildError
from robot_backend_sim.common.render.background import BackgroundConfig
from robot_backend_sim.marvin.assembly import (
    MarvinBinding,
    UrdfSemantics,
    bind_marvin_robot,
    read_urdf_semantics,
)
from robot_backend_sim.marvin.robot_config import MarvinRobotConfig
from robot_backend_sim.marvin.scene_base import (
    CameraMountConfig,
    DomainRandomizationConfig,
    MarvinSceneBase,
    PhysicsConfig,
    TableConfig,
    add_marvin_camera_mount,
    add_marvin_cameras,
    add_marvin_lights,
    add_marvin_table,
    compile_marvin_spec,
    create_marvin_spec,
    resolve_marvin_camera_entries,
    resolve_marvin_domain_randomization,
    validate_marvin_camera_entries,
    validate_marvin_cameras,
)

__all__ = [
    "MarvinTableScene",
    "MarvinTableSceneConfig",
    "MarvinTableSceneIndices",
    "TableEnvironmentConfig",
    "build_marvin_table_scene",
    "load_marvin_table_scene_config",
]

TableSceneConfigError = StrictMappingError


class TableEnvironmentConfig(StrictMappingModel):
    environment: Literal["table"]
    frame: Literal["robot_base"]
    table: TableConfig
    camera_mount: CameraMountConfig


class MarvinTableSceneConfig(StrictMappingModel):
    source: str = ""
    physics: PhysicsConfig
    robot: MarvinRobotConfig
    task: TableEnvironmentConfig
    background: BackgroundConfig | None = None
    cameras: Annotated[
        tuple[CameraConfig, ...],
        BeforeValidator(as_tuple),
        Field(min_length=3, max_length=3),
    ]
    domain_randomization: DomainRandomizationConfig = Field(
        default_factory=DomainRandomizationConfig
    )
    urdf_path: Path | None = Field(default=None, exclude=True)

    @model_validator(mode="before")
    @classmethod
    def _cameras_are_named(cls, data: object) -> object:
        return resolve_marvin_camera_entries(data)

    @model_validator(mode="after")
    def _scene(self) -> MarvinTableSceneConfig:
        validate_marvin_camera_entries(self.cameras)
        return self

    @property
    def table(self) -> TableConfig:
        return self.task.table

    @property
    def reset(self) -> MarvinRobotConfig:
        return self.robot


def load_marvin_table_scene_config(path: Path | str) -> MarvinTableSceneConfig:
    """Load one Marvin empty-table scene YAML and resolve the selected URDF path."""
    source_path = Path(path).resolve()
    try:
        document = read_unique_yaml(source_path)
    except OSError as error:
        raise TableSceneConfigError(source_path, "<file>", str(error)) from error
    except UniqueKeyError as error:
        raise TableSceneConfigError(error.source, error.field, error.message) from error
    if not isinstance(document, dict):
        raise TableSceneConfigError(source_path, "<root>", "must be a mapping")
    config = validate_config_model(
        MarvinTableSceneConfig,
        {**resolve_marvin_domain_randomization(document, source_path), "source": str(source_path)},
        source_path,
        TableSceneConfigError,
    )
    try:
        urdf_path = robot_model_path(config.robot.assembly)
    except KeyError as error:
        raise TableSceneConfigError(source_path, "robot.assembly", str(error)) from error
    if not urdf_path.is_file():
        raise TableSceneConfigError(
            source_path, "robot.assembly", f"model asset is missing: {urdf_path}"
        )
    return config.model_copy(update={"urdf_path": urdf_path})


@dataclass(frozen=True, slots=True)
class MarvinTableSceneIndices:
    robot: MarvinBinding
    camera_ids: Mapping[str, int]


class MarvinTableScene(MarvinSceneBase):
    """One compiled Marvin robot + calibrated empty table scene."""

    @property
    def contact_object_names(self) -> tuple[str, ...]:
        return ()

    @property
    def object_free_joint_qpos(self) -> Mapping[str, int]:
        return MappingProxyType({})

    @property
    def support_body_names(self) -> tuple[str, ...]:
        return ("table",)

    def reset(self, seed: int) -> None:
        if isinstance(seed, bool) or not isinstance(seed, int):
            raise TypeError("seed must be an integer")
        if seed < 0:
            raise ValueError("seed must be a non-negative integer")
        self.reset_run_state()
        self._reset_robot_joints()
        self._apply_domain_randomization(seed)
        mujoco.mj_forward(self.model, self.data)


def build_marvin_table_scene(config: MarvinTableSceneConfig) -> MarvinTableScene:
    """Assemble, compile and bind one Marvin robot + empty table scene."""
    if config.urdf_path is None:
        raise SceneBuildError("scene config has no resolved URDF path")
    if config.robot.assembly != "marvin":
        raise SceneBuildError(f"unsupported robot assembly {config.robot.assembly!r}")
    if config.task.environment != "table":
        raise SceneBuildError(f"unsupported table environment {config.task.environment!r}")
    spec = create_marvin_spec(
        config.physics, config.robot, config.urdf_path, dr=config.domain_randomization
    )
    add_marvin_lights(spec)
    add_marvin_table(
        spec,
        config.task.table,
        config.physics.object_friction,
        config.robot.base_position,
        config.robot.base_yaw_deg,
    )
    add_marvin_camera_mount(
        spec,
        config.task.camera_mount,
        config.robot.base_position,
        config.robot.base_yaw_deg,
    )
    add_marvin_cameras(spec, config.cameras)
    model, data = compile_marvin_spec(
        spec, config.cameras, modelname="marvin_table", dr=config.domain_randomization
    )

    semantics: UrdfSemantics = read_urdf_semantics(config.urdf_path)
    robot_binding = bind_marvin_robot(model, config.robot, semantics)
    indices = MarvinTableSceneIndices(
        robot=robot_binding,
        camera_ids=MappingProxyType(validate_marvin_cameras(model, config.cameras)),
    )
    scene = MarvinTableScene(model, data, config, indices)
    scene.reset(0)
    return scene
