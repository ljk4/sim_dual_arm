"""Scene compilation and run-state reset shared by simulation scenes.

Robot assembly and task-environment modules add their own bodies, geoms,
joints and actuators to an ``MjSpec``.  This container only turns that spec
into a model/data pair and provides the deterministic episode-boundary reset
of every writable run-state field.  It knows nothing about a specific robot or
task.
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from typing import TYPE_CHECKING

import mujoco

from robot_backend_sim.common.physics.robot_geometry import RobotGeometry

if TYPE_CHECKING:
    from robot_backend_sim.common.render.background import SceneBackground


class SceneBuildError(RuntimeError):
    """The assembled MuJoCo model is not usable."""


class CompiledScene:
    """One compiled model and its writable data."""

    use_measured_initial_reference = False
    background_seed: int | None = None

    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData) -> None:
        self.model = model
        self.data = data
        self._nominal_cam_pos = model.cam_pos.copy()
        self._nominal_cam_quat = model.cam_quat.copy()
        self._record_expected_camera_poses()
        self.render_background: SceneBackground | None = None
        # The compiled model is immutable, so resolve the body-name table once
        # instead of rebuilding it on every 500 Hz contact-snapshot capture.
        self.body_names: tuple[str, ...] = tuple(
            str(model.body(index).name) or f"body[{index}]" for index in range(int(model.nbody))
        )
        self.geom_names: tuple[str, ...] = tuple(
            str(model.geom(index).name) or f"geom[{index}]" for index in range(int(model.ngeom))
        )

    def nominal_camera_pose(self, name: str) -> tuple[tuple[float, ...], tuple[float, ...]]:
        """Return the camera's immutable compiled calibration reference."""
        camera_id = int(self.model.camera(name).id)
        return (
            tuple(float(value) for value in self._nominal_cam_pos[camera_id]),
            tuple(float(value) for value in self._nominal_cam_quat[camera_id]),
        )

    def expected_camera_pose(self, name: str) -> tuple[tuple[float, ...], tuple[float, ...]]:
        """Return the exact local pose produced by the most recent scene reset."""
        camera_id = int(self.model.camera(name).id)
        return (
            tuple(float(value) for value in self._expected_cam_pos[camera_id]),
            tuple(float(value) for value in self._expected_cam_quat[camera_id]),
        )

    def _record_expected_camera_poses(self) -> None:
        """Snapshot an intentional scene pose update without aliasing MjModel views."""
        self._expected_cam_pos = self.model.cam_pos.copy()
        self._expected_cam_quat = self.model.cam_quat.copy()

    @property
    def contact_object_names(self) -> tuple[str, ...]:
        """Names of the free bodies that the task environment exposes to contacts.

        Robot and task assemblies provide this identity; the generic compile and
        reset container does not guess it from model adjacency.
        """
        raise NotImplementedError("the scene assembly must declare its contact objects")

    @property
    def robot_geometry(self) -> RobotGeometry:
        """Named robot chains, body groups and finger bindings for planning."""
        raise NotImplementedError("the robot assembly must declare its geometry")

    @property
    def object_free_joint_qpos(self) -> Mapping[str, int]:
        """Free-joint qpos address of every configured contact object."""
        raise NotImplementedError("the task environment must declare object addresses")

    @property
    def support_body_names(self) -> tuple[str, ...]:
        """Non-object bodies that can support a configured contact object."""
        raise NotImplementedError("the task environment must declare support bodies")

    def reset_run_state(self) -> None:
        """Clear all writable run state before a scene writes its initial pose.

        ``mj_resetData`` restores the compiled defaults; the explicit clear
        also covers fields that a caller may have written during a run and
        keeps the reset independent of integrator-specific warm-start caches.
        """
        model = self.model
        data = self.data
        mujoco.mj_resetData(model, data)
        data.time = 0.0
        data.qpos[:] = model.qpos0
        data.qvel[:] = 0.0
        data.act[:] = 0.0
        data.ctrl[:] = 0.0
        data.qfrc_applied[:] = 0.0
        data.xfrc_applied[:] = 0.0
        data.qacc_warmstart[:] = 0.0

    def capture_positions(
        self, positions: tuple[float, ...], capture_seq: int
    ) -> tuple[float, ...]:
        """Provide the observed state for a capture; physical feedback uses the measured state."""
        return positions


def compile_spec(
    spec: mujoco.MjSpec,
    cameras: Sequence[object],
    *,
    modelname: str | None = None,
) -> tuple[mujoco.MjModel, mujoco.MjData]:
    """Compile one assembled spec and size the offscreen framebuffer.

    Camera declarations are plain objects with ``width`` and ``height`` fields;
    the scene-specific assembly validates name, parent and lens after compile.
    """
    if modelname is not None:
        spec.modelname = modelname
    if cameras:
        spec.visual.global_.offwidth = max(int(camera.width) for camera in cameras)
        spec.visual.global_.offheight = max(int(camera.height) for camera in cameras)
    try:
        model = spec.compile()
    except Exception as error:
        raise SceneBuildError(f"MuJoCo scene compilation failed: {error}") from error
    return model, mujoco.MjData(model)
