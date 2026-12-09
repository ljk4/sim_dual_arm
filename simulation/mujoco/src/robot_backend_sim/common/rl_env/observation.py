"""One immutable physical observation shared by RL rewards and diagnostics."""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np
from robot_contracts.contact_force import CONTACT_FORCE_ORDER, CONTACT_FORCE_UNIT

from robot_backend_sim.common.physics.contact_snapshot import ContactSnapshot, build_contact_snapshot
from robot_backend_sim.common.physics.finger_pad_force import (
    FingerPadForce,
    capture_finger_pad_forces,
    ordered_pad_forces,
)
from robot_backend_sim.common.physics.robot_io import Measurement, RobotIO, gripper_indices
from robot_backend_sim.common.physics.scene_container import CompiledScene


UNIT_STD_FLOORS: dict[str, float] = {
    "rad": 0.01,
    "rad/s": 0.01,
    "m": 0.001,
    "m/s": 0.001,
    "quat": 0.01,
    CONTACT_FORCE_UNIT: 0.1,
}


@dataclass(frozen=True, slots=True)
class PrivilegedFeatureSpec:
    """Semantic name and SI unit for one scalar in a privileged observation."""

    name: str
    unit: str


def feature_std_floors(specs: Sequence[PrivilegedFeatureSpec]) -> np.ndarray:
    """Return unit-based minimum normalization standard deviations."""
    floors = []
    for spec in specs:
        value = UNIT_STD_FLOORS.get(spec.unit)
        if value is None:
            raise ValueError(f"unknown privileged feature unit {spec.unit!r} for {spec.name!r}")
        floors.append(value)
    return np.asarray(floors, dtype=np.float64)


@dataclass(frozen=True, slots=True)
class TaskObservation:
    """Measured SI state, object/TCP geometry and signed gripper-local forces."""

    measurement: Measurement
    contacts: ContactSnapshot
    finger_pad_forces: tuple[FingerPadForce, ...]

    def privileged_vector(
        self,
        *,
        joint_indices: Sequence[int] | None = None,
        active_sides: Sequence[str] | None = None,
    ) -> np.ndarray:
        """Flatten in declared object/chain order, retaining quaternion wxyz."""
        if joint_indices is None:
            values = [*self.measurement.positions, *self.measurement.velocities]
        else:
            values = [
                *(self.measurement.positions[index] for index in joint_indices),
                *(self.measurement.velocities[index] for index in joint_indices),
            ]
        kept_sides = None if active_sides is None else set(active_sides)
        for obj in self.contacts.objects:
            values.extend((*obj.center, *obj.quaternion_wxyz, *obj.linear_velocity, *obj.angular_velocity))
        for gripper in self.contacts.grippers:
            if kept_sides is not None and gripper.side not in kept_sides:
                continue
            values.extend((*gripper.tcp_position, *gripper.tcp_quaternion_wxyz))
            for obj in self.contacts.objects:
                values.extend(a - b for a, b in zip(obj.center, gripper.tcp_position, strict=True))
        for (side, _finger_index), force in zip(
            CONTACT_FORCE_ORDER, ordered_pad_forces(self.finger_pad_forces), strict=True
        ):
            if kept_sides is not None and side not in kept_sides:
                continue
            values.extend(force)
        result = np.asarray(values, dtype=np.float64)
        if not np.isfinite(result).all():
            raise ValueError("privileged observation contains non-finite values")
        return result


def capture_task_observation(scene: CompiledScene, io: RobotIO, capture_seq: int) -> TaskObservation:
    """Capture once after mj_forward; consumers share these frozen facts."""
    measurement = io.measure()
    openings = {
        side: measurement.positions[index]
        for side, index in gripper_indices(io.joint_names).items()
    }
    robot = scene.indices.robot
    return TaskObservation(
        measurement=measurement,
        contacts=build_contact_snapshot(scene, gripper_openings=openings, capture_seq=capture_seq),
        finger_pad_forces=capture_finger_pad_forces(
            scene.model,
            scene.data,
            pad_geom_ids=robot.finger_pad_geom_ids,
            gripper_body_ids=robot.hand_body_ids,
        ),
    )
