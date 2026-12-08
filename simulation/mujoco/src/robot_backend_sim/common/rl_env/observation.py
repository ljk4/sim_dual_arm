"""One immutable physical observation shared by RL rewards and diagnostics."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from robot_backend_sim.common.physics.contact_snapshot import ContactSnapshot, build_contact_snapshot
from robot_backend_sim.common.physics.finger_pad_force import (
    FingerPadForce,
    capture_finger_pad_forces,
    ordered_pad_forces,
)
from robot_backend_sim.common.physics.robot_io import Measurement, RobotIO, gripper_indices
from robot_backend_sim.common.physics.scene_container import CompiledScene


@dataclass(frozen=True, slots=True)
class TaskObservation:
    """Measured SI state, object/TCP geometry and signed gripper-local forces."""

    measurement: Measurement
    contacts: ContactSnapshot
    finger_pad_forces: tuple[FingerPadForce, ...]

    def privileged_vector(self) -> np.ndarray:
        """Flatten in declared object/chain order, retaining quaternion wxyz."""
        values = [*self.measurement.positions, *self.measurement.velocities]
        for obj in self.contacts.objects:
            values.extend((*obj.center, *obj.quaternion_wxyz, *obj.linear_velocity, *obj.angular_velocity))
        for gripper in self.contacts.grippers:
            values.extend((*gripper.tcp_position, *gripper.tcp_quaternion_wxyz))
            for obj in self.contacts.objects:
                values.extend(a - b for a, b in zip(obj.center, gripper.tcp_position, strict=True))
        for force in ordered_pad_forces(self.finger_pad_forces):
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
