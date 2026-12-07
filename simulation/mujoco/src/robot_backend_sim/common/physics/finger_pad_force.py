"""Resolve MuJoCo contact forces at finger pads in each gripper's local frame."""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass

import mujoco
import numpy as np
from robot_contracts.contact_force import CONTACT_FORCE_ORDER


@dataclass(frozen=True, slots=True)
class FingerPadForce:
    """Force on the pad in SI units, with a signed closing-axis component."""

    side: str
    finger_index: int
    normal_n: float
    tangential_n: tuple[float, float]


def ordered_pad_forces(forces: Sequence[FingerPadForce]) -> tuple[tuple[float, ...], ...]:
    """Freeze four signed XYZ resultants in the shared finger order."""
    by_finger = {(force.side, force.finger_index): force for force in forces}
    if len(forces) != len(CONTACT_FORCE_ORDER) or set(by_finger) != set(CONTACT_FORCE_ORDER):
        raise ValueError("pad forces must contain each canonical finger exactly once")
    return tuple(
        (by_finger[key].normal_n, *by_finger[key].tangential_n) for key in CONTACT_FORCE_ORDER
    )


def capture_finger_pad_forces(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    *,
    pad_geom_ids: Mapping[str, Sequence[int]],
    gripper_body_ids: Mapping[str, int],
) -> tuple[FingerPadForce, ...]:
    """Sum force on each pad in local X (closing axis), Y and Z (tangents)."""
    pads = {
        geom_id: (side, finger_index)
        for side, geom_ids in pad_geom_ids.items()
        for finger_index, geom_id in enumerate(geom_ids, start=1)
    }
    totals = {geom_id: np.zeros(3, dtype=np.float64) for geom_id in pads}
    world_to_gripper = {
        side: data.xmat[gripper_body_ids[side]].reshape(3, 3).T for side in pad_geom_ids
    }
    wrench = np.empty(6, dtype=np.float64)
    for index in range(data.ncon):
        contact = data.contact[index]
        if contact.efc_address < 0:
            continue
        geom1, geom2 = int(contact.geom1), int(contact.geom2)
        if geom1 not in pads and geom2 not in pads:
            continue
        mujoco.mj_contactForce(model, data, index, wrench)
        # MuJoCo's contact basis is stored by row and the force acts on geom2.
        world_force = contact.frame.reshape(3, 3).T @ wrench[:3]
        if geom1 in pads:
            totals[geom1] -= world_to_gripper[pads[geom1][0]] @ world_force
        if geom2 in pads:
            totals[geom2] += world_to_gripper[pads[geom2][0]] @ world_force
    forces = []
    for geom_id, (side, finger_index) in pads.items():
        normal, tangent_y, tangent_z = totals[geom_id]
        forces.append(
            FingerPadForce(side, finger_index, float(normal), (float(tangent_y), float(tangent_z)))
        )
    return tuple(forces)
