"""Task-independent codec and privileged-observation layout for Cartesian policies."""

from __future__ import annotations

from collections.abc import Sequence

import numpy as np
from robot_contracts.contact_force import CONTACT_FORCE_AXES, CONTACT_FORCE_ORDER, CONTACT_FORCE_UNIT

from robot_backend_sim.common.physics.robot_io import gripper_indices
from robot_backend_sim.common.rl_env.environment import RLEnv
from robot_backend_sim.common.rl_env.ik import (
    CartesianAntiWindup,
    CartesianBounds,
    CartesianDeltaIK,
    PreviousCommandCartesianIK,
)
from robot_backend_sim.common.rl_env.observation import PrivilegedFeatureSpec

MEASURED_POSITION = "measured_position"
PREVIOUS_COMMAND = "previous_command"


def make_cartesian_ik(
    env: RLEnv,
    bounds: CartesianBounds,
    action_reference: str,
    *,
    active_sides: tuple[str, ...] | None = None,
    anti_windup: CartesianAntiWindup | None = None,
) -> CartesianDeltaIK:
    """Select an action reference without choosing a robot arm or task."""
    if action_reference == PREVIOUS_COMMAND:
        return PreviousCommandCartesianIK(
            env, bounds, active_sides=active_sides, anti_windup=anti_windup
        )
    if action_reference == MEASURED_POSITION:
        if anti_windup is not None:
            raise ValueError("anti-windup requires a previous-command action reference")
        return CartesianDeltaIK(env, bounds, active_sides=active_sides)
    raise ValueError(f"unknown Cartesian action reference: {action_reference!r}")


def reset_cartesian_ik(ik: CartesianDeltaIK) -> None:
    """Clear command memory and latch inactive targets at the new episode origin."""
    if isinstance(ik, PreviousCommandCartesianIK):
        ik.reset()
    elif len(ik.chains) < len(ik.env.scene.robot_geometry.chains):
        ik.set_inactive_targets(ik.env.task_observation.measurement.positions)


def side_joint_indices(env: RLEnv, active_sides: Sequence[str]) -> tuple[int, ...]:
    """Return joint indices excluding joints owned by inactive robot chains."""
    available = tuple(chain.side for chain in env.scene.robot_geometry.chains)
    kept = set(active_sides)
    if not active_sides or len(kept) != len(active_sides) or kept - set(available):
        raise ValueError(f"active_sides must name distinct available arms: {available}")
    inactive = set(available) - kept
    if not inactive:
        return tuple(range(len(env.io.joint_names)))
    grippers = gripper_indices(env.io.joint_names)
    inactive_names: set[str] = set()
    for chain in env.scene.robot_geometry.chains:
        if chain.side in inactive:
            inactive_names.update(chain.joint_names)
            if chain.side in grippers:
                inactive_names.add(env.io.joint_names[grippers[chain.side]])
    return tuple(
        index
        for index, name in enumerate(env.io.joint_names)
        if name not in inactive_names
        and not any(name.startswith(f"{side}_") for side in inactive)
    )


def privileged_feature_specs(
    env: RLEnv,
    action_reference: str,
    *,
    active_sides: Sequence[str] | None = None,
    active_sides_only: bool = False,
) -> tuple[PrivilegedFeatureSpec, ...]:
    """Return deterministic semantic names and SI units matching `privileged_input`."""
    if action_reference not in {MEASURED_POSITION, PREVIOUS_COMMAND}:
        raise ValueError(f"unknown action reference: {action_reference!r}")
    all_sides = tuple(chain.side for chain in env.scene.robot_geometry.chains)
    resolved_sides = all_sides if active_sides is None else tuple(active_sides)
    active_indices = side_joint_indices(env, resolved_sides)
    joint_indices = active_indices if active_sides_only else tuple(range(len(env.io.joint_names)))
    kept_sides = set(resolved_sides) if active_sides_only else None
    units = {joint.name: joint.unit for joint in env.profile.joints}
    specs: list[PrivilegedFeatureSpec] = []
    for index in joint_indices:
        name = env.io.joint_names[index]
        specs.append(PrivilegedFeatureSpec(f"q/{name}", units[name]))
    for index in joint_indices:
        name = env.io.joint_names[index]
        specs.append(PrivilegedFeatureSpec(f"dq/{name}", f"{units[name]}/s"))
    object_names = env.scene.contact_object_names
    for obj in object_names:
        specs.extend(PrivilegedFeatureSpec(f"object/{obj}/pos/{axis}", "m") for axis in ("x", "y", "z"))
        specs.extend(
            PrivilegedFeatureSpec(f"object/{obj}/quat/{axis}", "quat") for axis in ("w", "x", "y", "z")
        )
        specs.extend(
            PrivilegedFeatureSpec(f"object/{obj}/linvel/{axis}", "m/s") for axis in ("x", "y", "z")
        )
        specs.extend(
            PrivilegedFeatureSpec(f"object/{obj}/angvel/{axis}", "rad/s") for axis in ("x", "y", "z")
        )
    for chain in env.scene.robot_geometry.chains:
        if kept_sides is not None and chain.side not in kept_sides:
            continue
        specs.extend(
            PrivilegedFeatureSpec(f"{chain.side}_tcp/pos/{axis}", "m") for axis in ("x", "y", "z")
        )
        specs.extend(
            PrivilegedFeatureSpec(f"{chain.side}_tcp/quat/{axis}", "quat")
            for axis in ("w", "x", "y", "z")
        )
        for obj in object_names:
            specs.extend(
                PrivilegedFeatureSpec(f"{chain.side}_tcp/{obj}_relative/{axis}", "m")
                for axis in ("x", "y", "z")
            )
    for side, finger_index in CONTACT_FORCE_ORDER:
        if kept_sides is not None and side not in kept_sides:
            continue
        specs.extend(
            PrivilegedFeatureSpec(f"pad_force/{side}_{finger_index}/{axis}", CONTACT_FORCE_UNIT)
            for axis in CONTACT_FORCE_AXES
        )
    if action_reference == PREVIOUS_COMMAND:
        for index in joint_indices:
            name = env.io.joint_names[index]
            specs.append(PrivilegedFeatureSpec(f"cmd/{name}", units[name]))
        for side in resolved_sides:
            specs.extend(
                PrivilegedFeatureSpec(f"virtual_tcp_residual/{side}/translation/{axis}", "m")
                for axis in ("x", "y", "z")
            )
            specs.extend(
                PrivilegedFeatureSpec(f"virtual_tcp_residual/{side}/rotation/{axis}", "rad")
                for axis in ("x", "y", "z")
            )
    return tuple(specs)


def privileged_input(ik: CartesianDeltaIK, *, active_sides_only: bool = False) -> np.ndarray:
    """Append command memory and per-arm TCP residuals in action-chain order."""
    if active_sides_only:
        sides = tuple(chain.side for chain in ik.chains)
        joint_indices = side_joint_indices(ik.env, sides)
        raw = ik.env.task_observation.privileged_vector(
            joint_indices=joint_indices, active_sides=sides
        )
    else:
        joint_indices = None
        raw = ik.env.task_observation.privileged_vector()
    if not isinstance(ik, PreviousCommandCartesianIK):
        return raw
    commanded = (
        ik.last_commanded if joint_indices is None else ik.last_commanded[list(joint_indices)]
    )
    residual = ik.residual
    parts = [
        residual[chain.side][axis]
        for chain in ik.chains
        for axis in ("translation_m", "rotation_rad")
    ]
    return np.concatenate((raw, commanded, *parts))
