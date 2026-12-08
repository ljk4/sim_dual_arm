"""Task-independent codec and privileged-observation layout for Cartesian policies."""

from __future__ import annotations

import numpy as np

from robot_backend_sim.common.rl_env.environment import RLEnv
from robot_backend_sim.common.rl_env.ik import (
    CartesianAntiWindup,
    CartesianBounds,
    CartesianDeltaIK,
    PreviousCommandCartesianIK,
)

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


def privileged_input(ik: CartesianDeltaIK) -> np.ndarray:
    """Append command memory and per-arm TCP residuals in action-chain order."""
    raw = ik.env.task_observation.privileged_vector()
    if not isinstance(ik, PreviousCommandCartesianIK):
        return raw
    residual = ik.residual
    parts = [
        residual[chain.side][axis]
        for chain in ik.chains
        for axis in ("translation_m", "rotation_rad")
    ]
    return np.concatenate((raw, ik.last_commanded, *parts))
