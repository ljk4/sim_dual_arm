"""Local privileged-teacher deployment; never masquerades as a visual actor."""

from __future__ import annotations

from dataclasses import asdict
from pathlib import Path

import numpy as np
import torch

from dual_arm_rl.ppo import PrivilegedPPO
from robot_backend_sim.common.rl_env.action_reference import (
    MEASURED_POSITION,
    PREVIOUS_COMMAND,
    make_cartesian_ik,
    privileged_input,
    reset_cartesian_ik,
)
from robot_backend_sim.common.rl_env.environment import RLEnv
from robot_backend_sim.common.rl_env.ik import CartesianAntiWindup, CartesianBounds


def environment_identity(env: RLEnv, action_reference: str = MEASURED_POSITION) -> dict:
    """Bind tensor layout to semantic names and physical action units."""
    layout = "state_velocity_objects_wxyz_tcp_relative_pad_xyz"
    if action_reference == PREVIOUS_COMMAND:
        layout += "_previous_command_si_virtual_tcp_residual_si"
    elif action_reference != MEASURED_POSITION:
        raise ValueError(f"unknown action reference: {action_reference!r}")
    return {
        "joint_names": list(env.io.joint_names),
        "object_names": list(env.scene.contact_object_names),
        "chain_sides": [chain.side for chain in env.scene.robot_geometry.chains],
        "control_hz": env.control_hz,
        "observation_layout": layout,
        "action_units": [joint.unit for joint in env.profile.joints],
        "profile_digest": env.profile.digest,
    }


def physical_dr_identity(env: RLEnv) -> dict:
    """Record DR domains affecting dynamics and geometry, without host paths."""
    dr = env.scene.config.domain_randomization
    return {
        "enabled": dr.enabled,
        "geometry": dr.geometry.model_dump(mode="json"),
        "dynamics": dr.dynamics.model_dump(mode="json"),
    }


class TeacherDeployment:
    """Load a local teacher and map privileged observations to absolute SI."""

    def __init__(self, checkpoint: Path, env: RLEnv) -> None:
        from dual_arm_rl.bc_ppo import BCPPOPolicy

        header = torch.load(checkpoint, map_location="cpu", weights_only=True)
        policy_kind = header.get("policy_kind")
        active_sides = None
        anti_windup = None
        if policy_kind == BCPPOPolicy.checkpoint_kind:
            self.policy, self.metadata = BCPPOPolicy.from_checkpoint(header)
            required = {"action_reference", "active_sides", "anti_windup", "physical_dr"}
            if missing := required.difference(self.metadata):
                raise ValueError(f"BC/PPO checkpoint missing deployment metadata: {sorted(missing)}")
            self.action_reference = self.metadata["action_reference"]
            sides = self.metadata["active_sides"]
            if not isinstance(sides, list) or not sides or any(not isinstance(side, str) for side in sides):
                raise ValueError("BC/PPO checkpoint active_sides must be a nonempty ordered string list")
            active_sides = tuple(sides)
            anti_windup_spec = self.metadata["anti_windup"]
            if anti_windup_spec is not None:
                anti_windup = CartesianAntiWindup(**anti_windup_spec)
            if self.metadata["physical_dr"] != physical_dr_identity(env):
                raise ValueError("BC/PPO checkpoint and rollout physical/geometric DR differ")
        elif policy_kind is None:
            self.policy, self.metadata = PrivilegedPPO.load(checkpoint)
            self.action_reference = MEASURED_POSITION
            if self.metadata.get("action_reference", MEASURED_POSITION) != MEASURED_POSITION:
                raise ValueError("mechanism checkpoint requires a measured-position action reference")
        else:
            raise ValueError(f"unsupported teacher checkpoint kind: {policy_kind!r}")
        del header
        if self.metadata["environment"] != environment_identity(env, self.action_reference):
            raise ValueError("teacher checkpoint and deployment environment identity differ")
        self.ik = make_cartesian_ik(
            env,
            CartesianBounds(**self.metadata["cartesian_bounds"]),
            self.action_reference,
            active_sides=active_sides,
            anti_windup=anti_windup,
        )
        self.reset()
        if privileged_input(self.ik).size != self.policy.observation_dim:
            raise ValueError("teacher checkpoint has an incompatible observation width")
        if self.ik.action_dim != self.policy.action_dim:
            raise ValueError("teacher checkpoint has an incompatible action width")

    def reset(self) -> None:
        """Call after resetting the physical episode when reusing this instance."""
        reset_cartesian_ik(self.ik)

    def predict_absolute(self) -> np.ndarray:
        """Read physical truth locally, then return one absolute SI target."""
        return self.ik.absolute_action(self.policy.deterministic(privileged_input(self.ik)[None, :])[0])


def checkpoint_metadata(
    env: RLEnv,
    bounds: CartesianBounds,
    *,
    source: str,
    seed: int,
    action_reference: str = MEASURED_POSITION,
    active_sides: tuple[str, ...] | None = None,
    anti_windup: CartesianAntiWindup | None = None,
) -> dict:
    """Describe one training environment and the selected Cartesian action codec."""
    sides = tuple(chain.side for chain in env.scene.robot_geometry.chains)
    if active_sides is None:
        active_sides = sides
    if not active_sides or len(set(active_sides)) != len(active_sides) or set(active_sides) - set(sides):
        raise ValueError("checkpoint active sides must name distinct available arms")
    if anti_windup is not None and action_reference != PREVIOUS_COMMAND:
        raise ValueError("anti-windup requires a previous-command action reference")
    return {
        "environment": environment_identity(env, action_reference),
        "cartesian_bounds": asdict(bounds),
        "action_reference": action_reference,
        "active_sides": list(active_sides),
        "anti_windup": None if anti_windup is None else asdict(anti_windup),
        "physical_dr": physical_dr_identity(env),
        "policy_source": source,
        "seed": seed,
        "privileged_teacher": True,
    }
