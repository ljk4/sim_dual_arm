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
    privileged_feature_specs,
    privileged_input,
    reset_cartesian_ik,
)
from robot_backend_sim.common.rl_env.environment import RLEnv
from robot_backend_sim.common.rl_env.ik import CartesianAntiWindup, CartesianBounds


def environment_identity(
    env: RLEnv,
    action_reference: str = MEASURED_POSITION,
    *,
    active_sides: tuple[str, ...] | None = None,
    observe_active_sides_only: bool = False,
) -> dict:
    """Bind tensor layout to semantic names and physical action units."""
    layout = "state_velocity_objects_wxyz_tcp_relative_pad_xyz"
    if action_reference == PREVIOUS_COMMAND:
        layout += "_previous_command_si_virtual_tcp_residual_si"
    elif action_reference != MEASURED_POSITION:
        raise ValueError(f"unknown action reference: {action_reference!r}")
    all_sides = [chain.side for chain in env.scene.robot_geometry.chains]
    if observe_active_sides_only:
        layout += "_active_sides_only"
    identity: dict = {
        "joint_names": list(env.io.joint_names),
        "object_names": list(env.scene.contact_object_names),
        "chain_sides": all_sides,
        "control_hz": env.control_hz,
        "observation_layout": layout,
        "action_units": [joint.unit for joint in env.profile.joints],
        "profile_digest": env.profile.digest,
    }
    if observe_active_sides_only:
        observed = list(all_sides if active_sides is None else active_sides)
        specs = privileged_feature_specs(
            env,
            action_reference,
            active_sides=tuple(observed),
            active_sides_only=True,
        )
        identity["observed_sides"] = observed
        identity["feature_names"] = [spec.name for spec in specs]
        identity["feature_units"] = [spec.unit for spec in specs]
    return identity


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
        self.observe_active_sides_only = False
        if policy_kind == BCPPOPolicy.checkpoint_kind:
            self.policy, self.metadata = BCPPOPolicy.from_checkpoint(header)
            required = {
                "action_reference",
                "active_sides",
                "anti_windup",
                "physical_dr",
                "observe_active_sides_only",
            }
            if missing := required.difference(self.metadata):
                raise ValueError(f"BC/PPO checkpoint missing deployment metadata: {sorted(missing)}")
            self.action_reference = self.metadata["action_reference"]
            sides = self.metadata["active_sides"]
            if not isinstance(sides, list) or not sides or any(not isinstance(side, str) for side in sides):
                raise ValueError("BC/PPO checkpoint active_sides must be a nonempty ordered string list")
            active_sides = tuple(sides)
            observe_flag = self.metadata["observe_active_sides_only"]
            if type(observe_flag) is not bool:
                raise ValueError("BC/PPO checkpoint observe_active_sides_only must be boolean")
            self.observe_active_sides_only = observe_flag
            anti_windup_spec = self.metadata["anti_windup"]
            if anti_windup_spec is not None:
                anti_windup = CartesianAntiWindup(**anti_windup_spec)
            if self.metadata["physical_dr"] != physical_dr_identity(env):
                raise ValueError("BC/PPO checkpoint and rollout physical/geometric DR differ")
            self.policy.freeze_normalizer()
        elif policy_kind is None:
            self.policy, self.metadata = PrivilegedPPO.load(checkpoint)
            self.action_reference = MEASURED_POSITION
            if self.metadata.get("action_reference", MEASURED_POSITION) != MEASURED_POSITION:
                raise ValueError("mechanism checkpoint requires a measured-position action reference")
            if self.metadata.get("observe_active_sides_only", False):
                raise ValueError("mechanism checkpoint does not support active-sides-only projection")
        else:
            raise ValueError(f"unsupported teacher checkpoint kind: {policy_kind!r}")
        del header
        expected_identity = environment_identity(
            env,
            self.action_reference,
            active_sides=active_sides,
            observe_active_sides_only=self.observe_active_sides_only,
        )
        if self.metadata["environment"] != expected_identity:
            raise ValueError("teacher checkpoint and deployment environment identity differ")
        self.ik = make_cartesian_ik(
            env,
            CartesianBounds(**self.metadata["cartesian_bounds"]),
            self.action_reference,
            active_sides=active_sides,
            anti_windup=anti_windup,
        )
        self.reset()
        if (
            privileged_input(self.ik, active_sides_only=self.observe_active_sides_only).size
            != self.policy.observation_dim
        ):
            raise ValueError("teacher checkpoint has an incompatible observation width")
        if self.ik.action_dim != self.policy.action_dim:
            raise ValueError("teacher checkpoint has an incompatible action width")

    def reset(self) -> None:
        """Call after resetting the physical episode when reusing this instance."""
        reset_cartesian_ik(self.ik)

    def predict_absolute(self) -> np.ndarray:
        """Read physical truth locally, then return one absolute SI target."""
        vector = privileged_input(self.ik, active_sides_only=self.observe_active_sides_only)
        return self.ik.absolute_action(self.policy.deterministic(vector[None, :])[0])


def checkpoint_metadata(
    env: RLEnv,
    bounds: CartesianBounds,
    *,
    source: str,
    seed: int,
    action_reference: str = MEASURED_POSITION,
    active_sides: tuple[str, ...] | None = None,
    anti_windup: CartesianAntiWindup | None = None,
    observe_active_sides_only: bool = False,
) -> dict:
    """Describe one training environment and the selected Cartesian action codec."""
    if type(observe_active_sides_only) is not bool:
        raise ValueError("observe_active_sides_only must be boolean")
    sides = tuple(chain.side for chain in env.scene.robot_geometry.chains)
    if active_sides is None:
        active_sides = sides
    if not active_sides or len(set(active_sides)) != len(active_sides) or set(active_sides) - set(sides):
        raise ValueError("checkpoint active sides must name distinct available arms")
    if anti_windup is not None and action_reference != PREVIOUS_COMMAND:
        raise ValueError("anti-windup requires a previous-command action reference")
    return {
        "environment": environment_identity(
            env,
            action_reference,
            active_sides=active_sides,
            observe_active_sides_only=observe_active_sides_only,
        ),
        "cartesian_bounds": asdict(bounds),
        "action_reference": action_reference,
        "active_sides": list(active_sides),
        "anti_windup": None if anti_windup is None else asdict(anti_windup),
        "observe_active_sides_only": observe_active_sides_only,
        "physical_dr": physical_dr_identity(env),
        "policy_source": source,
        "seed": seed,
        "privileged_teacher": True,
    }
