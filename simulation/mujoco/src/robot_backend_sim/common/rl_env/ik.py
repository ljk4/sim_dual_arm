"""Semantic multi-arm Cartesian increments to the existing absolute SI action."""

from __future__ import annotations

from dataclasses import dataclass
from copy import copy

import gymnasium as gym
import mink
import numpy as np
from gymnasium import spaces

from robot_backend_sim.common.physics.robot_io import gripper_indices, validate_targets
from robot_backend_sim.common.rl_env.environment import RLEnv


@dataclass(frozen=True, slots=True)
class CartesianBounds:
    """Per-decision bounds; translation/rotation are world-frame increments."""

    translation_m: float
    rotation_rad: float
    gripper_m: float

    def __post_init__(self) -> None:
        if not all(np.isfinite(v) and v > 0 for v in (self.translation_m, self.rotation_rad, self.gripper_m)):
            raise ValueError("Cartesian action bounds must be finite and positive")


class CartesianDeltaIK:
    """Solve on private mink data, freezing object and gripper degrees of freedom."""

    def __init__(
        self,
        env: RLEnv,
        bounds: CartesianBounds,
        *,
        active_sides: tuple[str, ...] | None = None,
        inactive_targets: np.ndarray | None = None,
    ) -> None:
        self.env = env
        self.bounds = bounds
        available = {chain.side: chain for chain in env.scene.robot_geometry.chains}
        sides = tuple(available) if active_sides is None else active_sides
        if not sides or len(set(sides)) != len(sides) or set(sides) - available.keys():
            raise ValueError(f"active_sides must name distinct available arms: {tuple(available)}")
        self.chains = tuple(available[side] for side in sides)
        self.action_dim = len(self.chains) * 7
        self._gripper_axes = gripper_indices(env.io.joint_names)
        self._arm_axes = []
        self._arm_joints = []
        velocities = {}
        for chain in self.chains:
            axes = [i for i, name in enumerate(env.io.joint_names)
                    if name.startswith(f"{chain.side}_") and i != self._gripper_axes[chain.side]]
            if len(axes) != len(chain.joint_names):
                raise ValueError("public profile axes must match each semantic arm chain")
            joints = [env.scene.model.joint(name) for name in chain.joint_names]
            self._arm_axes.append(axes)
            self._arm_joints.append(joints)
            velocities.update({name: env.profile.joints[axis].max_velocity
                               for name, axis in zip(chain.joint_names, axes, strict=True)})
        public_active_axes = {
            axis for axes in self._arm_axes for axis in axes
        } | {self._gripper_axes[side] for side in sides}
        self._inactive_axes = sorted(set(range(len(env.io.joint_names))) - public_active_axes)
        self._inactive_targets = None
        if inactive_targets is not None:
            self.set_inactive_targets(inactive_targets)
        active_dofs = {int(joint.dofadr[0]) for joints in self._arm_joints for joint in joints}
        active_joints = {int(joint.id) for joints in self._arm_joints for joint in joints}
        # Passive fingers can sit just beyond a soft physical stop. Their IK
        # velocity is frozen, so asking the QP to repair that stop is infeasible.
        # Limit only solved arm joints on a private kinematic model; physical
        # limits and all live model/data fields remain untouched.
        ik_model = copy(env.scene.model)
        for joint_id in range(ik_model.njnt):
            if joint_id not in active_joints:
                ik_model.jnt_limited[joint_id] = False
        self._configuration = mink.Configuration(ik_model)
        self._freeze = mink.DofFreezingTask(
            ik_model, dof_indices=sorted(set(range(ik_model.nv)) - active_dofs),
        )
        self._limits = [mink.ConfigurationLimit(ik_model), mink.VelocityLimit(ik_model, velocities)]

    def set_inactive_targets(self, targets: np.ndarray) -> None:
        """Hold inactive public axes at an episode-specific SI reference."""
        validated = validate_targets(targets, self.env.profile.joints)
        self._inactive_targets = np.asarray(validated, dtype=np.float64)[self._inactive_axes]

    def inverse_increment(self, absolute: np.ndarray) -> np.ndarray:
        """Encode a recorded SI target against the current measured TCP, without clipping."""
        env = self.env
        targets = validate_targets(absolute, env.profile.joints)
        configuration = self._configuration
        configuration.update(env.scene.data.qpos.copy())
        current = [
            configuration.get_transform_frame_to_world(chain.tcp_site, "site").as_matrix().copy()
            for chain in self.chains
        ]
        goal_qpos = configuration.q.copy()
        for axes, joints in zip(self._arm_axes, self._arm_joints, strict=True):
            for axis, joint in zip(axes, joints, strict=True):
                goal_qpos[int(joint.qposadr[0])] = targets[axis]
        configuration.update(goal_qpos)
        encoded = np.empty(self.action_dim, dtype=np.float64)
        for index, chain in enumerate(self.chains):
            raw = encoded[index * 7:(index + 1) * 7]
            before = current[index]
            after = configuration.get_transform_frame_to_world(chain.tcp_site, "site").as_matrix()
            raw[:3] = (after[:3, 3] - before[:3, 3]) / self.bounds.translation_m
            rotation_delta = after[:3, :3] @ before[:3, :3].T
            raw[3:6] = mink.SO3.from_matrix(rotation_delta).log() / self.bounds.rotation_rad
            axis = self._gripper_axes[chain.side]
            raw[6] = (
                targets[axis] - env.task_observation.measurement.positions[axis]
            ) / self.bounds.gripper_m
        return encoded

    def absolute_action(self, increment: np.ndarray) -> np.ndarray:
        """Return bounded absolute SI targets; never write the live simulation."""
        delta = np.asarray(increment, dtype=np.float64)
        if delta.shape != (self.action_dim,) or not np.isfinite(delta).all() or np.any(np.abs(delta) > 1.0):
            raise ValueError("Cartesian increments must be finite and within [-1, 1]")
        env = self.env
        configuration = self._configuration
        configuration.update(env.scene.data.qpos.copy())
        tasks = []
        for index, chain in enumerate(self.chains):
            part = delta[index * 7:(index + 1) * 7]
            target = configuration.get_transform_frame_to_world(chain.tcp_site, "site").as_matrix().copy()
            target[:3, 3] += part[:3] * self.bounds.translation_m
            target[:3, :3] = mink.SO3.exp(part[3:6] * self.bounds.rotation_rad).as_matrix() @ target[:3, :3]
            task = mink.FrameTask(chain.tcp_site, "site", position_cost=1.0, orientation_cost=1.0, lm_damping=1.0)
            task.set_target(mink.SE3.from_matrix(target))
            tasks.append(task)
        posture = mink.PostureTask(configuration.model, cost=1e-3)
        posture.set_target(configuration.q.copy())
        velocity = mink.solve_ik(
            configuration, [*tasks, posture], 1.0 / env.control_hz, solver="daqp",
            limits=self._limits, constraints=[self._freeze],
        )
        configuration.integrate_inplace(velocity, 1.0 / env.control_hz)
        result = np.asarray(env.task_observation.measurement.positions).copy()
        if self._inactive_targets is not None:
            result[self._inactive_axes] = self._inactive_targets
        for index, chain in enumerate(self.chains):
            for axis, joint in zip(self._arm_axes[index], self._arm_joints[index], strict=True):
                spec = env.profile.joints[axis]
                result[axis] = np.clip(configuration.q[int(joint.qposadr[0])], spec.minimum, spec.maximum)
            axis = self._gripper_axes[chain.side]
            spec = env.profile.joints[axis]
            result[axis] = np.clip(result[axis] + delta[index * 7 + 6] * self.bounds.gripper_m,
                                   spec.minimum, spec.maximum)
        return np.asarray(validate_targets(result, env.profile.joints))


@dataclass(frozen=True, slots=True)
class CartesianAntiWindup:
    """Limits on virtual arm target residual relative to the issued TCP."""

    translation_m: float = 0.050
    rotation_rad: float = 0.15

    def __post_init__(self) -> None:
        if not all(np.isfinite(value) and value > 0 for value in (
            self.translation_m, self.rotation_rad
        )):
            raise ValueError("Cartesian anti-windup limits must be finite and positive")


class PreviousCommandCartesianIK(CartesianDeltaIK):
    """An opt-in codec whose memory is cleared at the physical episode reset.

    Encode an existing absolute-command stream, or decode a latent stream into
    commands. In decode mode, small commands accumulate in a virtual target
    instead of disappearing into measured tracking lag or the IK regularizer.
    """

    def __init__(
        self,
        env: RLEnv,
        bounds: CartesianBounds,
        *,
        active_sides: tuple[str, ...] | None = None,
        substeps: int = 4,
        anti_windup: CartesianAntiWindup | None = None,
    ) -> None:
        super().__init__(env, bounds, active_sides=active_sides)
        if isinstance(substeps, bool) or not isinstance(substeps, int) or substeps <= 0:
            raise ValueError("IK substeps must be a positive integer")
        self.substeps = substeps
        self.anti_windup = anti_windup
        self._arm_residual: dict[str, dict[str, np.ndarray]] = {}
        self._anti_windup_counts: dict[str, dict[str, int]] = {}
        self._anti_windup_activations = 0
        self._last_commanded: np.ndarray | None = None
        self._mode: str | None = None
        self._virtual: list[np.ndarray] = []
        self._tracking_gap: dict[str, dict[str, float]] = {}
        self._commanded_arm_pairs = []
        for chain in env.scene.robot_geometry.chains:
            axes = [
                i for i, name in enumerate(env.io.joint_names)
                if name.startswith(f"{chain.side}_") and i != self._gripper_axes[chain.side]
            ]
            for name, axis in zip(chain.joint_names, axes, strict=True):
                self._commanded_arm_pairs.append((int(env.scene.model.joint(name).qposadr[0]), axis))

    @property
    def last_commanded(self) -> np.ndarray:
        if self._last_commanded is None:
            raise RuntimeError("reset previous-command IK after resetting the physical episode")
        return self._last_commanded.copy()

    @property
    def tracking_gap(self) -> dict[str, dict[str, float]]:
        """Copy virtual-target residuals and synchronous command-to-measurement gaps."""
        return {side: parts.copy() for side, parts in self._tracking_gap.items()}

    @property
    def residual(self) -> dict[str, dict[str, np.ndarray]]:
        """Signed virtual-minus-issued TCP error in world coordinates."""
        return {
            side: {name: value.copy() for name, value in parts.items()}
            for side, parts in self._arm_residual.items()
        }

    @property
    def anti_windup_activations(self) -> int:
        """Number of control ticks in this episode that projected the arm target."""
        return self._anti_windup_activations

    @property
    def anti_windup_counts(self) -> dict[str, dict[str, int]]:
        """Number of positional and rotational projections, separately per arm."""
        return {side: parts.copy() for side, parts in self._anti_windup_counts.items()}

    def _commanded_configuration(self, absolute: np.ndarray) -> None:
        qpos = self.env.scene.data.qpos.copy()
        for qpos_axis, public_axis in self._commanded_arm_pairs:
            qpos[qpos_axis] = absolute[public_axis]
        self._configuration.update(qpos)

    def _tcp_matrices(self) -> list[np.ndarray]:
        return [
            self._configuration.get_transform_frame_to_world(chain.tcp_site, "site").as_matrix().copy()
            for chain in self.chains
        ]

    @staticmethod
    def _world_rotation_delta(before: np.ndarray, after: np.ndarray) -> np.ndarray:
        rotation_delta = after[:3, :3] @ before[:3, :3].T
        return mink.SO3.from_matrix(rotation_delta).log()

    def reset(self, targets: np.ndarray | None = None) -> None:
        """Seed the command and virtual target from physical reset SI by default."""
        measured = self.env.task_observation.measurement.positions
        reference = np.array(
            validate_targets(measured if targets is None else targets, self.env.profile.joints),
            dtype=np.float64,
        )
        self._commanded_configuration(reference)
        self._virtual = self._tcp_matrices()
        self._last_commanded = reference
        self._mode = None
        self._tracking_gap = {}
        self._arm_residual = {
            chain.side: {"translation_m": np.zeros(3), "rotation_rad": np.zeros(3)}
            for chain in self.chains
        }
        self._anti_windup_counts = {
            chain.side: {"translation": 0, "rotation": 0} for chain in self.chains
        }
        self._anti_windup_activations = 0

    def encode_target(self, absolute: np.ndarray, *, advance: bool = True) -> np.ndarray:
        """Compute unclipped FK deltas against the previous original SI command."""
        if advance and self._mode == "decode":
            raise RuntimeError("use an independent previous-command encoder")
        reference = self.last_commanded
        target = np.asarray(validate_targets(absolute, self.env.profile.joints))
        if not np.allclose(target[self._inactive_axes], reference[self._inactive_axes], atol=1e-8, rtol=0):
            raise ValueError("recorded command moves the fixed inactive arm")
        self._commanded_configuration(reference)
        before = self._tcp_matrices()
        self._commanded_configuration(target)
        after = self._tcp_matrices()
        result = np.empty(self.action_dim, dtype=np.float64)
        for index, chain in enumerate(self.chains):
            part = result[index * 7:(index + 1) * 7]
            part[:3] = (after[index][:3, 3] - before[index][:3, 3]) / self.bounds.translation_m
            part[3:6] = self._world_rotation_delta(before[index], after[index]) / self.bounds.rotation_rad
            axis = self._gripper_axes[chain.side]
            part[6] = (target[axis] - reference[axis]) / self.bounds.gripper_m
        if not np.isfinite(result).all():
            raise FloatingPointError("previous-command encoding produced a non-finite delta")
        if advance:
            self._mode = "encode"
            self._last_commanded = target.copy()
        return result

    def inverse_increment(self, absolute: np.ndarray) -> np.ndarray:
        """Non-advancing preview using this codec's explicit command basis."""
        return self.encode_target(absolute, advance=False)

    def absolute_action(self, increment: np.ndarray) -> np.ndarray:
        """Accumulate latent targets and bound the total issued joint step."""
        if self._mode == "encode":
            raise RuntimeError("use an independent previous-command decoder")
        delta = np.asarray(increment, dtype=np.float64)
        if delta.shape != (self.action_dim,) or not np.isfinite(delta).all() or np.any(np.abs(delta) > 1):
            raise ValueError("Cartesian increments must be finite and within [-1, 1]")
        reference = self.last_commanded
        env, configuration = self.env, self._configuration
        tick_s = 1.0 / env.control_hz
        dt = tick_s / self.substeps
        measured = np.asarray(env.task_observation.measurement.positions)
        configuration.update(env.scene.data.qpos.copy())
        measured_tcp = self._tcp_matrices()
        self._commanded_configuration(reference)
        posture = mink.PostureTask(configuration.model, cost=1e-5)
        posture.set_target(configuration.q.copy())
        desired_poses = [pose.copy() for pose in self._virtual]
        tasks = []
        for index, (chain, target) in enumerate(zip(self.chains, desired_poses, strict=True)):
            part = delta[index * 7:(index + 1) * 7]
            target[:3, 3] += part[:3] * self.bounds.translation_m
            target[:3, :3] = mink.SO3.exp(part[3:6] * self.bounds.rotation_rad).as_matrix() @ target[:3, :3]
            task = mink.FrameTask(
                chain.tcp_site, "site", position_cost=1.0, orientation_cost=1.0, lm_damping=1e-4
            )
            task.set_target(mink.SE3.from_matrix(target))
            tasks.append(task)
        # Each solve can use only its allotted fraction of the physical tick.
        for _ in range(self.substeps):
            velocity = mink.solve_ik(
                configuration, [*tasks, posture], dt, solver="daqp",
                limits=self._limits, constraints=[self._freeze],
            )
            if not np.isfinite(velocity).all():
                raise FloatingPointError("previous-command IK returned non-finite velocity")
            configuration.integrate_inplace(velocity, dt)

        result = reference.copy()
        desired_openings = []
        for index, chain in enumerate(self.chains):
            for axis, joint in zip(self._arm_axes[index], self._arm_joints[index], strict=True):
                candidate = float(configuration.q[int(joint.qposadr[0])])
                spec = env.profile.joints[axis]
                if abs(candidate - reference[axis]) > spec.max_velocity * tick_s + 1e-8:
                    raise RuntimeError(f"previous-command IK exceeded summed velocity limit: {spec.name}")
                result[axis] = np.clip(candidate, spec.minimum, spec.maximum)
            axis = self._gripper_axes[chain.side]
            spec = env.profile.joints[axis]
            requested_delta = delta[index * 7 + 6] * self.bounds.gripper_m
            maximum_delta = spec.max_velocity * tick_s
            desired_opening = reference[axis] + requested_delta
            desired_openings.append(desired_opening)
            result[axis] = np.clip(
                reference[axis] + np.clip(requested_delta, -maximum_delta, maximum_delta),
                spec.minimum, spec.maximum,
            )
        result = np.asarray(validate_targets(result, env.profile.joints))
        self._commanded_configuration(result)
        decoded_tcp = self._tcp_matrices()
        gaps = {}
        residuals = {}
        projections = []
        for index, chain in enumerate(self.chains):
            axis = self._gripper_axes[chain.side]
            decoded, desired, physical = decoded_tcp[index], desired_poses[index], measured_tcp[index]
            translation = desired[:3, 3] - decoded[:3, 3]
            rotation = self._world_rotation_delta(decoded, desired)
            translation_norm = float(np.linalg.norm(translation))
            rotation_norm = float(np.linalg.norm(rotation))
            limits = self.anti_windup
            # Project only the part outside the allowed tangent-space ball,
            # about the issued TCP (never measured state). At the boundary,
            # an inward action propagates in full and reduces the residual.
            if limits is not None and translation_norm - limits.translation_m > 1e-12:
                translation *= limits.translation_m / translation_norm
                desired[:3, 3] = decoded[:3, 3] + translation
                projections.append((chain.side, "translation"))
            if limits is not None and rotation_norm - limits.rotation_rad > 1e-12:
                rotation *= limits.rotation_rad / rotation_norm
                desired[:3, :3] = mink.SO3.exp(rotation).as_matrix() @ decoded[:3, :3]
                projections.append((chain.side, "rotation"))
            residuals[chain.side] = {"translation_m": translation, "rotation_rad": rotation}
            gaps[chain.side] = {
                "translation_m": float(np.linalg.norm(translation)),
                "rotation_rad": float(np.linalg.norm(rotation)),
                "opening_m": float(abs(desired_openings[index] - result[axis])),
                "command_measured_translation_m": float(np.linalg.norm(decoded[:3, 3] - physical[:3, 3])),
                "command_measured_rotation_rad": float(np.linalg.norm(self._world_rotation_delta(physical, decoded))),
                "command_measured_opening_m": float(abs(result[axis] - measured[axis])),
            }
        if not all(np.isfinite(value) for gap in gaps.values() for value in gap.values()):
            raise FloatingPointError("previous-command IK reported non-finite tracking gaps")
        if projections:
            self._anti_windup_activations += 1
            for side, name in projections:
                self._anti_windup_counts[side][name] += 1
        self._arm_residual = residuals
        self._mode = "decode"
        self._last_commanded = result.copy()
        self._virtual = desired_poses
        self._tracking_gap = gaps
        return result


class CartesianActionWrapper(gym.ActionWrapper):
    """Keep IK in each vector worker and export the actual 16-dimensional action."""

    def __init__(self, env: RLEnv, bounds: CartesianBounds) -> None:
        super().__init__(env)
        self.ik = CartesianDeltaIK(env, bounds)
        self.action_space = spaces.Box(-1.0, 1.0, (self.ik.action_dim,), dtype=np.float64)

    def action(self, action: np.ndarray) -> np.ndarray:
        """Map the normalized latent action to physical absolute targets."""
        return self.ik.absolute_action(action)

    def step(self, action: np.ndarray):
        absolute = self.action(action)
        observation, reward, terminated, truncated, info = self.env.step(absolute)
        return observation, reward, terminated, truncated, {**info, "absolute_action": absolute}
