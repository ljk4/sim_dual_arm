"""Bounded virtual targets and damped differential IK, independent of a backend."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np
from robot_contracts.models import RobotProfile

from robot_teleop.config import TeleopSettings
from robot_teleop.kinematics import (
    UrdfChain,
    rotation_error,
    rotation_vector,
    rpy_rotation,
)


def _bounded(vector: np.ndarray, radius: float) -> np.ndarray:
    return vector * min(1.0, radius / max(float(np.linalg.norm(vector)), 1e-12))


@dataclass(frozen=True)
class TeleopCommand:
    positions: tuple[float, ...]
    active: bool
    constrained: bool
    singular_value: float


class TeleopController:
    """Integrate one fixed-period command without accumulating tracking error.

    ``reset`` must follow a settled Stop before activation or switching arms.
    Stop itself belongs to the lease owner and the shared backend braking path.
    """

    def __init__(
        self,
        settings: TeleopSettings,
        profile: RobotProfile,
        max_accelerations: tuple[float, ...],
        period_s: float = 0.05,
    ) -> None:
        self.settings, self.profile, self.period_s = settings, profile, period_s
        if period_s <= 0 or not np.isfinite(period_s):
            raise ValueError("control period must be positive and finite")
        self.chains = {
            name: UrdfChain(
                Path(settings.urdf), settings.root_link, arm.tip_link, arm.urdf_joints, arm.tcp_xyz
            )
            for name, arm in settings.arms.items()
        }
        names = profile.joint_names
        owned = {
            joint for arm in settings.arms.values() for joint in (*arm.joints, arm.gripper_joint)
        }
        if owned != set(names):
            raise ValueError("teleop arms must cover the complete robot action vector")
        self.axes = {
            name: np.array([names.index(joint) for joint in arm.joints])
            for name, arm in settings.arms.items()
        }
        self.grippers = {
            name: names.index(arm.gripper_joint) for name, arm in settings.arms.items()
        }
        self.lower = np.array([joint.minimum for joint in profile.joints])
        self.upper = np.array([joint.maximum for joint in profile.joints])
        self.velocity = np.array([joint.max_velocity for joint in profile.joints])
        self.acceleration = np.asarray(max_accelerations, dtype=float)
        if (
            self.acceleration.shape != self.lower.shape
            or not np.all(np.isfinite(self.acceleration))
            or np.any(self.acceleration <= 0)
        ):
            raise ValueError("positive accelerations must match the profile")
        self.frame = rpy_rotation(settings.input_frame_rpy)
        self.q: np.ndarray | None = None
        self.v = np.zeros(len(names))
        self.filtered = np.zeros(6)
        self.virtual: dict[str, np.ndarray] = {}
        self.gripper_targets: dict[str, float] = {}

    def reset(self, measured: tuple[float, ...]) -> None:
        """Reanchor virtual poses to current measured positions after a settled stop."""
        positions = np.asarray(measured, dtype=float)
        if (
            positions.shape != self.lower.shape
            or not np.all(np.isfinite(positions))
            or np.any(positions < self.lower - 1e-9)
            or np.any(positions > self.upper + 1e-9)
        ):
            raise ValueError("measured joints are outside the configured profile")
        # Normalize floating-point roundoff at a closed hard-limit endpoint.
        positions = np.clip(positions, self.lower, self.upper)
        self.q, self.v, self.filtered = positions.copy(), np.zeros_like(positions), np.zeros(6)
        self.virtual = {
            name: chain.evaluate(positions[self.axes[name]])[0]
            for name, chain in self.chains.items()
        }
        for name, pose in self.virtual.items():
            arm = self.settings.arms[name]
            if np.any(pose[:3, 3] < arm.workspace_min) or np.any(pose[:3, 3] > arm.workspace_max):
                raise ValueError(f"measured TCP is outside the {name} workspace")
        self.gripper_targets = {
            name: float(positions[index]) for name, index in self.grippers.items()
        }

    def step(
        self,
        measured: tuple[float, ...],
        twist: tuple[float, ...],
        arm: str,
        *,
        fine: bool = False,
        speed_scale: float = 1.0,
        gripper_toggle: bool = False,
    ) -> TeleopCommand:
        """Produce one absolute joint target, bounded in step, velocity and acceleration."""
        if self.q is None:
            raise ValueError("controller must be reset before activation")
        measured_array, stick = np.asarray(measured, dtype=float), np.asarray(twist, dtype=float)
        if (
            measured_array.shape != self.q.shape
            or stick.shape != (6,)
            or not np.all(np.isfinite(measured_array))
            or not np.all(np.isfinite(stick))
            or not np.isfinite(speed_scale)
            or not 0.1 <= speed_scale <= 1.0
        ):
            raise ValueError("invalid teleop sample")
        config, dt = self.settings, self.period_s
        indices, arm_config = self.axes[arm], config.arms[arm]
        alpha = dt / (config.filter_time_s + dt)
        self.filtered += alpha * (stick - self.filtered)
        scale = speed_scale * (config.fine_scale if fine else 1.0)
        linear = self.frame @ _bounded(self.filtered[:3], 1.0) * config.linear_speed_m_s * scale
        angular = self.frame @ _bounded(self.filtered[3:], 1.0) * config.angular_speed_rad_s * scale
        measured_pose, _ = self.chains[arm].evaluate(measured_array[indices])
        virtual = self.virtual[arm]
        candidate = virtual[:3, 3] + linear * dt
        bounded = np.clip(candidate, arm_config.workspace_min, arm_config.workspace_max)
        bounded = measured_pose[:3, 3] + _bounded(
            bounded - measured_pose[:3, 3], config.max_position_error_m
        )
        bounded = np.clip(bounded, arm_config.workspace_min, arm_config.workspace_max)
        if np.linalg.norm(bounded - measured_pose[:3, 3]) > config.max_position_error_m + 1e-10:
            raise ValueError("measured TCP has left the bounded workspace")
        constrained = not np.allclose(candidate, bounded, atol=1e-10)
        virtual[:3, 3] = bounded
        desired_rotation = rotation_vector(angular * dt) @ virtual[:3, :3]
        error = rotation_error(desired_rotation, measured_pose[:3, :3])
        limited_error = _bounded(error, config.max_rotation_error_rad)
        constrained = constrained or not np.allclose(error, limited_error, atol=1e-10)
        virtual[:3, :3] = rotation_vector(limited_error) @ measured_pose[:3, :3]
        pose, jacobian = self.chains[arm].evaluate(self.q[indices])
        error_twist = np.concatenate(
            (
                (virtual[:3, 3] - pose[:3, 3]) * config.position_gain,
                rotation_error(virtual[:3, :3], pose[:3, :3]) * config.rotation_gain,
            )
        )
        inverse = jacobian.T @ np.linalg.solve(
            jacobian @ jacobian.T + config.damping**2 * np.eye(6), np.eye(6)
        )
        center = (self.lower[indices] + self.upper[indices]) / 2
        joint_velocity = inverse @ error_twist
        if np.linalg.norm(stick) > 1e-8:
            joint_velocity += (np.eye(len(indices)) - inverse @ jacobian) @ (
                (center - self.q[indices]) * config.nullspace_gain * scale
            )
        desired = np.zeros_like(self.q)
        desired[indices] = joint_velocity
        gripper = self.grippers[arm]
        if gripper_toggle:
            middle = (self.lower[gripper] + self.upper[gripper]) / 2
            self.gripper_targets[arm] = (
                self.upper[gripper] if self.gripper_targets[arm] <= middle else self.lower[gripper]
            )
        target = self.gripper_targets[arm]
        if abs(target - self.q[gripper]) > config.gripper_deadband_m:
            desired[gripper] = (target - self.q[gripper]) / dt
        limit = self.velocity.copy()
        for index, joint in enumerate(self.profile.joints):
            if joint.unit == "rad":
                limit[index] = min(limit[index], config.max_joint_step_rad / dt)
        # Use trapezoidal kinematics with an acceleration margin so two-target
        # follower chunks always remain C1-feasible inside the nominal window.
        eff_a = self.acceleration * 0.75
        a_dt = eff_a * dt
        max_a_dt = self.acceleration * dt
        rem_pos = np.maximum(0.0, self.upper - self.q - 0.5 * np.maximum(0.0, self.v) * dt)
        rem_neg = np.maximum(0.0, self.q - self.lower - 0.5 * np.maximum(0.0, -self.v) * dt)
        positive = np.sqrt(a_dt**2 + 2.0 * eff_a * rem_pos) - a_dt
        negative = np.sqrt(a_dt**2 + 2.0 * eff_a * rem_neg) - a_dt
        bounded_velocity = np.clip(
            desired, -np.minimum(limit, negative), np.minimum(limit, positive)
        )
        next_v = np.clip(bounded_velocity, self.v - a_dt, self.v + a_dt)
        next_q = self.q + 0.5 * (self.v + next_v) * dt
        # If an inherited follower velocity needs up to full max_acceleration to stop inside a limit,
        # permit full deceleration (and zero-velocity hold at the endpoint) rather than overshooting.
        over = next_q > self.upper
        if np.any(over):
            brake_v = np.maximum(
                0.0, np.maximum(self.v - max_a_dt, 2.0 * (self.upper - self.q) / dt - self.v)
            )
            next_v = np.where(over, np.minimum(next_v, brake_v), next_v)
            next_q = np.where(
                over, np.minimum(self.upper, self.q + 0.5 * (self.v + next_v) * dt), next_q
            )
        under = next_q < self.lower
        if np.any(under):
            brake_v = np.minimum(
                0.0, np.minimum(self.v + max_a_dt, 2.0 * (self.lower - self.q) / dt - self.v)
            )
            next_v = np.where(under, np.maximum(next_v, brake_v), next_v)
            next_q = np.where(
                under, np.maximum(self.lower, self.q + 0.5 * (self.v + next_v) * dt), next_q
            )
        if np.any(np.abs(next_v) > limit + 1e-10):
            raise ValueError("inherited reference cannot satisfy the teleop step bound")
        if np.any(next_q < self.lower - 1e-10) or np.any(next_q > self.upper + 1e-10):
            raise ValueError("teleop braking envelope exceeded a joint limit")
        next_q = np.clip(next_q, self.lower, self.upper)
        # Flag only real boundary/limit hits, not normal accel smoothing, step caps or gripper travel.
        arm_joint_limited = bool(
            np.any(
                (desired[indices] > positive[indices] + 1e-10)
                & (positive[indices] < limit[indices])
            )
            or np.any(
                (desired[indices] < -negative[indices] - 1e-10)
                & (negative[indices] < limit[indices])
            )
        )
        constrained = constrained or arm_joint_limited
        active = bool(np.any(np.abs(next_q - self.q) > 1e-8))
        self.q, self.v = next_q, next_v
        return TeleopCommand(
            tuple(float(value) for value in next_q),
            active,
            constrained,
            float(np.linalg.svd(jacobian, compute_uv=False)[-1]),
        )
