"""Freshness and neutral/release interlocks for gamepad messages."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from robot_teleop.config import TeleopSettings


@dataclass(frozen=True)
class InputState:
    enabled: bool = False
    twist: tuple[float, ...] = (0.0,) * 6
    fine: bool = False
    arm_switch: bool = False
    gripper_toggle: bool = False
    start: bool = False
    discard: bool = False
    estop: bool = False
    speed_delta: int = 0
    fresh: bool = False


class GamepadInput:
    """Validate Joy payloads and reject motion until a neutral release is seen.

    The caller serializes ``update``/``sample``.  Time is local monotonic receipt
    time, independent of the device header or simulation clock.
    """

    def __init__(self, settings: TeleopSettings) -> None:
        self.settings = settings
        self.mapping = settings.mapping
        self._at = -math.inf
        self._neutral = False
        self._enabled = False
        self._axes: tuple[float, ...] = ()
        self._buttons: tuple[int, ...] = ()
        self._edges: set[int] = set()
        self._gripper = False
        self._gripper_edge = False
        self._estop = False

    def invalidate(self) -> None:
        """Latch a release requirement after a fault, stale input or arm change."""
        self._neutral = False
        self._enabled = False
        self._edges.clear()
        self._gripper_edge = False

    def update(self, axes: list[float], buttons: list[int], now: float) -> bool:
        """Accept one complete payload; malformed input immediately inhibits motion."""
        mapping = self.mapping
        axis_indices = (
            *mapping.translation_axes,
            *mapping.rotation_axes,
            mapping.deadman_axis,
            mapping.gripper_axis,
        )
        button_indices = (
            mapping.orientation_button,
            mapping.arm_button,
            mapping.fine_button,
            mapping.start_button,
            mapping.discard_button,
            mapping.speed_up_button,
            mapping.speed_down_button,
            *mapping.estop_buttons,
        )
        if (
            len(axes) <= max(axis_indices)
            or len(buttons) <= max(button_indices)
            or any(not math.isfinite(value) or abs(value) > 1.001 for value in axes)
            or any(value not in (0, 1) for value in buttons)
        ):
            self.invalidate()
            self._at = -math.inf
            return False
        if now - self._at > self.settings.input_timeout_s:
            self.invalidate()
            self._buttons = tuple(buttons)  # reconnect is not a button press
            self._gripper = (
                axes[mapping.gripper_axis] * mapping.gripper_sign > mapping.gripper_threshold
            )
        previous = self._buttons or (0,) * len(buttons)
        self._edges.update(
            i
            for i, value in enumerate(buttons)
            if value and (i >= len(previous) or not previous[i])
        )
        deadman = axes[mapping.deadman_axis] * mapping.deadman_sign > mapping.deadman_threshold
        sticks = set((*mapping.translation_axes, *mapping.rotation_axes))
        neutral = all(abs(axes[index]) <= self.settings.deadzone for index in sticks)
        if not deadman and neutral:
            self._neutral = True
        self._estop = self._estop or all(buttons[index] for index in mapping.estop_buttons)
        self._enabled = self._neutral and deadman and not self._estop
        gripper = axes[mapping.gripper_axis] * mapping.gripper_sign > mapping.gripper_threshold
        self._gripper_edge = self._gripper_edge or (gripper and not self._gripper and self._enabled)
        self._gripper = gripper
        self._axes, self._buttons, self._at = tuple(axes), tuple(buttons), now
        return True

    def sample(self, now: float) -> InputState:
        """Read current axes once and consume button edges once per control tick."""
        if now - self._at > self.settings.input_timeout_s:
            self.invalidate()
            return InputState(estop=self._estop)
        mapping = self.mapping
        edges, self._edges = self._edges, set()
        gripper, self._gripper_edge = self._gripper_edge, False
        linear = np.array(
            [
                self._axes[i] * sign
                for i, sign in zip(mapping.translation_axes, mapping.translation_signs, strict=True)
            ]
        )
        angular = np.array(
            [0.0, 0.0, self._axes[mapping.rotation_axes[2]] * mapping.rotation_signs[2]]
        )
        if self._buttons[mapping.orientation_button]:
            angular[:2] = [
                self._axes[i] * sign
                for i, sign in zip(
                    mapping.rotation_axes[:2], mapping.rotation_signs[:2], strict=True
                )
            ]
            linear[:2] = 0.0
        twist = np.concatenate((linear, angular))
        twist = (
            np.sign(twist)
            * np.maximum(0.0, np.abs(twist) - self.settings.deadzone)
            / (1 - self.settings.deadzone)
        )
        # Radial limiting prevents diagonal stick combinations exceeding a speed cap.
        for offset in (0, 3):
            vector = twist[offset : offset + 3]
            vector /= max(1.0, float(np.linalg.norm(vector)))
        return InputState(
            enabled=self._enabled,
            twist=tuple(float(value) for value in twist),
            fine=bool(self._buttons[mapping.fine_button]),
            arm_switch=mapping.arm_button in edges,
            gripper_toggle=gripper,
            start=mapping.start_button in edges,
            discard=mapping.discard_button in edges,
            estop=self._estop,
            speed_delta=int(mapping.speed_up_button in edges)
            - int(mapping.speed_down_button in edges),
            fresh=True,
        )
