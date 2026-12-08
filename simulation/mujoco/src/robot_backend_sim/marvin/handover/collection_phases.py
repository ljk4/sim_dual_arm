"""Measured, task-local Handover phase evidence for RL collection."""

from __future__ import annotations

import math
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from robot_contracts.task_state import TaskState

    from robot_backend_sim.marvin.handover.observation import HandoverObservation
    from robot_backend_sim.marvin.handover.plan import HandoverLayout
    from robot_backend_sim.marvin.handover.task_config import HandoverTaskConfig


class HandoverCollectionPhases:
    """Track the measured handoff sequence without changing the evaluator."""

    def __init__(self, config: HandoverTaskConfig, layout: HandoverLayout) -> None:
        self.phase = "left_approach"
        self._config = config
        self._layout = layout
        self._right_approach_distance = 0.0
        self._left_release_distance = 0.0
        self._transport_distance = 0.0
        self._transport_progress = False
        self._carry_peak_z = 0.0
        self._left_closed_m = 0.0
        self._right_closed_m = 0.0
        self._settled_since_ns: int | None = None

    def __call__(self, obs: HandoverObservation, state: TaskState) -> str:
        gates = self._config.gates
        minimum = self._config.planning.diagnostics.contact_force_min_n
        tolerance = gates.gripper_position_tolerance_m
        left, right = obs.holding("left", minimum), obs.holding("right", minimum)
        airborne = obs.external_support_force(()) <= 0.0
        sequence = state.metric("handover_sequence")
        block = obs.block_center
        left_distance = math.dist(obs.left_tcp_position, block)
        right_distance = math.dist(obs.right_tcp_position, block)
        box_x, box_y, _ = self._layout.box_center
        dx, dy = block[0] - box_x, block[1] - box_y
        box_distance_xy = math.hypot(dx, dy)
        c, s = math.cos(self._layout.box_yaw_rad), math.sin(self._layout.box_yaw_rad)
        over_box = (
            abs(c * dx + s * dy) <= self._layout.box_inner_xy[0] / 2
            and abs(-s * dx + c * dy) <= self._layout.box_inner_xy[1] / 2
        )
        at_box_mouth = (
            over_box
            and block[2] <= self._layout.box_rim_z
            + self._config.planning.transport.preplace_block_center_above_rim_m
        )
        if self.phase == "left_approach":
            if left and not right:
                self.phase = "left_grasp"
        elif self.phase == "left_grasp":
            if left and airborne and obs.block_height_above_initial_m >= tolerance:
                self._right_approach_distance = right_distance
                self.phase = "left_lift"
        elif self.phase == "left_lift":
            if (
                left and airborne and sequence["left_airborne_stable"]
                and self._right_approach_distance - right_distance >= tolerance
            ):
                self.phase = "handover_approach"
        elif self.phase == "handover_approach":
            if left and right and airborne:
                self._left_closed_m = obs.left_opening_m
                self.phase = "dual_hold"
        elif self.phase == "dual_hold":
            if (
                right and airborne and sequence["dual_airborne_stable"]
                and obs.left_opening_m - self._left_closed_m >= tolerance
            ):
                self._left_release_distance = left_distance
                self.phase = "left_release"
        elif self.phase == "left_release":
            if (
                right and airborne and not obs.left_contacts
                and obs.left_opening_m >= gates.release_opening_m
                and left_distance - self._left_release_distance >= tolerance
            ):
                self._transport_distance = box_distance_xy
                self._carry_peak_z = block[2]
                self.phase = "left_retreat"
        elif self.phase == "left_retreat":
            # A hand that just opened can still be alongside the block. Require
            # retreat by at least one block half-extent before labeling transport.
            left_clear = left_distance - self._left_release_distance >= min(
                self._layout.block_half_extents
            )
            if right and airborne and not obs.left_contacts:
                self._carry_peak_z = max(self._carry_peak_z, block[2])
                # Preserve real progress made while the arms move concurrently.
                self._transport_progress |= self._transport_distance - box_distance_xy >= tolerance
                # A handoff over the opening need not move farther towards its center.
                if sequence["complete"] and left_clear and (self._transport_progress or over_box):
                    self.phase = "right_transport"
        elif self.phase == "right_transport":
            if right and not obs.left_contacts:
                self._carry_peak_z = max(self._carry_peak_z, block[2])
                if over_box and (at_box_mouth or self._carry_peak_z - block[2] >= tolerance):
                    self._right_closed_m = obs.right_opening_m
                    self.phase = "right_place"
        elif self.phase == "right_place":
            if (
                not obs.left_contacts and over_box
                and obs.right_opening_m - self._right_closed_m >= tolerance
            ):
                self.phase = "right_release"
        elif self.phase == "right_release":
            success = self._config.success
            settled = (
                not obs.left_contacts and not obs.right_contacts
                and obs.right_opening_m >= gates.release_opening_m
                and state.metric("block_contained")
                and state.metric("box_bottom_support_force_n")
                >= success.min_box_support_normal_force_n
                and math.hypot(*obs.block_linear_velocity) <= success.max_linear_speed_m_s
                and math.hypot(*obs.block_angular_velocity) <= success.max_angular_speed_rad_s
            )
            if not settled:
                self._settled_since_ns = None
            elif self._settled_since_ns is None:
                self._settled_since_ns = obs.sim_time_ns
            elif obs.sim_time_ns - self._settled_since_ns >= round(gates.stable_duration_s * 1e9):
                # Observe real settling after release; do not label a 2 ms landing as stable.
                self.phase = "stable"
        return self.phase
