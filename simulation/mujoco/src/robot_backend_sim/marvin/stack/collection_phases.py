"""Stack-specific, measured phase evidence for policy collection."""

from __future__ import annotations

import math
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from robot_contracts.task_state import TaskState

    from robot_backend_sim.marvin.stack.config import StackTaskConfig
    from robot_backend_sim.marvin.stack.evaluator import TaskObservation


class StackCollectionPhases:
    """Label the observed sequence, without advancing the evaluator or the robot."""

    def __init__(self, initial: TaskObservation, config: StackTaskConfig) -> None:
        self.phase = "pregrasp"
        self._config = config
        self._source_start = initial.source.center
        self._peak_z = initial.source.center[2]
        self._place_opening = initial.right_gripper_opening_m
        self._release_distance = 0.0

    def __call__(self, obs: TaskObservation, state: TaskState) -> str:
        gates = self._config.gates
        success = self._config.success
        source, target = obs.source.center, obs.target.center
        holding = (
            obs.right_finger_source_contacts >= 2
            and obs.right_finger_source_min_force_n >= gates.hold_min_force_n
        )
        released = (
            obs.right_finger_source_contacts == 0
            and obs.right_gripper_opening_m >= gates.release_opening_m
        )
        if holding:
            self._peak_z = max(self._peak_z, source[2])
        if self.phase == "pregrasp":
            grasp_radius = (
                math.hypot(*self._config.source_half_extents_m)
                + gates.gripper_position_tolerance_m
            )
            if obs.right_tcp_to_source_m <= grasp_radius:
                self.phase = "grasp"
        elif self.phase == "grasp":
            if holding and obs.right_finger_source_max_speed_m_s <= gates.finger_max_speed_m_s:
                self.phase = "close"
        elif self.phase == "close":
            if (
                holding
                and source[2] - self._source_start[2] >= success.support_height_tolerance_m
                and obs.source_table_normal_force_n <= success.max_source_table_normal_force_n
            ):
                self.phase = "lift"
        elif self.phase == "lift":
            moved_xy = math.dist(source[:2], self._source_start[:2])
            closer_to_target = math.dist(source[:2], target[:2]) < math.dist(
                self._source_start[:2], target[:2]
            )
            if (
                holding
                and self._peak_z - self._source_start[2] >= gates.lift_height_m
                and moved_xy >= gates.place_xy_tolerance_m
                and closer_to_target
            ):
                self.phase = "transport"
        elif self.phase == "transport":
            above_target = max(abs(a - b) for a, b in zip(source[:2], target[:2], strict=True))
            if (
                holding
                and above_target <= gates.place_xy_tolerance_m
                and self._peak_z - source[2] >= gates.place_z_tolerance_m
            ):
                self._place_opening = obs.right_gripper_opening_m
                self.phase = "lower"
        elif self.phase == "lower":
            conditions = {item["name"]: item["passed"] for item in state.metric("conditions")}
            supported = all(
                conditions.get(name, False)
                for name in (
                    "source_on_target_height",
                    "source_xy_inside_target",
                    "source_target_vertical_contact",
                    "target_on_table",
                    "source_not_on_table",
                )
            )
            opened = obs.right_gripper_opening_m - self._place_opening
            if supported and opened >= gates.gripper_position_tolerance_m:
                self._release_distance = obs.right_tcp_to_source_m
                self.phase = "open"
        elif self.phase == "open":
            away = obs.right_tcp_to_source_m - self._release_distance
            if released and away >= gates.gripper_position_tolerance_m:
                self.phase = "retreat"
        elif self.phase == "retreat":
            if obs.right_tcp_to_source_m >= gates.retreat_min_tcp_to_source_m and state.metric(
                "conditions_passed"
            ):
                self.phase = "stable"
        return self.phase
