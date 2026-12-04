"""Non-recording gamepad control node supporting single-backend teleop and Real2Sim Lockstep.

No MCAP files, no campaign ledger, and no 180 s episode cap:
  - Connects to backend(s) and acquires lease(s) immediately on startup (auto-standby).
  - Hold LT to move (20 Hz bounded follower), release LT for smooth bounded Stop.
  - LB switches active arm, RB adjusts orientation, RT toggles gripper, right-stick click
    enables fine mode, D-pad up/down adjusts speed scale.
  - View (with LT released): resets simulation scene (single sim) or re-syncs sim to real
    pose via ``<sim_ns>/sync_to_source`` (lockstep).
  - X + Y: latches E-stop across all backends; requires restarting the process.
"""

from __future__ import annotations

import argparse
import copy
import json
import os
import signal
import subprocess
import sys
import threading
import time
import uuid
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from typing import Any

import numpy as np
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from robot_api_msgs.msg import (
    BackendInfo,
    CameraFrame,
    ExecutionFeedback as ExecutionFeedbackMessage,
    ObservationIndex,
    RobotState,
)
from robot_contracts.action_chunks import ActionWindow
from robot_contracts.execution_feedback import ExecutionFeedback
from robot_contracts.models import ContractError, RunContext, Target
from robot_contracts.stream_request import (
    REQUEST_STREAM_FIRST,
    REQUEST_STREAM_NEXT,
    StreamRequest,
    Trajectory,
)
from robot_ros_support.conversions import context_from_message, context_message, stamp, time_ns
from robot_ros_support.qos import EVENT_QOS, INFO_QOS, RELIABLE_SENSOR_QOS, SENSOR_QOS
from robot_ros_support.stream_conversions import execution_feedback_from_message
from robot_teleop.config import TeleopSettings
from robot_teleop.controller import TeleopController
from robot_teleop.input import GamepadInput, InputState
from sensor_msgs.msg import Joy, JoyFeedback
from std_msgs.msg import String
from std_srvs.srv import Trigger

from dual_arm_runtime.observation import ExactCaptureBuffer, ExactObservation
from dual_arm_runtime.robot_control_client import RobotControlClient
from dual_arm_runtime.runtime_config import (
    RuntimeConfiguration,
    control_limits,
    follower_limits,
    load_runtime_configuration_document,
)
from dual_arm_runtime.scenario_runtime import resolve_robot_teleop, resolve_scenario_runtime

_TERMINAL = frozenset({"COMPLETED", "CANCELED", "FAILED"})
_REQUIRED_CONTROL_CAPABILITIES = (
    "continuous_chunks",
    "exact_capture",
    "lease",
    "stop",
    "command_query",
    "control_events",
    "follower_reference",
    "bounded_target_follower",
)
_LEASE_ROTATE_SEGMENTS = 48


class _SegmentPaused(Exception):
    """Current LT hold segment was paused by deadman release, arm switch, estop or fault."""


class _BackendChannel:
    """Own ROS subscriptions, exact capture buffer, lease and commands for one backend."""

    def __init__(
        self,
        node: Node,
        name: str,
        namespace: str,
        configuration: RuntimeConfiguration,
        index_pub: Any,
        stop_event: threading.Event,
    ) -> None:
        self.node = node
        self.name = name
        self.namespace = namespace.rstrip("/")
        self.configuration = configuration
        self.profile = configuration.profile
        self._index_pub = index_pub
        self._stop_event = stop_event
        self._group = ReentrantCallbackGroup()
        self._cond = threading.Condition()

        self._info: BackendInfo | None = None
        self._context: RunContext | None = None
        self._last_index_id = 0
        self._latest_obs: ExactObservation | None = None
        self._terminal_execution: dict[str, ExecutionFeedback] = {}
        self._command_seq = 0
        self._active_command_id = ""
        self._segments_on_lease = 0
        self._fault_reason = ""

        self._max_accel = control_limits(configuration)
        self._follower_limits = follower_limits(configuration, self._max_accel)
        channel_recipe = configuration.recipe.model_copy(update={"robot_namespace": self.namespace})
        self.control = RobotControlClient(
            node,
            channel_recipe,
            configuration.profile,
            self._max_accel,
            stop_event,
            self._on_control_fault,
            follower_limits=self._follower_limits,
            log=None,
        )
        self._sync_client = node.create_client(
            Trigger, f"{self.namespace}/sync_to_source", callback_group=self._group
        )
        self._buffer = ExactCaptureBuffer(
            configuration.profile.camera_names,
            max_age_ns=configuration.recipe.observation.max_age_ns,
            wall_arrival_timeout_ns=round(
                configuration.recipe.observation.wall_arrival_timeout_s * 1_000_000_000
            ),
            capacity=configuration.recipe.observation.capacity,
        )

        node.create_subscription(
            BackendInfo,
            f"{self.namespace}/info",
            self._on_info,
            INFO_QOS,
            callback_group=self._group,
        )
        sensor_qos = RELIABLE_SENSOR_QOS if configuration.recipe.observation.reliable else SENSOR_QOS
        node.create_subscription(
            RobotState,
            f"{self.namespace}/state",
            self._on_state,
            sensor_qos,
            callback_group=self._group,
        )
        for cam_name in configuration.profile.camera_names:
            node.create_subscription(
                CameraFrame,
                f"{self.namespace}/cameras/{cam_name}/frame",
                lambda msg, c=cam_name: self._on_frame(c, msg),
                sensor_qos,
                callback_group=self._group,
            )
        node.create_subscription(
            ExecutionFeedbackMessage,
            f"{self.namespace}/execution_feedback",
            self._on_feedback,
            EVENT_QOS,
            callback_group=self._group,
        )

    @property
    def context(self) -> RunContext | None:
        with self._cond:
            return self._context

    @property
    def capabilities(self) -> set[str]:
        with self._cond:
            return set() if self._info is None else set(self._info.capabilities)

    @property
    def backend_kind(self) -> str:
        with self._cond:
            return "" if self._info is None else str(self._info.backend_kind)

    @property
    def fault_reason(self) -> str:
        with self._cond:
            return self._fault_reason

    def clear_fault(self) -> None:
        with self._cond:
            self._fault_reason = ""

    def _on_control_fault(self, reason: str) -> None:
        with self._cond:
            if not self._fault_reason:
                self._fault_reason = reason
            self._cond.notify_all()

    def _on_info(self, message: BackendInfo) -> None:
        with self._cond:
            self._info = message
            self._cond.notify_all()

    def _on_state(self, message: RobotState) -> None:
        ctx = context_from_message(message.context)
        with self._cond:
            target = self._context
            if target is None:
                return
            if (
                ctx.backend_instance_id != target.backend_instance_id
                or ctx.clock_epoch != target.clock_epoch
                or ctx.robot_profile_hash != target.robot_profile_hash
            ):
                return
            stamp_ns = time_ns(message.stamp)
            self._buffer.add(
                "state",
                target,
                int(message.state_seq),
                stamp_ns,
                message,
                wall_arrival_ns=time.monotonic_ns(),
            )
            self._cond.notify_all()

    def _on_frame(self, camera_name: str, message: CameraFrame) -> None:
        ctx = context_from_message(message.context)
        with self._cond:
            target = self._context
            if target is None:
                return
            if (
                ctx.backend_instance_id != target.backend_instance_id
                or ctx.clock_epoch != target.clock_epoch
                or ctx.robot_profile_hash != target.robot_profile_hash
            ):
                return
            stamp_ns = time_ns(message.image.header.stamp)
            self._buffer.add(
                camera_name,
                target,
                int(message.frame_seq),
                stamp_ns,
                message,
                wall_arrival_ns=time.monotonic_ns(),
            )
            self._cond.notify_all()

    def _on_feedback(self, message: ExecutionFeedbackMessage) -> None:
        try:
            fb = execution_feedback_from_message(message)
        except Exception:
            return
        with self._cond:
            if fb.phase in _TERMINAL:
                self._terminal_execution[fb.command_id] = fb
                self._cond.notify_all()

    def robot_time_ns(self) -> int:
        val = self._buffer.latest_state_stamp()
        return 0 if val is None else val

    def connect_and_acquire(self, timeout_s: float, min_clock_epoch: int = -1) -> RunContext:
        deadline = time.monotonic() + timeout_s
        with self._cond:
            while (
                self._info is None
                or not self._info.ready
                or int(self._info.context.clock_epoch) < min_clock_epoch
            ):
                if self._stop_event.is_set():
                    raise ContractError("EPISODE_STOPPED", f"{self.name}: stopped while waiting")
                if time.monotonic() >= deadline:
                    raise ContractError("NOT_READY", f"{self.name} ({self.namespace}/info)")
                self._cond.wait(timeout=0.1)
            info = self._info
        if "read_only" in info.capabilities:
            raise ContractError(
                "READ_ONLY_BACKEND",
                f"{self.name} ({self.namespace}) is running with --read-only; use --enable-motion to control",
            )
        if info.context.robot_profile_hash != self.profile.digest:
            raise ContractError("SCHEMA_MISMATCH", f"{self.name}: robot_profile_hash differs")
        if tuple(info.joint_names) != self.profile.joint_names:
            raise ContractError("SCHEMA_MISMATCH", f"{self.name}: joint_names differ")
        if tuple(info.camera_names) != self.profile.camera_names:
            raise ContractError("SCHEMA_MISMATCH", f"{self.name}: camera_names differ")
        if info.control_grid_ns <= 0:
            raise ContractError("SCHEMA_MISMATCH", f"{self.name}: invalid control grid")
        self._follower_limits = self.control.bind_control_grid(int(info.control_grid_ns))
        missing = [c for c in _REQUIRED_CONTROL_CAPABILITIES if c not in info.capabilities]
        if missing:
            raise ContractError(
                "UNSUPPORTED_CAPABILITY",
                f"{self.name}: missing capabilities {', '.join(missing)}",
            )
        self.control.wait_ready()
        base_ctx = context_from_message(info.context)
        context = base_ctx.model_copy(
            update={"episode_id": f"teleop-{self.name}-{uuid.uuid4().hex[:8]}", "control_epoch": 1}
        )
        self._bind_context(context)
        self.control.acquire(context)
        return context

    def _bind_context(self, context: RunContext) -> None:
        with self._cond:
            self._context = context
            self._buffer.set_context(context)
            self._last_index_id = 0
            self._latest_obs = None
            self._terminal_execution.clear()
            self._command_seq = 0
            self._active_command_id = ""
            self._segments_on_lease = 0
            self._fault_reason = ""
            self._cond.notify_all()

    def _publish_index(self, obs: ExactObservation) -> None:
        with self._cond:
            if obs.observation_id == self._last_index_id:
                return
            self._last_index_id = obs.observation_id
            self._latest_obs = obs
        message = ObservationIndex(
            context=context_message(obs.context),
            observation_id=obs.observation_id,
            state_seq=obs.state_seq,
            camera_names=list(obs.frames),
            frame_seqs=[sample.sequence for sample in obs.frames.values()],
            reference_time=stamp(obs.stamp_ns),
        )
        self._index_pub.publish(message)

    def wait_observation(
        self,
        *,
        after_id: int = 0,
        timeout_s: float = 2.0,
        pause_event: threading.Event | None = None,
    ) -> ExactObservation:
        deadline = time.monotonic() + timeout_s
        while True:
            if self._stop_event.is_set():
                raise ContractError("EPISODE_STOPPED", f"{self.name}: stopped")
            if pause_event is not None and pause_event.is_set():
                raise _SegmentPaused()
            with self._cond:
                try:
                    candidate = self._buffer.assemble(self.robot_time_ns(), time.monotonic_ns())
                except ContractError as error:
                    if error.reason == "STALE_OBSERVATION":
                        raise
                    candidate = None
                if candidate is not None and candidate.observation_id > after_id:
                    obs = candidate
                    break
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise ContractError("WALL_TIMEOUT", f"{self.name}: observation timeout")
                self._cond.wait(timeout=min(remaining, 0.02))
        self._publish_index(obs)
        return obs

    def fresh_observation_for_anchor(
        self,
        anchor_start_ns: int,
        last_obs_id: int,
        pause_event: threading.Event,
    ) -> ExactObservation:
        """Obtain a fresh observation whose stamp does not exceed ``anchor_start_ns``."""
        # Bound wait strictly inside the chunk lead margin so a single camera hiccup
        # falls back to the latest cached observation instead of starving the stream.
        remaining_lead_ns = anchor_start_ns - self.robot_time_ns() - 40_000_000
        wait_budget_s = min(0.03, max(0.0, remaining_lead_ns / 1_000_000_000))
        if wait_budget_s > 0.002:
            try:
                obs = self.wait_observation(
                    after_id=last_obs_id, timeout_s=wait_budget_s, pause_event=pause_event
                )
                if obs.stamp_ns <= anchor_start_ns:
                    return obs
            except ContractError as error:
                if error.reason != "WALL_TIMEOUT":
                    raise
        with self._cond:
            cached = self._latest_obs
        if cached is not None and cached.stamp_ns <= anchor_start_ns:
            return cached
        return self.wait_observation(after_id=0, timeout_s=1.0, pause_event=pause_event)

    def next_command_identity(self) -> tuple[str, int]:
        self._command_seq += 1
        self._segments_on_lease += 1
        cmd_id = f"{self.name}-seg-{self._command_seq}-{uuid.uuid4().hex[:6]}"
        self._active_command_id = cmd_id
        return cmd_id, self._command_seq

    def wait_successor_anchor(
        self, command_id: str, expected_predecessor_seq: int, pause_event: threading.Event
    ) -> Any:
        context = self.context
        assert context is not None
        deadline = time.monotonic() + self.configuration.recipe.command_timeout_s
        last_error: Exception | None = None
        while time.monotonic() < deadline:
            if self._stop_event.is_set():
                raise ContractError("EPISODE_STOPPED", f"{self.name}: stopped")
            if pause_event.is_set():
                raise _SegmentPaused()
            try:
                anchor = self.control.get_anchor(context)
            except ContractError as error:
                if error.reason == "STREAM_ANCHOR_UNAVAILABLE":
                    try:
                        fb = self.control.query(context, command_id, ignore_stop=True)
                        if fb.phase in ("STOPPING", "FAILED", "CANCELED"):
                            reason = fb.stop_reason or fb.reason or error.reason
                            raise ContractError(reason, f"{self.name}: stream stopped") from error
                    except ContractError:
                        pass
                    raise
                if error.reason not in {
                    "STREAM_PENDING_EXISTS",
                    "STREAM_NOT_STARTED",
                    "CHUNK_RESULT_EXPIRED",
                    "RESULT_EXPIRED",
                }:
                    raise
                last_error = error
                time.sleep(0.005)
                continue
            if int(anchor.predecessor_seq) != expected_predecessor_seq:
                raise ContractError(
                    "STREAM_ANCHOR_MISMATCH",
                    f"{self.name}: expected predecessor {expected_predecessor_seq}, got {anchor.predecessor_seq}",
                )
            return anchor
        raise ContractError(
            "STREAM_ANCHOR_TIMEOUT", f"{self.name}: anchor timeout ({last_error or 'deadline'})"
        )

    def submit_targets(
        self,
        *,
        command_id: str,
        command_seq: int,
        chunk_index: int,
        obs: ExactObservation,
        anchor: Any,
        q_pair: tuple[tuple[float, ...], tuple[float, ...]],
        action_period_ns: int,
    ) -> Any:
        context = self.context
        assert context is not None
        handoff_offset = int(anchor.start_backend_time_ns) - obs.stamp_ns
        if handoff_offset < 0:
            raise ContractError(
                "CHUNK_EXPIRED",
                f"{self.name}: anchor handoff {anchor.start_backend_time_ns} precedes obs {obs.stamp_ns}",
            )
        targets = (
            Target(handoff_offset + action_period_ns, q_pair[0]),
            Target(handoff_offset + 2 * action_period_ns, q_pair[1]),
        )
        window = ActionWindow(
            obs.observation_id,
            obs.stamp_ns,
            int(anchor.start_backend_time_ns),
            targets,
            2,
        )
        accept_before = self.robot_time_ns() + self.configuration.recipe.command_acceptance_ns
        request = StreamRequest(
            trajectory=Trajectory(
                context,
                self.control.lease_id,
                command_id,
                command_seq,
                obs.observation_id,
                accept_before,
                self.profile.joint_names,
                window.source_targets,
            ),
            kind=REQUEST_STREAM_FIRST if chunk_index == 1 else REQUEST_STREAM_NEXT,
            anchor=anchor,
            observation_time_ns=obs.stamp_ns,
            target_count=2,
            settle_at_end=False,
        )
        return self.control.submit_follower(request)

    def stop_and_settle(self, reason: str) -> None:
        context = self.context
        if context is None or not self.control.lease_id:
            return
        self.control.stop_episode(reason)
        cmd_id = self._active_command_id
        if not cmd_id:
            return
        deadline = time.monotonic() + self.configuration.recipe.control.stop_timeout_s
        while time.monotonic() < deadline:
            with self._cond:
                if cmd_id in self._terminal_execution:
                    return
            try:
                fb = self.control.query(context, cmd_id, ignore_stop=True)
                if fb.phase in _TERMINAL:
                    with self._cond:
                        self._terminal_execution[cmd_id] = fb
                    return
            except ContractError as error:
                if error.reason in {"RESULT_EXPIRED", "BACKEND_CLOSED"}:
                    return
                if error.reason != "CALL_TIMEOUT":
                    raise
            time.sleep(0.02)
        raise ContractError("TELEOP_STOP_TIMEOUT", f"{self.name}: command {cmd_id} did not settle")

    def maybe_rotate_lease(self) -> None:
        """Rotate lease while idle so long teleop sessions never hit command history limits."""
        if self._segments_on_lease < _LEASE_ROTATE_SEGMENTS:
            return
        self.control.cleanup("LEASE_ROTATE")
        self.connect_and_acquire(self.configuration.recipe.startup_timeout_s)

    def reset_simulation(self, seed: int) -> RunContext:
        context = self.context
        if context is None or not self.control.lease_id:
            raise ContractError("STALE_CONTEXT", f"{self.name}: no active lease for reset")
        if "simulation_reset" not in self.capabilities:
            raise ContractError("UNSUPPORTED_CAPABILITY", f"{self.name}: reset_simulation unavailable")
        new_ctx = self.control.reset(context, self.control.lease_id, seed)
        return self.connect_and_acquire(
            self.configuration.recipe.startup_timeout_s, min_clock_epoch=new_ctx.clock_epoch
        )

    def sync_to_source(self) -> RunContext:
        context = self.context
        current_epoch = 0 if context is None else context.clock_epoch
        self.control.cleanup("SYNC_TO_SOURCE")
        if not self._sync_client.wait_for_service(timeout_sec=self.configuration.recipe.call_timeout_s):
            raise ContractError(
                "NOT_READY",
                f"{self.namespace}/sync_to_source unavailable (start simulation backend with --sync-state-from)",
            )
        future = self._sync_client.call_async(Trigger.Request())
        deadline = time.monotonic() + self.configuration.recipe.call_timeout_s
        while not future.done():
            if self._stop_event.is_set():
                raise ContractError("EPISODE_STOPPED", "sync_to_source aborted")
            if time.monotonic() >= deadline:
                raise ContractError("CALL_TIMEOUT", f"{self.namespace}/sync_to_source timed out")
            time.sleep(0.01)
        response = future.result()
        if not response.success:
            raise ContractError("SYNC_FAILED", response.message or "sync_to_source rejected")
        return self.connect_and_acquire(
            self.configuration.recipe.startup_timeout_s, min_clock_epoch=current_epoch + 1
        )

    def cleanup(self, reason: str) -> None:
        self.control.cleanup(reason)


class PureTeleopNode(Node):
    """Non-recording gamepad control node supporting single-backend and Lockstep modes."""

    def __init__(
        self,
        *,
        configuration: RuntimeConfiguration,
        mode: str,
        channels_spec: list[tuple[str, str]],
        reset_seed: int,
    ) -> None:
        super().__init__("pure_teleop_control")
        self.configuration = configuration
        self.mode = mode
        self.reset_seed = reset_seed
        self.settings = TeleopSettings(**configuration.teleop_settings)
        self.input = GamepadInput(self.settings)
        self._group = ReentrantCallbackGroup()
        self._lock = threading.RLock()
        self._shutdown = threading.Event()

        self.state = InputState()
        self.arm = self.settings.active_arm
        self.speed = 1.0
        self.gripper_pending = False
        self.gripper_targets: dict[str, float] | None = None
        self.estop_latched = False
        self.reset_requested = False
        self.segment_active = False
        self.pause = threading.Event()
        self.stopped = threading.Event()
        self.stopped.set()
        self.pause_reason = ""
        self.stop_error = ""
        self.last_status_note = "连接后端中..."
        self._stop_job = threading.Event()
        self._rumble_until = float("inf")

        self._index_pub = self.create_publisher(
            ObservationIndex, "/runtime/observation_index", EVENT_QOS
        )
        self.channels = [
            _BackendChannel(self, name, ns, configuration, self._index_pub, self._shutdown)
            for name, ns in channels_spec
        ]
        self._pool = ThreadPoolExecutor(max_workers=max(2, len(self.channels)), thread_name_prefix="teleop-rpc")

        joy_topic = configuration.recipe.teleop.joy_topic
        self.period_s = configuration.recipe.teleop.action_period_ns / 1_000_000_000
        self._feedback_pub = self.create_publisher(JoyFeedback, joy_topic + "/set_feedback", 10)
        self._activity_pub = self.create_publisher(String, "/runtime/teleop_state", EVENT_QOS)
        self.create_subscription(Joy, joy_topic, self._on_joy, SENSOR_QOS, callback_group=self._group)
        self.create_timer(self.period_s, self._tick, callback_group=self._group)
        self.create_timer(0.05, self._renew_all, callback_group=self._group)

        self._stop_worker_thread = threading.Thread(
            target=self._stop_worker, name="teleop-stop-worker", daemon=True
        )
        self._stop_worker_thread.start()
        self._control_thread = threading.Thread(
            target=self._control_loop, name="teleop-control-loop", daemon=True
        )
        self._control_thread.start()
        self.fatal_error = ""

    def _renew_all(self) -> None:
        for ch in self.channels:
            ch.control.renew()

    def _on_joy(self, message: Joy) -> None:
        with self._lock:
            valid = self.input.update(list(message.axes), list(message.buttons), time.monotonic())
            if not valid:
                self._request_pause("INVALID_JOY")

    def _request_pause(self, reason: str) -> None:
        if self.segment_active and not self.pause.is_set():
            self.pause_reason = reason
            self.pause.set()
            self.stopped.clear()
            self._stop_job.set()

    def _invalidate_input(self) -> None:
        """Invalidate deadman latch and clear cached enabled state under self._lock."""
        self.input.invalidate()
        self.state = InputState(fresh=self.state.fresh)

    def _rumble(self, intensity: float, duration_s: float) -> None:
        with self._lock:
            self._feedback_pub.publish(
                JoyFeedback(type=JoyFeedback.TYPE_RUMBLE, id=0, intensity=intensity)
            )
            self._rumble_until = time.monotonic() + duration_s

    def _tick(self) -> None:
        now = time.monotonic()
        with self._lock:
            self.state = state = self.input.sample(now)
            if state.arm_switch and not self.estop_latched:
                arms = tuple(self.settings.arms)
                self.arm = arms[(arms.index(self.arm) + 1) % len(arms)]
                self._invalidate_input()
                self._request_pause("ARM_SWITCH")
                self._rumble(0.2, 0.1 if arms.index(self.arm) == 0 else 0.2)
                print(f"[遥操] 切换激活臂 -> {self.arm}（请松开 LT 归中后重新使能）", flush=True)
            if state.speed_delta and not self.estop_latched:
                self.speed = min(1.0, max(0.1, round(self.speed + 0.1 * state.speed_delta, 2)))
                print(f"[遥操] 速度倍率 -> {self.speed:.1f}x", flush=True)
            if state.gripper_toggle and state.enabled and not state.arm_switch and not self.estop_latched:
                self.gripper_pending = not self.gripper_pending
            if state.estop:
                if not self.estop_latched:
                    self.estop_latched = True
                    self.last_status_note = "已触发 X+Y 锁存软停，请按 Ctrl-C 退出并重启"
                    print(
                        "\n[安全软停] 已触发 X+Y 锁存软停并刹停全部后端；需按 Ctrl-C 退出后重新启动。",
                        flush=True,
                    )
                    self._rumble(0.6, 0.35)
                self._request_pause("TELEOP_ESTOP")
            elif not state.enabled:
                self._request_pause("JOY_TIMEOUT" if not state.fresh else "DEADMAN_RELEASED")
            if state.discard and not self.estop_latched and not state.enabled and not self.segment_active:
                self.reset_requested = True
            if now >= self._rumble_until:
                self._feedback_pub.publish(
                    JoyFeedback(type=JoyFeedback.TYPE_RUMBLE, id=0, intensity=0.0)
                )
                self._rumble_until = float("inf")
            payload = {
                "mode": self.mode,
                "arm": self.arm,
                "speed_scale": self.speed,
                "fine": state.fine,
                "is_active": bool(
                    not self.estop_latched
                    and state.enabled
                    and (
                        state.gripper_toggle
                        or self.gripper_pending
                        or any(abs(v) > 1e-8 for v in state.twist)
                    )
                ),
                "deadman": bool(state.enabled and not self.estop_latched),
                "input_fresh": state.fresh,
                "recording": False,
                "estop": self.estop_latched,
                "paused": self.pause.is_set(),
                "note": self.last_status_note,
                "backend_time_ns": self.channels[0].robot_time_ns(),
            }
        self._activity_pub.publish(String(data=json.dumps(payload, separators=(",", ":"))))

    def _stop_all_parallel(self, reason: str) -> str:
        futures = [self._pool.submit(ch.stop_and_settle, reason) for ch in self.channels]
        errors: list[str] = []
        for ch, fut in zip(self.channels, futures, strict=True):
            try:
                fut.result()
            except Exception as error:
                errors.append(f"{ch.name}: {error}")
        return "; ".join(errors)

    def _stop_worker(self) -> None:
        while not self._shutdown.is_set():
            if not self._stop_job.wait(self.period_s):
                continue
            self._stop_job.clear()
            err = self._stop_all_parallel(self.pause_reason or "TELEOP_PAUSE")
            if err:
                with self._lock:
                    self.stop_error = err
            self.stopped.set()

    def _begin_segment(self) -> bool:
        with self._lock:
            if (
                self.estop_latched
                or not self.state.enabled
                or not self.stopped.is_set()
                or self.reset_requested
            ):
                return False
            self.pause.clear()
            self.stop_error = ""
            self.segment_active = True
            return True

    def _end_segment(self) -> None:
        with self._lock:
            self.segment_active = False
            self.gripper_pending = False

    def _motion_snapshot(self) -> tuple[InputState, str, float, bool]:
        with self._lock:
            pending, self.gripper_pending = self.gripper_pending, False
            return self.state, self.arm, self.speed, pending

    def _handle_view_reset(self) -> None:
        with self._lock:
            self.reset_requested = False
        if self.mode == "lockstep":
            sim_ch = self.channels[1]
            print("[Lockstep] 正在将仿真端重新对齐至真机当前位姿...", flush=True)
            try:
                sim_ch.sync_to_source()
                with self._lock:
                    self.gripper_targets = None
                    self._invalidate_input()
                    self.last_status_note = "仿真已重新对齐真机当前位姿，待命中"
                print("[Lockstep] 仿真已重新对齐至真机当前位姿（松开 LT 归中后可继续控制）", flush=True)
            except Exception as error:
                with self._lock:
                    self.last_status_note = f"仿真重对齐失败: {error}"
                print(f"[Lockstep] 仿真重对齐失败: {error}", file=sys.stderr, flush=True)
            return

        ch = self.channels[0]
        if "simulation_reset" not in ch.capabilities:
            print("[遥操] 真机后端不支持软件复位，请手动调整起始状态。", flush=True)
            return
        print(f"[遥操] 正在复位仿真场景 (seed={self.reset_seed})...", flush=True)
        try:
            ch.reset_simulation(self.reset_seed)
            with self._lock:
                self.gripper_targets = None
                self._invalidate_input()
                self.last_status_note = "仿真已复位，待命中"
            print("[遥操] 仿真场景已复位（松开 LT 归中后可继续控制）", flush=True)
        except Exception as error:
            with self._lock:
                self.last_status_note = f"仿真复位失败: {error}"
            print(f"[遥操] 仿真复位失败: {error}", file=sys.stderr, flush=True)

    def _run_segment(self) -> None:
        max_accel = control_limits(self.configuration)
        action_period_ns = self.configuration.recipe.teleop.action_period_ns
        controller = TeleopController(
            self.settings,
            self.configuration.profile,
            max_accel,
            period_s=action_period_ns / 1_000_000_000,
        )

        # Acquire fresh observation & initial anchor on all channels in parallel.
        obs_futs = [
            self._pool.submit(
                ch.wait_observation,
                after_id=ch._last_index_id,
                timeout_s=2.0,
                pause_event=self.pause,
            )
            for ch in self.channels
        ]
        observations = [fut.result() for fut in obs_futs]
        anchor_futs = [
            self._pool.submit(ch.control.get_anchor, ch.context) for ch in self.channels
        ]
        anchors = [fut.result() for fut in anchor_futs]

        measured_primary = tuple(observations[0].state.payload.joints.position)
        controller.reset(measured_primary)
        with self._lock:
            if self.gripper_targets is not None:
                controller.gripper_targets = dict(self.gripper_targets)
            else:
                controller.gripper_targets = {
                    name: float(anchors[0].reference.positions[idx])
                    for name, idx in controller.grippers.items()
                }
        cmd_ids = [ch.next_command_identity() for ch in self.channels]
        last_obs_ids = [obs.observation_id for obs in observations]

        chunk_index = 1
        while not self._shutdown.is_set():
            if self.pause.is_set():
                raise _SegmentPaused()
            if chunk_index > 1:
                anchor_futs = [
                    self._pool.submit(
                        ch.wait_successor_anchor, cmd_ids[i][0], chunk_index - 1, self.pause
                    )
                    for i, ch in enumerate(self.channels)
                ]
                anchors = [fut.result() for fut in anchor_futs]
                obs_futs = [
                    self._pool.submit(
                        ch.fresh_observation_for_anchor,
                        int(anchors[i].start_backend_time_ns),
                        last_obs_ids[i],
                        self.pause,
                    )
                    for i, ch in enumerate(self.channels)
                ]
                observations = [fut.result() for fut in obs_futs]
                last_obs_ids = [obs.observation_id for obs in observations]

            state, arm, speed, gripper = self._motion_snapshot()
            if not state.enabled or self.estop_latched:
                raise _SegmentPaused()

            # Compute ONE shared pair of 2 absolute targets on the 50 ms grid from primary anchor.
            measured_primary = tuple(observations[0].state.payload.joints.position)
            controller.q = np.array(anchors[0].reference.positions, dtype=float)
            controller.v = np.array(anchors[0].reference.velocities, dtype=float)
            spec = copy.deepcopy(controller)
            cmd1 = spec.step(
                measured_primary,
                state.twist,
                arm,
                fine=state.fine,
                speed_scale=speed,
                gripper_toggle=gripper,
            )
            cmd2 = spec.step(
                measured_primary,
                state.twist,
                arm,
                fine=state.fine,
                speed_scale=speed,
                gripper_toggle=False,
            )
            q_pair = (cmd1.positions, cmd2.positions)
            constrained = cmd1.constrained or cmd2.constrained or min(cmd1.singular_value, cmd2.singular_value) < 0.01

            # Submit the exact same 2 targets concurrently to all channels (fail-closed if any fails).
            submit_futs = [
                self._pool.submit(
                    ch.submit_targets,
                    command_id=cmd_ids[i][0],
                    command_seq=cmd_ids[i][1],
                    chunk_index=chunk_index,
                    obs=observations[i],
                    anchor=anchors[i],
                    q_pair=q_pair,
                    action_period_ns=action_period_ns,
                )
                for i, ch in enumerate(self.channels)
            ]
            submit_errors: list[str] = []
            for ch, fut in zip(self.channels, submit_futs, strict=True):
                try:
                    fut.result()
                except _SegmentPaused:
                    raise
                except Exception as error:
                    submit_errors.append(f"{ch.name}: {error}")
            if submit_errors:
                raise ContractError("SUBMIT_FAILED", "; ".join(submit_errors))

            controller = spec
            with self._lock:
                self.gripper_targets = dict(controller.gripper_targets)
            if constrained:
                self._rumble(0.08, 0.1)
            chunk_index += 1

    def _control_loop(self) -> None:
        try:
            connect_futs = [
                self._pool.submit(
                    ch.connect_and_acquire, self.configuration.recipe.startup_timeout_s
                )
                for ch in self.channels
            ]
            for ch, fut in zip(self.channels, connect_futs, strict=True):
                ctx = fut.result()
                print(
                    f"已连接后端 [{ch.name}] ({ch.namespace}, kind={ch.backend_kind}, "
                    f"clock_epoch={ctx.clock_epoch}) 并获取控制租约",
                    flush=True,
                )
            with self._lock:
                self.last_status_note = "已就绪待命：摇杆归中后按住 LT 开始控制"
            print(
                "已进入纯手柄控制待命状态（零录制、无时长限制；按住 LT 即动、松开即停，Ctrl-C 退出）",
                flush=True,
            )

            while not self._shutdown.is_set():
                if self.estop_latched:
                    self._shutdown.wait(0.1)
                    continue
                if self.reset_requested:
                    self._handle_view_reset()
                    continue
                # Check backend lease/channel faults.
                faults = [f"{ch.name}: {ch.fault_reason}" for ch in self.channels if ch.fault_reason]
                if faults:
                    detail = "; ".join(faults)
                    self.fatal_error = detail
                    print(f"错误: 后端控制链路故障 ({detail})，正在安全退出", file=sys.stderr, flush=True)
                    self._shutdown.set()
                    break
                if not self._begin_segment():
                    self._shutdown.wait(0.02)
                    continue
                segment_fault = ""
                try:
                    self._run_segment()
                except _SegmentPaused:
                    pass
                except Exception as error:
                    segment_fault = str(error)
                finally:
                    with self._lock:
                        self._request_pause("SEGMENT_FAULT" if segment_fault else "TELEOP_SEGMENT_END")
                    if not self.stopped.wait(self.configuration.recipe.control.stop_timeout_s):
                        print("警告: 独立停机线程等待超时，强制补发 Stop", file=sys.stderr, flush=True)
                    fence_err = self._stop_all_parallel(
                        "SEGMENT_FAULT" if segment_fault else (self.pause_reason or "TELEOP_SEGMENT_END")
                    )
                    self._end_segment()
                    if segment_fault or fence_err:
                        msg = "; ".join(v for v in (segment_fault, fence_err) if v)
                        with self._lock:
                            self._invalidate_input()
                            self.last_status_note = f"联动停机: {msg}"
                        if self.mode == "lockstep":
                            print(
                                f"[Lockstep 联动停机] {msg}\n"
                                "  -> 双端已平滑刹停；请松开 LT，按 View 重新对齐仿真至真机当前位姿后继续。",
                                file=sys.stderr,
                                flush=True,
                            )
                        else:
                            hint = (
                                "请松开 LT 后按 View 复位仿真，或重启后端与 teleop.sh"
                                if any(
                                    code in msg
                                    for code in (
                                        "STREAM_ANCHOR_UNAVAILABLE",
                                        "STREAM_START_MISSED",
                                        "UNDERRUN",
                                    )
                                )
                                else "请松开 LT 归中后重新使能"
                            )
                            print(
                                f"[控制段中断] {msg}（{hint}）",
                                file=sys.stderr,
                                flush=True,
                            )
                    elif self.pause_reason in {"JOY_TIMEOUT", "INVALID_JOY", "ARM_SWITCH"}:
                        with self._lock:
                            self._invalidate_input()
                    # Quietly rotate leases if needed so long sessions never exhaust command history.
                    if not self._shutdown.is_set() and not self.estop_latched:
                        try:
                            for ch in self.channels:
                                ch.maybe_rotate_lease()
                        except Exception as rot_err:
                            self.fatal_error = str(rot_err)
                            self._shutdown.set()
        except Exception as error:
            if not self._shutdown.is_set():
                self.fatal_error = str(error)
                print(f"错误: 纯手柄控制异常: {error}", file=sys.stderr, flush=True)
                self._shutdown.set()

    def request_shutdown(self) -> None:
        self._shutdown.set()
        with self._lock:
            self._request_pause("TELEOP_SHUTDOWN")

    def shutdown_complete(self) -> bool:
        return self._shutdown.is_set() and not self._control_thread.is_alive()

    def close(self) -> None:
        self.request_shutdown()
        self._control_thread.join(timeout=8.0)
        self._stop_worker_thread.join(timeout=5.0)
        futs = [self._pool.submit(ch.cleanup, "TELEOP_SHUTDOWN") for ch in self.channels]
        for fut in futs:
            try:
                fut.result(timeout=5.0)
            except Exception:
                pass
        self._pool.shutdown(wait=False)
        try:
            self._feedback_pub.publish(
                JoyFeedback(type=JoyFeedback.TYPE_RUMBLE, id=0, intensity=0.0)
            )
        except Exception:
            pass


def _spawn_helpers(
    args: argparse.Namespace,
    configuration: RuntimeConfiguration,
    *,
    primary_ns: str,
    sim_ns: str,
) -> list[subprocess.Popen]:
    children: list[subprocess.Popen] = []
    if not args.external_joy:
        if not Path("/dev/input").is_dir():
            raise RuntimeError(
                "/dev/input 不可用；请先连接手柄并在宿主机运行 ./env.sh up runtime"
            )
        joy_log = Path("/tmp/teleop-joy.log")
        with joy_log.open("a", encoding="utf-8") as log:
            command = [
                "ros2",
                "run",
                "joy",
                "game_controller_node",
                "--ros-args",
                "-r",
                "joy:=" + configuration.recipe.teleop.joy_topic,
                "-r",
                "joy/set_feedback:=" + configuration.recipe.teleop.joy_topic + "/set_feedback",
                "-p",
                "autorepeat_rate:=50.0",
                "-p",
                "deadzone:=0.0",
                "-p",
                "coalesce_interval_ms:=1",
            ]
            command += (
                ["-p", f"device_name:={args.device_name}"]
                if args.device_name
                else ["-p", f"device_id:={args.device_id}"]
            )
            children.append(
                subprocess.Popen(
                    command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True
                )
            )
    use_compare_hud = bool(args.compare_hud or (args.mode == "lockstep" and args.hud))
    if use_compare_hud:
        command = [
            sys.executable,
            "-m",
            "dual_arm_runtime.teleop.compare_hud",
            "--robot",
            args.robot,
            "--real-namespace",
            primary_ns,
            "--sim-namespace",
            sim_ns,
            "--port",
            str(args.hud_port),
        ]
        if args.task is not None:
            command += ["--backend", args.backend, "--task", args.task]
        if args.shared_root is not None:
            command += ["--shared-root", str(args.shared_root)]
        children.append(subprocess.Popen(command, start_new_session=True))
        print(f"Real2Sim 对照 HUD: http://127.0.0.1:{args.hud_port}", flush=True)
    elif args.hud:
        command = [
            sys.executable,
            "-m",
            "dual_arm_runtime.teleop.hud",
            "--port",
            str(args.hud_port),
            "--namespace",
            primary_ns,
            "--cameras",
            *configuration.profile.camera_names,
        ]
        children.append(subprocess.Popen(command, start_new_session=True))
        print(f"Teleop HUD: http://127.0.0.1:{args.hud_port}", flush=True)
    return children


def _stop_helpers(children: list[subprocess.Popen]) -> None:
    for child in reversed(children):
        if child.poll() is None:
            try:
                os.killpg(child.pid, signal.SIGINT)
                child.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid, signal.SIGKILL)
                child.wait()
            except ProcessLookupError:
                pass


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="scripts/teleop.sh",
        description="Non-recording gamepad control (single backend or Real2Sim Lockstep).",
    )
    parser.add_argument("--project-root", type=Path, default=Path("/app"))
    parser.add_argument("--robot", required=True, help="robot id")
    parser.add_argument(
        "--backend",
        default=None,
        help="target backend id (required for --mode single or when --task is set)",
    )
    parser.add_argument(
        "--task",
        default=None,
        help="optional task id; omit for robot-level empty-table profile",
    )
    parser.add_argument(
        "--mode",
        choices=("single", "lockstep"),
        default="single",
        help="single: control one backend; lockstep: drive real + sim simultaneously",
    )
    parser.add_argument(
        "--namespace",
        default="/robot",
        help="target backend namespace in single mode (default: /robot)",
    )
    parser.add_argument(
        "--real-namespace",
        default="/real",
        help="real backend namespace in lockstep mode (default: /real)",
    )
    parser.add_argument(
        "--sim-namespace",
        default="/sim",
        help="sim backend namespace in lockstep mode or --compare-hud (default: /sim)",
    )
    parser.add_argument("--seed", type=int, default=0, help="simulation reset seed for View button")
    parser.add_argument("--shared-root", type=Path, default=None, help="override shared root")
    parser.add_argument("--device-name", default="", help="SDL gamepad device name")
    parser.add_argument("--device-id", type=int, default=0, help="SDL gamepad device index")
    parser.add_argument(
        "--external-joy",
        action="store_true",
        help="reuse an already running /teleop/joy publisher instead of spawning game_controller_node",
    )
    parser.add_argument(
        "--hud",
        action="store_true",
        help="open browser HUD (single HUD in single mode, Real2Sim Compare HUD in lockstep mode)",
    )
    parser.add_argument(
        "--compare-hud",
        action="store_true",
        help="open Real2Sim Compare HUD (e.g. single real control + sim mirror on --sim-namespace)",
    )
    parser.add_argument("--hud-port", type=int, default=8766, help="HUD HTTP port (default: 8766)")
    return parser


def main(argv: list[str] | None = None) -> int:
    args = _parser().parse_args(argv)
    if args.mode == "single" and not args.backend:
        raise SystemExit("错误: --mode single 必须显式指定 --backend")
    if args.mode == "lockstep":
        if args.real_namespace.rstrip("/") == args.sim_namespace.rstrip("/"):
            raise SystemExit("错误: --real-namespace 与 --sim-namespace 不能相同")
        if args.task is not None and not args.backend:
            raise SystemExit("错误: --mode lockstep 指定 --task 时必须同时传入 --backend")
        config_backend = args.backend or ""
    else:
        config_backend = args.backend

    try:
        if args.task is None:
            resolved = resolve_robot_teleop(
                robot=args.robot,
                backend=config_backend,
                shared_root=args.shared_root,
                project_root=args.project_root,
                seed=args.seed,
            )
        else:
            resolved = resolve_scenario_runtime(
                robot=args.robot,
                backend=config_backend,
                task=args.task,
                role="teleop",
                shared_root=args.shared_root,
                project_root=args.project_root,
                seed=args.seed,
            )
        configuration = load_runtime_configuration_document(
            resolved.document,
            source=resolved.source,
            base_dir=resolved.base_dir,
            project_root=args.project_root,
            selection=resolved.selection,
        )
    except Exception as error:
        print(f"错误: 加载遥操配置失败: {error}", file=sys.stderr, flush=True)
        return 2

    if args.mode == "lockstep":
        channels_spec = [("real", args.real_namespace), ("sim", args.sim_namespace)]
        primary_ns = args.real_namespace
        sim_ns = args.sim_namespace
    else:
        channels_spec = [(config_backend, args.namespace)]
        primary_ns = args.namespace
        sim_ns = args.sim_namespace

    if args.task is not None:
        label = f"{args.robot}/{config_backend}/{args.task}"
    elif config_backend:
        label = f"{args.robot}/{config_backend} (空桌默认)"
    else:
        label = f"{args.robot} (空桌默认)"
    binding_path = resolved.selection.get("binding", {}).get("path", "")
    recipe_path = resolved.selection.get("recipe", {}).get("path", "")
    print(
        "=== 纯手柄遥操控制（非采集）===\n"
        f"模式: {args.mode} | 目标: {label}\n"
        f"Binding/Manifest: {binding_path}\n"
        f"运行配方: {recipe_path}\n"
        f"后端命名空间: {', '.join(f'{n}={ns}' for n, ns in channels_spec)}\n"
        f"Teleop 配置: {configuration.recipe.teleop.config} | external_joy={args.external_joy}\n"
        "按键: 按住 LT 使能运动（松开即停）| 左/右摇杆平移与 Z/Yaw | RB 姿态 | LB 切臂 | "
        "RT 夹爪 | 右摇杆键精细档 | 十字键上下调速 | View(松开LT)复位或重对齐 | X+Y 锁存软停\n"
        "================================",
        flush=True,
    )

    children: list[subprocess.Popen] = []
    node: PureTeleopNode | None = None
    executor: SingleThreadedExecutor | None = None
    stop_flag = False

    def on_signal(_signum: int, _frame: object) -> None:
        nonlocal stop_flag
        stop_flag = True
        if node is not None:
            node.request_shutdown()

    previous = {sig: signal.signal(sig, on_signal) for sig in (signal.SIGINT, signal.SIGTERM)}
    exit_code = 0
    try:
        children = _spawn_helpers(args, configuration, primary_ns=primary_ns, sim_ns=sim_ns)
        rclpy.init(args=None, signal_handler_options=SignalHandlerOptions.NO)
        executor = SingleThreadedExecutor()
        node = PureTeleopNode(
            configuration=configuration,
            mode=args.mode,
            channels_spec=channels_spec,
            reset_seed=args.seed,
        )
        executor.add_node(node)
        while rclpy.ok() and not stop_flag and not node.shutdown_complete():
            if any(child.poll() is not None for child in children):
                print("错误: joy 或 HUD 子进程意外退出，正在停止控制", file=sys.stderr, flush=True)
                exit_code = 1
                node.request_shutdown()
                break
            executor.spin_once(timeout_sec=0.02)
        if node.fatal_error and exit_code == 0:
            exit_code = 1
    except KeyboardInterrupt:
        pass
    except Exception as error:
        print(f"错误: {error}", file=sys.stderr, flush=True)
        exit_code = 2
    finally:
        for sig, handler in previous.items():
            signal.signal(sig, handler)
        if node is not None:
            closer = threading.Thread(target=node.close, daemon=True)
            closer.start()
            deadline = time.monotonic() + 10.0
            while closer.is_alive() and time.monotonic() < deadline:
                if executor is not None:
                    try:
                        executor.spin_once(timeout_sec=0.02)
                    except Exception:
                        break
                else:
                    time.sleep(0.02)
            closer.join(timeout=1.0)
            if executor is not None:
                executor.shutdown(timeout_sec=1.0)
            node.destroy_node()
        elif executor is not None:
            executor.shutdown(timeout_sec=1.0)
        if rclpy.ok():
            rclpy.shutdown()
        _stop_helpers(children)
    print(f"纯手柄控制已退出 (exit_code={exit_code})", flush=True)
    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
