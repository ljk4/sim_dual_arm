"""ROS input and a stop worker independent of prediction/submission RPCs."""

from __future__ import annotations

import json
import os
import threading
import time

from robot_ros_support.qos import EVENT_QOS, SENSOR_QOS
from robot_teleop.config import TeleopSettings
from robot_teleop.input import GamepadInput, InputState
from sensor_msgs.msg import Joy, JoyFeedback
from std_msgs.msg import String


class TeleopAdapter:
    """Keep callbacks nonblocking and latch each pause until the backend settles."""

    def __init__(self, node: object) -> None:
        self.node = node
        self.settings = TeleopSettings(**node.config.teleop_settings)
        self.input = GamepadInput(self.settings)
        self.lock = threading.RLock()
        self.state = InputState()
        self.arm = self.settings.active_arm
        self.speed = 1.0
        self.qualified = int(os.environ.get("TELEOP_QUALIFIED", "0"))
        self.gripper_pending = False
        self.gripper_targets = None
        self.finish_requested = False
        self.discard_requested = False
        self.segment_active = False
        self.pause = threading.Event()
        self.stopped = threading.Event()
        self.stopped.set()
        self.stop_error = ""
        self.pause_reason = ""
        self._closing = threading.Event()
        self._stop_job = threading.Event()
        self._rumble_until = 0.0
        topic = node.config.recipe.teleop.joy_topic
        self.period_s = node.config.recipe.teleop.action_period_ns / 1_000_000_000
        self.joy_topic = topic
        self.feedback = node.create_publisher(JoyFeedback, topic + "/set_feedback", 10)
        self.activity = node.create_publisher(String, "/runtime/teleop_state", EVENT_QOS)
        node.create_subscription(Joy, topic, self.on_joy, SENSOR_QOS)
        self.timer = node.create_timer(self.period_s, self.tick)
        self.worker = threading.Thread(target=self._stop_worker, name="teleop-stop", daemon=True)
        self.worker.start()

    def on_joy(self, message: Joy) -> None:
        with self.lock:
            valid = self.input.update(list(message.axes), list(message.buttons), time.monotonic())
            if not valid:
                self.request_pause("INVALID_JOY")
        self.node._episode.record(self.joy_topic, message, self.node.robot_time_ns())

    def request_pause(self, reason: str) -> None:
        """Called under the input lock; it never waits on a ROS service."""
        if self.segment_active and not self.pause.is_set():
            self.pause_reason = reason
            self.pause.set()
            self.stopped.clear()
            self._stop_job.set()

    def tick(self) -> None:
        now = time.monotonic()
        with self.lock:
            self.state = state = self.input.sample(now)
            episode = self.node._episode
            if state.arm_switch:
                arms = tuple(self.settings.arms)
                self.arm = arms[(arms.index(self.arm) + 1) % len(arms)]
                self.input.invalidate()
                self.state = InputState(fresh=state.fresh)
                self.request_pause("ARM_SWITCH")
                self.rumble(0.2, 0.1 if arms.index(self.arm) == 0 else 0.2)
            if state.speed_delta:
                self.speed = min(1.0, max(0.1, round(self.speed + 0.1 * state.speed_delta, 2)))
            if state.gripper_toggle and state.enabled and not state.arm_switch:
                self.gripper_pending = not self.gripper_pending
            if state.estop:
                self.discard_requested = True
                self.request_pause("TELEOP_ESTOP")
            elif not state.enabled:
                self.request_pause("JOY_TIMEOUT" if not state.fresh else "DEADMAN_RELEASED")
            if state.discard:
                self.discard_requested = True
                self.request_pause("TELEOP_DISCARDED")
            if state.start and not state.estop:
                if episode.worker_alive():
                    self.finish_requested = True
                    self.request_pause("TELEOP_FINISH")
                elif state.fresh and not state.enabled:
                    self.finish_requested = self.discard_requested = False
                    self.stop_error = ""
                    self.gripper_targets = None
                    episode.start(self.node.config.recipe.teleop.task_id)
                    self.rumble(0.25, 0.15)
            if episode.stop_requested.is_set():
                self.request_pause("RUNTIME_STOP")
            if now >= self._rumble_until:
                self.feedback.publish(
                    JoyFeedback(type=JoyFeedback.TYPE_RUMBLE, id=0, intensity=0.0)
                )
                self._rumble_until = float("inf")
            message = String(
                data=json.dumps(
                    {
                        "arm": self.arm,
                        "speed_scale": self.speed,
                        "fine": state.fine,
                        "is_active": bool(
                            state.enabled
                            and (
                                state.gripper_toggle
                                or self.gripper_pending
                                or any(abs(value) > 1e-8 for value in state.twist)
                            )
                        ),
                        "deadman": state.enabled,
                        "input_fresh": state.fresh,
                        "recording": episode.worker_alive(),
                        "finish_requested": self.finish_requested,
                        "paused": self.pause.is_set(),
                        "qualified_episodes": self.qualified,
                        "backend_time_ns": self.node.robot_time_ns(),
                    },
                    separators=(",", ":"),
                )
            )
        self.node._episode.record("/runtime/teleop_state", message, self.node.robot_time_ns())
        self.activity.publish(message)

    def rumble(self, intensity: float, duration_s: float) -> None:
        with self.lock:
            self.feedback.publish(
                JoyFeedback(type=JoyFeedback.TYPE_RUMBLE, id=0, intensity=intensity)
            )
            self._rumble_until = time.monotonic() + duration_s

    def begin_segment(self) -> bool:
        with self.lock:
            if not self.state.enabled or self.finish_requested or self.discard_requested:
                return False
            if not self.stopped.is_set():
                return False
            self.pause.clear()
            self.segment_active = True
            return True

    def end_segment(self) -> None:
        with self.lock:
            self.segment_active = False
            self.gripper_pending = False

    def motion(self) -> tuple[InputState, str, float, bool]:
        with self.lock:
            pending, self.gripper_pending = self.gripper_pending, False
            return self.state, self.arm, self.speed, pending

    def _stop_worker(self) -> None:
        while not self._closing.is_set():
            if not self._stop_job.wait(self.period_s):
                continue
            self._stop_job.clear()
            try:
                self.node._control.stop_episode(self.pause_reason)
                self.node.wait_stop_settled(
                    self.node._episode.sent_command_ids,
                    self.node.config.recipe.control.stop_timeout_s,
                )
            except Exception as error:
                self.stop_error = str(error)
                self.node._episode.report_control_fault(f"TELEOP_STOP_FAILED: {error}")
            finally:
                self.stopped.set()

    def close(self) -> None:
        self._closing.set()
        self.worker.join(
            timeout=(
                self.node.config.recipe.call_timeout_s
                + self.node.config.recipe.control.stop_timeout_s
                + 0.1
            )
        )
        if self.worker.is_alive():
            raise RuntimeError("teleop stop worker did not exit before ROS teardown")
        self.feedback.publish(JoyFeedback(type=JoyFeedback.TYPE_RUMBLE, id=0, intensity=0.0))
