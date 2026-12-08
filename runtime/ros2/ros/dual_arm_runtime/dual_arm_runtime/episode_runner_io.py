"""Protocols and the thread-safe failure latch used by one episode runner."""

from __future__ import annotations

import threading
from collections.abc import Callable, Sequence
from pathlib import Path
from typing import TYPE_CHECKING, Protocol

from robot_contracts.action_chunks import ChunkAnchor
from robot_contracts.episodes import RuntimeResult, TaskResult
from robot_contracts.execution_feedback import ExecutionFeedback
from robot_contracts.models import RunContext
from robot_contracts.stream_request import StreamRequest
from robot_contracts.trajectory.follower_reference import FollowerReference, FollowerValidationLimits
from robot_contracts.trajectory.spline import ReferencePlan
from robot_run_logging import EventContext, Scalar

from dual_arm_runtime.observation import ExactObservation
from dual_arm_runtime.recording_queue import RecordingStats

if TYPE_CHECKING:
    from robot_api_msgs.msg import BackendInfo

    from dual_arm_runtime.policy_client import PolicyClient
    from dual_arm_runtime.runtime_config import RuntimeConfiguration


class FailureLog:
    """Aggregate the primary fault and later cleanup/recording reasons.

    The lock protects only the string.  Setting the stop event and waking the ROS
    condition happen outside it; no RPC, join or disk operation runs here.
    """

    def __init__(self, stop_requested: threading.Event, notify: Callable[[], None]) -> None:
        self._lock = threading.Lock()
        self._stop_requested = stop_requested
        self._notify = notify
        self._reason = ""

    @property
    def reason(self) -> str:
        with self._lock:
            return self._reason

    def reset(self, reason: str = "") -> None:
        with self._lock:
            self._reason = reason

    def fail(self, reason: str) -> None:
        """Keep the first primary fault and request a stop."""
        with self._lock:
            if not self._reason:
                self._reason = reason
        self._stop_requested.set()
        self._notify()

    def request_stop(self) -> None:
        """Ask the worker to stop without recording a fault."""
        self._stop_requested.set()
        self._notify()

    def append(self, reason: str) -> None:
        """Append a later cleanup reason without losing the primary fault."""
        with self._lock:
            if not reason or reason in self._reason:
                return
            if self._reason:
                self._reason = f"{self._reason}; {reason}"
            else:
                self._reason = reason
        self._stop_requested.set()
        self._notify()

    def merge(self, reason: str) -> None:
        """Take a recorder's combined reason without duplicating the primary fault."""
        with self._lock:
            if not reason or reason in self._reason:
                return
            if self._reason and self._reason not in reason:
                self._reason = f"{self._reason}; {reason}"
            else:
                self._reason = reason
        self._stop_requested.set()
        self._notify()


class Recorder(Protocol):
    """The small recorder surface owned by one episode."""

    directory: Path

    def append(self, topic: str, message: object, timestamp_ns: int) -> None: ...

    def check_health(self) -> None: ...

    def stats(self) -> RecordingStats: ...

    def finish(
        self,
        runtime: RuntimeResult | None = None,
        *,
        current_runtime: Callable[[], RuntimeResult] | None = None,
        task_result: TaskResult | None = None,
    ) -> Path: ...


class ControlPort(Protocol):
    @property
    def lease_id(self) -> str: ...

    @property
    def lease_context(self) -> RunContext | None: ...

    def bind_control_grid(self, grid_ns: int) -> FollowerValidationLimits | None: ...

    def wait_ready(self) -> None: ...

    def acquire(self, context: RunContext) -> str: ...

    def reset(self, context: RunContext, lease_id: str, seed: int) -> RunContext: ...

    def query(
        self, context: RunContext, command_id: str, *, request: StreamRequest
    ) -> ExecutionFeedback: ...

    def get_anchor(
        self, context: RunContext, start_sim_time_ns: int | None = None
    ) -> ChunkAnchor: ...

    @property
    def follower_validation_limits(self) -> FollowerValidationLimits | None: ...

    def submit_follower(
        self,
        request: StreamRequest,
        *,
        plan: ReferencePlan | None = None,
        before_send: Callable[[], None] | None = None,
    ) -> object: ...

    def stop_episode(self, reason: str) -> None: ...

    def cleanup(self, reason: str = "EPISODE_END") -> None: ...


class EpisodeIO(Protocol):
    """ROS-side operations with bounded waits; every method is worker-thread safe."""

    @property
    def info_topic(self) -> str: ...

    def wait_backend(
        self, episode_id: str, timeout_s: float, stop: threading.Event
    ) -> tuple[RunContext, BackendInfo]: ...

    def bind_context(self, context: RunContext) -> None: ...

    def record_backend_info(self, context: RunContext) -> None: ...

    def wait_observation(
        self, after_id: int, timeout_s: float, stop: threading.Event
    ) -> ExactObservation: ...

    def publish_command(self, request: StreamRequest, timestamp_ns: int) -> None: ...

    def record_follower_reference(self, reference: FollowerReference) -> None: ...

    def record_task_state(self, fact: object) -> None: ...

    def task_client(self) -> object: ...

    def record_execution(self, execution: ExecutionFeedback) -> None: ...

    def wait_terminal(
        self, command_id: str, timeout_s: float, stop: threading.Event
    ) -> ExecutionFeedback: ...

    def wait_stop_settled(self, command_ids: Sequence[str], timeout_s: float) -> None: ...

    def robot_time_ns(self) -> int: ...

    def record_topics(self) -> dict[str, str]: ...

    def log_error(self, message: str) -> None: ...

    def notify(self) -> None: ...


class EpisodeLifecycle(Protocol):
    """Explicit runner surface shared with stream execution and finalization.

    This replaces ``runner: object`` plus direct ``runner._private`` access
    across modules.  Mutation of episode-owned state goes through methods so
    the runner keeps its locks.
    """

    configuration: RuntimeConfiguration
    io: EpisodeIO
    control: ControlPort
    log: object | None
    stop_requested: threading.Event
    shutdown_pending: bool
    task_id: str
    task_result: TaskResult
    frozen_task_fact: object | None
    managed_runtime: RuntimeResult | None
    last_stream_command_id: str
    end_requested: bool
    current_path: str
    current_clock_epoch: int | None
    context: RunContext | None
    failure_reason: str
    record_directory: str
    sent_command_ids: tuple[str, ...]
    elapsed_s: float
    test_only: bool
    retain_policy_connection: bool
    policy_connection: PolicyClient | None
    policy_identity: dict[str, str | list[str] | None]

    def close_policy_connection(self) -> None: ...

    def prepare_sidecar_dir(self, episode_id: str) -> Path: ...

    def emit(
        self,
        event: str,
        *,
        level: str = "INFO",
        reason: str | None = None,
        context: EventContext | None = None,
        fields: dict[str, Scalar] | None = None,
        exception: BaseException | None = None,
    ) -> None: ...

    def append_fault(self, reason: str) -> None: ...

    def merge_faults(self, reason: str) -> None: ...

    def register_command(self, command_id: str) -> None: ...

    def unregister_command(self, command_id: str) -> None: ...

    def current_runtime_result(self) -> RuntimeResult: ...

    def begin_finishing(self) -> None: ...

    def take_recorder(self) -> Recorder | None: ...

    def set_record_directory(self, path: Path) -> None: ...

    def clear_run_context(self) -> None: ...


__all__ = [
    "ControlPort",
    "EpisodeIO",
    "EpisodeLifecycle",
    "FailureLog",
    "Recorder",
]
