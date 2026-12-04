"""Owner captures remain consistent with concurrent ROS command admission."""

import threading
from collections import deque
from types import SimpleNamespace

from robot_backend_hardware.common.ros_backend import HardwareBackendNode


def test_capture_queues_atomic_context_and_feedback_without_nested_locks():
    """Pause a writer between identity updates exactly as the queue lock is entered."""
    writer_requested = threading.Event()
    writer_partial = threading.Event()
    writer_commit = threading.Event()
    closing = threading.Event()
    execution = SimpleNamespace(lock=threading.RLock(), context="old-context", value="old-feedback")
    execution.tick = lambda *_args: (0.0,)
    execution.feedback = lambda: execution.value
    execution.capture = lambda *_args: None
    failures = []

    def admit_command():
        try:
            assert writer_requested.wait(2), "owner never reached its capture queue"
            with execution.lock:
                execution.context = "new-context"
                writer_partial.set()
                assert writer_commit.wait(2), (
                    "owner held execution.lock while entering capture queue"
                )
                execution.value = "new-feedback"
        except BaseException as error:
            failures.append(error)

    class CaptureLock:
        def __enter__(self):
            writer_requested.set()
            assert writer_partial.wait(2), "capture queue was entered while execution.lock was held"

        def __exit__(self, *_exception):
            closing.set()
            writer_commit.set()

    node = object.__new__(HardwareBackendNode)
    node.execution = execution
    node.port = SimpleNamespace(read=lambda: ((0.0,), (0.0,)), apply=lambda _q: None,
                                capture_hz=30, capture=lambda **_options: {})
    node._closing = closing
    node._capture_lock = CaptureLock()
    node._captures = deque()
    thread = threading.Thread(target=admit_command)
    thread.start()
    try:
        node._run()
    finally:
        writer_requested.set()
        writer_commit.set()
        thread.join(timeout=3)
    assert not thread.is_alive()
    assert not failures
    assert len(node._captures) == 1
    context, _sequence, _now, _q, _v, _frames, feedback = node._captures[0]
    assert (context, feedback) == ("old-context", "old-feedback")
