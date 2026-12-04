"""ROS Robot API adapter for a hardware execution owner and SI I/O port."""

from __future__ import annotations

import logging
import threading
import time
from array import array
from collections import deque

import numpy as np
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from robot_api_msgs.msg import (
    BackendInfo,
    CameraFrame,
    ControlEvent,
    ExecutionFeedback,
    FollowerReference,
    ObservationIndex,
    RobotState,
)
from robot_api_msgs.srv import (
    AcquireControl,
    GetStreamAnchor,
    QueryStreamCommand,
    ReleaseControl,
    RenewControl,
    Stop,
    SubmitFollower,
)
from robot_contracts.capture_clock import CaptureClock
from robot_contracts.models import ContractError
from robot_ros_support.conversions import (
    context_from_message,
    context_message,
    stamp,
    time_ns,
)
from robot_ros_support.follower_conversions import (
    follower_reference_message,
    reference_segments_from_messages,
)
from robot_ros_support.qos import EVENT_QOS, INFO_QOS, RELIABLE_SENSOR_QOS
from robot_ros_support.stream_conversions import (
    anchor_message,
    control_event_message,
    execution_feedback_message,
    stream_chunk_status_message,
    stream_command_from_message,
)
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import Header

CONTROL_GRID_NS = 10_000_000

CAPABILITIES = [
    "continuous_chunks",
    "exact_capture",
    "lease",
    "stop",
    "command_query",
    "control_events",
    "follower_reference",
    "bounded_target_follower",
    "execution_feedback.gripper_set",
    "reliable_sensor_streams",
]


READ_ONLY_CAPABILITIES = [
    "exact_capture",
    "reliable_sensor_streams",
    "read_only",
]


class HardwareBackendNode(Node):
    """Run physical I/O on one thread; keep DDS and lease renewals responsive."""

    _read_only: bool = False

    def __init__(self, execution, port, namespace="/robot", *, read_only: bool = False):
        super().__init__("hardware_backend")
        self.execution, self.port, self.root = execution, port, namespace.rstrip("/")
        self._read_only = bool(read_only)
        self._group = ReentrantCallbackGroup()
        self._closing = threading.Event()
        self._captures = deque()
        self._capture_lock = threading.Lock()
        self._info = self.create_publisher(BackendInfo, self.root + "/info", INFO_QOS)
        self._state = self.create_publisher(RobotState, self.root + "/state", RELIABLE_SENSOR_QOS)
        self._frames = {
            camera.name: self.create_publisher(
                CameraFrame, self.root + f"/cameras/{camera.name}/frame", RELIABLE_SENSOR_QOS
            )
            for camera in execution.profile.cameras
        }
        self._events = self.create_publisher(ControlEvent, self.root + "/control_events", EVENT_QOS)
        self._feedback = self.create_publisher(
            ExecutionFeedback, self.root + "/execution_feedback", EVENT_QOS
        )
        self._references = self.create_publisher(
            FollowerReference, self.root + "/follower_references", EVENT_QOS
        )
        for service, name, operation in (
            (AcquireControl, "acquire_control", self.acquire),
            (RenewControl, "renew_control", self.renew),
            (ReleaseControl, "release_control", self.release),
            (Stop, "stop", self.stop),
            (GetStreamAnchor, "get_stream_anchor", self.anchor),
            (QueryStreamCommand, "query_stream_command", self.query),
            (SubmitFollower, "submit_follower", self.submit),
        ):
            self.create_service(
                service,
                self.root + "/" + name,
                self._service(operation),
                callback_group=self._group,
            )
        self.create_timer(0.01, self.publish)
        self.create_timer(0.5, self.info)
        self.create_subscription(
            ObservationIndex, "/runtime/observation_index", self.observe, EVENT_QOS
        )
        self.worker = threading.Thread(target=self._run, name="hardware-owner", daemon=True)
        self.worker.start()
        self.info()

    def _service(self, operation):
        def callback(request, response):
            try:
                operation(request, response)
                if hasattr(response, "success"):
                    response.success = True
            except Exception as error:
                response.reason = (
                    error.reason if isinstance(error, ContractError) else f"HARDWARE_ERROR:{error}"
                )
                if hasattr(response, "accepted"):
                    response.accepted = False
                elif hasattr(response, "success"):
                    response.success = False
            return response

        return callback

    def _require_writable(self) -> None:
        if self._read_only:
            raise ContractError(
                "READ_ONLY_BACKEND",
                "hardware backend is running with --read-only; restart with --enable-motion to control",
            )

    def acquire(self, request, response):
        self._require_writable()
        response.lease_id = self.execution.acquire(
            context_from_message(request.context),
            request.owner_id,
            time_ns(request.duration),
            time.monotonic_ns(),
        )
        self.info()

    def observe(self, message):
        try:
            self.execution.observe(
                context_from_message(message.context),
                message.observation_id,
                message.state_seq,
                time_ns(message.reference_time),
                message.camera_names,
                message.frame_seqs,
            )
        except ContractError as error:
            self.get_logger().error(str(error))

    def renew(self, request, response):
        self._require_writable()
        self.execution.renew(
            context_from_message(request.context),
            request.lease_id,
            time_ns(request.duration),
            time.monotonic_ns(),
        )

    def release(self, request, response):
        self._require_writable()
        self.execution.release(
            context_from_message(request.context), request.lease_id, time.monotonic_ns()
        )

    def stop(self, request, response):
        self._require_writable()
        with self.execution.lock:
            self.execution._lease(
                context_from_message(request.context), request.lease_id, time.monotonic_ns()
            )
            self.execution.stop(request.reason)

    def anchor(self, request, response):
        self._require_writable()
        response.anchor = anchor_message(
            self.execution.get_anchor(
                context_from_message(request.context),
                request.lease_id,
                time.monotonic_ns(),
                request.start_backend_time_ns if request.has_start else None,
            )
        )

    def query(self, request, response):
        response.execution = execution_feedback_message(
            self.execution.query(context_from_message(request.context), request.command_id)
        )

    def submit(self, request, response):
        self._require_writable()
        command = stream_command_from_message(request.request)
        plan = reference_segments_from_messages(
            request.segments, self.execution.profile.joint_names
        )
        execution, chunk, reference = self.execution.submit(command, plan, time.monotonic_ns())
        response.accepted = response.has_execution = response.has_chunk = response.has_reference = (
            True
        )
        response.execution, response.chunk = (
            execution_feedback_message(execution),
            stream_chunk_status_message(chunk),
        )
        response.reference = follower_reference_message(reference)

    def info(self):
        execution = self.execution
        self._info.publish(
            BackendInfo(
                context=context_message(execution.context),
                backend_kind="hardware",
                ready=not bool(execution.fault),
                test_only=execution.test_only,
                control_grid_ns=execution.limits.duration_grid_ns,
                joint_names=list(execution.profile.joint_names),
                joint_units=[joint.unit for joint in execution.profile.joints],
                camera_names=list(execution.profile.camera_names),
                capabilities=READ_ONLY_CAPABILITIES if self._read_only else CAPABILITIES,
            )
        )

    def _run(self):
        origin, tick, sequence = time.monotonic_ns(), 0, 0
        capture_clock = CaptureClock(self.port.capture_hz, first_index=0)
        try:
            while not self._closing.is_set():
                scheduled = origin + tick * CONTROL_GRID_NS
                delay = (scheduled - time.monotonic_ns()) / 1e9
                if delay > 0:
                    self._closing.wait(delay)
                wall = time.monotonic_ns()
                if self._closing.is_set():
                    break
                if wall - scheduled > 50_000_000:
                    raise RuntimeError(
                        "hardware owner missed its command deadline by "
                        f"{(wall - scheduled) / 1e6:.1f} ms"
                    )
                now = tick * CONTROL_GRID_NS
                q, v = self.port.read()
                if self._read_only:
                    with self.execution.lock:
                        self.execution.measured, self.execution.velocities = q, v
                else:
                    target = self.execution.tick(now, wall, q, v)
                    self.port.apply(target)
                frames = self.port.capture(allow_wait=True) if capture_clock.due(now) else None
                if frames is not None:
                    capture_clock.advance(now)
                    sequence += 1
                    with self.execution.lock:
                        self.execution.capture(sequence, now)
                        context = self.execution.context
                        feedback = self.execution.feedback()
                    with self._capture_lock:
                        if len(self._captures) >= 32:
                            raise RuntimeError("hardware capture publisher queue is full")
                        self._captures.append(
                            (
                                context,
                                sequence,
                                now,
                                q,
                                v,
                                frames,
                                feedback,
                            )
                        )
                tick += 1
        except Exception as error:
            self.execution.fail(str(error))
            try:
                self.port.emergency_stop()
            except Exception as stop_error:
                self.get_logger().error(f"physical stop failed: {stop_error}")
            self.get_logger().error(f"hardware fault: {error}")
            logging.getLogger(__name__).exception("hardware owner stopped")
            self.info()

    def publish(self):
        with self.execution.lock:
            events = tuple(self.execution.events)
            references = tuple(self.execution.references)
            self.execution.events.clear()
            self.execution.references.clear()
        for event in events:
            self._events.publish(control_event_message(event))
        for reference in references:
            self._references.publish(follower_reference_message(reference))
        with self._capture_lock:
            captures = list(self._captures)
            self._captures.clear()
        for context, sequence, now, q, v, frames, feedback in captures:
            header = Header(stamp=stamp(now))
            self._state.publish(
                RobotState(
                    context=context_message(context),
                    state_seq=sequence,
                    stamp=stamp(now),
                    joints=JointState(
                        header=header,
                        name=list(self.execution.profile.joint_names),
                        position=list(q),
                        velocity=list(v),
                    ),
                    status="FAULT" if self.execution.fault else "READY",
                    fault_reason=self.execution.fault,
                )
            )
            for camera in self.execution.profile.cameras:
                rgb, intrinsics, _received, _device_sequence = frames[camera.name]
                camera_header = Header(stamp=stamp(now), frame_id=camera.frame_id)
                matrix = np.array(intrinsics["camera_matrix"]).reshape(3, 3)
                info = CameraInfo(
                    header=camera_header,
                    width=camera.width,
                    height=camera.height,
                    distortion_model="plumb_bob",
                    d=list(intrinsics.get("distortion_coefficients") or [0.0] * 5),
                    k=list(matrix.ravel()),
                    r=list(np.eye(3).ravel()),
                    p=[
                        matrix[0, 0],
                        0.0,
                        matrix[0, 2],
                        0.0,
                        0.0,
                        matrix[1, 1],
                        matrix[1, 2],
                        0.0,
                        0.0,
                        0.0,
                        1.0,
                        0.0,
                    ],
                )
                image = Image(
                    header=camera_header,
                    width=camera.width,
                    height=camera.height,
                    encoding="rgb8",
                    step=camera.width * 3,
                    data=array("B", rgb.tobytes()),
                )
                self._frames[camera.name].publish(
                    CameraFrame(
                        context=context_message(context),
                        frame_seq=sequence,
                        image=image,
                        camera_info=info,
                        calibration_digest=camera.calibration_digest,
                    )
                )
            if feedback is not None:
                self._feedback.publish(execution_feedback_message(feedback))

    def destroy_node(self):
        self._closing.set()
        first_error = None
        try:
            self.worker.join(timeout=3.0)
            if self.worker.is_alive():
                raise RuntimeError("hardware owner did not stop before ROS teardown")
        except BaseException as error:
            first_error = error
        for cleanup in (self.port.emergency_stop, self.port.close, super().destroy_node):
            try:
                cleanup()
            except BaseException as error:
                if first_error is None:
                    first_error = error
        if first_error is not None:
            raise first_error
