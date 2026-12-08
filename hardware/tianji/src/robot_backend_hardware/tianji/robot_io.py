"""SI joint/camera port for the public hardware Robot API."""

from __future__ import annotations

import math
import threading
import time

import numpy as np

from robot_backend_hardware.tianji.assembly import build_devices
from robot_backend_hardware.tianji.types import CommandSpace, MotionMode


class TianJiRobotIO:
    """Own APEX tracking, independent serial loops and fresh RGB snapshots."""

    test_only = False
    position_hold_axes = (*range(7), *range(8, 15))

    def __init__(self, settings, profile, *, read_only: bool = False):
        self.profile = profile
        self.read_only = bool(read_only)
        settings = settings.model_copy(
            update={
                "cameras": [
                    camera for camera in settings.cameras if camera.name in profile.camera_names
                ]
            }
        )
        if set(camera.name for camera in settings.cameras) != set(profile.camera_names):
            raise ValueError("hardware configuration must provide every profile camera")
        rates = {camera.fps for camera in settings.cameras}
        if len(rates) != 1:
            raise ValueError("synchronized profile cameras must have the same frame rate")
        self.capture_hz = rates.pop()
        self.devices = build_devices(settings, read_only=self.read_only)
        self._closing = threading.Event()
        self._gripper_lock = threading.Lock()
        self._grippers = {}
        self._threads = []
        self._frame_sequences = {}
        self._previous_q = None
        self._previous_time = 0.0
        self._fault = ""

    def start(self):
        # Camera freshness is established before entering actuator tracking.
        results = self.devices.cameras.start_all()
        if not all(results.values()):
            raise RuntimeError(f"camera startup failed: {results}")
        self.devices.arms.start()
        for side, gripper in self.devices.grippers.items():
            gripper.start()
            thread = threading.Thread(
                target=self._service_gripper,
                args=(side, gripper),
                daemon=True,
                name=f"gripper-service-{side}",
            )
            self._threads.append(thread)
            thread.start()
        deadline = time.monotonic() + 5.0
        while True:
            try:
                q, _v = self.read()
                self.capture()
                break
            except RuntimeError:
                if time.monotonic() >= deadline:
                    raise
                self._closing.wait(0.02)
        for value, joint in zip(q, self.profile.joints, strict=True):
            if not joint.minimum - 1e-9 <= value <= joint.maximum + 1e-9:
                raise RuntimeError(f"measured {joint.name} is outside profile limits")
        if not self.read_only:
            self.devices.arms.set_motion_mode(MotionMode.ONLINE_TRACKING, CommandSpace.JOINT)

    def stop_velocity_limits(self, control):
        """Convert the per-finger stable-speed bound to total jaw-opening speed."""
        finger_speed = control["finger_velocity_max_m_s"]
        if not math.isfinite(finger_speed) or finger_speed <= 0:
            raise ValueError("finger_velocity_max_m_s must be finite and positive")
        limits = list(control["velocity_tolerances"])
        for index in (7, 15):
            limits[index] = min(limits[index], 2 * finger_speed)
        return tuple(limits)

    def _service_gripper(self, side, gripper):
        try:
            while not self._closing.is_set():
                state = gripper.service_step()
                value = state.get(f"{side}arm_gripper_state_pos")
                with self._gripper_lock:
                    if value is not None:
                        self._grippers[side] = (float(value[0]), time.monotonic())
                    elif self.read_only:
                        self._grippers.pop(side, None)
                self._closing.wait(0.01)
        except Exception as error:
            self._fault = f"{side} gripper: {error}"

    def read(self):
        if self._fault:
            raise RuntimeError(self._fault)
        if not self.devices.arms.is_healthy():
            raise RuntimeError("APEX state is unhealthy")
        raw = self.devices.arms.poll_state()
        now = time.monotonic()
        positions = []
        with self._gripper_lock:
            grippers = dict(self._grippers)
        for side in ("left", "right"):
            joints = raw.get(f"{side}arm_state_joint_pos")
            grip = grippers.get(side)
            if joints is None or len(joints) != 7 or grip is None or now - grip[1] > 0.4:
                raise RuntimeError(f"stale {side} joint/gripper feedback")
            positions.extend(float(value) for value in np.radians(joints))
            positions.append(grip[0])
        q = np.array(positions)
        if not np.all(np.isfinite(q)):
            raise RuntimeError("nonfinite measured joint state")
        velocity = (
            np.zeros_like(q)
            if self._previous_q is None
            else (q - self._previous_q) / (now - self._previous_time)
        )
        self._previous_q, self._previous_time = q, now
        return tuple(q), tuple(velocity)

    def apply(self, positions):
        if self.read_only:
            return
        q = np.asarray(positions)
        self.devices.arms.send_cmd(
            {
                "leftarm_cmd_joint_pos": np.degrees(q[:7]),
                "rightarm_cmd_joint_pos": np.degrees(q[8:15]),
            }
        )
        for side, index in (("left", 7), ("right", 15)):
            self.devices.grippers[side].send_cmd(
                {f"{side}arm_gripper_cmd_pos": np.array([q[index]])}
            )

    def capture(self, *, allow_wait: bool = False):
        result = {}
        now = time.monotonic()
        # These three RealSense streams expose monotonic receipt metadata. A
        # stream without metadata is rejected rather than given a fresh stamp.
        streams = {stream.name: stream for stream in self.devices.cameras._streams}
        sequences = {}
        waiting = False
        for camera in self.profile.cameras:
            stream = streams[camera.name]
            if not hasattr(stream, "get_frame_with_meta"):
                raise RuntimeError(f"{camera.name} does not expose frame freshness metadata")
            frame, sequence, received = stream.get_frame_with_meta()
            if (
                frame is None
                or received is None
                or now - received > 0.1
            ):
                raise RuntimeError(f"stale camera frame: {camera.name}")
            previous = self._frame_sequences.get(camera.name, -1)
            if allow_wait and sequence == previous:
                waiting = True
            elif sequence <= previous:
                raise RuntimeError(f"stale camera frame: {camera.name}")
            if frame.shape != (camera.height, camera.width, 3) or frame.dtype != np.uint8:
                raise RuntimeError(f"camera shape/encoding mismatch: {camera.name}")
            result[camera.name] = (frame, stream.get_intrinsics(), received, sequence)
            sequences[camera.name] = sequence
        if waiting:
            return None
        self._frame_sequences.update(sequences)
        return result

    def emergency_stop(self):
        if self.read_only:
            return
        self.devices.arms.set_motion_mode(MotionMode.TRAJECTORY, CommandSpace.JOINT)

    def close(self):
        self._closing.set()
        first_error = None
        cleanups = [lambda thread=thread: thread.join(timeout=1.0) for thread in self._threads]
        cleanups.extend(
            [
                self.devices.cameras.stop_all,
                *(gripper.stop for gripper in self.devices.grippers.values()),
                self.devices.arms.stop,
            ]
        )
        for cleanup in cleanups:
            try:
                cleanup()
            except BaseException as error:
                if first_error is None:
                    first_error = error
        if first_error is not None:
            raise first_error
