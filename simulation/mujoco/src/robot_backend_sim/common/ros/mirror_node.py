"""Kinematic & visual MuJoCo state mirror for Real2Sim live comparison.

Subscribes to a source robot backend's ``<source_namespace>/state`` (RobotState),
applies joint & 4-bar gripper positions directly via ``io.sync_positions()``
(``mj_forward`` with zero physics stepping), and publishes:
  - ``<namespace>/visualization/mujoco_state`` for ``./env.sh viewer``
  - ``<namespace>/state`` and ``<namespace>/info``
  - ``<namespace>/cameras/<cam>/frame`` rendered via headless EGL ``SceneRenderer``
"""

from __future__ import annotations

import argparse
import math
import signal
import sys
import threading
import time
import uuid
from array import array
from pathlib import Path
from typing import Any

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from robot_api_msgs.msg import BackendInfo, CameraFrame, RobotState
from robot_contracts.models import CameraSpec, RunContext
from robot_contracts.profiles import load_profile
from robot_ros_support.conversions import context_message, stamp
from robot_ros_support.qos import INFO_QOS, RELIABLE_SENSOR_QOS, SENSOR_QOS
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import Float64MultiArray, Header

from robot_backend_sim.common.config.backend_config import (
    BackendConfigError,
    load_backend_document,
)
from robot_backend_sim.common.config.scenario_config import (
    ScenarioError,
    resolve_robot_backend,
    resolve_scenario_backend,
)
from robot_backend_sim.common.config.scene_loader import load_scene_config_for
from robot_backend_sim.common.physics.robot_adapters import build_io_for, build_scene_for
from robot_backend_sim.common.render.rendering import SceneRenderer, capture_snapshot


def _mount_calibration(
    scene_config: Any, camera: CameraSpec
) -> tuple[float, float, float, float]:
    scene_camera = next(item for item in scene_config.cameras if item.name == camera.name)
    width = int(camera.width)
    height = int(camera.height)
    fovy = math.radians(float(scene_camera.fovy))
    fy = height / (2.0 * math.tan(fovy / 2.0))
    return fy, fy, (width - 1) / 2.0, (height - 1) / 2.0


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robot", required=True, help="robot id")
    parser.add_argument("--backend", default="mujoco", help="simulation backend id (default: mujoco)")
    parser.add_argument(
        "--task",
        default=None,
        help="optional task id; omit to load robot-level empty-table scene",
    )
    parser.add_argument("--shared-root", type=Path, default=None, help="override shared root")
    parser.add_argument(
        "--source-namespace",
        default="/real",
        help="source backend ROS namespace to mirror from (default: /real)",
    )
    parser.add_argument(
        "--namespace",
        default="/sim",
        help="mirror output ROS namespace (default: /sim)",
    )
    parser.add_argument(
        "--rate",
        type=float,
        default=30.0,
        help="mirror render/publish rate in Hz (default: 30.0)",
    )
    parser.add_argument(
        "--no-visualization",
        action="store_true",
        help="disable <namespace>/visualization/mujoco_state publisher",
    )
    parser.add_argument(
        "--no-cameras",
        action="store_true",
        help="disable offscreen EGL camera rendering",
    )
    return parser


class MuJoCoMirrorNode(Node):
    """Pure kinematic + visual MuJoCo shadow mirror driven by ``<source_ns>/state``."""

    def __init__(
        self,
        *,
        scene: Any,
        scene_config: Any,
        io: Any,
        profile: Any,
        source_namespace: str,
        namespace: str,
        rate_hz: float,
        visualization_enabled: bool,
        render_cameras: bool,
    ) -> None:
        super().__init__("mujoco_mirror")
        self._scene = scene
        self._scene_config = scene_config
        self._io = io
        self._profile = profile
        self._source_ns = source_namespace.rstrip("/")
        self._root = namespace.rstrip("/")
        self._rate_hz = rate_hz
        self._visualization_enabled = visualization_enabled
        self._render_cameras = render_cameras
        self._run_context = RunContext(
            profile.robot_id,
            profile.digest,
            f"mirror-{uuid.uuid4().hex[:12]}",
            "mujoco-mirror",
            0,
        )
        self._lock = threading.Lock()
        self._latest_q: tuple[float, ...] | None = None
        self._latest_stamp: Any = None
        self._source_seq = 0
        self._rendered_seq = -1
        self._last_render_wall = 0.0
        self._publish_seq = 0
        self._first_source_announced = False

        self._calibrations = {
            camera.name: _mount_calibration(scene_config, camera) for camera in profile.cameras
        }
        self._renderer: SceneRenderer | None = None
        if render_cameras and profile.cameras:
            first_cam = profile.cameras[0]
            self._renderer = SceneRenderer(
                scene.model,
                profile.camera_names,
                width=int(first_cam.width),
                height=int(first_cam.height),
                background=scene.render_background,
                copy_model=scene.background_seed is not None,
            )

        self._info_pub = self.create_publisher(BackendInfo, f"{self._root}/info", INFO_QOS)
        self._state_pub = self.create_publisher(
            RobotState, f"{self._root}/state", RELIABLE_SENSOR_QOS
        )
        self._visual_pub = (
            self.create_publisher(
                Float64MultiArray, f"{self._root}/visualization/mujoco_state", SENSOR_QOS
            )
            if visualization_enabled
            else None
        )
        self._camera_pubs = (
            {
                camera.name: self.create_publisher(
                    CameraFrame,
                    f"{self._root}/cameras/{camera.name}/frame",
                    RELIABLE_SENSOR_QOS,
                )
                for camera in profile.cameras
            }
            if render_cameras
            else {}
        )
        self.create_subscription(
            RobotState, f"{self._source_ns}/state", self._on_source_state, SENSOR_QOS
        )
        self.create_timer(1.0 / rate_hz, self._tick)
        self.create_timer(0.5, self._publish_info)
        self._publish_info()

    def _on_source_state(self, message: RobotState) -> None:
        names = tuple(message.joints.name)
        positions = tuple(float(v) for v in message.joints.position)
        if len(names) != len(positions):
            return
        by_name = dict(zip(names, positions, strict=True))
        try:
            ordered = tuple(by_name[name] for name in self._profile.joint_names)
        except KeyError:
            return
        if not all(math.isfinite(value) for value in ordered):
            return
        with self._lock:
            self._latest_q = ordered
            self._latest_stamp = message.stamp
            self._source_seq += 1

    def _publish_info(self) -> None:
        self._info_pub.publish(
            BackendInfo(
                context=context_message(self._run_context),
                backend_kind="mujoco_mirror",
                ready=True,
                test_only=False,
                control_grid_ns=round(float(self._scene.model.opt.timestep) * 1_000_000_000),
                joint_names=list(self._profile.joint_names),
                joint_units=[joint.unit for joint in self._profile.joints],
                camera_names=list(self._profile.camera_names),
                capabilities=["mirror_visualization"],
            )
        )

    def _tick(self) -> None:
        with self._lock:
            latest_q = self._latest_q
            source_stamp = self._latest_stamp
            source_seq = self._source_seq
        if latest_q is not None:
            if not self._first_source_announced:
                print(
                    f"镜像已收到首帧源状态 ({self._source_ns}/state)，开始实时同步与渲染",
                    flush=True,
                )
                self._first_source_announced = True
            synced = self._io.sync_positions(latest_q)
        else:
            synced = self._io.measure().positions

        snapshot = capture_snapshot(
            self._scene.model, self._scene.data, background_seed=self._scene.background_seed
        )
        if self._visual_pub is not None:
            self._visual_pub.publish(Float64MultiArray(data=snapshot.state.tolist()))

        now = time.monotonic()
        should_publish = (
            source_seq != self._rendered_seq or (now - self._last_render_wall) >= 0.5
        )
        if not should_publish:
            return

        self._rendered_seq = source_seq
        self._last_render_wall = now
        self._publish_seq += 1
        stamp_msg = source_stamp if source_stamp is not None else stamp(time.monotonic_ns())
        self._state_pub.publish(
            RobotState(
                context=context_message(self._run_context),
                state_seq=self._publish_seq,
                stamp=stamp_msg,
                joints=JointState(
                    header=Header(stamp=stamp_msg),
                    name=list(self._profile.joint_names),
                    position=list(synced),
                    velocity=[0.0] * len(synced),
                ),
                status="MIRROR" if latest_q is not None else "WAITING_SOURCE",
                fault_reason="",
            )
        )
        if self._renderer is None:
            return
        frames = self._renderer.render_rgb(snapshot)
        for camera in self._profile.cameras:
            frame = frames[camera.name]
            header = Header(stamp=stamp_msg, frame_id=camera.frame_id)
            payload = array("B")
            payload.frombytes(frame.data)
            image = Image(
                header=header,
                height=camera.height,
                width=camera.width,
                encoding="rgb8",
                is_bigendian=0,
                step=camera.width * 3,
                data=payload,
            )
            fx, fy, cx, cy = self._calibrations[camera.name]
            info = CameraInfo(
                header=header,
                width=camera.width,
                height=camera.height,
                distortion_model="plumb_bob",
                d=[0.0] * 5,
                k=[fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0],
                p=[fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0],
            )
            self._camera_pubs[camera.name].publish(
                CameraFrame(
                    context=context_message(self._run_context),
                    frame_seq=self._publish_seq,
                    image=image,
                    camera_info=info,
                    calibration_digest=camera.calibration_digest,
                )
            )

    def close(self) -> None:
        if self._renderer is not None:
            self._renderer.close()
            self._renderer = None


def main(argv: list[str] | None = None) -> int:
    args = _parser().parse_args(argv)
    if args.rate <= 0 or args.rate > 120.0:
        raise SystemExit("--rate must be within (0, 120]")
    if args.source_namespace.rstrip("/") == args.namespace.rstrip("/"):
        raise SystemExit("--source-namespace and --namespace must be distinct")
    try:
        if args.task is None:
            resolved = resolve_robot_backend(
                robot=args.robot, role="teleop", shared_root=args.shared_root
            )
        else:
            resolved = resolve_scenario_backend(
                robot=args.robot,
                backend=args.backend,
                task=args.task,
                role="teleop",
                shared_root=args.shared_root,
            )
        config = load_backend_document(resolved.document, resolved.source)
    except (ScenarioError, BackendConfigError) as error:
        print(f"错误: 无法加载镜像仿真配置: {error}", file=sys.stderr, flush=True)
        return 2

    scene_config = load_scene_config_for(config.scene_path)
    profile = load_profile(config.profile_path, config.schemas_path)
    scene = build_scene_for(scene_config)
    io = build_io_for(scene, profile, velocity_feedforward=False)

    label = (
        f"{args.robot}/{args.backend}/{args.task}"
        if args.task is not None
        else f"{args.robot}/{args.backend} (空桌默认)"
    )
    binding_path = resolved.selection.get("binding", {}).get("path", "")
    print(
        "=== MuJoCo Real2Sim 状态镜像 ===\n"
        f"方案: {label}\n"
        f"Binding/Manifest: {binding_path}\n"
        f"场景: {config.scene_path} | Profile: {config.profile_path}\n"
        f"订阅源状态: {args.source_namespace.rstrip('/')}/state\n"
        f"发布镜像命名空间: {args.namespace.rstrip('/')} | 频率: {args.rate:.1f} Hz | "
        f"3D 视图话题: {'开启' if not args.no_visualization else '关闭'} | "
        f"相机渲染: {'开启' if not args.no_cameras else '关闭'}\n"
        "正在等待源状态（按 Ctrl-C 退出）...",
        flush=True,
    )

    stop_requested = False

    def handle_signal(_signum: int, _frame: object) -> None:
        nonlocal stop_requested
        stop_requested = True

    previous = {
        sig: signal.signal(sig, handle_signal) for sig in (signal.SIGINT, signal.SIGTERM)
    }
    rclpy.init(args=None, signal_handler_options=SignalHandlerOptions.NO)
    node: MuJoCoMirrorNode | None = None
    executor = SingleThreadedExecutor()
    try:
        node = MuJoCoMirrorNode(
            scene=scene,
            scene_config=scene_config,
            io=io,
            profile=profile,
            source_namespace=args.source_namespace,
            namespace=args.namespace,
            rate_hz=args.rate,
            visualization_enabled=not args.no_visualization,
            render_cameras=not args.no_cameras,
        )
        executor.add_node(node)
        while rclpy.ok() and not stop_requested:
            executor.spin_once(timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        for sig, handler in previous.items():
            signal.signal(sig, handler)
        executor.shutdown(timeout_sec=1.0)
        if node is not None:
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    print("MuJoCo 状态镜像已停止", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
