"""TianJi Robot API process: select a scenario, then explicitly enable physical I/O."""

from __future__ import annotations

import argparse
import logging
import sys
import uuid
from datetime import datetime
from logging.handlers import RotatingFileHandler
from pathlib import Path

import rclpy
from rclpy.executors import SingleThreadedExecutor
from robot_contracts.binding import load_binding, resolve_binding_path
from robot_contracts.capture_clock import NANOSECONDS_PER_SECOND
from robot_contracts.io import read_yaml_unique_mapping
from robot_contracts.models import RunContext
from robot_contracts.profiles import load_profile
from robot_contracts.project_paths import (
    container_data_root,
    logs_root,
    resolve_shared_root,
)
from robot_contracts.robot_manifest import load_robot_manifest
from robot_contracts.trajectory.follower_reference import FollowerValidationLimits
from robot_contracts.trajectory.spline import ReferenceSample

from robot_backend_hardware.common.execution import HardwareExecution
from robot_backend_hardware.common.ros_backend import CONTROL_GRID_NS, HardwareBackendNode
from robot_backend_hardware.tianji.config import load_config
from robot_backend_hardware.tianji.robot_io import TianJiRobotIO


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    selection = parser.add_mutually_exclusive_group(required=True)
    selection.add_argument("--robot", help="robot id (omit --task for robot-level default profile)")
    selection.add_argument("--config", type=Path, help="direct hardware backend recipe")
    parser.add_argument("--backend", default=None, help="hardware backend id (default: tianji when --task omitted)")
    parser.add_argument("--task", default=None, help="optional task id under shared/scenarios/<robot>/<backend>/<task>/")
    parser.add_argument(
        "--role",
        choices=("teleop", "policy"),
        default="teleop",
        help="scenario stage to validate when --task is specified (default: teleop)",
    )
    parser.add_argument("--shared-root", type=Path)
    parser.add_argument("--namespace", default="/robot")
    parser.add_argument(
        "--devices",
        type=Path,
        default=None,
        help="override devices.yaml path (e.g. local laptop device config)",
    )
    parser.add_argument(
        "--left-gripper-port",
        default=None,
        help="override left gripper serial port (e.g. /dev/ttyUSB0), clearing usb_port/serial_number",
    )
    parser.add_argument(
        "--right-gripper-port",
        default=None,
        help="override right gripper serial port (e.g. /dev/ttyUSB1), clearing usb_port/serial_number",
    )
    mode_group = parser.add_mutually_exclusive_group()
    mode_group.add_argument(
        "--enable-motion", action="store_true", help="connect devices and enter APEX joint tracking"
    )
    mode_group.add_argument(
        "--read-only",
        action="store_true",
        help="read-only observation mode: publish /state and cameras without enabling motion or accepting commands",
    )
    args = parser.parse_args()
    shared = resolve_shared_root(args.shared_root)
    if args.robot:
        if args.task is not None:
            if not args.backend:
                parser.error("--task requires --backend")
            binding = load_binding(
                resolve_binding_path(shared, args.robot, args.backend, args.task), shared_root=shared
            )
            if binding.binding.backend.kind != "hardware":
                parser.error("the selected binding must have backend.kind=hardware")
            binding.validate_stage("inference" if args.role == "policy" else "teleop")
            reference = binding.references.get("recipes.hardware_backend")
            if reference is None:
                parser.error("binding requires recipes.hardware_backend")
            recipe_path = reference.path
            profile_path = binding.references["profiles.robot"].path
        else:
            backend_name = args.backend or "tianji"
            if backend_name != "tianji":
                parser.error(f"task-free TianJi backend requires --backend tianji (got {backend_name!r})")
            args.backend = backend_name
            manifest = load_robot_manifest(args.robot, shared)
            recipe_path = manifest.recipes.get("hardware_backend")
            if recipe_path is None:
                parser.error(f"robot {args.robot!r} declares no recipes.hardware_backend in robot.yaml")
            profile_path = manifest.profiles["robot"]
    else:
        if args.backend or args.task:
            parser.error("--config conflicts with --backend/--task")
        recipe_path = args.config.resolve()
        profile_path = None
    recipe = read_yaml_unique_mapping(
        recipe_path, label="hardware backend recipe", error_cls=ValueError
    )
    base = recipe_path.parent
    if profile_path is None:
        profile_path = (base / recipe["robot_profile"]).resolve()
    schemas = shared / "common/interfaces/schemas"
    profile = load_profile(profile_path, schemas)
    control = read_yaml_unique_mapping(
        (base / recipe["control_constraints"]).resolve(), label="control", error_cls=ValueError
    )
    follower = read_yaml_unique_mapping(
        (base / recipe["follower_config"]).resolve(), label="follower", error_cls=ValueError
    )
    stream = read_yaml_unique_mapping(
        (base / recipe["stream"]).resolve(), label="stream", error_cls=ValueError
    )
    if (
        tuple(control["joint_names"]) != profile.joint_names
        or tuple(follower["joint_names"]) != profile.joint_names
    ):
        parser.error("control/follower joint order differs from the profile")
    limits = FollowerValidationLimits(
        joint_names=profile.joint_names,
        max_accelerations=tuple(control["max_accelerations"]),
        max_target_deviations=tuple(follower["max_target_deviations"]),
        target_count=follower["target_count"],
        max_terminal_tail_duration_ns=round(follower["max_terminal_tail_duration_s"] * 1e9),
        duration_grid_ns=CONTROL_GRID_NS,
    )
    device_path = Path(args.devices) if args.devices is not None else Path(recipe["devices"])
    if not device_path.is_absolute():
        device_path = (base / device_path).resolve()
    settings = load_config(device_path)
    if args.left_gripper_port or args.right_gripper_port:
        left_cfg = settings.grippers.left
        right_cfg = settings.grippers.right
        if args.left_gripper_port:
            left_cfg = left_cfg.model_copy(
                update={"port": args.left_gripper_port, "usb_port": "", "serial_number": ""}
            )
        if args.right_gripper_port:
            right_cfg = right_cfg.model_copy(
                update={"port": args.right_gripper_port, "usb_port": "", "serial_number": ""}
            )
        settings = settings.model_copy(
            update={"grippers": settings.grippers.model_copy(update={"left": left_cfg, "right": right_cfg})}
        )
        # Re-validate distinct gripper ports after overrides.
        settings = type(settings).model_validate(settings.model_dump(mode="python"))
    mode_label = "read-only" if args.read_only else ("enable-motion" if args.enable_motion else "unset")
    grippers_cfg = getattr(settings, "grippers", None)
    gripper_summary = (
        f" | Grippers: left={grippers_cfg.left.port} right={grippers_cfg.right.port}"
        if grippers_cfg is not None
        else ""
    )
    print(
        f"Binding/recipe: {recipe_path}\nProfile: {profile_path}\nDevices: {device_path}\n"
        f"Mode: {mode_label}{gripper_summary}\n"
        f"Namespace: {args.namespace} | SI joint vector={profile.joint_names}",
        flush=True,
    )
    if not args.enable_motion and not args.read_only:
        parser.error(
            "explicitly pass --enable-motion (to control robot) or --read-only (for observation/mirror only)"
        )
    run_id = (
        ("hardware-ro-" if args.read_only else "hardware-")
        + datetime.now().strftime("%Y%m%d_%H%M%S")
        + "-"
        + uuid.uuid4().hex[:8]
    )
    log_root = (
        logs_root(
            container_data_root(),
            args.robot if args.task is not None else None,
            args.backend if args.task is not None else None,
            args.task,
        )
        / "backend"
        / run_id
    )
    log_root.mkdir(parents=True)
    logging.basicConfig(
        level=logging.INFO,
        handlers=[
            RotatingFileHandler(log_root / "backend.log", maxBytes=8 * 1024**2, backupCount=3)
        ],
        format="%(asctime)s %(levelname)s %(name)s %(message)s",
    )
    print(
        f"Logs: {log_root}\nControl: {(base / recipe['control_constraints']).resolve()}\n"
        f"Follower: {(base / recipe['follower_config']).resolve()}",
        flush=True,
    )
    port = TianJiRobotIO(settings, profile, read_only=args.read_only)
    context = RunContext(
        profile.robot_id, profile.digest, uuid.uuid4().hex, "hardware-monotonic", 0
    )
    execution = HardwareExecution(
        profile,
        context,
        limits,
        control,
        profile.initial_positions,
        position_hold_axes=port.position_hold_axes,
        stop_velocity_tolerances=port.stop_velocity_limits(control),
        stream=stream,
    )
    node = executor = None
    try:
        print(
            f"Timing: command={NANOSECONDS_PER_SECOND / CONTROL_GRID_NS:g}Hz | "
            f"capture={port.capture_hz:g}Hz",
            flush=True,
        )
        port.start()
        q, v = port.read()
        execution.reference = ReferenceSample(q, (0.0,) * len(q), (0.0,) * len(q))
        execution.measured, execution.velocities = q, v
        rclpy.init()
        node = HardwareBackendNode(execution, port, args.namespace, read_only=args.read_only)
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        if args.read_only:
            print(
                "Hardware Robot API ready in READ-ONLY mode (publishing /state and cameras; control disabled).",
                flush=True,
            )
        else:
            print(
                "Hardware Robot API ready; motion requires a Runtime lease "
                "and an enabled input source.",
                flush=True,
            )
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        first_error = sys.exception()
        cleanups = []
        if executor is not None:
            cleanups.append(executor.shutdown)
        cleanups.append(node.destroy_node if node is not None else port.close)
        for cleanup in cleanups:
            try:
                cleanup()
            except BaseException as error:
                if first_error is None:
                    first_error = error
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except BaseException as error:
            if first_error is None:
                first_error = error
        if first_error is not None:
            raise first_error


if __name__ == "__main__":
    main()
