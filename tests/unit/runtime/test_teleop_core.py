"""Exercise real-URDF teleop kinematics, motion bounds and gamepad interlocks."""

from __future__ import annotations

import os
from pathlib import Path

import numpy as np
import pytest
import yaml
from robot_contracts.profiles import load_profile
from robot_teleop.config import GamepadMapping, load_teleop_settings
from robot_teleop.controller import TeleopController
from robot_teleop.input import GamepadInput
from robot_teleop.kinematics import UrdfChain, rotation_error

ROOT = Path(os.environ.get("PROJECT_ROOT", Path(__file__).resolve().parents[3]))
SETTINGS_PATH = ROOT / "shared/robots/marvin/teleop.yaml"
ZERO_TWIST = (0.0,) * 6


@pytest.fixture(scope="module")
def settings():
    return load_teleop_settings(SETTINGS_PATH)


@pytest.fixture(params=("stack", "handover"))
def robot_profile(request):
    return load_profile(
        ROOT / f"shared/scenarios/marvin/mujoco/{request.param}/profiles/robot/profile.json",
        ROOT / "shared/common/interfaces/schemas",
    )


@pytest.fixture
def controller(settings, robot_profile):
    constraints = yaml.safe_load(
        (ROOT / "shared/robots/marvin/profiles/control/marvin_control.yaml").read_text(
            encoding="utf-8"
        )
    )
    return TeleopController(settings, robot_profile, tuple(constraints["max_accelerations"]))


def _gamepad(settings):
    mapping = settings.mapping
    axes = [0.0] * (
        max(
            *mapping.translation_axes,
            *mapping.rotation_axes,
            mapping.deadman_axis,
            mapping.gripper_axis,
        )
        + 1
    )
    axes[mapping.deadman_axis] = -mapping.deadman_sign
    axes[mapping.gripper_axis] = -mapping.gripper_sign
    buttons = [0] * (
        max(
            mapping.orientation_button,
            mapping.arm_button,
            mapping.fine_button,
            mapping.start_button,
            mapping.discard_button,
            mapping.speed_up_button,
            mapping.speed_down_button,
            *mapping.estop_buttons,
        )
        + 1
    )
    return GamepadInput(settings), axes, buttons


def _enable(pad, axes, buttons, mapping, now=0.0):
    assert pad.update(axes, buttons, now)
    assert not pad.sample(now).enabled
    axes[mapping.deadman_axis] = mapping.deadman_sign
    assert pad.update(axes, buttons, now + 0.01)
    assert pad.sample(now + 0.01).enabled


@pytest.mark.parametrize("arm", ("left", "right"))
def test_real_urdf_tcp_offset_and_jacobian(settings, robot_profile, arm):
    config = settings.arms[arm]
    chain = UrdfChain(
        Path(settings.urdf), settings.root_link, config.tip_link, config.urdf_joints, config.tcp_xyz
    )
    bare_chain = UrdfChain(
        Path(settings.urdf),
        settings.root_link,
        config.tip_link,
        config.urdf_joints,
        (0.0, 0.0, 0.0),
    )
    indices = [robot_profile.joint_names.index(name) for name in config.joints]
    positions = np.asarray(robot_profile.initial_positions)[indices]
    pose, jacobian = chain.evaluate(positions)
    bare_pose, _ = bare_chain.evaluate(positions)
    np.testing.assert_allclose(pose[:3, :3], bare_pose[:3, :3], atol=1e-12)
    np.testing.assert_allclose(
        pose[:3, 3], bare_pose[:3, 3] + bare_pose[:3, :3] @ config.tcp_xyz, atol=1e-12
    )
    epsilon = 1e-6
    numerical = np.empty_like(jacobian)
    for index in range(len(positions)):
        delta = np.zeros_like(positions)
        delta[index] = epsilon
        positive, _ = chain.evaluate(positions + delta)
        negative, _ = chain.evaluate(positions - delta)
        numerical[:3, index] = (positive[:3, 3] - negative[:3, 3]) / (2 * epsilon)
        numerical[3:, index] = rotation_error(positive[:3, :3], negative[:3, :3]) / (2 * epsilon)
    np.testing.assert_allclose(jacobian, numerical, atol=2e-7, rtol=2e-6)


def test_both_task_initial_poses_are_inside_workspace(controller, robot_profile):
    controller.reset(robot_profile.initial_positions)
    for name, pose in controller.virtual.items():
        arm = controller.settings.arms[name]
        assert np.all(pose[:3, 3] >= arm.workspace_min)
        assert np.all(pose[:3, 3] <= arm.workspace_max)


@pytest.mark.parametrize("arm", ("left", "right"))
def test_zero_input_keeps_arm_and_intermediate_gripper_still(controller, robot_profile, arm):
    measured = np.asarray(robot_profile.initial_positions).copy()
    for index in controller.grippers.values():
        measured[index] = 0.043
    controller.reset(tuple(measured))
    for _ in range(200):
        command = controller.step(tuple(measured), ZERO_TWIST, arm)
        np.testing.assert_allclose(command.positions, measured, atol=1e-12, rtol=0)
        assert not command.active


@pytest.mark.parametrize("arm", ("left", "right"))
@pytest.mark.parametrize("motion", ("translation", "rotation", "random"))
def test_motion_respects_joint_step_velocity_and_acceleration(
    controller, robot_profile, arm, motion
):
    measured = np.asarray(robot_profile.initial_positions).copy()
    controller.reset(tuple(measured))
    previous_velocity = np.zeros_like(measured)
    radians = np.array([joint.unit == "rad" for joint in robot_profile.joints])
    inactive = np.array(
        [
            index
            for index in range(len(measured))
            if index not in {*controller.axes[arm], controller.grippers[arm]}
        ]
    )
    initial = measured.copy()
    random = np.random.default_rng(73)
    for tick in range(180):
        if motion == "translation":
            twist = (0.8, -0.6, 1.0, 0.0, 0.0, 0.0)
        elif motion == "rotation":
            twist = (0.0, 0.0, 0.0, 0.8, -1.0, 0.6)
        else:
            twist = tuple(random.uniform(-1.0, 1.0, 6))
        command = controller.step(tuple(measured), twist, arm, gripper_toggle=tick in (0, 90))
        next_positions = np.asarray(command.positions)
        delta = next_positions - measured
        velocity = delta / controller.period_s
        assert np.all(np.isfinite(next_positions))
        assert np.all(next_positions >= controller.lower - 1e-10)
        assert np.all(next_positions <= controller.upper + 1e-10)
        assert np.all(np.abs(delta[radians]) <= np.deg2rad(1.0) + 1e-10)
        assert np.all(np.abs(velocity) <= controller.velocity + 1e-10)
        assert np.all(
            np.abs(velocity - previous_velocity)
            <= controller.acceleration * controller.period_s + 1e-10
        )
        np.testing.assert_allclose(next_positions[inactive], initial[inactive], atol=1e-12, rtol=0)
        measured, previous_velocity = next_positions, velocity


@pytest.mark.parametrize("arm", ("left", "right"))
def test_frozen_measurements_bound_virtual_position_and_rotation(controller, robot_profile, arm):
    measured = robot_profile.initial_positions
    controller.reset(measured)
    measured_pose = controller.virtual[arm].copy()
    bounds = controller.settings.arms[arm]
    for _ in range(1000):
        controller.step(measured, (1.0, 1.0, 1.0, 1.0, -1.0, 1.0), arm)
        virtual = controller.virtual[arm]
        assert np.linalg.norm(virtual[:3, 3] - measured_pose[:3, 3]) <= 0.03 + 1e-10
        assert np.all(virtual[:3, 3] >= np.asarray(bounds.workspace_min) - 1e-10)
        assert np.all(virtual[:3, 3] <= np.asarray(bounds.workspace_max) + 1e-10)
        assert (
            np.linalg.norm(rotation_error(virtual[:3, :3], measured_pose[:3, :3]))
            <= controller.settings.max_rotation_error_rad + 1e-10
        )


def test_gripper_toggle_settles_inside_deadband_without_chatter(controller, robot_profile):
    arm = controller.settings.active_arm
    measured = np.asarray(robot_profile.initial_positions).copy()
    index = controller.grippers[arm]
    measured[index] = 0.043
    controller.reset(tuple(measured))
    for tick in range(180):
        command = controller.step(tuple(measured), ZERO_TWIST, arm, gripper_toggle=tick == 0)
        assert not command.constrained
        measured = np.asarray(command.positions)
    assert (
        abs(measured[index] - controller.upper[index])
        <= controller.settings.gripper_deadband_m + 1e-10
    )
    settled = measured.copy()
    for _ in range(100):
        measured = np.asarray(controller.step(tuple(measured), ZERO_TWIST, arm).positions)
        np.testing.assert_allclose(measured, settled, atol=1e-12, rtol=0)


def test_constrained_flag_ignores_normal_smoothing_but_flags_bounds_and_tracking_error(
    controller, robot_profile
):
    arm = controller.settings.active_arm
    measured = np.asarray(robot_profile.initial_positions).copy()
    controller.reset(tuple(measured))
    # Normal acceleration, steady motion, and deceleration away from bounds must not flag.
    for tick in range(40):
        twist = (0.8, 0.0, 0.0, 0.0, 0.0, 0.0) if tick < 20 else ZERO_TWIST
        command = controller.step(tuple(measured), twist, arm)
        assert not command.constrained
        measured = np.asarray(command.positions)

    # Exceeding tracking error cap (frozen measurements) must flag.
    frozen = tuple(measured)
    controller.reset(frozen)
    saw_tracking_constrained = False
    for _ in range(40):
        if controller.step(frozen, (1.0, 0.0, 0.0, 0.0, 0.0, 0.0), arm).constrained:
            saw_tracking_constrained = True
            break
    assert saw_tracking_constrained

    # Pushing down into the lower Z workspace boundary must flag.
    measured = np.asarray(robot_profile.initial_positions).copy()
    controller.reset(tuple(measured))
    arm_bounds = controller.settings.arms[arm]
    controller.virtual[arm][2, 3] = arm_bounds.workspace_min[2]
    assert controller.step(tuple(measured), (0.0, 0.0, -1.0, 0.0, 0.0, 0.0), arm).constrained

    # Pushing an arm joint into its physical upper limit must flag.
    measured = np.asarray(robot_profile.initial_positions).copy()
    indices = controller.axes[arm]
    target_joint = indices[-1]
    measured[target_joint] = controller.upper[target_joint] - 1e-4
    controller.reset(tuple(measured))
    _, jacobian = controller.chains[arm].evaluate(measured[indices])
    # Pick a rotation direction aligned with increasing the last joint toward its upper bound.
    axis_dir = jacobian[3:, -1]
    if np.linalg.norm(axis_dir) > 1e-6:
        rot_twist = tuple((axis_dir / np.linalg.norm(axis_dir)).tolist())
        saw_joint_limit = False
        for _ in range(20):
            command = controller.step(tuple(measured), (0.0, 0.0, 0.0, *rot_twist), arm)
            if command.constrained:
                saw_joint_limit = True
                break
            measured = np.asarray(command.positions)
        assert saw_joint_limit


def test_chained_two_target_follower_chunks_remain_feasible_under_reversals(
    controller, robot_profile
):
    import copy

    from dual_arm_runtime.robot_control_client import generate_follower_plan
    from robot_contracts.action_chunks import ChunkAnchor
    from robot_contracts.models import RunContext, Target
    from robot_contracts.stream_request import (
        REQUEST_STREAM_FIRST,
        REQUEST_STREAM_NEXT,
        StreamRequest,
        Trajectory,
    )
    from robot_contracts.trajectory.follower_reference import FollowerValidationLimits
    from robot_contracts.trajectory.spline import ReferenceSample
    from robot_trajectory.sampling import sample_reference_interval

    foll_doc = yaml.safe_load(
        (ROOT / "shared/robots/marvin/profiles/control/marvin_follower_teleop.yaml").read_text(
            encoding="utf-8"
        )
    )
    flimits = FollowerValidationLimits(
        joint_names=robot_profile.joint_names,
        max_accelerations=tuple(float(v) for v in controller.acceleration),
        max_target_deviations=tuple(float(v) for v in foll_doc["max_target_deviations"]),
        target_count=int(foll_doc["target_count"]),
        max_terminal_tail_duration_ns=round(float(foll_doc["max_terminal_tail_duration_s"]) * 1e9),
    )
    arm = controller.settings.active_arm
    q = np.array(robot_profile.initial_positions, dtype=float)
    v = np.zeros_like(q)
    controller.reset(tuple(q))
    ctx = RunContext(
        robot_profile.robot_id,
        robot_profile.digest,
        "backend-test",
        "mujoco-sim",
        0,
        episode_id="ep-reversal",
        control_epoch=1,
    )
    handoff_ns = 100_000_000
    rng = np.random.default_rng(7)
    twist = (0.0, 0.0, 0.0, 0.0, 1.0, 0.0)
    for chunk in range(1, 121):
        controller.q = q.copy()
        controller.v = v.copy()
        if chunk == 50:
            twist = (1.0, -1.0, -1.0, 0.0, 0.0, 1.0)
        elif chunk > 50 and chunk % 4 == 0:
            twist = tuple(rng.choice([-1.0, 0.0, 1.0], size=6).tolist())
        spec = copy.deepcopy(controller)
        cmd1 = spec.step(tuple(q), twist, arm, gripper_toggle=chunk in (10, 40, 80))
        cmd2 = spec.step(tuple(q), twist, arm, gripper_toggle=False)
        anchor = ChunkAnchor(
            "stream-test",
            chunk - 1,
            handoff_ns,
            ReferenceSample(tuple(q), tuple(v), (0.0,) * len(q)),
            robot_profile.digest,
        )
        req = StreamRequest(
            trajectory=Trajectory(
                ctx,
                "lease-1",
                "cmd-1",
                1,
                chunk,
                handoff_ns + 500_000_000,
                robot_profile.joint_names,
                (Target(100_000_000, cmd1.positions), Target(150_000_000, cmd2.positions)),
            ),
            kind=REQUEST_STREAM_FIRST if chunk == 1 else REQUEST_STREAM_NEXT,
            anchor=anchor,
            observation_time_ns=handoff_ns - 50_000_000,
            target_count=2,
            settle_at_end=False,
        )
        plan = generate_follower_plan(req, robot_profile, flimits)
        assert plan.duration_ns == 100_000_000
        end_ref = sample_reference_interval(plan, plan.duration_ns)
        q = np.array(end_ref.positions, dtype=float)
        v = np.array(end_ref.velocities, dtype=float)
        handoff_ns += plan.duration_ns
        controller = spec


def test_stick_deadzone_yields_exact_zero_twist(settings):
    pad, axes, buttons = _gamepad(settings)
    _enable(pad, axes, buttons, settings.mapping)
    for index in set((*settings.mapping.translation_axes, *settings.mapping.rotation_axes)):
        axes[index] = settings.deadzone * 0.9
    assert pad.update(axes, buttons, 0.02)
    state = pad.sample(0.02)
    assert state.enabled
    assert state.twist == ZERO_TWIST
    axes[settings.mapping.translation_axes[0]] = settings.deadzone + 0.1
    assert pad.update(axes, buttons, 0.03)
    assert any(pad.sample(0.03).twist)


def test_initial_and_reconnected_held_deadman_need_neutral_release(settings):
    pad, axes, buttons = _gamepad(settings)
    mapping = settings.mapping
    axes[mapping.deadman_axis] = mapping.deadman_sign
    assert pad.update(axes, buttons, 0.0)
    assert not pad.sample(0.0).enabled
    axes[mapping.deadman_axis] = -mapping.deadman_sign
    assert pad.update(axes, buttons, 0.01)
    axes[mapping.deadman_axis] = mapping.deadman_sign
    assert pad.update(axes, buttons, 0.02)
    assert pad.sample(0.02).enabled
    now = settings.input_timeout_s + 0.03
    assert not pad.sample(now).enabled
    assert pad.update(axes, buttons, now + 0.01)
    assert not pad.sample(now + 0.01).enabled
    axes[mapping.deadman_axis] = -mapping.deadman_sign
    axes[mapping.translation_axes[0]] = 1.0
    assert pad.update(axes, buttons, now + 0.02)
    axes[mapping.deadman_axis] = mapping.deadman_sign
    assert pad.update(axes, buttons, now + 0.03)
    assert not pad.sample(now + 0.03).enabled
    axes[mapping.deadman_axis] = -mapping.deadman_sign
    axes[mapping.translation_axes[0]] = 0.0
    assert pad.update(axes, buttons, now + 0.04)
    axes[mapping.deadman_axis] = mapping.deadman_sign
    assert pad.update(axes, buttons, now + 0.05)
    assert pad.sample(now + 0.05).enabled


def test_gripper_and_arm_buttons_fire_once_per_press(settings):
    pad, axes, buttons = _gamepad(settings)
    mapping = settings.mapping
    _enable(pad, axes, buttons, mapping)
    axes[mapping.gripper_axis] = mapping.gripper_sign
    buttons[mapping.arm_button] = 1
    assert pad.update(axes, buttons, 0.02)
    state = pad.sample(0.02)
    assert state.gripper_toggle and state.arm_switch
    assert not pad.sample(0.02).gripper_toggle
    assert not pad.sample(0.02).arm_switch
    assert pad.update(axes, buttons, 0.03)
    state = pad.sample(0.03)
    assert not state.gripper_toggle and not state.arm_switch
    axes[mapping.gripper_axis] = -mapping.gripper_sign
    buttons[mapping.arm_button] = 0
    assert pad.update(axes, buttons, 0.04)
    axes[mapping.gripper_axis] = mapping.gripper_sign
    buttons[mapping.arm_button] = 1
    assert pad.update(axes, buttons, 0.05)
    state = pad.sample(0.05)
    assert state.gripper_toggle and state.arm_switch


@pytest.mark.parametrize(
    "fault", ("short_axes", "short_buttons", "nan", "out_of_range", "bad_button")
)
def test_malformed_input_immediately_disables_motion(settings, fault):
    pad, axes, buttons = _gamepad(settings)
    _enable(pad, axes, buttons, settings.mapping)
    if fault == "short_axes":
        axes = []
    elif fault == "short_buttons":
        buttons = []
    elif fault == "nan":
        axes[0] = float("nan")
    elif fault == "out_of_range":
        axes[0] = 1.1
    else:
        buttons[0] = 2
    assert not pad.update(axes, buttons, 0.02)
    state = pad.sample(0.02)
    assert not state.enabled and not state.fresh


def test_soft_estop_is_latched_across_release_and_reconnect(settings):
    pad, axes, buttons = _gamepad(settings)
    _enable(pad, axes, buttons, settings.mapping)
    for index in settings.mapping.estop_buttons:
        buttons[index] = 1
    assert pad.update(axes, buttons, 0.02)
    assert pad.sample(0.02).estop
    buttons = [0] * len(buttons)
    axes[settings.mapping.deadman_axis] = -settings.mapping.deadman_sign
    now = settings.input_timeout_s + 0.1
    assert pad.update(axes, buttons, now)
    axes[settings.mapping.deadman_axis] = settings.mapping.deadman_sign
    assert pad.update(axes, buttons, now + 0.01)
    state = pad.sample(now + 0.01)
    assert state.estop and not state.enabled


def test_loader_resolves_urdf_and_applies_only_allowed_overrides(settings):
    assert Path(settings.urdf).is_absolute()
    assert Path(settings.urdf).is_file()
    overrides = {
        "active_arm": "left",
        "linear_speed_m_s": 0.03,
        "angular_speed_rad_s": 0.2,
        "fine_scale": 0.15,
        "input_frame_rpy": [0.0, 0.0, 1.2],
    }
    effective = load_teleop_settings(SETTINGS_PATH, overrides)
    for name, expected in overrides.items():
        assert getattr(effective, name) == (
            tuple(expected) if isinstance(expected, list) else expected
        )
    with pytest.raises(ValueError, match="unsupported teleop overrides"):
        load_teleop_settings(SETTINGS_PATH, {"max_joint_step_rad": 0.2})


@pytest.mark.parametrize(
    "change",
    (
        {"translation_axes": (1, 1, 3)},
        {"rotation_axes": (0, 0, 2)},
        {"translation_axes": (-1, 0, 3)},
        {"deadman_axis": -1},
        {"orientation_button": -1},
        {"gripper_axis": True},
        {"rotation_axes": (0, 1.5, 2)},
        {"estop_buttons": (2, 2)},
    ),
)
def test_invalid_or_duplicate_gamepad_indices_are_rejected(change):
    with pytest.raises(ValueError):
        GamepadMapping(**change)
