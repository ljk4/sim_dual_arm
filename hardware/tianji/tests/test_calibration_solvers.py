"""Offline tests for FK reconciliation, gripper caliper, ChArUco hand-eye, and Sys-ID."""
from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any

import cv2
import numpy as np
import pytest

from robot_backend_hardware.common.gripper import GripperCommand, GripperState, TwoFingerGripper
from robot_backend_hardware.tianji.arms import _quat_to_euler_xyz
from robot_backend_hardware.tianji.calibration.fk_reconcile import (
    APEX_CHEST_Z_M,
    APEX_NOMINAL_SHOULDER_Y_M,
    R_GRIPPER_BASE_TO_APEX_FLANGE,
    URDF_NOMINAL_SHOULDER_Y_M,
    UrdfArmChain,
    arm_joint_names,
    reconcile_samples,
)
from robot_backend_hardware.tianji.calibration.gripper_caliper import (
    compute_caliper_calibration,
    probe_gripper_touch,
)
from robot_backend_hardware.tianji.calibration.handeye_charuco import (
    CharucoBoardSpec,
    _compute_excitation_metrics,
    board_corner_points,
    create_charuco_board,
    detect_charuco_pose,
    generate_board_pdf,
    main as handeye_main,
    mujoco_camera_pose,
    opencv_to_mujoco_rotation,
    solve_captures_document,
    solve_eye_in_hand,
    solve_eye_to_hand_from_board,
    solve_session,
    solve_table_board_pose_from_touches,
    solve_tcp_offset_from_pivot_touches,
)
from robot_backend_hardware.tianji.calibration.handeye_recorder import _load_or_init_session, _save_session
from robot_backend_hardware.tianji.calibration.sysid import fit_servo_dynamics


REPO_ROOT = Path(__file__).resolve().parents[3]
URDF_PATH = REPO_ROOT / "shared/robots/marvin/urdf/Marvin_Stand_M6_2026.4.8.urdf"


def _matrix_to_apex_pose(T: np.ndarray) -> dict[str, float]:
    R = T[:3, :3]
    trace = float(np.trace(R))
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        qw = 0.25 * s
        qx = (R[2, 1] - R[1, 2]) / s
        qy = (R[0, 2] - R[2, 0]) / s
        qz = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        qw = (R[2, 1] - R[1, 2]) / s
        qx = 0.25 * s
        qy = (R[0, 1] + R[1, 0]) / s
        qz = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        qw = (R[0, 2] - R[2, 0]) / s
        qx = (R[0, 1] + R[1, 0]) / s
        qy = 0.25 * s
        qz = (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
        qw = (R[1, 0] - R[0, 1]) / s
        qx = (R[0, 2] + R[2, 0]) / s
        qy = (R[1, 2] + R[2, 1]) / s
        qz = 0.25 * s
    rx, ry, rz = _quat_to_euler_xyz(qx, qy, qz, qw)
    return {
        "x": float(T[0, 3]),
        "y": float(T[1, 3]),
        "z": float(T[2, 3]),
        "rx": math.degrees(rx),
        "ry": math.degrees(ry),
        "rz": math.degrees(rz),
    }


def _wxyz_to_matrix(w: float, x: float, y: float, z: float) -> np.ndarray:
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def test_urdf_fk_and_reconcile_passes_and_flags_mismatch() -> None:
    chain = UrdfArmChain(URDF_PATH)
    for side, link in (("left", "Arm_L7_Link"), ("right", "Arm_R7_Link")):
        names = arm_joint_names(side)
        samples = []
        for degs in (
            [0.0, -45.0, 15.0, -70.0, 20.0, 10.0, -15.0],
            [25.0, -50.0, -20.0, -85.0, -15.0, 25.0, 30.0],
        ):
            T = chain.forward_kinematics(link, {n: math.radians(d) for n, d in zip(names, degs)})
            samples.append({"joints_deg": degs, "apex_pose": _matrix_to_apex_pose(T)})

        ok_res = reconcile_samples(chain, side, samples, target_link=link)
        assert ok_res["passed"] is True
        assert ok_res["max_pos_err_mm"] < 1e-6
        assert ok_res["max_rot_err_deg"] < 1e-4

        bad_samples = [
            {
                "joints_deg": samples[0]["joints_deg"],
                "apex_pose": {**samples[0]["apex_pose"], "z": samples[0]["apex_pose"]["z"] + 0.002},
            }
        ]
        bad_res = reconcile_samples(chain, side, bad_samples, target_link=link)
        assert bad_res["passed"] is False
        assert bad_res["max_pos_err_mm"] == pytest.approx(2.0, abs=1e-3)


def test_urdf_fk_default_apex_flange_mode_and_board_pdf(tmp_path: Path) -> None:
    chain = UrdfArmChain(URDF_PATH)
    for side, g_link, dy in (
        ("left", "Arm_L_gripper_base", -(URDF_NOMINAL_SHOULDER_Y_M - APEX_NOMINAL_SHOULDER_Y_M)),
        ("right", "Arm_R_gripper_base", +(URDF_NOMINAL_SHOULDER_Y_M - APEX_NOMINAL_SHOULDER_Y_M)),
    ):
        names = arm_joint_names(side)
        degs = [10.0, -35.0, 25.0, -75.0, -15.0, 20.0, -30.0]
        T = chain.forward_kinematics(g_link, {n: math.radians(d) for n, d in zip(names, degs)})
        T[:3, :3] = T[:3, :3] @ R_GRIPPER_BASE_TO_APEX_FLANGE
        T[:3, 3] = T[:3, 3] + np.array([0.0, dy, -APEX_CHEST_Z_M], dtype=np.float64)
        res = reconcile_samples(chain, side, [{"joints_deg": degs, "apex_pose": _matrix_to_apex_pose(T)}])
        assert res["passed"] is True
        assert res["max_pos_err_mm"] < 1e-3
        assert res["max_rot_err_deg"] < 1e-3
        assert "urdf_stand_211mm" in res["candidate_frames"]

    pdf_path = generate_board_pdf(CharucoBoardSpec(), tmp_path / "board.pdf")
    raw = pdf_path.read_bytes()
    assert raw.startswith(b"%PDF-1.4")
    assert b"/MediaBox [0 0 841.89 595.28]" in raw
    assert b"%%EOF" in raw


class _FakeCaliperGripper(TwoFingerGripper):
    def __init__(self, touch_mm: float) -> None:
        super().__init__(name="fake_90c", max_stroke_mm=90.0)
        self._touch_mm = touch_mm
        self._pos_mm = 90.0
        self._holding = False
        self.commands: list[GripperCommand] = []

    def start(self) -> None:
        pass

    def stop(self) -> None:
        pass

    def enable(self) -> None:
        pass

    def disable(self) -> None:
        pass

    def is_healthy(self) -> bool:
        return True

    def get(self) -> GripperState:
        return GripperState(
            position_mm=self._pos_mm,
            speed=0.0,
            current=1.0 if self._holding else 0.0,
            is_holding=self._holding,
            is_moving=False,
            valid=True,
        )

    def set(self, cmd: GripperCommand) -> None:
        self.commands.append(cmd)
        if cmd.position_mm <= self._touch_mm:
            self._pos_mm = self._touch_mm
            self._holding = True
        else:
            self._pos_mm = cmd.position_mm
            self._holding = False


def test_gripper_caliper_math_and_safe_probe() -> None:
    fake = _FakeCaliperGripper(touch_mm=4.4)
    measured_empty = probe_gripper_touch(fake, speed_pct=10.0, force_pct=15.0, reopen_mm=85.0)
    assert measured_empty == pytest.approx(4.4)
    assert fake.commands[-1].position_mm == pytest.approx(85.0)

    with pytest.raises(ValueError, match="speed_pct"):
        probe_gripper_touch(fake, speed_pct=50.0, force_pct=15.0)
    with pytest.raises(ValueError, match="force_pct"):
        probe_gripper_touch(fake, speed_pct=10.0, force_pct=60.0)

    cal = compute_caliper_calibration(
        "right",
        measured_empty,
        {"red_cube": 44.6, "blue_cube": 54.4},
    )
    assert cal.pad_inward_offset_m == pytest.approx(0.0022)
    assert cal.measured_widths_m["red_cube"] == pytest.approx(0.0402)
    assert cal.measured_widths_m["blue_cube"] == pytest.approx(0.0500)


def _se3(rvec: tuple[float, float, float], tvec: tuple[float, float, float]) -> np.ndarray:
    R, _ = cv2.Rodrigues(np.array(rvec, dtype=np.float64).reshape(3, 1))
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = R
    T[:3, 3] = tvec
    return T


def _render_charuco_view(
    spec: CharucoBoardSpec,
    K: np.ndarray,
    width: int,
    height: int,
    T_cam_board: np.ndarray,
) -> np.ndarray:
    board = create_charuco_board(spec)
    board_px_w, board_px_h = 1050, 750
    board_img = board.generateImage((board_px_w, board_px_h), marginSize=0)
    px_per_m = board_px_w / (spec.squares_x * spec.square_length_m)

    R_cb = T_cam_board[:3, :3]
    t_cb = T_cam_board[:3, 3]
    # 3x3 planar homography mapping board meter coordinates (X_b, Y_b, 1) -> pixel (u, v, 1)
    H_px_to_board = np.diag([1.0 / px_per_m, 1.0 / px_per_m, 1.0])
    H_board_to_cam_px = K @ np.column_stack([R_cb[:, 0], R_cb[:, 1], t_cb])
    H = H_board_to_cam_px @ H_px_to_board
    warped = cv2.warpPerspective(board_img, H, (width, height), borderValue=220)
    return cv2.cvtColor(warped, cv2.COLOR_GRAY2RGB)


def test_charuco_handeye_tcp_and_table_solvers() -> None:
    spec = CharucoBoardSpec()
    K = np.array([[500.0, 0.0, 320.0], [0.0, 500.0, 240.0], [0.0, 0.0, 1.0]], dtype=np.float64)

    # 1. Detect synthetic ChArUco board pose
    T_cb_gt = _se3((0.18, -0.12, 0.25), (-0.11, -0.07, 0.45))
    img = _render_charuco_view(spec, K, 640, 480, T_cb_gt)
    T_cb_est, rms_px, n_corners = detect_charuco_pose(img, K, None, spec)
    assert n_corners >= 12
    assert rms_px < 0.8
    assert np.linalg.norm(T_cb_est[:3, 3] - T_cb_gt[:3, 3]) * 1000.0 < 1.5

    # 2. Pivot TCP calibration
    tcp_gt = np.array([0.0, -0.236, 0.002], dtype=np.float64)
    world_pivot_gt = np.array([0.52, -0.18, 0.81], dtype=np.float64)
    pivot_poses = []
    for rvec in (
        (0.0, 0.0, 0.0),
        (0.35, -0.20, 0.15),
        (-0.30, 0.25, -0.25),
        (0.20, 0.35, -0.40),
        (-0.25, -0.30, 0.35),
    ):
        R_i, _ = cv2.Rodrigues(np.array(rvec, dtype=np.float64))
        t_i = world_pivot_gt - R_i @ tcp_gt
        T_i = np.eye(4, dtype=np.float64)
        T_i[:3, :3] = R_i
        T_i[:3, 3] = t_i
        pivot_poses.append(T_i)
    tcp_est, pivot_est, rms_m = solve_tcp_offset_from_pivot_touches(pivot_poses)
    assert rms_m < 1e-6
    assert np.allclose(tcp_est, tcp_gt, atol=1e-5)
    assert np.allclose(pivot_est, world_pivot_gt, atol=1e-5)

    # 3. Table ChArUco pose from 4 touched corners
    T_base_board_gt = _se3((0.0, 0.0, 0.22), (0.45, -0.15, 0.783))
    corners = board_corner_points(spec)
    corner_pts = [corners[0], corners[5], corners[18], corners[23]]
    touch_poses = []
    for pt_b in corner_pts:
        p_world = (T_base_board_gt[:3, :3] @ pt_b) + T_base_board_gt[:3, 3]
        T_flange = _se3((0.1, -0.2, 0.3), tuple((p_world - _se3((0.1, -0.2, 0.3), (0, 0, 0))[:3, :3] @ tcp_gt).tolist()))
        touch_poses.append(T_flange)
    T_bb_est, top_z, fit_rms = solve_table_board_pose_from_touches(
        touch_poses, corner_pts, tcp_gt, board_thickness_m=0.003
    )
    assert fit_rms < 1e-6
    assert top_z == pytest.approx(0.780, abs=1e-6)
    assert np.allclose(T_bb_est, T_base_board_gt, atol=1e-5)

    # 4. Eye-to-hand top camera
    T_base_cam_gt = _se3((2.1, 0.05, -1.55), (0.04, 0.0, 1.46))
    T_cb_top = np.linalg.inv(T_base_cam_gt) @ T_base_board_gt
    T_base_cam_est, spread_mm = solve_eye_to_hand_from_board(T_base_board_gt, [T_cb_top, T_cb_top])
    assert spread_mm < 1e-6
    assert np.allclose(T_base_cam_est, T_base_cam_gt, atol=1e-5)

    # 5. Eye-in-hand wrist camera across varied 6-DOF gripper poses
    T_gc_gt = _se3((-0.15, 0.02, 0.04), (0.05, -0.02, -0.08))
    T_bg_list = [
        _se3(rv, tv)
        for rv, tv in (
            ((0.4, -0.2, 0.1), (0.35, -0.25, 1.15)),
            ((-0.5, 0.4, -0.3), (0.48, -0.10, 1.10)),
            ((0.1, 0.6, -0.6), (0.40, -0.30, 1.22)),
            ((-0.3, -0.5, 0.7), (0.55, -0.18, 1.08)),
            ((0.7, 0.1, -0.4), (0.32, -0.05, 1.18)),
            ((-0.2, 0.7, 0.5), (0.52, -0.22, 1.25)),
        )
    ]
    T_cb_wrist = [np.linalg.inv(T_bg @ T_gc_gt) @ T_base_board_gt for T_bg in T_bg_list]
    T_gc_est, wrist_spread_mm = solve_eye_in_hand(T_bg_list, T_cb_wrist)
    assert wrist_spread_mm < 1.0
    assert np.linalg.norm(T_gc_est[:3, 3] - T_gc_gt[:3, 3]) * 1000.0 < 1.0
    mj = mujoco_camera_pose(T_gc_est)
    R_mj_expected = opencv_to_mujoco_rotation(T_gc_est[:3, :3])
    R_mj_roundtrip = _wxyz_to_matrix(*mj["quat_wxyz"])
    assert np.allclose(R_mj_roundtrip, R_mj_expected, atol=1e-5)


def test_eye_in_hand_first_solves_board_table_cam_high_and_touch_check() -> None:
    T_base_board_gt = _se3((0.0, 0.0, 0.12), (0.55, -0.05, 0.78))
    T_gc_left_gt = _se3((-0.12, 0.03, 0.04), (0.04, -0.03, -0.06))
    T_gc_right_gt = _se3((0.10, -0.02, 0.05), (-0.04, -0.03, -0.07))
    T_base_cam_high_gt = _se3((2.1, 0.04, -1.55), (0.10, 0.0, 1.48))

    poses = [
        _se3(rv, tv)
        for rv, tv in (
            ((0.4, -0.2, 0.1), (0.35, -0.25, 1.15)),
            ((-0.5, 0.4, -0.3), (0.48, -0.10, 1.10)),
            ((0.1, 0.6, -0.6), (0.40, -0.30, 1.22)),
            ((-0.3, -0.5, 0.7), (0.55, -0.18, 1.08)),
            ((0.7, 0.1, -0.4), (0.32, -0.05, 1.18)),
            ((-0.2, 0.7, 0.5), (0.52, -0.22, 1.25)),
        )
    ]
    T_bg_touch = _se3((math.pi / 2.0, 0.0, 0.0), (0.55, -0.05, 0.78 + 0.220))

    doc = {
        "board": {"board_thickness_m": 0.0},
        "cam_left_wrist_samples": [
            {"matrix": T_bg.tolist(), "T_cam_board": (np.linalg.inv(T_bg @ T_gc_left_gt) @ T_base_board_gt).tolist()}
            for T_bg in poses
        ],
        "cam_right_wrist_samples": [
            {"matrix": T_bg.tolist(), "T_cam_board": (np.linalg.inv(T_bg @ T_gc_right_gt) @ T_base_board_gt).tolist()}
            for T_bg in poses
        ],
        "cam_high_samples": [
            {"T_cam_board": (np.linalg.inv(T_base_cam_high_gt) @ T_base_board_gt).tolist()},
            {"T_cam_board": (np.linalg.inv(T_base_cam_high_gt) @ T_base_board_gt).tolist()},
        ],
        "table_plane_touches": {
            "right": {"matrix": T_bg_touch.tolist(), "flange_to_tip_m": 0.220},
        },
    }
    res = solve_captures_document(doc, urdf_path=URDF_PATH)
    assert res["table"]["source"] == "joint_common_board"
    assert res["table"]["top_z_m"] == pytest.approx(0.78, abs=1e-3)
    assert res["dual_arm_consistency"]["dual_arm_board_delta_m"] == pytest.approx([0.0, 0.0, 0.0], abs=1e-3)
    assert res["dual_arm_consistency"]["independent_board_gap_mm"] < 0.5
    assert res["table_touch_check"]["right"]["z_diff_mm"] == pytest.approx(0.0, abs=1.0)
    assert np.allclose(np.asarray(res["cam_high"]["T_base_cam_cv"]), T_base_cam_high_gt, atol=2e-3)
    assert res["validation"]["passed"] is True
    for side_cam in ("cam_left_wrist", "cam_right_wrist"):
        assert res[side_cam]["reproj_640x480_in_sample"]["max_px"] < 0.1
        assert res[side_cam]["reproj_640x480_holdout_interleaved"]["max_px"] < 0.1
        assert res[side_cam]["reproj_640x480_holdout_contiguous"]["max_px"] < 0.1


def test_joint_common_board_flags_large_dual_arm_conflict() -> None:
    T_board_left = _se3((0.0, 0.0, 0.10), (0.55, 0.00, 0.78))
    T_board_right = _se3((0.0, 0.0, 0.10), (0.55, 0.020, 0.78))  # 20 mm Y discrepancy
    T_gc_left = _se3((-0.12, 0.03, 0.04), (0.04, -0.03, -0.06))
    T_gc_right = _se3((0.10, -0.02, 0.05), (-0.04, -0.03, -0.07))

    poses = [
        _se3(rv, tv)
        for rv, tv in (
            ((0.4, -0.2, 0.1), (0.35, -0.25, 1.15)),
            ((-0.5, 0.4, -0.3), (0.48, -0.10, 1.10)),
            ((0.1, 0.6, -0.6), (0.40, -0.30, 1.22)),
            ((-0.3, -0.5, 0.7), (0.55, -0.18, 1.08)),
            ((0.7, 0.1, -0.4), (0.32, -0.05, 1.18)),
            ((-0.2, 0.7, 0.5), (0.52, -0.22, 1.25)),
            ((0.5, 0.3, 0.2), (0.42, -0.15, 1.12)),
            ((-0.4, -0.2, -0.5), (0.50, -0.28, 1.20)),
            ((0.2, -0.6, 0.3), (0.38, -0.08, 1.16)),
        )
    ]
    doc = {
        "board": {"board_thickness_m": 0.0},
        "cam_left_wrist_samples": [
            {"matrix": T_bg.tolist(), "T_cam_board": (np.linalg.inv(T_bg @ T_gc_left) @ T_board_left).tolist()}
            for T_bg in poses
        ],
        "cam_right_wrist_samples": [
            {"matrix": T_bg.tolist(), "T_cam_board": (np.linalg.inv(T_bg @ T_gc_right) @ T_board_right).tolist()}
            for T_bg in poses
        ],
    }
    res = solve_captures_document(doc, urdf_path=URDF_PATH)
    assert res["dual_arm_consistency"]["independent_board_gap_mm"] == pytest.approx(20.0, abs=0.5)
    assert res["validation"]["passed"] is False
    assert any("dual_arm_consistency" in msg for msg in res["validation"]["failures"])


def test_two_step_offline_video_and_motion_session_extraction_and_solve(tmp_path: Path) -> None:
    spec = CharucoBoardSpec(board_thickness_m=0.0)
    chain = UrdfArmChain(URDF_PATH)

    # Known ground truth board + cameras in URDF base frame (matching real Marvin tabletop workspace)
    T_board_gt = _se3((math.pi, 0.0, 0.02), (0.635, 0.130, 0.726))
    T_gc_left_gt = np.eye(4, dtype=np.float64)
    T_gc_left_gt[:3, :3] = np.array(
        [[-1.0, 0.0, 0.0], [0.0, 0.5, -math.sqrt(0.75)], [0.0, -math.sqrt(0.75), -0.5]],
        dtype=np.float64,
    )
    T_gc_left_gt[:3, 3] = [0.005, -0.120, 0.085]

    T_gc_right_gt = np.eye(4, dtype=np.float64)
    T_gc_right_gt[:3, :3] = np.array(
        [[1.0, 0.0, 0.0], [0.0, 0.5, -math.sqrt(0.75)], [0.0, math.sqrt(0.75), 0.5]],
        dtype=np.float64,
    )
    T_gc_right_gt[:3, 3] = [-0.004, -0.115, -0.085]

    K_wrist = np.array([[400.0, 0.0, 320.0], [0.0, 400.0, 240.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    K_high = np.array([[900.0, 0.0, 640.0], [0.0, 900.0, 360.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    D_zero = [0.0, 0.0, 0.0, 0.0, 0.0]

    # Aim cam_high directly at board center from chest mount
    board_center_w = (T_board_gt @ np.array([0.105, 0.075, 0.0, 1.0]))[:3]
    cam_pos = np.array([0.10, 0.02, 1.22])
    z_cam = board_center_w - cam_pos
    z_cam /= np.linalg.norm(z_cam)
    x_cam = np.cross(z_cam, np.array([0.0, 0.0, 1.0]))
    x_cam /= np.linalg.norm(x_cam)
    y_cam = np.cross(z_cam, x_cam)
    T_bc_high_gt = np.eye(4, dtype=np.float64)
    T_bc_high_gt[:3, :3] = np.column_stack([x_cam, y_cam, z_cam])
    T_bc_high_gt[:3, 3] = cam_pos

    # 9 diverse URDF joint poses per arm looking at the tabletop board
    qs_left = [
        [-166.0, 48.0, 149.0, -87.0, 27.0, -43.0, -72.0],
        [-164.0, 47.0, 133.0, -82.0, 23.0, -20.0, -80.0],
        [-165.0, 37.0, 145.0, -83.0, 24.0, -49.0, -61.0],
        [-166.0, 38.0, 148.0, -70.0, 2.0, -32.0, -66.0],
        [-165.0, 42.0, 140.0, -67.0, 10.0, -49.0, -66.0],
        [-163.0, 48.0, 139.0, -41.0, -4.0, -51.0, -72.0],
        [-164.0, 41.0, 130.0, -52.0, -9.0, -9.0, -81.0],
        [-164.0, 43.0, 126.0, -76.0, 7.0, 10.0, -82.0],
        [-162.0, 44.0, 135.0, -86.0, 17.0, 13.0, -82.0],
    ]
    qs_right = [
        [30.0, -18.0, -21.0, -91.0, -31.0, -48.0, 11.0],
        [31.0, -37.0, -17.0, -87.0, -31.0, -49.0, 21.0],
        [33.0, -36.0, -18.0, -88.0, -4.0, -48.0, 38.0],
        [35.0, -68.0, -32.0, -57.0, -1.0, -48.0, 31.0],
        [37.0, -69.0, -25.0, -59.0, 30.0, -20.0, 65.0],
        [38.0, -69.0, -24.0, -58.0, 44.0, -3.0, 67.0],
        [18.0, -67.0, -28.0, -39.0, 40.0, -48.0, 57.0],
        [16.0, -72.0, -45.0, -25.0, 81.0, -15.0, 65.0],
        [26.0, -79.0, -50.0, -23.0, 69.0, -11.0, 76.0],
    ]
    q_l0, q_r0 = qs_left[0], qs_right[0]

    session_dir = tmp_path / "session"
    session_dir.mkdir(parents=True, exist_ok=True)

    def write_wrist_segment(side: str, qs: list[list[float]], T_gc: np.ndarray) -> dict[str, Any]:
        cam_name = f"cam_{side}_wrist"
        prefix = "L" if side == "left" else "R"
        j_names = arm_joint_names(side)
        video_path = session_dir / f"{cam_name}.avi"
        frames_path = session_dir / f"{cam_name}_frames.jsonl"
        motion_path = session_dir / f"motion_{side}.jsonl"
        writer = cv2.VideoWriter(str(video_path), cv2.VideoWriter_fourcc(*"MJPG"), 10.0, (640, 480))
        assert writer.isOpened()

        frame_rows: list[str] = []
        motion_rows: list[str] = []
        t = 100.0
        f_idx = 0
        dt_f = 0.1
        for k, q in enumerate(qs):
            # 1) Moving ramp between poses (should be rejected by offline stillness filter!)
            if k > 0:
                q_prev = qs[k - 1]
                for step in range(3):
                    alpha = (step + 1) / 4.0
                    q_mid = [(1.0 - alpha) * a + alpha * b for a, b in zip(q_prev, q, strict=True)]
                    motion_rows.append(json.dumps({"t_mid_s": round(t, 4), f"{side}_deg": q_mid}))
                    # Write blank frame during motion to verify it is never picked
                    writer.write(np.full((480, 640, 3), 120, dtype=np.uint8))
                    frame_rows.append(json.dumps({"frame_idx": f_idx, "t_mono_s": round(t, 4)}))
                    f_idx += 1
                    t += dt_f
            # 2) Stationary plateau (9 frames = 0.8 s at 10 Hz)
            T_bg = chain.forward_kinematics(
                f"Arm_{prefix}_gripper_base",
                {n: math.radians(v) for n, v in zip(j_names, q, strict=True)},
            )
            T_cb = np.linalg.inv(T_bg @ T_gc) @ T_board_gt
            rgb = _render_charuco_view(spec, K_wrist, 640, 480, T_cb)
            bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
            for _ in range(9):
                motion_rows.append(json.dumps({"t_mid_s": round(t - 0.02, 4), f"{side}_deg": q}))
                motion_rows.append(json.dumps({"t_mid_s": round(t + 0.02, 4), f"{side}_deg": q}))
                writer.write(bgr)
                frame_rows.append(json.dumps({"frame_idx": f_idx, "t_mono_s": round(t, 4)}))
                f_idx += 1
                t += dt_f
        writer.release()
        frames_path.write_text("\n".join(frame_rows) + "\n", encoding="utf-8")
        motion_path.write_text("\n".join(motion_rows) + "\n", encoding="utf-8")
        return {
            "cameras": {cam_name: {"video": video_path.name, "frames_jsonl": frames_path.name, "frame_count": f_idx}},
            "motion_jsonl": motion_path.name,
            "motion_sample_count": len(motion_rows),
        }

    # Write cam_high video (6 frames)
    high_vid = session_dir / "cam_high.avi"
    high_frames = session_dir / "cam_high_frames.jsonl"
    hw = cv2.VideoWriter(str(high_vid), cv2.VideoWriter_fourcc(*"MJPG"), 10.0, (1280, 720))
    assert hw.isOpened()
    T_cb_high = np.linalg.inv(T_bc_high_gt) @ T_board_gt
    high_bgr = cv2.cvtColor(_render_charuco_view(spec, K_high, 1280, 720, T_cb_high), cv2.COLOR_RGB2BGR)
    h_rows = []
    for i in range(6):
        hw.write(high_bgr)
        h_rows.append(json.dumps({"frame_idx": i, "t_mono_s": round(10.0 + i * 0.1, 4)}))
    hw.release()
    high_frames.write_text("\n".join(h_rows) + "\n", encoding="utf-8")

    seg_left = write_wrist_segment("left", qs_left, T_gc_left_gt)
    seg_right = write_wrist_segment("right", qs_right, T_gc_right_gt)

    # Write a physical common-point touch pair (same physical point under URDF FK -> ~0 mm delta)
    touch_path = session_dir / "touch_common.jsonl"
    touch_path.write_text(
        json.dumps({"pair_index": 1, "flange_to_tip_m": 0.244, "left_joints_deg": q_l0, "right_joints_deg": q_r0}) + "\n",
        encoding="utf-8",
    )

    session_doc = {
        "format_version": 2,
        "board": {
            "squares_x": spec.squares_x,
            "squares_y": spec.squares_y,
            "square_length_m": spec.square_length_m,
            "marker_length_m": spec.marker_length_m,
            "dictionary_name": spec.dictionary_name,
            "board_thickness_m": spec.board_thickness_m,
        },
        "cameras": {
            "cam_high": {
                "width": 1280,
                "height": 720,
                "fps": 10,
                "camera_matrix": K_high.tolist(),
                "distortion_coefficients": D_zero,
                "eval_remap": {"target_width": 320, "target_height": 240, "target_fovy_deg": 42.0},
            },
            "cam_left_wrist": {
                "width": 640,
                "height": 480,
                "fps": 10,
                "camera_matrix": K_wrist.tolist(),
                "distortion_coefficients": D_zero,
                "eval_remap": {"target_width": 320, "target_height": 240, "target_fovy_deg": 60.0},
            },
            "cam_right_wrist": {
                "width": 640,
                "height": 480,
                "fps": 10,
                "camera_matrix": K_wrist.tolist(),
                "distortion_coefficients": D_zero,
                "eval_remap": {"target_width": 320, "target_height": 240, "target_fovy_deg": 60.0},
            },
        },
        "segments": {
            "high": {"cameras": {"cam_high": {"video": high_vid.name, "frames_jsonl": high_frames.name, "frame_count": 6}}},
            "left": seg_left,
            "right": seg_right,
            "touch_common": {"file": touch_path.name, "pair_count": 1, "flange_to_tip_m": 0.244},
        },
    }
    (session_dir / "session.json").write_text(json.dumps(session_doc, indent=2), encoding="utf-8")

    res = solve_session(
        session_dir,
        urdf_path=URDF_PATH,
        settle_window_s=0.5,
        max_settle_ptp_deg=0.15,
        min_corners=12,
        min_pos_m=0.01,
        min_rot_deg=3.0,
    )
    assert (session_dir / "extracted_captures.json").is_file()
    assert res["validation"]["passed"] is True
    assert res["cam_left_wrist"]["sample_count"] == len(qs_left)
    assert res["cam_right_wrist"]["sample_count"] == len(qs_right)
    assert res["cam_left_wrist"]["reproj_320x240_in_sample"]["pixel_source"] == "detected_corners"
    assert res["cam_right_wrist"]["reproj_320x240_in_sample"]["pixel_source"] == "detected_corners"
    assert res["cam_high"]["reproj_320x240_in_sample"]["pixel_source"] == "detected_corners"
    assert res["cam_left_wrist"]["reproj_320x240_holdout_interleaved"]["max_px"] < 1.5
    assert res["cam_right_wrist"]["reproj_320x240_holdout_contiguous"]["max_px"] < 1.5
    assert res["dual_arm_consistency"]["independent_board_gap_mm"] < 5.0
    assert "common_point_touch_check" in res
    assert np.linalg.norm(np.asarray(res["cam_left_wrist"]["T_gripper_cam_cv"])[:3, 3] - T_gc_left_gt[:3, 3]) < 0.003
    assert np.linalg.norm(np.asarray(res["cam_right_wrist"]["T_gripper_cam_cv"])[:3, 3] - T_gc_right_gt[:3, 3]) < 0.003
    assert np.linalg.norm(np.asarray(res["cam_high"]["T_base_cam_cv"])[:3, 3] - T_bc_high_gt[:3, 3]) < 0.005


def test_solve_captures_document_fails_when_no_camera_calibrated() -> None:
    res = solve_captures_document(
        {"board": {"squares_x": 7, "squares_y": 5, "square_length_m": 0.03, "marker_length_m": 0.022}},
        urdf_path=URDF_PATH,
    )
    assert res["validation"]["passed"] is False
    assert any("no calibration cameras solved" in msg for msg in res["validation"]["failures"])


def test_excitation_180deg_cli_mutual_exclusion_and_session_board_guard(tmp_path: Path) -> None:
    T0 = np.eye(4, dtype=np.float64)
    T180 = np.diag([-1.0, -1.0, 1.0, 1.0])
    T90 = np.array([[0.0, 0.0, 1.0, 0.1], [0.0, 1.0, 0.0, 0.0], [-1.0, 0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0]])
    T90x = np.array([[1.0, 0.0, 0.0, 0.0], [0.0, 0.0, -1.0, 0.1], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0]])
    T_cb = np.eye(4, dtype=np.float64)
    T_cb[2, 3] = 0.5
    metrics = _compute_excitation_metrics([T0, T180, T90, T90x], [{"T_cam_board": T_cb.tolist()} for _ in range(4)])
    assert all(math.isfinite(v) for v in metrics["rotvec_singular_values_rad"])
    assert math.isfinite(metrics["rot_condition_ratio"])

    with pytest.raises(SystemExit):
        handeye_main(["--record", "high", "--solve-session", str(tmp_path)])

    spec_a = CharucoBoardSpec(board_thickness_m=0.0)
    spec_b = CharucoBoardSpec(board_thickness_m=0.003)
    doc = _load_or_init_session(tmp_path, spec_a)
    _save_session(tmp_path, doc)
    assert _load_or_init_session(tmp_path, spec_a)["board"] == doc["board"]
    with pytest.raises(ValueError, match="does not match"):
        _load_or_init_session(tmp_path, spec_b)


def test_sysid_identifies_delay_step_clamp_and_gripper_deadband() -> None:
    dt = 0.02
    n = 150
    t = np.arange(n, dtype=np.float64) * dt
    q_cmd = np.zeros((n, 7), dtype=np.float64)
    # Sine wave with a brief fast step in joint 0 + sine in joint 5 & 6
    q_cmd[:, 0] = 0.20 * np.sin(2.0 * math.pi * 0.4 * t)
    q_cmd[60:, 0] += 0.30
    q_cmd[:, 5] = 0.10 * np.sin(2.0 * math.pi * 0.5 * t)

    # Simulate exact 2-step delay + 0.04 rad/step clamp
    q_fdb = np.zeros_like(q_cmd)
    queue = [q_cmd[0].copy() for _ in range(2)]
    cur = q_cmd[0].copy()
    for i in range(n):
        delayed = queue.pop(0)
        queue.append(q_cmd[i].copy())
        delta = np.clip(delayed - cur, -0.04, 0.04)
        cur = cur + delta
        q_fdb[i] = cur

    # Gripper with 3-step delay + 0.0004 m deadband
    g_cmd = np.full(n, 0.060, dtype=np.float64)
    g_cmd[20:40] = 0.0602  # within 0.0004 deadband -> should stay at 0.060
    g_cmd[40:65] = 0.0608  # 0.6/0.8 mm move -> clears deadband
    g_cmd[65:105] = 0.055  # 5.8 mm move -> should move after 3 steps
    g_cmd[105:] = 0.075    # 20 mm move -> should move after 3 steps
    g_fdb = np.full(n, 0.060, dtype=np.float64)
    g_queue = [0.060, 0.060, 0.060]
    latched = 0.060
    for i in range(n):
        g_queue.append(float(g_cmd[i]))
        delayed_g = g_queue.pop(0)
        if abs(delayed_g - latched) >= 0.0004:
            latched = delayed_g
        g_fdb[i] = latched

    res = fit_servo_dynamics(
        t,
        q_cmd,
        q_fdb,
        control_dt_s=dt,
        gripper_timestamps_s=t,
        g_cmd_m=g_cmd,
        g_fdb_m=g_fdb,
    )
    assert res.arm_delay_steps == 2
    assert res.gripper_delay_steps == 3
    assert 0.0002 <= res.gripper_deadband_m <= 0.0006
    assert res.max_joint_step_rad == pytest.approx(0.04, abs=0.008)
    assert "arm_delay_steps: 2" in res.servo_dynamics_yaml
