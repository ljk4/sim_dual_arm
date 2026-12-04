"""ChArUco hand-eye, table-plane, and TCP calibration with two-step offline solving."""
from __future__ import annotations

import argparse
import json
import math
import zlib
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any, Mapping, Sequence

import cv2
import numpy as np

from robot_backend_hardware.common.camera.remap import build_pinhole_matrix
from robot_backend_hardware.tianji.calibration.fk_reconcile import (
    DEFAULT_URDF_PATH,
    UrdfArmChain,
    _geodesic_angle_deg,
    arm_joint_names,
)


DEFAULT_SESSION_DIR = Path("/data/_system/debug/tianji_calibration/session")
DEFAULT_OUTPUT_PATH = Path("/data/_system/debug/tianji_calibration/handeye_result.json")
DEFAULT_MAX_REPROJ_PX = 3.0
DEFAULT_DUAL_ARM_WARN_MM = 8.0
DEFAULT_DUAL_ARM_FAIL_MM = 12.0

_ARUCO_DICTS = {
    "DICT_4X4_50": cv2.aruco.DICT_4X4_50,
    "DICT_4X4_100": cv2.aruco.DICT_4X4_100,
    "DICT_5X5_50": cv2.aruco.DICT_5X5_50,
    "DICT_5X5_100": cv2.aruco.DICT_5X5_100,
    "DICT_5X5_250": cv2.aruco.DICT_5X5_250,
    "DICT_6X6_250": cv2.aruco.DICT_6X6_250,
}


@dataclass(frozen=True)
class CharucoBoardSpec:
    """Physical geometry and dictionary of a printed ChArUco calibration board."""

    squares_x: int = 7
    squares_y: int = 5
    square_length_m: float = 0.030
    marker_length_m: float = 0.022
    dictionary_name: str = "DICT_5X5_100"
    board_thickness_m: float = 0.003


def create_charuco_board(spec: CharucoBoardSpec) -> cv2.aruco.CharucoBoard:
    if spec.dictionary_name not in _ARUCO_DICTS:
        raise ValueError(f"Unsupported ArUco dictionary: {spec.dictionary_name}")
    dictionary = cv2.aruco.getPredefinedDictionary(_ARUCO_DICTS[spec.dictionary_name])
    return cv2.aruco.CharucoBoard(
        (int(spec.squares_x), int(spec.squares_y)),
        float(spec.square_length_m),
        float(spec.marker_length_m),
        dictionary,
    )


def board_corner_points(spec: CharucoBoardSpec) -> np.ndarray:
    """Return all inner ChArUco corner 3D coordinates (N, 3) in board frame."""
    board = create_charuco_board(spec)
    return np.asarray(board.getChessboardCorners(), dtype=np.float64).reshape(-1, 3)


def generate_board_image(
    spec: CharucoBoardSpec,
    output_path: str | Path,
    *,
    pixels_per_meter: int = 4000,
    margin_px: int = 40,
) -> Path:
    """Render a printable ChArUco board PNG at exact square/marker aspect ratio."""
    board = create_charuco_board(spec)
    width_px = max(200, int(round(spec.squares_x * spec.square_length_m * pixels_per_meter)))
    height_px = max(200, int(round(spec.squares_y * spec.square_length_m * pixels_per_meter)))
    img = board.generateImage((width_px, height_px), marginSize=margin_px)
    dest = Path(output_path)
    dest.parent.mkdir(parents=True, exist_ok=True)
    if not cv2.imwrite(str(dest), img):
        raise OSError(f"Failed to write ChArUco image to {dest}")
    return dest


def generate_board_pdf(
    spec: CharucoBoardSpec,
    output_path: str | Path,
    *,
    px_per_mm: int = 8,
) -> Path:
    """Render a 1:1 true-scale A4 landscape PDF with corner IDs and a 100 mm scale bar."""
    page_w_mm, page_h_mm = 297.0, 210.0
    board_w_mm = spec.squares_x * spec.square_length_m * 1000.0
    board_h_mm = spec.squares_y * spec.square_length_m * 1000.0
    if board_w_mm > page_w_mm - 20.0 or board_h_mm > page_h_mm - 24.0:
        raise ValueError(
            f"Board {board_w_mm:.1f}x{board_h_mm:.1f}mm exceeds A4 landscape printable area"
        )

    page_w_px = int(round(page_w_mm * px_per_mm))
    page_h_px = int(round(page_h_mm * px_per_mm))
    board_w_px = int(round(board_w_mm * px_per_mm))
    board_h_px = int(round(board_h_mm * px_per_mm))
    x0 = (page_w_px - board_w_px) // 2
    y0 = (page_h_px - board_h_px) // 2

    canvas = np.full((page_h_px, page_w_px), 255, dtype=np.uint8)
    board = create_charuco_board(spec)
    board_img = board.generateImage((board_w_px, board_h_px), marginSize=0)
    canvas[y0 : y0 + board_h_px, x0 : x0 + board_w_px] = board_img

    sq_px = int(round(spec.square_length_m * 1000.0 * px_per_mm))
    inner_x = spec.squares_x - 1
    inner_y = spec.squares_y - 1
    tl_id = 0
    tr_id = inner_x - 1
    bl_id = (inner_y - 1) * inner_x
    br_id = inner_y * inner_x - 1

    header = (
        f"ChArUco {spec.squares_x}x{spec.squares_y} | {spec.dictionary_name} | "
        f"sq={spec.square_length_m*1000:.1f}mm | mk={spec.marker_length_m*1000:.1f}mm | "
        f"PRINT 100% ACTUAL SIZE (NO SCALING)"
    )
    cv2.putText(
        canvas, header, (max(20, x0 - 40), max(60, y0 - 60)),
        cv2.FONT_HERSHEY_SIMPLEX, 1.05, 0, 2, cv2.LINE_AA,
    )

    for label, cy, tx in (
        (f"ID {tl_id}", y0 + sq_px, max(20, x0 - 240)),
        (f"ID {bl_id}", y0 + inner_y * sq_px, max(20, x0 - 240)),
        (f"ID {tr_id}", y0 + sq_px, min(page_w_px - 220, x0 + board_w_px + 24)),
        (f"ID {br_id}", y0 + inner_y * sq_px, min(page_w_px - 220, x0 + board_w_px + 24)),
    ):
        cv2.putText(canvas, label, (tx, cy + 12), cv2.FONT_HERSHEY_SIMPLEX, 1.0, 0, 2, cv2.LINE_AA)
        edge_x = x0 - 8 if tx < x0 else x0 + board_w_px + 8
        cv2.line(canvas, (tx + (140 if tx < x0 else -8), cy), (edge_x, cy), 0, 2)

    bar_px = int(round(100.0 * px_per_mm))
    bar_x0 = (page_w_px - bar_px) // 2
    bar_y = min(page_h_px - 70, y0 + board_h_px + 90)
    cv2.line(canvas, (bar_x0, bar_y), (bar_x0 + bar_px, bar_y), 0, 4)
    cv2.line(canvas, (bar_x0, bar_y - 16), (bar_x0, bar_y + 16), 0, 4)
    cv2.line(canvas, (bar_x0 + bar_px, bar_y - 16), (bar_x0 + bar_px, bar_y + 16), 0, 4)
    cv2.putText(
        canvas, "100.0 mm scale check", (bar_x0 + bar_px // 2 - 190, bar_y + 42),
        cv2.FONT_HERSHEY_SIMPLEX, 0.95, 0, 2, cv2.LINE_AA,
    )

    pt_w = page_w_mm * 72.0 / 25.4
    pt_h = page_h_mm * 72.0 / 25.4
    img_stream = zlib.compress(canvas.tobytes(), level=6)
    content = f"q {pt_w:.2f} 0 0 {pt_h:.2f} 0 0 cm /Im0 Do Q\n".encode("ascii")

    objects = [
        b"1 0 obj << /Type /Catalog /Pages 2 0 R >> endobj\n",
        b"2 0 obj << /Type /Pages /Kids [3 0 R] /Count 1 >> endobj\n",
        (
            f"3 0 obj << /Type /Page /Parent 2 0 R /MediaBox [0 0 {pt_w:.2f} {pt_h:.2f}] "
            f"/Resources << /XObject << /Im0 4 0 R >> >> /Contents 5 0 R >> endobj\n"
        ).encode("ascii"),
        (
            f"4 0 obj << /Type /XObject /Subtype /Image /Width {page_w_px} /Height {page_h_px} "
            f"/ColorSpace /DeviceGray /BitsPerComponent 8 /Filter /FlateDecode "
            f"/Length {len(img_stream)} >> stream\n"
        ).encode("ascii") + img_stream + b"\nendstream endobj\n",
        (
            f"5 0 obj << /Length {len(content)} >> stream\n"
        ).encode("ascii") + content + b"endstream endobj\n",
    ]
    buf = bytearray(b"%PDF-1.4\n%\xe2\xe3\xcf\xd3\n")
    offsets = [0]
    for obj in objects:
        offsets.append(len(buf))
        buf.extend(obj)
    xref_pos = len(buf)
    buf.extend(f"xref\n0 {len(objects) + 1}\n0000000000 65535 f \n".encode("ascii"))
    for off in offsets[1:]:
        buf.extend(f"{off:010d} 00000 n \n".encode("ascii"))
    buf.extend(
        f"trailer << /Size {len(objects) + 1} /Root 1 0 R >>\nstartxref\n{xref_pos}\n%%EOF\n".encode("ascii")
    )
    dest = Path(output_path)
    dest.parent.mkdir(parents=True, exist_ok=True)
    dest.write_bytes(bytes(buf))
    return dest


def opencv_to_mujoco_rotation(R_parent_cam_cv: np.ndarray) -> np.ndarray:
    """Convert OpenCV camera (+X right, +Y down, +Z forward) to MuJoCo (+X right, +Y up, -Z forward)."""
    R_cv = np.asarray(R_parent_cam_cv, dtype=np.float64)
    if R_cv.shape != (3, 3):
        raise ValueError(f"Expected 3x3 rotation matrix, got {R_cv.shape}")
    return R_cv @ np.diag([1.0, -1.0, -1.0])


def rotation_matrix_to_wxyz_quat(R: np.ndarray) -> tuple[float, float, float, float]:
    """Convert a 3x3 proper rotation matrix into a normalized (w, x, y, z) MuJoCo quaternion."""
    m = np.asarray(R, dtype=np.float64)
    if m.shape != (3, 3):
        raise ValueError(f"Expected 3x3 rotation matrix, got {m.shape}")
    trace = float(np.trace(m))
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * s
        x = (m[2, 1] - m[1, 2]) / s
        y = (m[0, 2] - m[2, 0]) / s
        z = (m[1, 0] - m[0, 1]) / s
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2.0
        w = (m[2, 1] - m[1, 2]) / s
        x = 0.25 * s
        y = (m[0, 1] + m[1, 0]) / s
        z = (m[0, 2] + m[2, 0]) / s
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2.0
        w = (m[0, 2] - m[2, 0]) / s
        x = (m[0, 1] + m[1, 0]) / s
        y = 0.25 * s
        z = (m[1, 2] + m[2, 1]) / s
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2.0
        w = (m[1, 0] - m[0, 1]) / s
        x = (m[0, 2] + m[2, 0]) / s
        y = (m[1, 2] + m[2, 1]) / s
        z = 0.25 * s
    q = np.array([w, x, y, z], dtype=np.float64)
    q /= np.linalg.norm(q)
    if q[0] < 0.0:
        q = -q
    return tuple(float(v) for v in q.tolist())  # type: ignore[return-value]


def mujoco_camera_pose(T_parent_cam_cv: np.ndarray) -> dict[str, list[float]]:
    """Convert T_{parent <- cam_cv} into MuJoCo YAML pos + wxyz quaternion."""
    T = np.asarray(T_parent_cam_cv, dtype=np.float64)
    R_mj = opencv_to_mujoco_rotation(T[:3, :3])
    return {
        "pos": [round(float(v), 6) for v in T[:3, 3].tolist()],
        "quat_wxyz": [round(float(v), 6) for v in rotation_matrix_to_wxyz_quat(R_mj)],
    }


def _project_so3(R: np.ndarray) -> np.ndarray:
    U, _, Vt = np.linalg.svd(R)
    S = np.eye(3, dtype=np.float64)
    if np.linalg.det(U @ Vt) < 0.0:
        S[2, 2] = -1.0
    return U @ S @ Vt


def _skew(v: np.ndarray) -> np.ndarray:
    return np.array(
        [[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]],
        dtype=np.float64,
    )


def _so3_exp(w: np.ndarray) -> np.ndarray:
    theta = float(np.linalg.norm(w))
    if theta < 1e-12:
        return np.eye(3, dtype=np.float64) + _skew(w)
    K = _skew(w / theta)
    return np.eye(3, dtype=np.float64) + math.sin(theta) * K + (1.0 - math.cos(theta)) * (K @ K)


def _apply_se3_delta(T: np.ndarray, delta: np.ndarray) -> np.ndarray:
    """Apply tangent increment [dt(3), dw(3)] to a 4x4 SE(3) matrix."""
    out = T.copy()
    out[:3, :3] = _so3_exp(delta[3:6]) @ T[:3, :3]
    out[:3, 3] = T[:3, 3] + delta[:3]
    return out


def _average_transforms(transforms: Sequence[np.ndarray]) -> tuple[np.ndarray, float]:
    """Average SE(3) transforms cleanly and return (mean_T, pos_rms_spread_mm)."""
    if not transforms:
        raise ValueError("Cannot average empty transform sequence")
    mats = [np.asarray(T, dtype=np.float64) for T in transforms]
    t_mean = np.mean([T[:3, 3] for T in mats], axis=0)
    R_sum = np.sum([T[:3, :3] for T in mats], axis=0)
    R_mean = _project_so3(R_sum)
    T_mean = np.eye(4, dtype=np.float64)
    T_mean[:3, :3] = R_mean
    T_mean[:3, 3] = t_mean
    spread_mm = float(np.sqrt(np.mean([np.sum((T[:3, 3] - t_mean) ** 2) for T in mats])) * 1000.0)
    return T_mean, spread_mm


def create_charuco_detector(spec: CharucoBoardSpec) -> tuple[cv2.aruco.CharucoBoard, cv2.aruco.CharucoDetector]:
    """Create the OpenCV ChArUco board and subpixel detector for a board spec."""
    board = create_charuco_board(spec)
    det_params = cv2.aruco.DetectorParameters()
    det_params.minMarkerPerimeterRate = 0.01
    det_params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    return board, cv2.aruco.CharucoDetector(board, detectorParams=det_params)


def solve_charuco_pnp(
    board: cv2.aruco.CharucoBoard,
    charuco_corners: np.ndarray,
    charuco_ids: np.ndarray,
    camera_matrix: np.ndarray | Sequence[Sequence[float]],
    dist_coeffs: np.ndarray | Sequence[float] | None,
) -> dict[str, Any]:
    """Solve board PnP from already-detected ChArUco corners and return pose + raw corner pixels."""
    obj_points, img_points = board.matchImagePoints(charuco_corners, charuco_ids)
    K = np.asarray(camera_matrix, dtype=np.float64)
    dist = np.zeros(5, dtype=np.float64) if dist_coeffs is None else np.asarray(dist_coeffs, dtype=np.float64)
    ok, rvec, tvec = cv2.solvePnP(obj_points, img_points, K, dist, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        raise RuntimeError("cv2.solvePnP failed on ChArUco corners")

    projected, _ = cv2.projectPoints(obj_points, rvec, tvec, K, dist)
    rms_px = float(np.sqrt(np.mean(np.sum((projected.reshape(-1, 2) - img_points.reshape(-1, 2)) ** 2, axis=1))))

    R, _ = cv2.Rodrigues(rvec)
    T_cam_board = np.eye(4, dtype=np.float64)
    T_cam_board[:3, :3] = R
    T_cam_board[:3, 3] = tvec.reshape(3)
    ids_flat = [int(v) for v in np.asarray(charuco_ids).reshape(-1).tolist()]
    pts_2d = np.asarray(charuco_corners, dtype=np.float64).reshape(-1, 2)
    return {
        "T_cam_board": T_cam_board,
        "reproj_rms_px": rms_px,
        "n_corners": len(ids_flat),
        "corner_ids": ids_flat,
        "corners_px": [[round(float(u), 4), round(float(v), 4)] for u, v in pts_2d.tolist()],
    }


def detect_charuco_corners(
    image_rgb: np.ndarray,
    camera_matrix: np.ndarray | Sequence[Sequence[float]],
    dist_coeffs: np.ndarray | Sequence[float] | None,
    spec: CharucoBoardSpec,
    *,
    min_corners: int = 6,
) -> dict[str, Any]:
    """Detect ChArUco corners and solve PnP, returning pose plus raw detected corner pixels."""
    board, detector = create_charuco_detector(spec)
    gray = cv2.cvtColor(image_rgb, cv2.COLOR_RGB2GRAY) if image_rgb.ndim == 3 else image_rgb
    charuco_corners, charuco_ids, _, _ = detector.detectBoard(gray)
    if charuco_corners is None or charuco_ids is None or len(charuco_ids) < min_corners:
        count = 0 if charuco_ids is None else len(charuco_ids)
        raise ValueError(f"Detected only {count} ChArUco corners (need >= {min_corners})")
    return solve_charuco_pnp(board, charuco_corners, charuco_ids, camera_matrix, dist_coeffs)


def detect_charuco_pose(
    image_rgb: np.ndarray,
    camera_matrix: np.ndarray | Sequence[Sequence[float]],
    dist_coeffs: np.ndarray | Sequence[float] | None,
    spec: CharucoBoardSpec,
    *,
    min_corners: int = 6,
) -> tuple[np.ndarray, float, int]:
    """Detect a ChArUco board in an RGB/grayscale image and return (T_cam_board, reproj_rms_px, n_corners)."""
    det = detect_charuco_corners(image_rgb, camera_matrix, dist_coeffs, spec, min_corners=min_corners)
    return det["T_cam_board"], float(det["reproj_rms_px"]), int(det["n_corners"])


def solve_tcp_offset_from_pivot_touches(
    flange_poses_base: Sequence[np.ndarray],
) -> tuple[np.ndarray, np.ndarray, float]:
    """Solve flange-local TCP offset by pivoting around a fixed world contact point."""
    if len(flange_poses_base) < 4:
        raise ValueError(f"Pivot TCP solve needs >= 4 diverse orientations, got {len(flange_poses_base)}")
    rows_A: list[np.ndarray] = []
    rows_b: list[np.ndarray] = []
    for T in flange_poses_base:
        mat = np.asarray(T, dtype=np.float64)
        rows_A.append(np.hstack([mat[:3, :3], -np.eye(3, dtype=np.float64)]))
        rows_b.append(-mat[:3, 3])
    A = np.vstack(rows_A)
    b = np.concatenate(rows_b)
    sol, _, _, _ = np.linalg.lstsq(A, b, rcond=None)
    p_tcp_flange = sol[:3]
    p_world = sol[3:6]
    residual = A @ sol - b
    rms_m = float(np.sqrt(np.mean(np.sum(residual.reshape(-1, 3) ** 2, axis=1))))
    return p_tcp_flange, p_world, rms_m


def solve_table_board_pose_from_touches(
    touch_flange_poses_base: Sequence[np.ndarray],
    board_points_m: Sequence[Sequence[float]],
    tcp_offset_flange_m: Sequence[float] | np.ndarray,
    *,
    board_thickness_m: float = 0.003,
) -> tuple[np.ndarray, float, float]:
    """Kabsch rigid alignment from robot touch poses to ChArUco board points."""
    if len(touch_flange_poses_base) < 3 or len(touch_flange_poses_base) != len(board_points_m):
        raise ValueError("Need >= 3 matching touch poses and board points")
    tcp = np.asarray(tcp_offset_flange_m, dtype=np.float64).reshape(3)
    pts_base = np.array(
        [np.asarray(T, dtype=np.float64)[:3, :3] @ tcp + np.asarray(T, dtype=np.float64)[:3, 3] for T in touch_flange_poses_base],
        dtype=np.float64,
    )
    pts_board = np.asarray(board_points_m, dtype=np.float64).reshape(-1, 3)

    c_base = np.mean(pts_base, axis=0)
    c_board = np.mean(pts_board, axis=0)
    P = pts_board - c_board
    Q = pts_base - c_base
    H = P.T @ Q
    U, _, Vt = np.linalg.svd(H)
    S = np.eye(3, dtype=np.float64)
    if np.linalg.det(Vt.T @ U.T) < 0.0:
        S[2, 2] = -1.0
    R_base_board = Vt.T @ S @ U.T
    t_base_board = c_base - R_base_board @ c_board

    T_base_board = np.eye(4, dtype=np.float64)
    T_base_board[:3, :3] = R_base_board
    T_base_board[:3, 3] = t_base_board

    reconstructed = (R_base_board @ pts_board.T).T + t_base_board
    rms_m = float(np.sqrt(np.mean(np.sum((reconstructed - pts_base) ** 2, axis=1))))
    table_top_z_m = float(np.mean(pts_base[:, 2]) - float(board_thickness_m))
    return T_base_board, table_top_z_m, rms_m


def solve_eye_to_hand_from_board(
    T_base_board: np.ndarray,
    T_cam_board_samples: Sequence[np.ndarray],
) -> tuple[np.ndarray, float]:
    """Compute fixed top-camera pose T_{base <- cam_cv} from stationary board observations."""
    T_bb = np.asarray(T_base_board, dtype=np.float64)
    candidates = [T_bb @ np.linalg.inv(np.asarray(T_cb, dtype=np.float64)) for T_cb in T_cam_board_samples]
    return _average_transforms(candidates)


def solve_eye_in_hand(
    T_base_gripper_samples: Sequence[np.ndarray],
    T_cam_board_samples: Sequence[np.ndarray],
) -> tuple[np.ndarray, float]:
    """Solve T_{gripper <- cam_cv} across OpenCV hand-eye solvers and pick lowest board spread."""
    if len(T_base_gripper_samples) < 3 or len(T_base_gripper_samples) != len(T_cam_board_samples):
        raise ValueError("Eye-in-hand calibration requires >= 3 matching pose pairs")
    R_g2b = [np.asarray(T, dtype=np.float64)[:3, :3] for T in T_base_gripper_samples]
    t_g2b = [np.asarray(T, dtype=np.float64)[:3, 3].reshape(3, 1) for T in T_base_gripper_samples]
    R_t2c = [np.asarray(T, dtype=np.float64)[:3, :3] for T in T_cam_board_samples]
    t_t2c = [np.asarray(T, dtype=np.float64)[:3, 3].reshape(3, 1) for T in T_cam_board_samples]

    methods = (
        cv2.CALIB_HAND_EYE_TSAI,
        cv2.CALIB_HAND_EYE_PARK,
        cv2.CALIB_HAND_EYE_HORAUD,
        cv2.CALIB_HAND_EYE_DANIILIDIS,
    )
    best_T: np.ndarray | None = None
    best_spread = float("inf")
    for method in methods:
        try:
            R_c2g, t_c2g = cv2.calibrateHandEye(R_g2b, t_g2b, R_t2c, t_t2c, method=method)
        except cv2.error:
            continue
        if not (np.all(np.isfinite(R_c2g)) and np.all(np.isfinite(t_c2g))):
            continue
        T_cand = np.eye(4, dtype=np.float64)
        T_cand[:3, :3] = _project_so3(R_c2g)
        T_cand[:3, 3] = t_c2g.reshape(3)
        board_poses = [
            np.asarray(T_bg, dtype=np.float64) @ T_cand @ np.asarray(T_cb, dtype=np.float64)
            for T_bg, T_cb in zip(T_base_gripper_samples, T_cam_board_samples, strict=True)
        ]
        _, spread_mm = _average_transforms(board_poses)
        if spread_mm < best_spread:
            best_spread = spread_mm
            best_T = T_cand

    if best_T is None:
        raise RuntimeError("All cv2.calibrateHandEye solvers failed")
    return best_T, best_spread


def default_eval_remap(cam_name: str) -> dict[str, Any]:
    """Return the nominal centered simulation pinhole for a camera."""
    return {
        "target_width": 640,
        "target_height": 480,
        "target_fovy_deg": 42.0 if cam_name == "cam_high" else 60.0,
    }


def _eval_remap(cam_name: str, cam_intr: Mapping[str, Any] | None) -> dict[str, Any]:
    return {**default_eval_remap(cam_name), **((cam_intr or {}).get("eval_remap") or {})}


def _eval_size(cam_name: str, cam_intr: Mapping[str, Any] | None) -> str:
    remap = _eval_remap(cam_name, cam_intr)
    return f"{int(remap['target_width'])}x{int(remap['target_height'])}"


def _eval_camera_matrix(cam_name: str, cam_intr: Mapping[str, Any] | None) -> np.ndarray:
    """Resolve the centered pinhole matrix used for Real2Sim pixel metrics."""
    remap = _eval_remap(cam_name, cam_intr)
    return build_pinhole_matrix(
        int(remap["target_width"]), int(remap["target_height"]), float(remap["target_fovy_deg"])
    )


def _sample_eval_observations(
    sample: Mapping[str, Any],
    all_corners: np.ndarray,
    K_eval: np.ndarray,
    cam_intr: Mapping[str, Any] | None,
) -> tuple[np.ndarray, np.ndarray, str]:
    """Return (obj_pts_3d (P,3), obs_uv_eval (P,2), source_label) for one sample."""
    corners_px = sample.get("corners_px")
    corner_ids = sample.get("corner_ids")
    if corners_px is not None and corner_ids is not None and len(corners_px) == len(corner_ids) and len(corner_ids) > 0:
        if cam_intr is not None and "camera_matrix" in cam_intr:
            K_raw = np.asarray(cam_intr["camera_matrix"], dtype=np.float64)
            dist_raw = np.asarray(cam_intr.get("distortion_coefficients", [0.0] * 5), dtype=np.float64)
            ids_arr = np.asarray(corner_ids, dtype=np.int64).reshape(-1)
            pts_raw = np.asarray(corners_px, dtype=np.float64).reshape(-1, 1, 2)
            obs_uv = cv2.undistortPoints(pts_raw, K_raw, dist_raw, P=K_eval).reshape(-1, 2)
            return all_corners[ids_arr], obs_uv, "detected_corners"

    T_cb = np.asarray(sample["T_cam_board"], dtype=np.float64)
    pts_cam = all_corners @ T_cb[:3, :3].T + T_cb[:3, 3]
    proj = pts_cam @ K_eval.T
    obs_uv = proj[:, :2] / np.maximum(proj[:, 2:3], 1e-6)
    return all_corners.copy(), obs_uv, "pnp_reconstructed"


@dataclass
class _PackedCameraObs:
    T_bg: np.ndarray          # (M, 4, 4) — identity for static cam_high
    obj_pts: np.ndarray       # (P, 3)
    obs_uv: np.ndarray        # (P, 2)
    pose_idx: np.ndarray      # (P,) int
    K_eval: np.ndarray        # (3, 3)
    pixel_source: str
    n_poses: int


def _pack_observations(
    samples: Sequence[Mapping[str, Any]],
    T_bg_list: Sequence[np.ndarray],
    all_corners: np.ndarray,
    K_eval: np.ndarray,
    cam_intr: Mapping[str, Any] | None,
) -> _PackedCameraObs:
    objs: list[np.ndarray] = []
    uvs: list[np.ndarray] = []
    pidx: list[np.ndarray] = []
    sources: set[str] = set()
    for i, sample in enumerate(samples):
        obj_i, uv_i, src = _sample_eval_observations(sample, all_corners, K_eval, cam_intr)
        objs.append(obj_i)
        uvs.append(uv_i)
        pidx.append(np.full(len(obj_i), i, dtype=np.int64))
        sources.add(src)
    pixel_source = next(iter(sources)) if len(sources) == 1 else "mixed"
    return _PackedCameraObs(
        T_bg=np.asarray(T_bg_list, dtype=np.float64),
        obj_pts=np.vstack(objs),
        obs_uv=np.vstack(uvs),
        pose_idx=np.concatenate(pidx),
        K_eval=K_eval,
        pixel_source=pixel_source,
        n_poses=len(samples),
    )


def _camera_residuals_2d(
    T_board: np.ndarray,
    T_local_cam: np.ndarray,
    packed: _PackedCameraObs,
) -> np.ndarray:
    """Compute (P, 2) pixel residuals (projected - observed) for a packed camera dataset."""
    R_bc = packed.T_bg[:, :3, :3] @ T_local_cam[:3, :3]
    t_bc = (packed.T_bg[:, :3, :3] @ T_local_cam[:3, 3]) + packed.T_bg[:, :3, 3]
    pts_base = packed.obj_pts @ T_board[:3, :3].T + T_board[:3, 3]
    diff = pts_base - t_bc[packed.pose_idx]
    pts_cam = np.einsum("ij,ijk->ik", diff, R_bc[packed.pose_idx])
    proj = pts_cam @ packed.K_eval.T
    uv_pred = proj[:, :2] / np.maximum(proj[:, 2:3], 1e-6)
    return uv_pred - packed.obs_uv


def _summarize_pixel_errors(
    residuals_2d: np.ndarray,
    pose_idx: np.ndarray,
    n_poses: int,
    pixel_source: str,
    *,
    max_reproj_px: float = DEFAULT_MAX_REPROJ_PX,
) -> dict[str, Any]:
    norms = np.linalg.norm(residuals_2d, axis=1)
    per_pose_rms: list[float] = []
    per_pose_max: list[float] = []
    for i in range(n_poses):
        mask = pose_idx == i
        if np.any(mask):
            vals = norms[mask]
            per_pose_rms.append(float(np.sqrt(np.mean(vals ** 2))))
            per_pose_max.append(float(np.max(vals)))
        else:
            per_pose_rms.append(0.0)
            per_pose_max.append(0.0)
    worst_idx = int(np.argmax(per_pose_max)) if per_pose_max else -1
    return {
        "rms_px": round(float(np.sqrt(np.mean(norms ** 2))), 3),
        "p95_px": round(float(np.percentile(norms, 95)), 3),
        "max_px": round(float(np.max(norms)), 3),
        "n_at_or_above_3px": int(np.sum(norms >= float(max_reproj_px))),
        "n_points": int(norms.size),
        "n_poses": int(n_poses),
        "worst_pose_idx": worst_idx,
        "pixel_source": pixel_source,
        "passed": bool(float(np.max(norms)) < float(max_reproj_px)),
    }


def solve_joint_common_board(
    T_board_init: np.ndarray,
    wrist_packed: Mapping[str, _PackedCameraObs],
    wrist_init: Mapping[str, np.ndarray],
    *,
    fix_board: bool = False,
    max_iter: int = 60,
    eps: float = 1e-6,
) -> tuple[np.ndarray, dict[str, np.ndarray], dict[str, Any]]:
    """Jointly optimize one shared T_base_board and all wrist T_gripper_cam_cv via pure-NumPy LM."""
    sides = tuple(sorted(wrist_packed.keys()))
    if not sides:
        raise ValueError("Joint common-board optimization requires at least one wrist camera")

    T_board = np.asarray(T_board_init, dtype=np.float64).copy()
    T_board[:3, :3] = _project_so3(T_board[:3, :3])
    T_wrists = {
        s: np.asarray(wrist_init[s], dtype=np.float64).copy()
        for s in sides
    }
    for s in sides:
        T_wrists[s][:3, :3] = _project_so3(T_wrists[s][:3, :3])

    board_offset = 0 if fix_board else 6
    n_params = board_offset + 6 * len(sides)

    def unpack_apply(delta: np.ndarray) -> tuple[np.ndarray, dict[str, np.ndarray]]:
        tb = T_board if fix_board else _apply_se3_delta(T_board, delta[:6])
        tw = {
            s: _apply_se3_delta(T_wrists[s], delta[board_offset + 6 * i : board_offset + 6 * (i + 1)])
            for i, s in enumerate(sides)
        }
        return tb, tw

    def residual_at(tb: np.ndarray, tw: Mapping[str, np.ndarray]) -> np.ndarray:
        parts = [_camera_residuals_2d(tb, tw[s], wrist_packed[s]).ravel() for s in sides]
        return np.concatenate(parts)

    r0 = residual_at(T_board, T_wrists)
    c0 = 0.5 * float(np.dot(r0, r0))
    lam = 1e-3
    iters = 0
    converged = False

    for it in range(max_iter):
        iters = it + 1
        J = np.empty((r0.size, n_params), dtype=np.float64)
        for j in range(n_params):
            dj = np.zeros(n_params, dtype=np.float64)
            dj[j] = eps
            tb_j, tw_j = unpack_apply(dj)
            J[:, j] = (residual_at(tb_j, tw_j) - r0) / eps

        A = J.T @ J
        g = J.T @ r0
        diag_A = np.maximum(np.diag(A), 1e-12)

        accepted = False
        for _ in range(12):
            A_damped = A + lam * np.diag(diag_A)
            try:
                step = -np.linalg.solve(A_damped, g)
            except np.linalg.LinAlgError:
                lam *= 10.0
                continue
            tb_try, tw_try = unpack_apply(step)
            r_try = residual_at(tb_try, tw_try)
            c_try = 0.5 * float(np.dot(r_try, r_try))
            if c_try < c0:
                rel_improve = (c0 - c_try) / max(c0, 1e-12)
                step_norm = float(np.linalg.norm(step))
                T_board = tb_try
                T_board[:3, :3] = _project_so3(T_board[:3, :3])
                for s in sides:
                    T_wrists[s] = tw_try[s]
                    T_wrists[s][:3, :3] = _project_so3(T_wrists[s][:3, :3])
                r0 = r_try
                c0 = c_try
                lam = max(lam * 0.3, 1e-10)
                accepted = True
                if rel_improve < 1e-10 or step_norm < 1e-9:
                    converged = True
                break
            lam *= 5.0
            if lam > 1e12:
                break

        if converged or not accepted:
            converged = True
            break

    rms_px = float(np.sqrt(np.mean(np.sum(r0.reshape(-1, 2) ** 2, axis=1))))
    return T_board, T_wrists, {"iterations": iters, "converged": converged, "joint_rms_px": round(rms_px, 4)}


def _solve_cam_high_lm(
    T_board: np.ndarray,
    T_base_cam_init: np.ndarray,
    packed: _PackedCameraObs,
    *,
    max_iter: int = 40,
    eps: float = 1e-6,
) -> np.ndarray:
    """Refine static eye-to-hand T_base_cam_cv against a fixed shared T_base_board via LM."""
    _, solved, _ = solve_joint_common_board(
        T_board,
        {"cam_high": packed},
        {"cam_high": T_base_cam_init},
        fix_board=True,
        max_iter=max_iter,
        eps=eps,
    )
    return solved["cam_high"]


def _compute_excitation_metrics(
    T_bg_list: Sequence[np.ndarray],
    samples: Sequence[Mapping[str, Any]],
) -> dict[str, Any]:
    """Summarize 6-DOF rotation/translation excitation and board distance range."""
    rotvecs: list[np.ndarray] = []
    n = len(T_bg_list)
    for i in range(n):
        for j in range(i + 1, n):
            R_rel = T_bg_list[i][:3, :3].T @ T_bg_list[j][:3, :3]
            rvec, _ = cv2.Rodrigues(R_rel)
            vec = rvec.reshape(3)
            if float(np.linalg.norm(vec)) > 0.05:
                rotvecs.append(vec)
    sv = [0.0, 0.0, 0.0]
    cond_ratio = float("inf")
    if rotvecs:
        _, s, _ = np.linalg.svd(np.vstack(rotvecs), full_matrices=False)
        sv = [round(float(v), 3) for v in s.tolist()]
        if len(s) >= 3 and s[2] > 1e-9:
            cond_ratio = round(float(s[0] / s[2]), 2)
    pos = np.array([T[:3, 3] for T in T_bg_list], dtype=np.float64)
    dists = [float(np.linalg.norm(np.asarray(s["T_cam_board"], dtype=np.float64)[:3, 3])) for s in samples]
    info: dict[str, Any] = {
        "rotvec_singular_values_rad": sv,
        "rot_condition_ratio": cond_ratio,
        "gripper_pos_ptp_mm": [round(float(v), 1) for v in (np.ptp(pos, axis=0) * 1000.0).tolist()],
        "board_distance_m": {
            "min": round(min(dists), 3),
            "max": round(max(dists), 3),
            "mean": round(float(np.mean(dists)), 3),
        },
    }
    qs = [s["joints_deg"] for s in samples if "joints_deg" in s]
    if len(qs) == len(samples) and qs:
        q_arr = np.asarray(qs, dtype=np.float64)
        info["joint_ptp_deg"] = [round(float(v), 1) for v in np.ptp(q_arr, axis=0).tolist()]
    return info


def _check_intrinsics_diagnostic(
    samples: Sequence[Mapping[str, Any]],
    all_corners: np.ndarray,
    cam_intr: Mapping[str, Any] | None,
) -> dict[str, Any] | None:
    """Read-only self-check comparing factory focal length against OpenCV intrinsics fit."""
    if cam_intr is None or "camera_matrix" not in cam_intr or "width" not in cam_intr or "height" not in cam_intr:
        return None
    obj_list: list[np.ndarray] = []
    img_list: list[np.ndarray] = []
    for s in samples:
        if "corners_px" in s and "corner_ids" in s and len(s["corner_ids"]) >= 8:
            ids = np.asarray(s["corner_ids"], dtype=np.int64).reshape(-1)
            pts = np.asarray(s["corners_px"], dtype=np.float32).reshape(-1, 1, 2)
            obj_list.append(all_corners[ids].astype(np.float32).reshape(-1, 1, 3))
            img_list.append(pts)
    if len(obj_list) < 8:
        return None
    K_fac = np.asarray(cam_intr["camera_matrix"], dtype=np.float64)
    D_fac = np.asarray(cam_intr.get("distortion_coefficients", [0.0] * 5), dtype=np.float64)
    w, h = int(cam_intr["width"]), int(cam_intr["height"])
    try:
        rms, K_fit, _, _, _ = cv2.calibrateCamera(
            obj_list,
            img_list,
            (w, h),
            K_fac.copy(),
            D_fac.copy(),
            flags=cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_PRINCIPAL_POINT | cv2.CALIB_FIX_K3,
        )
    except cv2.error:
        return None
    fx_diff_pct = (float(K_fit[0, 0]) - float(K_fac[0, 0])) / float(K_fac[0, 0]) * 100.0
    fy_diff_pct = (float(K_fit[1, 1]) - float(K_fac[1, 1])) / float(K_fac[1, 1]) * 100.0
    return {
        "n_views": len(obj_list),
        "factory_fx_fy": [round(float(K_fac[0, 0]), 2), round(float(K_fac[1, 1]), 2)],
        "recal_fx_fy": [round(float(K_fit[0, 0]), 2), round(float(K_fit[1, 1]), 2)],
        "focal_diff_pct": [round(fx_diff_pct, 2), round(fy_diff_pct, 2)],
        "recal_rms_raw_px": round(float(rms), 3),
    }


def _evaluate_wrist_holdout(
    wrist_samples: Mapping[str, Sequence[Mapping[str, Any]]],
    wrist_T_bgs: Mapping[str, Sequence[np.ndarray]],
    wrist_K_eval: Mapping[str, np.ndarray],
    wrist_intr: Mapping[str, Mapping[str, Any] | None],
    all_corners: np.ndarray,
    *,
    fixed_board: np.ndarray | None,
    max_reproj_px: float,
    n_folds: int = 3,
) -> dict[str, dict[str, Any]]:
    """Run 3-fold interleaved and contiguous cross-validation for the joint common-board pipeline."""
    sides = tuple(sorted(wrist_samples.keys()))
    if not sides or any(len(wrist_samples[s]) < max(6, n_folds * 2) for s in sides):
        return {}

    out: dict[str, dict[str, Any]] = {}
    for split_kind in ("interleaved", "contiguous"):
        pooled_res: dict[str, list[np.ndarray]] = {s: [] for s in sides}
        pooled_pidx: dict[str, list[np.ndarray]] = {s: [] for s in sides}
        sources: dict[str, set[str]] = {s: set() for s in sides}
        for fold_idx in range(n_folds):
            train_packed: dict[str, _PackedCameraObs] = {}
            test_packed: dict[str, _PackedCameraObs] = {}
            init_wrists: dict[str, np.ndarray] = {}
            indep_boards: list[np.ndarray] = []
            test_global_idx: dict[str, list[int]] = {}
            for s in sides:
                n_s = len(wrist_samples[s])
                all_idx = np.arange(n_s)
                if split_kind == "interleaved":
                    held = all_idx[all_idx % n_folds == fold_idx].tolist()
                else:
                    held = np.array_split(all_idx, n_folds)[fold_idx].tolist()
                train = sorted(set(all_idx.tolist()) - set(held))
                test_global_idx[s] = held

                tr_samples = [wrist_samples[s][i] for i in train]
                tr_bgs = [wrist_T_bgs[s][i] for i in train]
                te_samples = [wrist_samples[s][i] for i in held]
                te_bgs = [wrist_T_bgs[s][i] for i in held]
                tr_cbs = [np.asarray(p["T_cam_board"], dtype=np.float64) for p in tr_samples]

                T_gc_init, _ = solve_eye_in_hand(tr_bgs, tr_cbs)
                init_wrists[s] = T_gc_init
                bposes = [T_bg @ T_gc_init @ T_cb for T_bg, T_cb in zip(tr_bgs, tr_cbs, strict=True)]
                T_bb_s, _ = _average_transforms(bposes)
                indep_boards.append(T_bb_s)

                train_packed[s] = _pack_observations(tr_samples, tr_bgs, all_corners, wrist_K_eval[s], wrist_intr[s])
                test_packed[s] = _pack_observations(te_samples, te_bgs, all_corners, wrist_K_eval[s], wrist_intr[s])
                sources[s].add(test_packed[s].pixel_source)

            if fixed_board is not None:
                T_board_init = fixed_board
                fix_b = True
            else:
                T_board_init, _ = _average_transforms(indep_boards)
                fix_b = False

            T_board_fit, T_wrists_fit, _ = solve_joint_common_board(
                T_board_init, train_packed, init_wrists, fix_board=fix_b
            )
            for s in sides:
                res_2d = _camera_residuals_2d(T_board_fit, T_wrists_fit[s], test_packed[s])
                global_map = np.asarray(test_global_idx[s], dtype=np.int64)
                pooled_res[s].append(res_2d)
                pooled_pidx[s].append(global_map[test_packed[s].pose_idx])

        out[split_kind] = {
            f"cam_{s}_wrist": _summarize_pixel_errors(
                np.vstack(pooled_res[s]),
                np.concatenate(pooled_pidx[s]),
                len(wrist_samples[s]),
                next(iter(sources[s])) if len(sources[s]) == 1 else "mixed",
                max_reproj_px=max_reproj_px,
            )
            for s in sides
        }
    return out


def _evaluate_cam_high_holdout(
    high_samples: Sequence[Mapping[str, Any]],
    T_board: np.ndarray,
    K_eval: np.ndarray,
    cam_intr: Mapping[str, Any] | None,
    all_corners: np.ndarray,
    *,
    max_reproj_px: float,
    n_folds: int = 3,
) -> dict[str, Any] | None:
    n = len(high_samples)
    if n < 3:
        return None
    folds = min(n_folds, n)
    eye_list = [np.eye(4, dtype=np.float64) for _ in range(n)]
    pooled_res: list[np.ndarray] = []
    pooled_pidx: list[np.ndarray] = []
    pixel_sources: set[str] = set()
    all_idx = np.arange(n)
    for k in range(folds):
        held = all_idx[all_idx % folds == k].tolist()
        train = sorted(set(all_idx.tolist()) - set(held))
        tr_s = [high_samples[i] for i in train]
        te_s = [high_samples[i] for i in held]
        tr_cbs = [np.asarray(s["T_cam_board"], dtype=np.float64) for s in tr_s]
        T_init, _ = solve_eye_to_hand_from_board(T_board, tr_cbs)
        tr_pack = _pack_observations(tr_s, [eye_list[i] for i in train], all_corners, K_eval, cam_intr)
        te_pack = _pack_observations(te_s, [eye_list[i] for i in held], all_corners, K_eval, cam_intr)
        pixel_sources.add(te_pack.pixel_source)
        T_fit = _solve_cam_high_lm(T_board, T_init, tr_pack)
        pooled_res.append(_camera_residuals_2d(T_board, T_fit, te_pack))
        pooled_pidx.append(np.asarray(held, dtype=np.int64)[te_pack.pose_idx])
    return _summarize_pixel_errors(
        np.vstack(pooled_res),
        np.concatenate(pooled_pidx),
        n,
        next(iter(pixel_sources)) if len(pixel_sources) == 1 else "mixed",
        max_reproj_px=max_reproj_px,
    )


def evaluate_common_point_touches(
    chain: UrdfArmChain,
    pairs: Sequence[Mapping[str, Any]],
) -> dict[str, Any]:
    """Evaluate camera-free dual-arm FK agreement on paired touches at the same physical point."""
    per_pair: list[dict[str, Any]] = []
    deltas: list[np.ndarray] = []
    for idx, entry in enumerate(pairs):
        flange_to_tip_m = float(entry.get("flange_to_tip_m", 0.244))
        tcp_l = np.asarray(entry.get("tcp_offset_left_m", [0.0, -flange_to_tip_m, 0.0]), dtype=np.float64)
        tcp_r = np.asarray(entry.get("tcp_offset_right_m", [0.0, -flange_to_tip_m, 0.0]), dtype=np.float64)
        T_l = chain.forward_kinematics(
            "Arm_L_gripper_base",
            {n: math.radians(float(d)) for n, d in zip(arm_joint_names("left"), entry["left_joints_deg"], strict=True)},
        )
        T_r = chain.forward_kinematics(
            "Arm_R_gripper_base",
            {n: math.radians(float(d)) for n, d in zip(arm_joint_names("right"), entry["right_joints_deg"], strict=True)},
        )
        p_l = T_l[:3, :3] @ tcp_l + T_l[:3, 3]
        p_r = T_r[:3, :3] @ tcp_r + T_r[:3, 3]
        d_mm = (p_l - p_r) * 1000.0
        deltas.append(d_mm)
        per_pair.append(
            {
                "pair_index": int(entry.get("pair_index", idx + 1)),
                "left_tip_xyz_m": [round(float(v), 5) for v in p_l.tolist()],
                "right_tip_xyz_m": [round(float(v), 5) for v in p_r.tolist()],
                "left_minus_right_mm": [round(float(v), 2) for v in d_mm.tolist()],
                "norm_mm": round(float(np.linalg.norm(d_mm)), 2),
            }
        )
    arr = np.vstack(deltas)
    mean_mm = np.mean(arr, axis=0)
    return {
        "pair_count": len(per_pair),
        "mean_left_minus_right_mm": [round(float(v), 2) for v in mean_mm.tolist()],
        "mean_norm_mm": round(float(np.linalg.norm(mean_mm)), 2),
        "max_pair_norm_mm": round(float(np.max([p["norm_mm"] for p in per_pair])), 2),
        "pairs": per_pair,
    }


def solve_captures_document(
    document: dict[str, Any],
    *,
    urdf_path: str | Path = DEFAULT_URDF_PATH,
    max_reproj_px: float = DEFAULT_MAX_REPROJ_PX,
    dual_arm_warn_mm: float = DEFAULT_DUAL_ARM_WARN_MM,
    dual_arm_fail_mm: float = DEFAULT_DUAL_ARM_FAIL_MM,
) -> dict[str, Any]:
    """Solve joint common-board hand-eye, table_top_z, holdout validation, and TCP checks."""
    spec = CharucoBoardSpec(**document.get("board", {}))
    all_corners = board_corner_points(spec)
    board_center_local = np.array(
        [spec.squares_x * spec.square_length_m * 0.5, spec.squares_y * spec.square_length_m * 0.5, 0.0],
        dtype=np.float64,
    )
    chain = UrdfArmChain(urdf_path)
    cam_intr_map: dict[str, Any] = dict(document.get("camera_intrinsics") or {})
    out: dict[str, Any] = {
        "board": document.get("board", {}),
        "solver": "joint_common_board_lm",
    }

    def fk_for(entry: Mapping[str, Any], side: str, target_link: str) -> np.ndarray:
        if "matrix" in entry:
            return np.asarray(entry["matrix"], dtype=np.float64)
        j_names = arm_joint_names(side)
        j_rad = {n: math.radians(float(d)) for n, d in zip(j_names, entry["joints_deg"], strict=True)}
        return chain.forward_kinematics(target_link, j_rad)

    tcp_solved_m: dict[str, list[float]] = {}
    for side in ("left", "right"):
        link7 = f"Arm_{'L' if side == 'left' else 'R'}7_Link"
        pivot_entries = document.get(f"pivot_touches_{side}", [])
        if pivot_entries:
            poses = [fk_for(e, side, link7) for e in pivot_entries]
            tcp, pivot_world, rms_m = solve_tcp_offset_from_pivot_touches(poses)
            tcp_solved_m[side] = [float(v) for v in tcp.tolist()]
            out[f"tcp_{side}"] = {
                "flange_link": link7,
                "tcp_offset_flange_m": tcp_solved_m[side],
                "pivot_world_m": [float(v) for v in pivot_world.tolist()],
                "rms_residual_mm": round(rms_m * 1000.0, 3),
            }

    fixed_board: np.ndarray | None = None
    board_touches = document.get("board_touches")
    if board_touches:
        side = board_touches.get("side", "right")
        link7 = f"Arm_{'L' if side == 'left' else 'R'}7_Link"
        tcp_vec = board_touches.get("tcp_offset_flange_m") or tcp_solved_m.get(side)
        if tcp_vec is None:
            raise ValueError("board_touches requires tcp_offset_flange_m or pivot_touches")
        touch_poses = [fk_for(e, side, link7) for e in board_touches["touches"]]
        if "board_points_m" in board_touches:
            pts_board = board_touches["board_points_m"]
        else:
            pts_board = [all_corners[int(cid)].tolist() for cid in board_touches["corner_ids"]]
        fixed_board, table_z, rms_m = solve_table_board_pose_from_touches(
            touch_poses, pts_board, tcp_vec, board_thickness_m=spec.board_thickness_m
        )
        out["table"] = {
            "source": "board_touches",
            "top_z_m": round(table_z, 6),
            "rms_fit_mm": round(rms_m * 1000.0, 3),
            "T_base_board": fixed_board.tolist(),
        }
    elif "T_base_board" in document:
        fixed_board = np.asarray(document["T_base_board"], dtype=np.float64)

    # 1. Independent AX=XB initialization + dual-arm consistency diagnostic
    wrist_samples: dict[str, list[Mapping[str, Any]]] = {}
    wrist_T_bgs: dict[str, list[np.ndarray]] = {}
    wrist_init: dict[str, np.ndarray] = {}
    wrist_indep_boards: dict[str, tuple[np.ndarray, float]] = {}
    wrist_packed: dict[str, _PackedCameraObs] = {}
    wrist_K_eval: dict[str, np.ndarray] = {}
    wrist_intr: dict[str, Mapping[str, Any] | None] = {}

    for side, key in (("left", "cam_left_wrist_samples"), ("right", "cam_right_wrist_samples")):
        pairs = document.get(key) or []
        if len(pairs) < 3:
            continue
        cam_name = f"cam_{side}_wrist"
        gripper_link = f"Arm_{'L' if side == 'left' else 'R'}_gripper_base"
        T_bg_list = [fk_for(p, side, gripper_link) for p in pairs]
        T_cb_list = [np.asarray(p["T_cam_board"], dtype=np.float64) for p in pairs]
        T_gc_init, spread_mm = solve_eye_in_hand(T_bg_list, T_cb_list)
        board_poses = [T_bg @ T_gc_init @ T_cb for T_bg, T_cb in zip(T_bg_list, T_cb_list, strict=True)]
        T_bb_side, board_spread_mm = _average_transforms(board_poses)

        intr = cam_intr_map.get(cam_name)
        K_eval = _eval_camera_matrix(cam_name, intr)
        wrist_samples[side] = list(pairs)
        wrist_T_bgs[side] = T_bg_list
        wrist_init[side] = T_gc_init
        wrist_indep_boards[side] = (T_bb_side, board_spread_mm)
        wrist_K_eval[side] = K_eval
        wrist_intr[side] = intr
        wrist_packed[side] = _pack_observations(pairs, T_bg_list, all_corners, K_eval, intr)

    dual_arm_gap_mm: float | None = None
    if "left" in wrist_indep_boards and "right" in wrist_indep_boards:
        T_left, sp_l = wrist_indep_boards["left"]
        T_right, sp_r = wrist_indep_boards["right"]
        delta_origin = T_left[:3, 3] - T_right[:3, 3]
        c_left = T_left[:3, :3] @ board_center_local + T_left[:3, 3]
        c_right = T_right[:3, :3] @ board_center_local + T_right[:3, 3]
        delta_center = c_left - c_right
        rot_diff_deg = _geodesic_angle_deg(T_left[:3, :3], T_right[:3, :3])
        dual_arm_gap_mm = float(np.linalg.norm(delta_origin) * 1000.0)
        out["dual_arm_consistency"] = {
            "dual_arm_board_delta_m": [round(float(v), 5) for v in delta_origin.tolist()],
            "dual_arm_board_center_delta_m": [round(float(v), 5) for v in delta_center.tolist()],
            "independent_board_gap_mm": round(dual_arm_gap_mm, 3),
            "independent_board_center_gap_mm": round(float(np.linalg.norm(delta_center) * 1000.0), 3),
            "dual_arm_board_rot_diff_deg": round(float(rot_diff_deg), 3),
            "independent_spread_mm": {"left": round(sp_l, 3), "right": round(sp_r, 3)},
        }

    # 2. Joint common-board nonlinear bundle adjustment (one shared board for all cameras)
    T_base_board: np.ndarray | None = fixed_board
    solved_wrists: dict[str, np.ndarray] = {}
    if wrist_packed:
        if fixed_board is not None:
            T_board_init = fixed_board
            fix_b = True
        else:
            T_board_init, _ = _average_transforms([v[0] for v in wrist_indep_boards.values()])
            fix_b = False

        T_base_board, solved_wrists, opt_meta = solve_joint_common_board(
            T_board_init, wrist_packed, wrist_init, fix_board=fix_b
        )
        out["joint_optimization"] = opt_meta

        if fixed_board is None:
            board_normal_z = float(T_base_board[2, 2])
            tilt_deg = math.degrees(math.acos(max(-1.0, min(1.0, abs(board_normal_z)))))
            table_z = float(T_base_board[2, 3] - spec.board_thickness_m)
            out["table"] = {
                "source": "joint_common_board",
                "top_z_m": round(table_z, 6),
                "board_tilt_deg": round(tilt_deg, 3),
                "T_base_board": T_base_board.tolist(),
            }

        for side in ("left", "right"):
            if side not in solved_wrists:
                continue
            cam_name = f"cam_{side}_wrist"
            size = _eval_size(cam_name, wrist_intr[side])
            gripper_link = f"Arm_{'L' if side == 'left' else 'R'}_gripper_base"
            T_gc = solved_wrists[side]
            T_bb_indep, indep_spread_mm = wrist_indep_boards[side]
            in_sample_res = _camera_residuals_2d(T_base_board, T_gc, wrist_packed[side])
            in_sample_summary = _summarize_pixel_errors(
                in_sample_res,
                wrist_packed[side].pose_idx,
                wrist_packed[side].n_poses,
                wrist_packed[side].pixel_source,
                max_reproj_px=max_reproj_px,
            )
            mount_shift_mm = (T_gc[:3, 3] - wrist_init[side][:3, 3]) * 1000.0
            mount_rot_deg = _geodesic_angle_deg(T_gc[:3, :3], wrist_init[side][:3, :3])
            rec: dict[str, Any] = {
                "parent": gripper_link,
                "sample_count": len(wrist_samples[side]),
                "independent_board_spread_mm": round(indep_spread_mm, 3),
                "joint_vs_independent_shift_mm": [round(float(v), 2) for v in mount_shift_mm.tolist()],
                "joint_vs_independent_rot_deg": round(float(mount_rot_deg), 3),
                "T_gripper_cam_cv": T_gc.tolist(),
                "T_base_board_independent": T_bb_indep.tolist(),
                "mujoco": mujoco_camera_pose(T_gc),
                f"reproj_{size}_in_sample": in_sample_summary,
                "excitation": _compute_excitation_metrics(wrist_T_bgs[side], wrist_samples[side]),
            }
            intr_diag = _check_intrinsics_diagnostic(wrist_samples[side], all_corners, wrist_intr[side])
            if intr_diag is not None:
                rec["intrinsics_diagnostic"] = intr_diag
            out[cam_name] = rec

    # 3. Eye-to-hand cam_high solved directly on the same shared T_base_board
    high_samples = document.get("cam_high_samples") or []
    high_holdout: dict[str, Any] | None = None
    if high_samples:
        if T_base_board is None:
            raise ValueError("cam_high_samples requires solved or provided T_base_board")
        T_cb_high = [np.asarray(s["T_cam_board"], dtype=np.float64) for s in high_samples]
        T_bc_init, spread_mm = solve_eye_to_hand_from_board(T_base_board, T_cb_high)
        high_intr = cam_intr_map.get("cam_high")
        high_size = _eval_size("cam_high", high_intr)
        K_eval_high = _eval_camera_matrix("cam_high", high_intr)
        high_packed = _pack_observations(
            high_samples,
            [np.eye(4, dtype=np.float64) for _ in high_samples],
            all_corners,
            K_eval_high,
            high_intr,
        )
        T_base_cam = _solve_cam_high_lm(T_base_board, T_bc_init, high_packed)
        high_res = _camera_residuals_2d(T_base_board, T_base_cam, high_packed)
        high_in_sample = _summarize_pixel_errors(
            high_res,
            high_packed.pose_idx,
            high_packed.n_poses,
            high_packed.pixel_source,
            max_reproj_px=max_reproj_px,
        )
        high_holdout = _evaluate_cam_high_holdout(
            high_samples,
            T_base_board,
            K_eval_high,
            high_intr,
            all_corners,
            max_reproj_px=max_reproj_px,
        )
        out["cam_high"] = {
            "parent": "ZJ_Robot_link",
            "sample_count": len(high_samples),
            "spread_mm": round(spread_mm, 3),
            "T_base_cam_cv": T_base_cam.tolist(),
            "mujoco": mujoco_camera_pose(T_base_cam),
            f"reproj_{high_size}_in_sample": high_in_sample,
        }
        if high_holdout is not None:
            out["cam_high"][f"reproj_{high_size}_holdout_interleaved"] = high_holdout

    # 4. Holdout cross-validation (3-fold interleaved + contiguous) on wrist cameras
    wrist_holdout = _evaluate_wrist_holdout(
        wrist_samples,
        wrist_T_bgs,
        wrist_K_eval,
        wrist_intr,
        all_corners,
        fixed_board=fixed_board,
        max_reproj_px=max_reproj_px,
    )
    for split_kind, per_cam in wrist_holdout.items():
        for cam_name, metrics in per_cam.items():
            if cam_name in out:
                size = _eval_size(cam_name, cam_intr_map.get(cam_name))
                out[cam_name][f"reproj_{size}_holdout_{split_kind}"] = metrics

    # 5. Independent verification samples (e.g. from simultaneous dual_check recording)
    verif_summary: dict[str, Any] = {}
    verif_doc = document.get("verification_samples") or {}
    verif_intr_map: dict[str, Any] = dict(document.get("verification_intrinsics") or {})
    if T_base_board is not None and verif_doc:
        for cam_name, v_samples in verif_doc.items():
            if not v_samples or cam_name not in out:
                continue
            v_intr = verif_intr_map.get(cam_name) or cam_intr_map.get(cam_name)
            size = _eval_size(cam_name, v_intr)
            K_eval = _eval_camera_matrix(cam_name, v_intr)
            if cam_name == "cam_high":
                T_local_cam = np.asarray(out[cam_name]["T_base_cam_cv"], dtype=np.float64)
                T_bgs = [np.eye(4, dtype=np.float64) for _ in v_samples]
            else:
                side = "left" if "left" in cam_name else "right"
                gripper_link = f"Arm_{'L' if side == 'left' else 'R'}_gripper_base"
                T_local_cam = np.asarray(out[cam_name]["T_gripper_cam_cv"], dtype=np.float64)
                T_bgs = [fk_for(s, side, gripper_link) for s in v_samples]
            v_pack = _pack_observations(v_samples, T_bgs, all_corners, K_eval, v_intr)
            v_res = _camera_residuals_2d(T_base_board, T_local_cam, v_pack)
            verif_summary[cam_name] = _summarize_pixel_errors(
                v_res, v_pack.pose_idx, v_pack.n_poses, v_pack.pixel_source, max_reproj_px=max_reproj_px
            )
            out.setdefault(f"independent_verification_{size}", {})[cam_name] = verif_summary[cam_name]

    # 6. Physical tabletop & dual-arm common-point touch checks
    if document.get("table_plane_touches"):
        touch_check: dict[str, Any] = {}
        ref_z = out.get("table", {}).get("top_z_m")
        for side, entry in document["table_plane_touches"].items():
            if side not in ("left", "right"):
                continue
            gripper_link = f"Arm_{'L' if side == 'left' else 'R'}_gripper_base"
            T_bg = fk_for(entry, side, gripper_link)
            flange_to_tip_m = float(entry.get("flange_to_tip_m", 0.244))
            p_tip = (T_bg @ np.array([0.0, -flange_to_tip_m, 0.0, 1.0], dtype=np.float64))[:3]
            touch_z = float(p_tip[2])
            rec_t: dict[str, Any] = {
                "flange_to_tip_m": flange_to_tip_m,
                "tip_xyz_m": [round(float(v), 5) for v in p_tip.tolist()],
                "touch_table_top_z_m": round(touch_z, 6),
            }
            if ref_z is not None:
                rec_t["z_diff_mm"] = round((touch_z - float(ref_z)) * 1000.0, 2)
            touch_check[side] = rec_t
        if touch_check:
            out["table_touch_check"] = touch_check

    if document.get("common_point_touches"):
        out["common_point_touch_check"] = evaluate_common_point_touches(chain, document["common_point_touches"])

    # 7. Unified acceptance gate (shared board + holdout < max_reproj_px + dual-arm sanity)
    failures: list[str] = []
    warnings: list[str] = []
    calibrated_cameras = [c for c in ("cam_high", "cam_left_wrist", "cam_right_wrist") if c in out]
    if not calibrated_cameras:
        failures.append("no calibration cameras solved (record high/left/right into the same --session-dir)")
    for cam_name in calibrated_cameras:
        for key_label, m in out[cam_name].items():
            if not key_label.startswith("reproj_"):
                continue
            if not m["passed"]:
                failures.append(
                    f"{cam_name}.{key_label}: max={m['max_px']:.3f}px >= {max_reproj_px:.1f}px "
                    f"(rms={m['rms_px']:.3f}px, >={max_reproj_px:g}px: {m['n_at_or_above_3px']}/{m['n_points']})"
                )
        if cam_name in verif_summary and not verif_summary[cam_name]["passed"]:
            vm = verif_summary[cam_name]
            failures.append(
                f"{cam_name}.independent_verification: max={vm['max_px']:.3f}px >= {max_reproj_px:.1f}px "
                f"(rms={vm['rms_px']:.3f}px)"
            )
    if dual_arm_gap_mm is not None:
        if dual_arm_gap_mm >= float(dual_arm_fail_mm):
            failures.append(
                f"dual_arm_consistency: independent left/right board gap {dual_arm_gap_mm:.2f}mm >= {dual_arm_fail_mm:.1f}mm"
            )
        elif dual_arm_gap_mm >= float(dual_arm_warn_mm):
            warnings.append(
                f"dual_arm_consistency: independent left/right board gap {dual_arm_gap_mm:.2f}mm >= {dual_arm_warn_mm:.1f}mm"
            )

    out["validation"] = {
        "max_reproj_px_threshold": float(max_reproj_px),
        "dual_arm_warn_mm": float(dual_arm_warn_mm),
        "dual_arm_fail_mm": float(dual_arm_fail_mm),
        "passed": len(failures) == 0,
        "failures": failures,
        "warnings": warnings,
    }
    return out


# ---------------------------------------------------------------------------
# Step 2: Offline extraction from recorded video(s) + motion JSONL logs
# ---------------------------------------------------------------------------

def _read_jsonl(path: Path) -> list[dict[str, Any]]:
    if not path.exists():
        return []
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines() if line.strip()]


def _read_video_frames_by_index(video_path: Path, target_indices: Sequence[int]) -> dict[int, np.ndarray]:
    """Decode only requested frame indices in a single forward pass (exact on all codecs)."""
    wanted = sorted({int(i) for i in target_indices if int(i) >= 0})
    if not wanted:
        return {}
    cap = cv2.VideoCapture(str(video_path))
    if not cap.isOpened():
        raise OSError(f"Failed to open calibration video: {video_path}")
    frames: dict[int, np.ndarray] = {}
    ptr = 0
    idx = 0
    max_idx = wanted[-1]
    try:
        while idx <= max_idx and ptr < len(wanted):
            if not cap.grab():
                break
            if idx == wanted[ptr]:
                ok, bgr = cap.retrieve()
                if ok and bgr is not None:
                    frames[idx] = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
                ptr += 1
            idx += 1
    finally:
        cap.release()
    return frames


def _find_stationary_frames(
    frame_rows: Sequence[Mapping[str, Any]],
    motion_rows: Sequence[Mapping[str, Any]],
    side: str,
    *,
    settle_window_s: float = 0.6,
    max_settle_ptp_deg: float = 0.15,
    time_offset_s: float = 0.0,
    max_bracket_gap_s: float = 0.35,
) -> list[dict[str, Any]]:
    """Align video frames to joint motion log and return strictly stationary frames with interpolated joints."""
    q_key = f"{side}_deg"
    valid_motion = [
        (float(r.get("t_mid_s", r.get("t_mono_s"))), [float(v) for v in r[q_key]])
        for r in motion_rows
        if q_key in r and len(r[q_key]) == 7
    ]
    if len(valid_motion) < 3:
        return []
    valid_motion.sort(key=lambda item: item[0])
    t_m = np.asarray([item[0] for item in valid_motion], dtype=np.float64)
    q_m = np.asarray([item[1] for item in valid_motion], dtype=np.float64)

    half_w = 0.5 * float(settle_window_s)
    min_span = 0.5 * float(settle_window_s)
    stationary: list[dict[str, Any]] = []

    for row in frame_rows:
        f_idx = int(row["frame_idx"])
        t_f = float(row["t_mono_s"])
        t_q = t_f + float(time_offset_s)
        lo = int(np.searchsorted(t_m, t_q - half_w, side="left"))
        hi = int(np.searchsorted(t_m, t_q + half_w, side="right"))
        if (hi - lo) < 3:
            continue
        if t_m[lo] > t_q or t_m[hi - 1] < t_q:
            continue
        if (t_m[hi - 1] - t_m[lo]) < min_span:
            continue
        pos = int(np.searchsorted(t_m, t_q, side="left"))
        if pos <= 0 or pos >= len(t_m):
            if pos == 0 and abs(t_m[0] - t_q) < 1e-6:
                q_interp = q_m[0]
            else:
                continue
        else:
            dt_bracket = float(t_m[pos] - t_m[pos - 1])
            if dt_bracket > max_bracket_gap_s:
                continue
            alpha = (t_q - float(t_m[pos - 1])) / max(dt_bracket, 1e-9)
            q_interp = (1.0 - alpha) * q_m[pos - 1] + alpha * q_m[pos]

        ptp_deg = float(np.max(np.ptp(q_m[lo:hi], axis=0)))
        if ptp_deg <= float(max_settle_ptp_deg):
            stationary.append(
                {
                    "frame_idx": f_idx,
                    "t_mono_s": t_f,
                    "settle_ptp_deg": round(ptp_deg, 4),
                    "joints_deg": [round(float(v), 5) for v in q_interp.tolist()],
                }
            )
    return stationary


def _group_plateaus(
    stationary: Sequence[dict[str, Any]],
    *,
    max_frame_gap: int = 3,
    max_time_gap_s: float = 0.35,
) -> list[list[dict[str, Any]]]:
    if not stationary:
        return []
    plateaus: list[list[dict[str, Any]]] = [[stationary[0]]]
    for item in stationary[1:]:
        prev = plateaus[-1][-1]
        if (item["frame_idx"] - prev["frame_idx"]) <= max_frame_gap and (
            item["t_mono_s"] - prev["t_mono_s"]
        ) <= max_time_gap_s:
            plateaus[-1].append(item)
        else:
            plateaus.append([item])
    return plateaus


def _select_diverse_samples(
    candidates: Sequence[dict[str, Any]],
    T_bgs: Sequence[np.ndarray],
    *,
    min_pos_m: float,
    min_rot_deg: float,
    max_samples: int,
) -> list[dict[str, Any]]:
    """Deduplicate nearby poses keeping best detection, then select up to max_samples maximizing diversity."""
    if not candidates:
        return []
    # 1. Greedy deduplication ordered by detection quality
    quality_order = sorted(
        range(len(candidates)),
        key=lambda i: (-int(candidates[i]["n_corners"]), float(candidates[i]["reproj_rms_px"]), float(candidates[i].get("settle_ptp_deg", 0.0))),
    )
    kept_idx: list[int] = []
    for i in quality_order:
        T_i = T_bgs[i]
        too_close = False
        for j in kept_idx:
            T_j = T_bgs[j]
            dpos = float(np.linalg.norm(T_i[:3, 3] - T_j[:3, 3]))
            drot = _geodesic_angle_deg(T_i[:3, :3], T_j[:3, :3])
            if dpos < min_pos_m and drot < min_rot_deg:
                too_close = True
                break
        if not too_close:
            kept_idx.append(i)

    # 2. If still above max_samples, farthest-point SE(3) sampling to maximize 6-DOF excitation
    if max_samples > 0 and len(kept_idx) > max_samples:
        selected = [kept_idx[0]]
        remaining = list(kept_idx[1:])
        while len(selected) < max_samples and remaining:
            best_rem = None
            best_dist = -1.0
            for cand_i in remaining:
                T_c = T_bgs[cand_i]
                min_d = min(
                    float(np.linalg.norm(T_c[:3, 3] - T_bgs[s][:3, 3])) / max(min_pos_m, 1e-4)
                    + _geodesic_angle_deg(T_c[:3, :3], T_bgs[s][:3, :3]) / max(min_rot_deg, 1e-4)
                    for s in selected
                )
                if min_d > best_dist:
                    best_dist = min_d
                    best_rem = cand_i
            assert best_rem is not None
            selected.append(best_rem)
            remaining.remove(best_rem)
        kept_idx = selected

    # Restore chronological order for meaningful contiguous holdout splits
    kept_idx.sort(key=lambda i: int(candidates[i].get("frame_idx", i)))
    return [candidates[i] for i in kept_idx]


def extract_session_captures(
    session_dir: str | Path,
    *,
    urdf_path: str | Path = DEFAULT_URDF_PATH,
    settle_window_s: float = 0.6,
    max_settle_ptp_deg: float = 0.15,
    time_offset_s: float = 0.0,
    min_corners: int = 12,
    max_pnp_rms_px: float = 1.2,
    min_pos_m: float = 0.030,
    min_rot_deg: float = 8.0,
    max_samples: int = 24,
    target_high_samples: int = 8,
    max_image_diff: float = 10.0,
) -> dict[str, Any]:
    """Step-2a offline extractor: parse recorded videos & motion JSONLs into a captures document."""
    root = Path(session_dir)
    session = json.loads((root / "session.json").read_text(encoding="utf-8"))
    spec = CharucoBoardSpec(**session.get("board", {}))
    cameras_meta: dict[str, Any] = dict(session.get("cameras") or {})
    segments: dict[str, Any] = dict(session.get("segments") or {})
    chain = UrdfArmChain(urdf_path)

    doc: dict[str, Any] = {
        "board": session.get("board", asdict(spec)),
        "camera_intrinsics": cameras_meta,
        "cam_high_samples": [],
        "cam_left_wrist_samples": [],
        "cam_right_wrist_samples": [],
        "extraction_summary": {
            "session_dir": str(root),
            "params": {
                "settle_window_s": float(settle_window_s),
                "max_settle_ptp_deg": float(max_settle_ptp_deg),
                "time_offset_s": float(time_offset_s),
                "min_corners": int(min_corners),
                "max_pnp_rms_px": float(max_pnp_rms_px),
                "min_pos_m": float(min_pos_m),
                "min_rot_deg": float(min_rot_deg),
                "max_samples": int(max_samples),
            },
            "segments": {},
        },
    }

    # 1. Extract cam_high static keyframes
    if "high" in segments:
        seg = segments["high"]
        cam_info = seg["cameras"]["cam_high"]
        frame_rows = _read_jsonl(root / cam_info["frames_jsonl"])
        n_total = len(frame_rows)
        cand_pos = sorted(
            {int(round(i)) for i in np.linspace(0, max(0, n_total - 1), min(n_total, max(30, target_high_samples * 3)))}
        )
        cand_indices = [int(frame_rows[p]["frame_idx"]) for p in cand_pos]
        decoded = _read_video_frames_by_index(root / cam_info["video"], cand_indices)
        K = np.asarray(cameras_meta["cam_high"]["camera_matrix"], dtype=np.float64)
        D = np.asarray(cameras_meta["cam_high"]["distortion_coefficients"], dtype=np.float64)
        valid_high: list[dict[str, Any]] = []
        for p in cand_pos:
            f_idx = int(frame_rows[p]["frame_idx"])
            img = decoded.get(f_idx)
            if img is None:
                continue
            try:
                det = detect_charuco_corners(img, K, D, spec, min_corners=min(min_corners, 8))
            except Exception:
                continue
            if det["reproj_rms_px"] > max_pnp_rms_px:
                continue
            valid_high.append(
                {
                    "frame_idx": f_idx,
                    "t_mono_s": float(frame_rows[p]["t_mono_s"]),
                    "T_cam_board": det["T_cam_board"].tolist(),
                    "reproj_rms_px": round(float(det["reproj_rms_px"]), 4),
                    "n_corners": int(det["n_corners"]),
                    "corner_ids": det["corner_ids"],
                    "corners_px": det["corners_px"],
                }
            )
        valid_high.sort(key=lambda s: (-int(s["n_corners"]), float(s["reproj_rms_px"]), int(s["frame_idx"])))
        selected_high = sorted(valid_high[:target_high_samples], key=lambda s: int(s["frame_idx"]))
        doc["cam_high_samples"] = selected_high
        doc["extraction_summary"]["segments"]["high"] = {
            "total_frames": n_total,
            "tested_frames": len(cand_pos),
            "valid_detections": len(valid_high),
            "selected_samples": len(selected_high),
        }

    # 2. Extract left & right eye-in-hand stationary keyframes
    for side in ("left", "right"):
        if side not in segments:
            continue
        seg = segments[side]
        cam_name = f"cam_{side}_wrist"
        cam_info = seg["cameras"][cam_name]
        frame_rows = _read_jsonl(root / cam_info["frames_jsonl"])
        motion_rows = _read_jsonl(root / seg["motion_jsonl"]) if seg.get("motion_jsonl") else []

        stationary = _find_stationary_frames(
            frame_rows,
            motion_rows,
            side,
            settle_window_s=settle_window_s,
            max_settle_ptp_deg=max_settle_ptp_deg,
            time_offset_s=time_offset_s,
        )
        plateaus = _group_plateaus(stationary)

        # Pick up to 5 evenly-spaced core frames per plateau (plus immediate neighbor for image stability)
        plateau_candidates: list[list[dict[str, Any]]] = []
        decode_indices: set[int] = set()
        for plat in plateaus:
            if len(plat) >= 5:
                trim = max(1, int(round(len(plat) * 0.15)))
                core = plat[trim : len(plat) - trim] or plat
            else:
                core = plat
            pick_pos = sorted({int(round(i)) for i in np.linspace(0, len(core) - 1, min(len(core), 5))})
            picks = [core[p] for p in pick_pos]
            plateau_candidates.append(picks)
            for item in picks:
                f_idx = int(item["frame_idx"])
                decode_indices.add(f_idx)
                if f_idx > 0:
                    decode_indices.add(f_idx - 1)

        decoded = _read_video_frames_by_index(root / cam_info["video"], sorted(decode_indices))
        K = np.asarray(cameras_meta[cam_name]["camera_matrix"], dtype=np.float64)
        D = np.asarray(cameras_meta[cam_name]["distortion_coefficients"], dtype=np.float64)

        best_per_plateau: list[dict[str, Any]] = []
        rejected_blur = 0
        for picks in plateau_candidates:
            plat_valid: list[dict[str, Any]] = []
            for item in picks:
                f_idx = int(item["frame_idx"])
                img = decoded.get(f_idx)
                if img is None:
                    continue
                prev_img = decoded.get(f_idx - 1)
                if prev_img is not None and max_image_diff > 0.0:
                    diff = float(
                        np.mean(
                            np.abs(
                                cv2.cvtColor(img, cv2.COLOR_RGB2GRAY).astype(np.float32)
                                - cv2.cvtColor(prev_img, cv2.COLOR_RGB2GRAY).astype(np.float32)
                            )
                        )
                    )
                    if diff > max_image_diff:
                        rejected_blur += 1
                        continue
                try:
                    det = detect_charuco_corners(img, K, D, spec, min_corners=min_corners)
                except Exception:
                    continue
                if det["reproj_rms_px"] > max_pnp_rms_px:
                    continue
                plat_valid.append(
                    {
                        "frame_idx": f_idx,
                        "t_mono_s": float(item["t_mono_s"]),
                        "settle_ptp_deg": float(item["settle_ptp_deg"]),
                        "joints_deg": list(item["joints_deg"]),
                        "T_cam_board": det["T_cam_board"].tolist(),
                        "reproj_rms_px": round(float(det["reproj_rms_px"]), 4),
                        "n_corners": int(det["n_corners"]),
                        "corner_ids": det["corner_ids"],
                        "corners_px": det["corners_px"],
                    }
                )
            if plat_valid:
                plat_valid.sort(
                    key=lambda s: (-int(s["n_corners"]), float(s["reproj_rms_px"]), float(s["settle_ptp_deg"]))
                )
                best_per_plateau.append(plat_valid[0])

        j_names = arm_joint_names(side)
        gripper_link = f"Arm_{'L' if side == 'left' else 'R'}_gripper_base"
        T_bgs = [
            chain.forward_kinematics(
                gripper_link,
                {n: math.radians(float(d)) for n, d in zip(j_names, s["joints_deg"], strict=True)},
            )
            for s in best_per_plateau
        ]
        selected = _select_diverse_samples(
            best_per_plateau,
            T_bgs,
            min_pos_m=min_pos_m,
            min_rot_deg=min_rot_deg,
            max_samples=max_samples,
        )
        doc[f"{cam_name}_samples"] = selected
        doc["extraction_summary"]["segments"][side] = {
            "total_frames": len(frame_rows),
            "motion_samples": len(motion_rows),
            "stationary_frames": len(stationary),
            "stationary_plateaus": len(plateaus),
            "valid_plateaus": len(best_per_plateau),
            "rejected_image_motion": rejected_blur,
            "selected_samples": len(selected),
        }

    # 3. Extract optional simultaneous dual_check verification samples
    if "dual_check" in segments:
        seg = segments["dual_check"]
        motion_rows = _read_jsonl(root / seg["motion_jsonl"]) if seg.get("motion_jsonl") else []
        verif: dict[str, list[dict[str, Any]]] = {}
        verif_intr: dict[str, Any] = {}
        for cam_name, cam_info in seg.get("cameras", {}).items():
            c_meta = cam_info.get("intrinsics") or cameras_meta.get(cam_name)
            if c_meta is None:
                continue
            verif_intr[cam_name] = c_meta
            frame_rows = _read_jsonl(root / cam_info["frames_jsonl"])
            K = np.asarray(c_meta["camera_matrix"], dtype=np.float64)
            D = np.asarray(c_meta["distortion_coefficients"], dtype=np.float64)
            if cam_name == "cam_high":
                picks = frame_rows[:: max(1, len(frame_rows) // 6)][:6]
            else:
                side = "left" if "left" in cam_name else "right"
                stat = _find_stationary_frames(
                    frame_rows,
                    motion_rows,
                    side,
                    settle_window_s=settle_window_s,
                    max_settle_ptp_deg=max_settle_ptp_deg,
                    time_offset_s=time_offset_s,
                )
                picks = stat[:: max(1, len(stat) // 6)][:6]
            decoded = _read_video_frames_by_index(root / cam_info["video"], [int(p["frame_idx"]) for p in picks])
            cam_verif: list[dict[str, Any]] = []
            for item in picks:
                img = decoded.get(int(item["frame_idx"]))
                if img is None:
                    continue
                try:
                    det = detect_charuco_corners(img, K, D, spec, min_corners=min(min_corners, 8))
                except Exception:
                    continue
                if det["reproj_rms_px"] > max_pnp_rms_px:
                    continue
                entry: dict[str, Any] = {
                    "frame_idx": int(item["frame_idx"]),
                    "t_mono_s": float(item["t_mono_s"]),
                    "T_cam_board": det["T_cam_board"].tolist(),
                    "reproj_rms_px": round(float(det["reproj_rms_px"]), 4),
                    "n_corners": int(det["n_corners"]),
                    "corner_ids": det["corner_ids"],
                    "corners_px": det["corners_px"],
                }
                if "joints_deg" in item:
                    entry["joints_deg"] = item["joints_deg"]
                cam_verif.append(entry)
            if cam_verif:
                verif[cam_name] = cam_verif
        if verif:
            doc["verification_samples"] = verif
            doc["verification_intrinsics"] = verif_intr

    # 4. Copy optional tabletop & common-point touches
    if session.get("table_plane_touches"):
        doc["table_plane_touches"] = session["table_plane_touches"]
    if "touch_common" in segments:
        touch_rows = _read_jsonl(root / segments["touch_common"]["file"])
        if touch_rows:
            doc["common_point_touches"] = touch_rows

    extracted_path = root / "extracted_captures.json"
    extracted_path.write_text(json.dumps(doc, indent=2, sort_keys=True), encoding="utf-8")
    return doc


def solve_session(
    session_dir: str | Path,
    *,
    urdf_path: str | Path = DEFAULT_URDF_PATH,
    settle_window_s: float = 0.6,
    max_settle_ptp_deg: float = 0.15,
    time_offset_s: float = 0.0,
    min_corners: int = 12,
    max_pnp_rms_px: float = 1.2,
    min_pos_m: float = 0.030,
    min_rot_deg: float = 8.0,
    max_samples: int = 24,
    max_reproj_px: float = DEFAULT_MAX_REPROJ_PX,
) -> dict[str, Any]:
    """Run full Step-2 offline pipeline: extract stationary keyframes from videos + joint BA solve."""
    doc = extract_session_captures(
        session_dir,
        urdf_path=urdf_path,
        settle_window_s=settle_window_s,
        max_settle_ptp_deg=max_settle_ptp_deg,
        time_offset_s=time_offset_s,
        min_corners=min_corners,
        max_pnp_rms_px=max_pnp_rms_px,
        min_pos_m=min_pos_m,
        min_rot_deg=min_rot_deg,
        max_samples=max_samples,
    )
    result = solve_captures_document(doc, urdf_path=urdf_path, max_reproj_px=max_reproj_px)
    result["extraction_summary"] = doc.get("extraction_summary", {})
    return result


def _print_result_summary(result: Mapping[str, Any]) -> None:
    print("\n=== Joint Common-Board Calibration Summary (remapped pixels) ===")
    if "table" in result:
        t = result["table"]
        print(
            f"  table: source={t.get('source')} top_z={t.get('top_z_m')} m "
            f"board_tilt={t.get('board_tilt_deg', '-')} deg"
        )
    if "dual_arm_consistency" in result:
        d = result["dual_arm_consistency"]
        print(
            f"  dual-arm independent check: gap={d['independent_board_gap_mm']:.2f} mm "
            f"delta_xyz={d['dual_arm_board_delta_m']} m rot_diff={d['dual_arm_board_rot_diff_deg']:.3f} deg"
        )
    if "common_point_touch_check" in result:
        c = result["common_point_touch_check"]
        print(
            f"  common-point physical touch ({c['pair_count']} pairs): "
            f"mean(L-R)={c['mean_left_minus_right_mm']} mm (norm={c['mean_norm_mm']:.2f} mm)"
        )
    val = result.get("validation", {})
    thresh = float(val.get("max_reproj_px_threshold", DEFAULT_MAX_REPROJ_PX))
    for cam in ("cam_high", "cam_left_wrist", "cam_right_wrist"):
        if cam not in result:
            continue
        info = result[cam]
        parts = [f"n={info['sample_count']}"]
        for key, m in info.items():
            if key.startswith("reproj_"):
                _, size, tag = key.split("_", 2)
                parts.append(
                    f"{tag} {size}: rms={m['rms_px']:.2f} max={m['max_px']:.2f} "
                    f"(>={thresh:g}px:{m['n_at_or_above_3px']}/{m['n_points']})"
                )
        if "excitation" in info:
            ex = info["excitation"]
            parts.append(f"cond={ex['rot_condition_ratio']}")
        if "intrinsics_diagnostic" in info:
            idg = info["intrinsics_diagnostic"]
            parts.append(f"dfocal={idg['focal_diff_pct']}%")
        print(f"  {cam:16s}: " + " | ".join(parts))

    for key, verification in result.items():
        if not key.startswith("independent_verification_"):
            continue
        size = key.removeprefix("independent_verification_")
        for cam, vm in verification.items():
            print(
                f"  verify {cam} {size}: rms={vm['rms_px']:.2f} max={vm['max_px']:.2f} "
                f"(>={thresh:g}px:{vm['n_at_or_above_3px']}/{vm['n_points']}, src={vm['pixel_source']})"
            )

    status = "PASSED" if val.get("passed") else "FAILED"
    print(f"=== VALIDATION GATE (<{thresh:.1f} px): {status} ===")
    for w in val.get("warnings", []):
        print(f"  [WARN] {w}")
    for f in val.get("failures", []):
        print(f"  [FAIL] {f}")


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path("/app/configs/devices.yaml"))
    parser.add_argument("--urdf", type=Path, default=DEFAULT_URDF_PATH)
    parser.add_argument("--squares-x", type=int, default=7)
    parser.add_argument("--squares-y", type=int, default=5)
    parser.add_argument("--square-length-m", type=float, default=0.030)
    parser.add_argument("--marker-length-m", type=float, default=0.022)
    parser.add_argument("--board-thickness-m", type=float, default=0.003)
    parser.add_argument("--generate-board-png", type=Path, default=None)
    parser.add_argument("--generate-board-pdf", type=Path, default=None)

    # Step 1: Online recording of raw video + motion JSONL
    parser.add_argument(
        "--record",
        choices=("high", "left", "right", "dual_check", "touch_common", "table_touch"),
        default=None,
        help="Step 1: record raw camera video and joint motion log into --session-dir",
    )
    parser.add_argument("--session-dir", type=Path, default=DEFAULT_SESSION_DIR)
    parser.add_argument("--duration-s", type=float, default=None)
    parser.add_argument("--record-fps", type=float, default=None)
    parser.add_argument("--flange-to-tip-m", type=float, default=0.244)
    parser.add_argument(
        "--preview-port",
        type=int,
        default=8765,
        help="HTTP port for live MJPEG recording preview (0 to disable)",
    )

    # Step 2: Offline extraction + joint optimization + holdout validation
    parser.add_argument(
        "--solve-session",
        type=Path,
        default=None,
        help="Step 2: extract stationary keyframes from recorded session dir and run joint BA solve",
    )
    parser.add_argument(
        "--solve-captures",
        type=Path,
        default=None,
        help="Step 2 (JSON only): solve directly from an existing captures JSON",
    )
    parser.add_argument(
        "--eval-current-remap",
        action="store_true",
        help="Evaluate recorded corners at the target geometry from --config",
    )
    parser.add_argument("--settle-window-s", type=float, default=0.6)
    parser.add_argument("--max-settle-ptp-deg", type=float, default=0.15)
    parser.add_argument("--time-offset-s", type=float, default=0.0)
    parser.add_argument("--min-corners", type=int, default=12)
    parser.add_argument("--max-pnp-rms-px", type=float, default=1.2)
    parser.add_argument("--min-pos-m", type=float, default=0.030)
    parser.add_argument("--min-rot-deg", type=float, default=8.0)
    parser.add_argument("--max-samples", type=int, default=24)
    parser.add_argument("--max-reproj-px", type=float, default=DEFAULT_MAX_REPROJ_PX)
    parser.add_argument("--output", type=Path, default=None)
    args = parser.parse_args(argv)

    selected_actions = [
        name
        for name, enabled in (
            ("--record", args.record is not None),
            ("--solve-session", args.solve_session is not None),
            ("--solve-captures", args.solve_captures is not None),
        )
        if enabled
    ]
    if len(selected_actions) > 1:
        parser.error(f"mutually exclusive options cannot be combined: {', '.join(selected_actions)}")
    if args.eval_current_remap and args.solve_captures is None:
        parser.error("--eval-current-remap requires --solve-captures")

    spec = CharucoBoardSpec(
        squares_x=args.squares_x,
        squares_y=args.squares_y,
        square_length_m=args.square_length_m,
        marker_length_m=args.marker_length_m,
        board_thickness_m=args.board_thickness_m,
    )

    if args.generate_board_png is not None:
        dest = generate_board_image(spec, args.generate_board_png)
        print(f"[calibrate_handeye] generated board PNG: {dest}")
    if args.generate_board_pdf is not None:
        dest = generate_board_pdf(spec, args.generate_board_pdf)
        print(f"[calibrate_handeye] generated board PDF: {dest}")
    if (
        (args.generate_board_png is not None or args.generate_board_pdf is not None)
        and not selected_actions
    ):
        return 0

    if args.record is not None:
        from robot_backend_hardware.tianji.calibration.handeye_recorder import record_calibration_segment

        print(
            f"[calibrate_handeye] mode=record:{args.record} config={args.config} urdf={args.urdf} "
            f"board={spec.squares_x}x{spec.squares_y} ({spec.square_length_m*1000:.1f}mm sq, "
            f"thickness={spec.board_thickness_m*1000:.1f}mm) session={args.session_dir}"
        )
        record_calibration_segment(
            args.config,
            args.urdf,
            spec,
            args.session_dir,
            args.record,
            duration_s=args.duration_s,
            record_fps=args.record_fps,
            flange_to_tip_m=args.flange_to_tip_m,
            preview_port=args.preview_port,
        )
        return 0

    output_path = args.output
    if output_path is None:
        output_path = (args.solve_session / "handeye_result.json") if args.solve_session is not None else DEFAULT_OUTPUT_PATH

    if args.solve_session is not None:
        print(
            f"[calibrate_handeye] mode=solve_session session={args.solve_session} urdf={args.urdf} "
            f"output={output_path} settle={args.settle_window_s}s/ptp<={args.max_settle_ptp_deg}deg "
            f"min_corners={args.min_corners} max_pnp_rms={args.max_pnp_rms_px}px "
            f"max_samples={args.max_samples} gate<{args.max_reproj_px}px"
        )
        result = solve_session(
            args.solve_session,
            urdf_path=args.urdf,
            settle_window_s=args.settle_window_s,
            max_settle_ptp_deg=args.max_settle_ptp_deg,
            time_offset_s=args.time_offset_s,
            min_corners=args.min_corners,
            max_pnp_rms_px=args.max_pnp_rms_px,
            min_pos_m=args.min_pos_m,
            min_rot_deg=args.min_rot_deg,
            max_samples=args.max_samples,
            max_reproj_px=args.max_reproj_px,
        )
    elif args.solve_captures is not None:
        print(
            f"[calibrate_handeye] mode=solve_captures captures={args.solve_captures} urdf={args.urdf} "
            f"output={output_path} gate<{args.max_reproj_px}px"
        )
        doc = json.loads(args.solve_captures.read_text(encoding="utf-8"))
        if args.eval_current_remap:
            from robot_backend_hardware.tianji.config import load_config

            remaps = {
                camera.name: camera.remap.model_dump(exclude={"enabled"})
                for camera in load_config(args.config).cameras
                if camera.remap is not None and camera.remap.enabled
            }
            for metadata_key in ("camera_intrinsics", "verification_intrinsics"):
                for camera, metadata in (doc.get(metadata_key) or {}).items():
                    if camera in remaps:
                        metadata["eval_remap"] = remaps[camera]
            print(f"[calibrate_handeye] evaluation remap: {args.config}")
        result = solve_captures_document(doc, urdf_path=args.urdf, max_reproj_px=args.max_reproj_px)
    else:
        raise SystemExit(
            "--record, --solve-session, --solve-captures, --generate-board-png, or --generate-board-pdf is required"
        )

    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(json.dumps(result, indent=2, sort_keys=True), encoding="utf-8")
    print(f"[calibrate_handeye] saved {output_path}")
    _print_result_summary(result)
    return 0 if result.get("validation", {}).get("passed", False) else 1


if __name__ == "__main__":
    raise SystemExit(main())
