"""ChArUco board hand-eye, table-plane, and TCP calibration solvers."""
from __future__ import annotations

import argparse
import json
import math
import threading
import time
import zlib
from dataclasses import asdict, dataclass
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Sequence

import cv2
import numpy as np

from robot_backend_hardware.tianji.calibration.fk_reconcile import (
    DEFAULT_URDF_PATH,
    UrdfArmChain,
    _geodesic_angle_deg,
    arm_joint_names,
)


DEFAULT_OUTPUT_PATH = Path("/data/_system/debug/tianji_calibration/handeye_result.json")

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

    # Margin annotations pointing to the 4 outer inner chessboard corners
    for label, cy, cx, tx in (
        (f"ID {tl_id}", y0 + sq_px, x0 + sq_px, max(20, x0 - 240)),
        (f"ID {bl_id}", y0 + inner_y * sq_px, x0 + sq_px, max(20, x0 - 240)),
        (f"ID {tr_id}", y0 + sq_px, x0 + inner_x * sq_px, min(page_w_px - 220, x0 + board_w_px + 24)),
        (f"ID {br_id}", y0 + inner_y * sq_px, x0 + inner_x * sq_px, min(page_w_px - 220, x0 + board_w_px + 24)),
    ):
        cv2.putText(canvas, label, (tx, cy + 12), cv2.FONT_HERSHEY_SIMPLEX, 1.0, 0, 2, cv2.LINE_AA)
        edge_x = x0 - 8 if tx < x0 else x0 + board_w_px + 8
        cv2.line(canvas, (tx + (140 if tx < x0 else -8), cy), (edge_x, cy), 0, 2)

    # 100.0 mm verification scale bar at bottom margin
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

    # Wrap lossless grayscale raster in an exact A4 landscape PDF (841.89 x 595.28 pt)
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


def detect_charuco_pose(
    image_rgb: np.ndarray,
    camera_matrix: np.ndarray | Sequence[Sequence[float]],
    dist_coeffs: np.ndarray | Sequence[float] | None,
    spec: CharucoBoardSpec,
    *,
    min_corners: int = 6,
) -> tuple[np.ndarray, float, int]:
    """Detect a ChArUco board in an RGB/grayscale image and return (T_cam_board, reproj_rms_px, n_corners)."""
    board = create_charuco_board(spec)
    det_params = cv2.aruco.DetectorParameters()
    det_params.minMarkerPerimeterRate = 0.01
    det_params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    detector = cv2.aruco.CharucoDetector(board, detectorParams=det_params)
    gray = cv2.cvtColor(image_rgb, cv2.COLOR_RGB2GRAY) if image_rgb.ndim == 3 else image_rgb
    charuco_corners, charuco_ids, _, _ = detector.detectBoard(gray)
    if charuco_corners is None or charuco_ids is None or len(charuco_ids) < min_corners:
        count = 0 if charuco_ids is None else len(charuco_ids)
        raise ValueError(f"Detected only {count} ChArUco corners (need >= {min_corners})")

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
    return T_cam_board, rms_px, int(len(charuco_ids))


def solve_tcp_offset_from_pivot_touches(
    flange_poses_base: Sequence[np.ndarray],
) -> tuple[np.ndarray, np.ndarray, float]:
    """Solve flange-local TCP offset by pivoting around a fixed world contact point.

    For each pose i: R_i @ p_tcp_flange + t_i = p_world_pivot  =>  [R_i, -I] x = -t_i.
    Returns (p_tcp_flange_m, p_world_pivot_m, rms_residual_m).
    """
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
    """Kabsch rigid alignment from robot touch poses to ChArUco board points.

    Computes world touch point p_base_i = R_i @ tcp_offset + t_i and aligns to p_board_i,
    returning (T_base_board, table_top_z_m, rms_fit_error_m).
    """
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


def solve_captures_document(
    document: dict[str, Any],
    *,
    urdf_path: str | Path = DEFAULT_URDF_PATH,
) -> dict[str, Any]:
    """Solve hand-eye, table_top_z, dual-arm consistency, and TCP from a capture JSON."""
    spec = CharucoBoardSpec(**document.get("board", {}))
    all_corners = board_corner_points(spec)
    chain = UrdfArmChain(urdf_path)
    out: dict[str, Any] = {"board": document.get("board", {})}

    def fk_for(entry: dict[str, Any], side: str, target_link: str) -> np.ndarray:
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
                "rms_residual_mm": rms_m * 1000.0,
            }

    T_base_board = None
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
        T_base_board, table_z, rms_m = solve_table_board_pose_from_touches(
            touch_poses, pts_board, tcp_vec, board_thickness_m=spec.board_thickness_m
        )
        out["table"] = {
            "source": "board_touches",
            "top_z_m": round(table_z, 6),
            "rms_fit_mm": rms_m * 1000.0,
            "T_base_board": T_base_board.tolist(),
        }

    # Solve wrist Eye-in-Hand first so they can derive T_base_board when corner touches are absent.
    wrist_board_estimates: dict[str, tuple[np.ndarray, float]] = {}
    for side, key in (("left", "cam_left_wrist_samples"), ("right", "cam_right_wrist_samples")):
        pairs = document.get(key) or []
        if len(pairs) < 3:
            continue
        gripper_link = f"Arm_{'L' if side == 'left' else 'R'}_gripper_base"
        T_bg_list = [fk_for(p, side, gripper_link) for p in pairs]
        T_cb_list = [np.asarray(p["T_cam_board"], dtype=np.float64) for p in pairs]
        T_gc, spread_mm = solve_eye_in_hand(T_bg_list, T_cb_list)
        board_poses = [T_bg @ T_gc @ T_cb for T_bg, T_cb in zip(T_bg_list, T_cb_list, strict=True)]
        T_bb_side, board_spread_mm = _average_transforms(board_poses)
        wrist_board_estimates[side] = (T_bb_side, board_spread_mm)
        mj = mujoco_camera_pose(T_gc)
        out[f"cam_{side}_wrist"] = {
            "parent": gripper_link,
            "sample_count": len(pairs),
            "consistency_spread_mm": round(spread_mm, 3),
            "board_spread_mm": round(board_spread_mm, 3),
            "T_gripper_cam_cv": T_gc.tolist(),
            "T_base_board_estimate": T_bb_side.tolist(),
            "mujoco": mj,
        }

    if "left" in wrist_board_estimates and "right" in wrist_board_estimates:
        T_left, _ = wrist_board_estimates["left"]
        T_right, _ = wrist_board_estimates["right"]
        delta_m = (T_left[:3, 3] - T_right[:3, 3]).tolist()
        rot_diff_deg = _geodesic_angle_deg(T_left[:3, :3], T_right[:3, :3])
        out["dual_arm_consistency"] = {
            "dual_arm_board_delta_m": [round(float(v), 5) for v in delta_m],
            "dual_arm_board_rot_diff_deg": round(float(rot_diff_deg), 3),
            "note": "delta_y ~ +0.052m indicates 349mm stand spacing vs URDF 401mm; ~0.0m confirms 401mm",
        }

    if T_base_board is None and "T_base_board" in document:
        T_base_board = np.asarray(document["T_base_board"], dtype=np.float64)
    if T_base_board is None and wrist_board_estimates:
        if "left" in wrist_board_estimates and "right" in wrist_board_estimates:
            T_l, sp_l = wrist_board_estimates["left"]
            T_r, sp_r = wrist_board_estimates["right"]
            if float(np.linalg.norm(T_l[:3, 3] - T_r[:3, 3])) < 0.015:
                T_base_board, _ = _average_transforms([T_l, T_r])
            else:
                T_base_board = T_r if sp_r <= sp_l else T_l
        else:
            T_base_board = next(iter(wrist_board_estimates.values()))[0]
        board_normal_z = float(T_base_board[2, 2])
        tilt_deg = math.degrees(math.acos(max(-1.0, min(1.0, abs(board_normal_z)))))
        table_z = float(T_base_board[2, 3] - spec.board_thickness_m)
        out["table"] = {
            "source": "eye_in_hand",
            "top_z_m": round(table_z, 6),
            "board_tilt_deg": round(tilt_deg, 3),
            "T_base_board": T_base_board.tolist(),
        }

    if document.get("cam_high_samples"):
        if T_base_board is None:
            raise ValueError("cam_high_samples requires solved or provided T_base_board")
        T_cb_list = [np.asarray(s["T_cam_board"], dtype=np.float64) for s in document["cam_high_samples"]]
        T_base_cam, spread_mm = solve_eye_to_hand_from_board(T_base_board, T_cb_list)
        mj = mujoco_camera_pose(T_base_cam)
        out["cam_high"] = {
            "parent": "ZJ_Robot_link",
            "sample_count": len(T_cb_list),
            "spread_mm": round(spread_mm, 3),
            "T_base_cam_cv": T_base_cam.tolist(),
            "mujoco": mj,
        }

    if document.get("table_plane_touches"):
        touch_check: dict[str, Any] = {}
        ref_z = out.get("table", {}).get("top_z_m")
        for side, entry in document["table_plane_touches"].items():
            if side not in ("left", "right"):
                continue
            gripper_link = f"Arm_{'L' if side == 'left' else 'R'}_gripper_base"
            T_bg = fk_for(entry, side, gripper_link)
            flange_to_tip_m = float(entry.get("flange_to_tip_m", 0.220))
            p_tip = (T_bg @ np.array([0.0, -flange_to_tip_m, 0.0, 1.0], dtype=np.float64))[:3]
            touch_z = float(p_tip[2])
            rec: dict[str, Any] = {
                "flange_to_tip_m": flange_to_tip_m,
                "tip_xyz_m": [round(float(v), 5) for v in p_tip.tolist()],
                "touch_table_top_z_m": round(touch_z, 6),
            }
            if ref_z is not None:
                rec["z_diff_mm"] = round((touch_z - float(ref_z)) * 1000.0, 2)
            touch_check[side] = rec
        if touch_check:
            out["table_touch_check"] = touch_check

    return out


def _run_interactive_capture(
    config_path: Path,
    spec: CharucoBoardSpec,
    capture_output: Path,
) -> dict[str, Any]:
    """Read-only drag-mode capture helper for TCP/table touches and multi-view hand-eye."""
    from robot_backend_hardware.common.camera.capture import MultiCameraCapture
    from robot_backend_hardware.tianji.apex_sdk import ApexClient
    from robot_backend_hardware.tianji.config import load_config

    cfg = load_config(config_path)
    rs_configs = [
        cam.model_copy(update={"remap": None})
        for cam in cfg.cameras
        if cam.backend == "realsense" and cam.name in ("cam_high", "cam_left_wrist", "cam_right_wrist")
    ]
    cameras = MultiCameraCapture(rs_configs)
    start_res = cameras.start_all()
    missing = [c.name for c in rs_configs if not start_res.get(c.name, False)]
    if missing:
        cameras.stop_all()
        raise RuntimeError(f"Failed to start RealSense cameras: {missing}")

    time.sleep(0.8)
    intrinsics = cameras.get_intrinsics()
    cam_intr: dict[str, tuple[np.ndarray, np.ndarray]] = {}
    for name in ("cam_high", "cam_left_wrist", "cam_right_wrist"):
        info = intrinsics[name]
        cam_intr[name] = (
            np.asarray(info["camera_matrix"], dtype=np.float64),
            np.asarray(info["distortion_coefficients"], dtype=np.float64),
        )

    inner_x = spec.squares_x - 1
    inner_y = spec.squares_y - 1
    corner_ids = [0, inner_x - 1, (inner_y - 1) * inner_x, inner_y * inner_x - 1]

    doc: dict[str, Any] = {
        "board": asdict(spec),
        "camera_intrinsics": {
            k: {"camera_matrix": v[0].tolist(), "distortion_coefficients": v[1].tolist()}
            for k, v in cam_intr.items()
        },
        "pivot_touches_right": [],
        "pivot_touches_left": [],
        "board_touches": None,
        "left_board_touches": [],
        "cam_high_samples": [],
        "cam_left_wrist_samples": [],
        "cam_right_wrist_samples": [],
    }

    try:
        with ApexClient(cfg.arms.host, timeout=cfg.arms.connect_timeout_s) as client:
            print("\n[interactive] Connected to APEX (read-only) and 3 RealSense cameras (raw 640x480).")
            print("[interactive] Put arms in zero-torque drag mode on the teach pendant when dragging.\n")

            # 1. Optional 4-pose pivot TCP touches for right arm
            ans = input("Step C.1: Collect >=4 pivot touches on RIGHT arm for TCP calibration? [y/N]: ").strip().lower()
            if ans == "y":
                print("  Close right gripper tip onto a fixed point on the table, tilt wrist to >=4 orientations.")
                while True:
                    cmd = input(f"  Pivot sample #{len(doc['pivot_touches_right'])+1}: [Enter]=record, 'd'=done: ").strip().lower()
                    if cmd == "d":
                        break
                    doc["pivot_touches_right"].append({"joints_deg": client.get_joint_positions(cfg.arms.right_arm, timeout=2.0)})
                    print(f"    recorded ({len(doc['pivot_touches_right'])} total)")

            # 2. 4-corner board touches for table.top_z + T_base_board
            ans = input("\nStep C.2: Collect 4 ChArUco corner touches with RIGHT arm? [Y/n]: ").strip().lower()
            if ans != "n":
                touches = []
                for cid in corner_ids:
                    input(f"  Touch board inner corner ID {cid} with closed right gripper tip, then press [Enter]...")
                    touches.append({"joints_deg": client.get_joint_positions(cfg.arms.right_arm, timeout=2.0)})
                doc["board_touches"] = {
                    "side": "right",
                    "corner_ids": corner_ids,
                    "touches": touches,
                    "tcp_offset_flange_m": [0.0, -0.236, 0.0],
                }
                if doc["pivot_touches_right"]:
                    doc["board_touches"].pop("tcp_offset_flange_m", None)

            # 3. Optional left-arm touch on board corners to verify shoulder spacing
            ans = input("\nStep C.3: Touch >=1 board corner with LEFT arm to cross-check shoulder width? [Y/n]: ").strip().lower()
            if ans != "n":
                for cid in (corner_ids[0], corner_ids[1]):
                    cmd = input(f"  Touch corner ID {cid} with LEFT gripper tip ([Enter]=record, 's'=skip): ").strip().lower()
                    if cmd == "s":
                        continue
                    doc["left_board_touches"].append({
                        "corner_id": cid,
                        "joints_deg": client.get_joint_positions(cfg.arms.left_arm, timeout=2.0),
                    })

            # 4. Multi-view ChArUco captures
            for cam_name, key, arm_name, min_n in (
                ("cam_high", "cam_high_samples", None, 3),
                ("cam_left_wrist", "cam_left_wrist_samples", cfg.arms.left_arm, 12),
                ("cam_right_wrist", "cam_right_wrist_samples", cfg.arms.right_arm, 12),
            ):
                print(f"\nStep C.4 ({cam_name}): Move arms clear / vary wrist 6-DOF poses seeing the board (need >= {min_n}).")
                while True:
                    cmd = input(f"  {cam_name} sample #{len(doc[key])+1}: [Enter]=capture, 'd'=done: ").strip().lower()
                    if cmd == "d":
                        break
                    frame = cameras.get_frame(cam_name)
                    if frame is None:
                        print("    [WARN] No frame yet, try again.")
                        continue
                    K, D = cam_intr[cam_name]
                    try:
                        T_cb, rms_px, n_corners = detect_charuco_pose(frame, K, D, spec)
                    except Exception as exc:
                        print(f"    [RETRY] Board not detected cleanly: {exc}")
                        continue
                    sample: dict[str, Any] = {
                        "T_cam_board": T_cb.tolist(),
                        "reproj_rms_px": round(rms_px, 4),
                        "n_corners": n_corners,
                    }
                    if arm_name is not None:
                        sample["joints_deg"] = client.get_joint_positions(arm_name, timeout=2.0)
                    doc[key].append(sample)
                    print(f"    [OK] corners={n_corners}, reproj_rms={rms_px:.3f}px (total={len(doc[key])})")
    finally:
        cameras.stop_all()

    capture_output.parent.mkdir(parents=True, exist_ok=True)
    capture_output.write_text(json.dumps(doc, indent=2, sort_keys=True), encoding="utf-8")
    print(f"[calibrate_handeye] saved interactive captures to {capture_output}")
    return doc


def _load_or_init_captures(path: Path, spec: CharucoBoardSpec) -> dict[str, Any]:
    if path.exists():
        doc = json.loads(path.read_text(encoding="utf-8"))
    else:
        doc = {}
    doc["board"] = asdict(spec)
    doc.setdefault("camera_intrinsics", {})
    doc.setdefault("cam_high_samples", [])
    doc.setdefault("cam_left_wrist_samples", [])
    doc.setdefault("cam_right_wrist_samples", [])
    doc.setdefault("table_plane_touches", {})
    return doc


def _save_captures(path: Path, doc: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(doc, indent=2, sort_keys=True), encoding="utf-8")


_PREVIEW_HTML = """<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8"/>
<meta name="viewport" content="width=device-width,initial-scale=1"/>
<title>{title} — ChArUco 标定实时引导</title>
<style>
  body {{ margin:0; padding:16px; background:#111418; color:#eef2f7; font-family:system-ui,-apple-system,sans-serif; }}
  .wrap {{ max-width:980px; margin:0 auto; }}
  .hdr {{ display:flex; align-items:baseline; justify-content:space-between; gap:16px; flex-wrap:wrap; }}
  .title {{ font-size:22px; font-weight:700; }}
  .count {{ font-size:40px; font-weight:800; color:#4ade80; }}
  .bar-bg {{ width:100%; height:14px; background:#232933; border-radius:999px; overflow:hidden; margin:10px 0 14px; }}
  .bar {{ height:100%; width:0%; background:linear-gradient(90deg,#22c55e,#38bdf8); transition:width .2s ease; }}
  .banner {{ padding:12px 16px; border-radius:10px; font-size:20px; font-weight:700; margin-bottom:12px; background:#1e293b; border-left:6px solid #64748b; }}
  .state-captured {{ background:#143623; border-left-color:#22c55e; color:#bbf7d0; }}
  .state-ready {{ background:#0e3342; border-left-color:#38bdf8; color:#bae6fd; }}
  .state-need_move {{ background:#3b260d; border-left-color:#f97316; color:#fed7aa; }}
  .state-moving {{ background:#362e0e; border-left-color:#eab308; color:#fef08a; }}
  .state-no_board {{ background:#3d161b; border-left-color:#ef4444; color:#fecaca; }}
  .metrics {{ display:grid; grid-template-columns:repeat(auto-fit,minmax(170px,1fr)); gap:8px; margin-bottom:12px; font-size:14px; }}
  .card {{ background:#1b2028; padding:8px 12px; border-radius:8px; }}
  .lbl {{ color:#94a3b8; font-size:12px; }}
  .val {{ font-size:18px; font-weight:700; margin-top:2px; }}
  img.feed {{ width:100%; max-width:960px; border-radius:10px; border:2px solid #334155; display:block; background:#000; }}
</style>
</head>
<body>
<div class="wrap">
  <div class="hdr">
    <div class="title" id="title">{title}</div>
    <div class="count"><span id="count">0</span> / <span id="target">18</span></div>
  </div>
  <div class="bar-bg"><div class="bar" id="bar"></div></div>
  <div class="banner" id="banner">正在初始化相机...</div>
  <div class="metrics">
    <div class="card"><div class="lbl">检测角点 (需 ≥10)</div><div class="val" id="corners">-</div></div>
    <div class="card"><div class="lbl">重投影误差 (需 ≤1.5px)</div><div class="val" id="rms">-</div></div>
    <div class="card"><div class="lbl">距最近已采位姿 (需 ≥3.5cm 或 ≥10°)</div><div class="val" id="delta">-</div></div>
    <div class="card"><div class="lbl">关节稳定度 (需 &lt;0.8°)</div><div class="val" id="ptp">-</div></div>
    <div class="card"><div class="lbl">剩余超时</div><div class="val" id="rem">-</div></div>
  </div>
  <img class="feed" src="/stream" alt="Live camera stream"/>
</div>
<script>
async function poll() {{
  try {{
    const r = await fetch('/status.json', {{cache: 'no-store'}});
    if (!r.ok) return;
    const s = await r.json();
    document.getElementById('count').textContent = s.count;
    document.getElementById('target').textContent = s.target;
    const pct = s.target > 0 ? Math.min(100, (100 * s.count / s.target)) : 0;
    document.getElementById('bar').style.width = pct.toFixed(1) + '%';
    const b = document.getElementById('banner');
    b.className = 'banner state-' + (s.state || 'moving');
    b.textContent = s.message || '';
    document.getElementById('corners').textContent = s.corners + ' / ' + (s.max_corners || 24);
    document.getElementById('rms').textContent = s.rms_px != null ? s.rms_px.toFixed(3) + ' px' : '-';
    document.getElementById('delta').textContent = s.dpos_cm != null ? (s.dpos_cm.toFixed(1) + ' cm / ' + s.drot_deg.toFixed(1) + '°') : '首帧任意';
    document.getElementById('ptp').textContent = s.ptp_deg != null ? s.ptp_deg.toFixed(2) + '°' : '-';
    document.getElementById('rem').textContent = s.remaining_s != null ? Math.max(0, Math.round(s.remaining_s)) + ' s' : '-';
  }} catch (e) {{}}
}}
setInterval(poll, 250);
poll();
</script>
</body>
</html>
"""


class _ReusableThreadingHTTPServer(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True


class _LivePreviewServer:
    """Zero-dependency local MJPEG + JSON HUD server for hand-eye auto-capture."""

    def __init__(self, port: int, title: str) -> None:
        self._port = int(port)
        self._title = title
        self._lock = threading.Lock()
        self._cond = threading.Condition(self._lock)
        self._seq = 0
        self._jpeg: bytes | None = None
        self._status: dict[str, Any] = {
            "title": title,
            "count": 0,
            "target": 18,
            "state": "moving",
            "message": "正在初始化...",
            "corners": 0,
            "max_corners": 24,
            "rms_px": None,
            "dpos_cm": None,
            "drot_deg": None,
            "ptp_deg": None,
            "remaining_s": None,
        }
        self._stopped = False
        self._server: _ReusableThreadingHTTPServer | None = None
        self._thread: threading.Thread | None = None

    def start(self) -> None:
        outer = self
        html_bytes = _PREVIEW_HTML.format(title=self._title).encode("utf-8")

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
                return

            def do_GET(self) -> None:  # noqa: N802
                path = self.path.split("?", 1)[0]
                if path == "/":
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html; charset=utf-8")
                    self.send_header("Cache-Control", "no-store")
                    self.send_header("Content-Length", str(len(html_bytes)))
                    self.end_headers()
                    self.wfile.write(html_bytes)
                    return
                if path == "/status.json":
                    with outer._lock:
                        payload = json.dumps(outer._status).encode("utf-8")
                    self.send_response(200)
                    self.send_header("Content-Type", "application/json; charset=utf-8")
                    self.send_header("Cache-Control", "no-store")
                    self.send_header("Content-Length", str(len(payload)))
                    self.end_headers()
                    self.wfile.write(payload)
                    return
                if path == "/stream":
                    self.send_response(200)
                    self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                    self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    last_seq = -1
                    try:
                        while not outer._stopped:
                            with outer._cond:
                                if outer._seq == last_seq:
                                    outer._cond.wait(timeout=0.2)
                                if outer._stopped:
                                    break
                                if outer._jpeg is None or outer._seq == last_seq:
                                    continue
                                jpeg = outer._jpeg
                                last_seq = outer._seq
                            header = (
                                b"--frame\r\n"
                                b"Content-Type: image/jpeg\r\n"
                                b"Content-Length: " + str(len(jpeg)).encode("ascii") + b"\r\n\r\n"
                            )
                            self.wfile.write(header + jpeg + b"\r\n")
                            self.wfile.flush()
                    except (BrokenPipeError, ConnectionResetError, OSError):
                        return
                    return
                self.send_error(404)

        self._server = _ReusableThreadingHTTPServer(("0.0.0.0", self._port), Handler)
        self._thread = threading.Thread(target=self._server.serve_forever, daemon=True)
        self._thread.start()

    def update(self, bgr_frame: np.ndarray, status: dict[str, Any]) -> None:
        ok, buf = cv2.imencode(".jpg", bgr_frame, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
        jpeg = buf.tobytes() if ok else None
        with self._cond:
            self._status = dict(status)
            if jpeg is not None:
                self._jpeg = jpeg
                self._seq += 1
            self._cond.notify_all()

    def stop(self) -> None:
        with self._cond:
            self._stopped = True
            self._cond.notify_all()
        if self._server is not None:
            self._server.shutdown()
            self._server.server_close()
            self._server = None
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None


def _run_auto_capture_arm(
    config_path: Path,
    urdf_path: Path,
    spec: CharucoBoardSpec,
    captures_path: Path,
    mode: str,
    *,
    target_samples: int,
    timeout_s: float,
    flange_to_tip_m: float,
    preview_port: int = 8765,
) -> None:
    """Hands-free motion-settled auto-capture for high/left/right or tabletop plane touch."""
    from robot_backend_hardware.common.camera.capture import RealSenseStream
    from robot_backend_hardware.tianji.apex_sdk import ApexClient
    from robot_backend_hardware.tianji.config import load_config

    cfg = load_config(config_path)
    doc = _load_or_init_captures(captures_path, spec)

    if mode in ("table_touch_left", "table_touch_right"):
        side = "left" if mode.endswith("left") else "right"
        arm_name = cfg.arms.left_arm if side == "left" else cfg.arms.right_arm
        chain = UrdfArmChain(urdf_path)
        j_names = arm_joint_names(side)
        gripper_link = f"Arm_{'L' if side == 'left' else 'R'}_gripper_base"
        with ApexClient(cfg.arms.host, timeout=cfg.arms.connect_timeout_s, enable_udp=False) as client:
            print(f"[auto_capture] waiting for {side} arm to hold steady on tabletop...")
            history: list[tuple[float, np.ndarray]] = []
            deadline = time.monotonic() + timeout_s
            while time.monotonic() < deadline:
                q = np.asarray(client.get_joint_positions_tcp(arm_name), dtype=np.float64)
                now = time.monotonic()
                history = [(t, x) for (t, x) in history if now - t <= 1.5]
                history.append((now, q))
                if len(history) >= 5 and (now - history[0][0]) >= 0.6:
                    qs = np.vstack([x for _, x in history])
                    if float(np.max(np.ptp(qs, axis=0))) < 0.4:
                        q_list = [round(float(v), 4) for v in q.tolist()]
                        T_bg = chain.forward_kinematics(
                            gripper_link,
                            {n: math.radians(d) for n, d in zip(j_names, q_list, strict=True)},
                        )
                        p_tip = (T_bg @ np.array([0.0, -flange_to_tip_m, 0.0, 1.0], dtype=np.float64))[:3]
                        doc["table_plane_touches"][side] = {
                            "joints_deg": q_list,
                            "flange_to_tip_m": float(flange_to_tip_m),
                        }
                        _save_captures(captures_path, doc)
                        print(
                            f"[auto_capture] saved table_plane_touches[{side}] "
                            f"tip_xyz={[round(float(v), 4) for v in p_tip.tolist()]}"
                        )
                        return
                time.sleep(0.02)
        raise TimeoutError(f"Timed out waiting for steady {side} tabletop touch")

    if mode == "high":
        cam_cfg = next(c for c in cfg.cameras if c.name == "cam_high")
        stream = None
        for w, h in ((1280, 720), (cam_cfg.width, cam_cfg.height)):
            cand = cam_cfg.model_copy(update={"width": w, "height": h, "remap": None})
            s = RealSenseStream(cand)
            if s.start():
                stream = s
                break
            s.stop()
        if stream is None:
            raise RuntimeError("Failed to start cam_high RealSense stream")
        try:
            time.sleep(1.0)
            intr = stream.get_intrinsics()
            K = np.asarray(intr["camera_matrix"], dtype=np.float64)
            D = np.asarray(intr["distortion_coefficients"], dtype=np.float64)
            doc["camera_intrinsics"]["cam_high"] = {
                "width": int(intr["width"]),
                "height": int(intr["height"]),
                "camera_matrix": K.tolist(),
                "distortion_coefficients": D.tolist(),
            }
            samples: list[dict[str, Any]] = []
            deadline = time.monotonic() + timeout_s
            saved_debug = False
            while len(samples) < target_samples and time.monotonic() < deadline:
                frame = stream.get_frame()
                if frame is None:
                    time.sleep(0.1)
                    continue
                try:
                    T_cb, rms_px, n_corners = detect_charuco_pose(frame, K, D, spec, min_corners=8)
                except Exception:
                    time.sleep(0.15)
                    continue
                if rms_px > 1.5:
                    time.sleep(0.15)
                    continue
                samples.append({
                    "T_cam_board": T_cb.tolist(),
                    "reproj_rms_px": round(rms_px, 4),
                    "n_corners": n_corners,
                })
                if not saved_debug:
                    board = create_charuco_board(spec)
                    det_params = cv2.aruco.DetectorParameters()
                    det_params.minMarkerPerimeterRate = 0.01
                    det_params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
                    detector = cv2.aruco.CharucoDetector(board, detectorParams=det_params)
                    bgr = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
                    cc, cid, _, _ = detector.detectBoard(cv2.cvtColor(frame, cv2.COLOR_RGB2GRAY))
                    if cc is not None and cid is not None:
                        cv2.aruco.drawDetectedCornersCharuco(bgr, cc, cid)
                    cv2.imwrite(str(captures_path.parent / "debug_cam_high_corners.png"), bgr)
                    saved_debug = True
                print(
                    f"[auto_capture] cam_high {len(samples)}/{target_samples} "
                    f"({intr['width']}x{intr['height']}) corners={n_corners} rms={rms_px:.3f}px"
                )
                time.sleep(0.25)
            if len(samples) < target_samples:
                raise TimeoutError(f"cam_high captured only {len(samples)}/{target_samples} valid frames")
            doc["cam_high_samples"] = samples
            _save_captures(captures_path, doc)
            print(f"[auto_capture] saved {len(samples)} cam_high samples to {captures_path}")
        finally:
            stream.stop()
        return

    # Eye-in-hand wrist auto-capture (left / right)
    side = mode
    cam_name = f"cam_{side}_wrist"
    arm_name = cfg.arms.left_arm if side == "left" else cfg.arms.right_arm
    sample_key = f"{cam_name}_samples"
    cam_cfg = next(c for c in cfg.cameras if c.name == cam_name).model_copy(update={"remap": None})
    stream = RealSenseStream(cam_cfg)
    if not stream.start():
        raise RuntimeError(f"Failed to start {cam_name}")

    chain = UrdfArmChain(urdf_path)
    j_names = arm_joint_names(side)
    gripper_link = f"Arm_{'L' if side == 'left' else 'R'}_gripper_base"

    def fk_bg(q_deg: Sequence[float]) -> np.ndarray:
        return chain.forward_kinematics(
            gripper_link, {n: math.radians(float(d)) for n, d in zip(j_names, q_deg, strict=True)}
        )

    board = create_charuco_board(spec)
    det_params = cv2.aruco.DetectorParameters()
    det_params.minMarkerPerimeterRate = 0.01
    det_params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    detector = cv2.aruco.CharucoDetector(board, detectorParams=det_params)
    max_corners = (spec.squares_x - 1) * (spec.squares_y - 1)

    preview: _LivePreviewServer | None = None
    if preview_port > 0:
        preview = _LivePreviewServer(preview_port, title=cam_name)
        preview.start()
        print(
            f"[auto_capture] live preview: http://localhost:{preview_port}/ "
            f"(listening on 0.0.0.0:{preview_port})",
            flush=True,
        )

    try:
        time.sleep(0.8)
        intr = stream.get_intrinsics()
        K = np.asarray(intr["camera_matrix"], dtype=np.float64)
        D = np.asarray(intr["distortion_coefficients"], dtype=np.float64)
        doc["camera_intrinsics"][cam_name] = {
            "width": int(intr["width"]),
            "height": int(intr["height"]),
            "camera_matrix": K.tolist(),
            "distortion_coefficients": D.tolist(),
        }
        samples: list[dict[str, Any]] = []
        recorded_T_bg: list[np.ndarray] = []
        history: list[tuple[float, np.ndarray]] = []
        last_status = 0.0
        flash_until = 0.0

        with ApexClient(cfg.arms.host, timeout=cfg.arms.connect_timeout_s, enable_udp=False) as client:
            print(f"[auto_capture] {cam_name}: drag wrist over board; pause ~0.5s at {target_samples} diverse poses...")
            deadline = time.monotonic() + timeout_s
            while len(samples) < target_samples and time.monotonic() < deadline:
                q = np.asarray(client.get_joint_positions_tcp(arm_name), dtype=np.float64)
                now = time.monotonic()
                remaining_s = deadline - now
                history = [(t, x) for (t, x) in history if now - t <= 0.45]
                history.append((now, q))
                steady = False
                ptp_deg: float | None = None
                if len(history) >= 2:
                    qs = np.vstack([x for _, x in history])
                    ptp_deg = float(np.max(np.ptp(qs, axis=0)))
                    if len(history) >= 3 and (now - history[0][0]) >= 0.35:
                        steady = ptp_deg < 0.8

                T_bg = fk_bg(q.tolist())
                min_dpos_m: float | None = None
                min_drot_deg: float | None = None
                diverse = True
                for T_prev in recorded_T_bg:
                    dpos = float(np.linalg.norm(T_bg[:3, 3] - T_prev[:3, 3]))
                    drot = _geodesic_angle_deg(T_bg[:3, :3], T_prev[:3, :3])
                    if min_dpos_m is None or dpos < min_dpos_m:
                        min_dpos_m = dpos
                    if min_drot_deg is None or drot < min_drot_deg:
                        min_drot_deg = drot
                    if dpos < 0.035 and drot < 10.0:
                        diverse = False

                frame = stream.get_frame()
                n_corners = 0
                rms_px: float | None = None
                T_cb: np.ndarray | None = None
                bgr: np.ndarray | None = None

                if frame is not None:
                    bgr = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
                    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
                    charuco_corners, charuco_ids, _, _ = detector.detectBoard(gray)
                    if charuco_corners is not None and charuco_ids is not None and len(charuco_ids) > 0:
                        n_corners = int(len(charuco_ids))
                        cv2.aruco.drawDetectedCornersCharuco(bgr, charuco_corners, charuco_ids, (0, 255, 0))
                        if n_corners >= 6:
                            obj_points, img_points = board.matchImagePoints(charuco_corners, charuco_ids)
                            ok, rvec, tvec = cv2.solvePnP(obj_points, img_points, K, D, flags=cv2.SOLVEPNP_ITERATIVE)
                            if ok:
                                projected, _ = cv2.projectPoints(obj_points, rvec, tvec, K, D)
                                rms_px = float(
                                    np.sqrt(np.mean(np.sum((projected.reshape(-1, 2) - img_points.reshape(-1, 2)) ** 2, axis=1)))
                                )
                                R_cb, _ = cv2.Rodrigues(rvec)
                                T_cb = np.eye(4, dtype=np.float64)
                                T_cb[:3, :3] = R_cb
                                T_cb[:3, 3] = tvec.reshape(3)
                                cv2.drawFrameAxes(bgr, K, D, rvec, tvec, 0.06)

                can_capture = (
                    steady
                    and diverse
                    and T_cb is not None
                    and n_corners >= 10
                    and rms_px is not None
                    and rms_px <= 1.5
                )

                if can_capture and T_cb is not None and rms_px is not None:
                    recorded_T_bg.append(T_bg)
                    samples.append({
                        "joints_deg": [round(float(v), 4) for v in q.tolist()],
                        "T_cam_board": T_cb.tolist(),
                        "reproj_rms_px": round(rms_px, 4),
                        "n_corners": n_corners,
                    })
                    doc[sample_key] = samples
                    _save_captures(captures_path, doc)
                    flash_until = now + 0.8
                    last_status = now
                    print(
                        f"[auto_capture] {cam_name} {len(samples)}/{target_samples} CAPTURED "
                        f"corners={n_corners} rms={rms_px:.3f}px"
                    )
                    state = "captured"
                    hud_msg = f"CAPTURED #{len(samples)}!"
                elif now < flash_until:
                    state = "captured"
                    hud_msg = f"CAPTURED #{len(samples)}! Move >=3.5cm / 10deg for next"
                elif not diverse:
                    state = "need_move"
                    hud_msg = "Move >=3.5cm or rotate >=10deg from last pose"
                    if now - last_status >= 2.5:
                        print(f"[auto_capture] {cam_name} {len(samples)}/{target_samples} (move >=3.5cm or rotate >=10deg)")
                        last_status = now
                elif n_corners < 10:
                    state = "no_board"
                    hud_msg = f"Need >=10 corners (now {n_corners}) - aim wrist at board"
                    if now - last_status >= 2.5:
                        print(f"[auto_capture] {cam_name} {len(samples)}/{target_samples} (only {n_corners} corners)")
                        last_status = now
                elif rms_px is not None and rms_px > 1.5:
                    state = "no_board"
                    hud_msg = f"RMS too high ({rms_px:.2f}px > 1.5px) - hold steady / less blur"
                elif not steady:
                    state = "moving"
                    hud_msg = "Good view! Hold steady ~0.5s to capture..."
                    if now - last_status >= 2.5:
                        print(f"[auto_capture] {cam_name} {len(samples)}/{target_samples} (moving/waiting...)")
                        last_status = now
                else:
                    state = "ready"
                    hud_msg = "Capturing..."

                if preview is not None and bgr is not None:
                    if now < flash_until:
                        cv2.rectangle(bgr, (0, 0), (bgr.shape[1] - 1, bgr.shape[0] - 1), (0, 230, 0), 8)
                    cv2.rectangle(bgr, (0, 0), (bgr.shape[1], 34), (20, 24, 30), -1)
                    rms_str = f"{rms_px:.2f}px" if rms_px is not None else "-"
                    top_txt = f"{cam_name} {len(samples)}/{target_samples} | c={n_corners} rms={rms_str} | {hud_msg}"
                    color_map = {
                        "captured": (80, 255, 120),
                        "ready": (255, 220, 80),
                        "need_move": (80, 170, 255),
                        "moving": (80, 235, 255),
                        "no_board": (100, 100, 255),
                    }
                    cv2.putText(
                        bgr,
                        top_txt[:78],
                        (8, 23),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.55,
                        color_map.get(state, (230, 230, 230)),
                        1,
                        cv2.LINE_AA,
                    )
                    preview.update(
                        bgr,
                        {
                            "title": cam_name,
                            "count": len(samples),
                            "target": target_samples,
                            "state": state,
                            "message": hud_msg,
                            "corners": n_corners,
                            "max_corners": max_corners,
                            "rms_px": round(rms_px, 4) if rms_px is not None else None,
                            "dpos_cm": round(min_dpos_m * 100.0, 2) if min_dpos_m is not None else None,
                            "drot_deg": round(min_drot_deg, 2) if min_drot_deg is not None else None,
                            "ptp_deg": round(ptp_deg, 3) if ptp_deg is not None else None,
                            "remaining_s": round(remaining_s, 1),
                        },
                    )

                time.sleep(0.01)
    finally:
        if preview is not None:
            preview.stop()
        stream.stop()

    print(f"[auto_capture] finished {cam_name} with {len(samples)}/{target_samples} samples saved to {captures_path}")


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
    parser.add_argument("--interactive-capture", type=Path, default=None)
    parser.add_argument(
        "--auto-capture-arm",
        choices=("high", "left", "right", "table_touch_left", "table_touch_right"),
        default=None,
    )
    parser.add_argument(
        "--captures-file",
        type=Path,
        default=Path("/data/_system/debug/tianji_calibration/handeye_captures.json"),
    )
    parser.add_argument("--target-samples", type=int, default=None)
    parser.add_argument("--timeout-s", type=float, default=120.0)
    parser.add_argument("--flange-to-tip-m", type=float, default=0.220)
    parser.add_argument(
        "--preview-port",
        type=int,
        default=8765,
        help="HTTP port for live MJPEG capture preview (0 to disable)",
    )
    parser.add_argument("--solve-captures", type=Path, default=None)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT_PATH)
    args = parser.parse_args(argv)

    spec = CharucoBoardSpec(
        squares_x=args.squares_x,
        squares_y=args.squares_y,
        square_length_m=args.square_length_m,
        marker_length_m=args.marker_length_m,
        board_thickness_m=args.board_thickness_m,
    )
    print(
        f"[calibrate_handeye] config={args.config} urdf={args.urdf} "
        f"board={spec.squares_x}x{spec.squares_y} ({spec.square_length_m*1000:.1f}mm sq) "
        f"output={args.output}"
    )

    if args.generate_board_png is not None:
        dest = generate_board_image(spec, args.generate_board_png)
        print(f"[calibrate_handeye] generated board PNG: {dest}")
    if args.generate_board_pdf is not None:
        dest = generate_board_pdf(spec, args.generate_board_pdf)
        print(f"[calibrate_handeye] generated board PDF: {dest}")
    if (
        (args.generate_board_png is not None or args.generate_board_pdf is not None)
        and args.solve_captures is None
        and args.interactive_capture is None
        and args.auto_capture_arm is None
    ):
        return 0

    if args.auto_capture_arm is not None:
        default_n = 5 if args.auto_capture_arm == "high" else 18
        _run_auto_capture_arm(
            args.config,
            args.urdf,
            spec,
            args.captures_file,
            args.auto_capture_arm,
            target_samples=args.target_samples if args.target_samples is not None else default_n,
            timeout_s=args.timeout_s,
            flange_to_tip_m=args.flange_to_tip_m,
            preview_port=args.preview_port,
        )
        return 0

    if args.interactive_capture is not None:
        doc = _run_interactive_capture(args.config, spec, args.interactive_capture)
        if args.solve_captures is None:
            result = solve_captures_document(doc, urdf_path=args.urdf)
            args.output.parent.mkdir(parents=True, exist_ok=True)
            args.output.write_text(json.dumps(result, indent=2, sort_keys=True), encoding="utf-8")
            print(f"[calibrate_handeye] saved {args.output}")
        return 0

    if args.solve_captures is None:
        raise SystemExit(
            "--solve-captures, --interactive-capture, --auto-capture-arm, --generate-board-png, or --generate-board-pdf is required"
        )

    doc = json.loads(args.solve_captures.read_text(encoding="utf-8"))
    result = solve_captures_document(doc, urdf_path=args.urdf)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2, sort_keys=True), encoding="utf-8")
    print(f"[calibrate_handeye] saved {args.output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
