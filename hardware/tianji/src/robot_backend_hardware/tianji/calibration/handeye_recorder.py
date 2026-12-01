"""Step-1 online raw video + motion recorder for offline ChArUco hand-eye calibration."""
from __future__ import annotations

import json
import math
import signal
import sys
import threading
import time
from dataclasses import asdict
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any

import cv2
import numpy as np

from robot_backend_hardware.tianji.calibration.fk_reconcile import (
    UrdfArmChain,
    _geodesic_angle_deg,
    arm_joint_names,
)
from robot_backend_hardware.tianji.calibration.handeye_charuco import (
    CharucoBoardSpec,
    create_charuco_detector,
    default_eval_remap,
    solve_charuco_pnp,
)


_RECORD_HUD_HTML = """<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8"/>
<meta name="viewport" content="width=device-width,initial-scale=1"/>
<title>{title} — 离线标定数据录制</title>
<style>
  body {{ margin:0; padding:16px; background:#111418; color:#eef2f7; font-family:system-ui,-apple-system,sans-serif; }}
  .wrap {{ max-width:980px; margin:0 auto; }}
  .hdr {{ display:flex; align-items:baseline; justify-content:space-between; gap:16px; flex-wrap:wrap; }}
  .title {{ font-size:22px; font-weight:700; }}
  .rec {{ font-size:28px; font-weight:800; color:#4ade80; }}
  .banner {{ padding:12px 16px; border-radius:10px; font-size:18px; font-weight:700; margin:10px 0 12px; background:#1e293b; border-left:6px solid #64748b; }}
  .state-steady {{ background:#143623; border-left-color:#22c55e; color:#bbf7d0; }}
  .state-moving {{ background:#362e0e; border-left-color:#eab308; color:#fef08a; }}
  .state-no_board {{ background:#3d161b; border-left-color:#ef4444; color:#fecaca; }}
  .metrics {{ display:grid; grid-template-columns:repeat(auto-fit,minmax(165px,1fr)); gap:8px; margin-bottom:12px; font-size:14px; }}
  .card {{ background:#1b2028; padding:8px 12px; border-radius:8px; }}
  .lbl {{ color:#94a3b8; font-size:12px; }}
  .val {{ font-size:17px; font-weight:700; margin-top:2px; }}
  img.feed {{ width:100%; max-width:960px; border-radius:10px; border:2px solid #334155; display:block; background:#000; }}
</style>
</head>
<body>
<div class="wrap">
  <div class="hdr">
    <div class="title" id="title">{title}</div>
    <div class="rec">REC <span id="elapsed">0.0</span>s | 建议静止姿态 <span id="poses">0</span></div>
  </div>
  <div class="banner" id="banner">正在初始化设备...</div>
  <div class="metrics">
    <div class="card"><div class="lbl">已录视频帧 / 关节采样</div><div class="val" id="counts">0 / 0</div></div>
    <div class="card"><div class="lbl">当前角点 / PnP RMS</div><div class="val" id="board">-</div></div>
    <div class="card"><div class="lbl">关节稳定度 (目标 &lt;0.15°)</div><div class="val" id="ptp">-</div></div>
    <div class="card"><div class="lbl">激励跨度 J1 / J7</div><div class="val" id="span">-</div></div>
    <div class="card"><div class="lbl">剩余上限时间</div><div class="val" id="rem">-</div></div>
  </div>
  <img class="feed" src="/stream" alt="Live camera stream"/>
</div>
<script>
async function poll() {{
  try {{
    const r = await fetch('/status.json', {{cache: 'no-store'}});
    if (!r.ok) return;
    const s = await r.json();
    document.getElementById('elapsed').textContent = s.elapsed_s != null ? s.elapsed_s.toFixed(1) : '0.0';
    document.getElementById('poses').textContent = s.steady_poses != null ? s.steady_poses : 0;
    const b = document.getElementById('banner');
    b.className = 'banner state-' + (s.state || 'moving');
    b.textContent = s.message || '';
    document.getElementById('counts').textContent = (s.frames || 0) + ' / ' + (s.motion_samples || 0);
    const rmsStr = s.rms_px != null ? s.rms_px.toFixed(2) + 'px' : '-';
    document.getElementById('board').textContent = (s.corners || 0) + '/' + (s.max_corners || 24) + ' | ' + rmsStr;
    document.getElementById('ptp').textContent = s.ptp_deg != null ? s.ptp_deg.toFixed(2) + '°' : '-';
    document.getElementById('span').textContent = s.j1_span_deg != null ? (s.j1_span_deg.toFixed(0) + '° / ' + s.j7_span_deg.toFixed(0) + '°') : '-';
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
    """Zero-dependency local MJPEG + JSON HUD server for calibration recording."""

    def __init__(self, port: int, title: str) -> None:
        self._port = int(port)
        self._title = title
        self._lock = threading.Lock()
        self._cond = threading.Condition(self._lock)
        self._seq = 0
        self._jpeg: bytes | None = None
        self._status: dict[str, Any] = {
            "title": title,
            "elapsed_s": 0.0,
            "steady_poses": 0,
            "frames": 0,
            "motion_samples": 0,
            "state": "moving",
            "message": "正在初始化...",
            "corners": 0,
            "max_corners": 24,
            "rms_px": None,
            "ptp_deg": None,
            "j1_span_deg": None,
            "j7_span_deg": None,
            "remaining_s": None,
        }
        self._stopped = False
        self._server: _ReusableThreadingHTTPServer | None = None
        self._thread: threading.Thread | None = None

    def start(self) -> None:
        outer = self
        html_bytes = _RECORD_HUD_HTML.format(title=self._title).encode("utf-8")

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


class _JointMotionLogger:
    """Dedicated background thread polling APEX dual-arm joints over TCP with monotonic timestamps."""

    def __init__(
        self,
        host: str,
        timeout_s: float,
        left_arm: str,
        right_arm: str,
        output_jsonl: Path,
    ) -> None:
        self._host = host
        self._timeout_s = float(timeout_s)
        self._left_arm = left_arm
        self._right_arm = right_arm
        self._output_jsonl = output_jsonl
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._thread: threading.Thread | None = None
        self._sample_count = 0
        self._latest: dict[str, Any] | None = None
        self._history: list[tuple[float, dict[str, list[float]]]] = []
        self._error: Exception | None = None

    def start(self) -> None:
        self._output_jsonl.parent.mkdir(parents=True, exist_ok=True)
        self._thread = threading.Thread(target=self._run, daemon=True, name="apex-motion-log")
        self._thread.start()

    @property
    def error(self) -> Exception | None:
        with self._lock:
            return self._error

    def stop(self) -> int:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=3.0)
            self._thread = None
        with self._lock:
            return self._sample_count

    def snapshot(self, side: str, window_s: float = 0.8) -> tuple[int, list[float] | None, float | None]:
        """Return (total_samples, latest_joints_deg, window_ptp_deg) for live HUD display."""
        with self._lock:
            count = self._sample_count
            latest_q = self._latest.get(f"{side}_deg") if self._latest is not None else None
            if not self._history:
                return count, latest_q, None
            t_end = self._history[-1][0]
            qs = [item[1][side] for item in self._history if (t_end - item[0]) <= window_s and side in item[1]]
            if len(qs) < 2:
                return count, latest_q, None
            arr = np.asarray(qs, dtype=np.float64)
            ptp = float(np.max(np.ptp(arr, axis=0)))
            return count, latest_q, ptp

    def _run(self) -> None:
        from robot_backend_hardware.tianji.apex_sdk import ApexClient

        try:
            with (
                ApexClient(self._host, timeout=self._timeout_s, enable_udp=False) as client,
                self._output_jsonl.open("w", encoding="utf-8") as fh,
            ):
                while not self._stop.is_set():
                    t_req = time.monotonic()
                    state = client.get_state_tcp()
                    t_resp = time.monotonic()
                    t_mid = 0.5 * (t_req + t_resp)
                    arms_map: dict[str, list[float]] = {}
                    for entry in state.get("arms", []):
                        arm_name = entry.get("arm")
                        pos = entry.get("jointState", {}).get("positions", [])
                        if arm_name == self._left_arm and len(pos) == 7:
                            arms_map["left"] = [round(float(v), 5) for v in pos]
                        elif arm_name == self._right_arm and len(pos) == 7:
                            arms_map["right"] = [round(float(v), 5) for v in pos]
                    if not arms_map:
                        time.sleep(0.01)
                        continue
                    record: dict[str, Any] = {
                        "t_req_s": round(t_req, 6),
                        "t_resp_s": round(t_resp, 6),
                        "t_mid_s": round(t_mid, 6),
                        "rtt_ms": round((t_resp - t_req) * 1000.0, 2),
                    }
                    if "left" in arms_map:
                        record["left_deg"] = arms_map["left"]
                    if "right" in arms_map:
                        record["right_deg"] = arms_map["right"]
                    fh.write(json.dumps(record) + "\n")
                    fh.flush()
                    with self._lock:
                        self._sample_count += 1
                        self._latest = record
                        self._history.append((t_mid, arms_map))
                        cutoff = t_mid - 2.0
                        if len(self._history) > 200:
                            self._history = [h for h in self._history if h[0] >= cutoff]
        except Exception as exc:
            if not self._stop.is_set():
                with self._lock:
                    self._error = exc


def _load_or_init_session(session_dir: Path, spec: CharucoBoardSpec) -> dict[str, Any]:
    session_path = session_dir / "session.json"
    spec_dict = asdict(spec)
    if session_path.exists():
        doc = json.loads(session_path.read_text(encoding="utf-8"))
        existing_board = doc.get("board")
        if existing_board is not None and existing_board != spec_dict:
            raise ValueError(
                f"Existing session {session_path} board spec {existing_board} does not match requested {spec_dict}"
            )
    else:
        doc = {}
    doc["board"] = spec_dict
    doc.setdefault("cameras", {})
    doc.setdefault("segments", {})
    return doc


def _save_session(session_dir: Path, doc: dict[str, Any]) -> Path:
    session_dir.mkdir(parents=True, exist_ok=True)
    session_path = session_dir / "session.json"
    session_path.write_text(json.dumps(doc, indent=2, sort_keys=True), encoding="utf-8")
    return session_path


def _extract_eval_remap(cam_cfg: Any) -> dict[str, Any]:
    if getattr(cam_cfg, "remap", None) is not None and cam_cfg.remap.enabled:
        return {
            "target_width": int(cam_cfg.remap.target_width),
            "target_height": int(cam_cfg.remap.target_height),
            "target_fovy_deg": float(cam_cfg.remap.target_fovy_deg),
        }
    return default_eval_remap(cam_cfg.name)


def _open_realsense_raw(cam_cfg: Any, *, prefer_hd: bool = False) -> Any:
    from robot_backend_hardware.common.camera.capture import RealSenseStream

    candidates = (
        ((1280, 720), (cam_cfg.width, cam_cfg.height)) if prefer_hd else ((cam_cfg.width, cam_cfg.height),)
    )
    for w, h in candidates:
        cand = cam_cfg.model_copy(update={"width": w, "height": h, "remap": None})
        stream = RealSenseStream(cand)
        if stream.start():
            return stream
        stream.stop()
    raise RuntimeError(f"Failed to start RealSense camera {cam_cfg.name}")


def _camera_metadata_dict(stream: Any, cam_cfg: Any) -> dict[str, Any]:
    intr = stream.get_intrinsics()
    K = np.asarray(intr["camera_matrix"], dtype=np.float64)
    D = np.asarray(intr["distortion_coefficients"], dtype=np.float64)
    return {
        "width": int(intr["width"]),
        "height": int(intr["height"]),
        "fps": int(intr.get("fps", cam_cfg.fps)),
        "camera_matrix": K.tolist(),
        "distortion_coefficients": D.tolist(),
        "eval_remap": _extract_eval_remap(cam_cfg),
    }


def _install_stop_handlers() -> tuple[threading.Event, dict[int, Any]]:
    stop_event = threading.Event()
    prev_handlers: dict[int, Any] = {}

    def _on_stop(_signum: int, _frame: Any) -> None:
        if not stop_event.is_set():
            print("\n[record] Stop signal received, flushing video & motion logs cleanly...", flush=True)
            stop_event.set()

    for sig in (signal.SIGINT, signal.SIGTERM):
        prev_handlers[sig] = signal.getsignal(sig)
        signal.signal(sig, _on_stop)
    return stop_event, prev_handlers


def _restore_stop_handlers(prev_handlers: dict[int, Any]) -> None:
    for sig, handler in prev_handlers.items():
        signal.signal(sig, handler)


def _wait_steady_joints(
    client: Any,
    arm_name: str,
    side: str,
    *,
    settle_ptp_deg: float,
    settle_window_s: float,
    timeout_s: float,
) -> list[float]:
    """Wait until one arm stays within settle_ptp_deg across settle_window_s and return averaged degrees."""
    history: list[tuple[float, np.ndarray]] = []
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        q = np.asarray(client.get_joint_positions_tcp(arm_name), dtype=np.float64)
        now = time.monotonic()
        history = [(t, x) for (t, x) in history if (now - t) <= settle_window_s + 0.4]
        history.append((now, q))
        if len(history) >= 4 and (now - history[0][0]) >= settle_window_s:
            qs = np.vstack([x for _, x in history])
            if float(np.max(np.ptp(qs, axis=0))) <= settle_ptp_deg:
                return [round(float(v), 5) for v in np.mean(qs, axis=0).tolist()]
        time.sleep(0.02)
    raise TimeoutError(f"Timed out waiting for steady {side} arm (ptp <= {settle_ptp_deg} deg)")


def _record_touch_common(
    cfg: Any,
    urdf_path: Path,
    session_dir: Path,
    doc: dict[str, Any],
    *,
    flange_to_tip_m: float,
    settle_ptp_deg: float = 0.15,
    settle_window_s: float = 0.6,
    timeout_s: float = 60.0,
) -> None:
    """Record paired left/right stationary touches on the same physical point (camera-free URDF check)."""
    from robot_backend_hardware.tianji.apex_sdk import ApexClient

    chain = UrdfArmChain(urdf_path)
    touch_path = session_dir / "touch_common.jsonl"
    existing: list[dict[str, Any]] = []
    if touch_path.exists():
        existing = [json.loads(line) for line in touch_path.read_text(encoding="utf-8").splitlines() if line.strip()]

    print(
        f"[record:touch_common] session={session_dir} flange_to_tip={flange_to_tip_m:.4f}m "
        f"(existing pairs={len(existing)})"
    )
    print(
        "[record:touch_common] Touch the EXACT SAME fixed point on the table/board with LEFT then RIGHT arm.\n"
        "  Hold still after pressing Enter; enter 'd' when finished."
    )
    with ApexClient(cfg.arms.host, timeout=cfg.arms.connect_timeout_s, enable_udp=False) as client:
        while True:
            idx = len(existing) + 1
            cmd = input(f"\nPair #{idx} — place LEFT tip on point #{idx} ([Enter]=capture, 'd'=done): ").strip().lower()
            if cmd == "d":
                break
            q_left = _wait_steady_joints(
                client,
                cfg.arms.left_arm,
                "left",
                settle_ptp_deg=settle_ptp_deg,
                settle_window_s=settle_window_s,
                timeout_s=timeout_s,
            )
            print(f"  [OK] LEFT steady captured: {[round(v, 2) for v in q_left]}")
            input(f"Pair #{idx} — move LEFT away, place RIGHT tip on the SAME point #{idx}, then press [Enter]...")
            q_right = _wait_steady_joints(
                client,
                cfg.arms.right_arm,
                "right",
                settle_ptp_deg=settle_ptp_deg,
                settle_window_s=settle_window_s,
                timeout_s=timeout_s,
            )
            print(f"  [OK] RIGHT steady captured: {[round(v, 2) for v in q_right]}")

            p_tip_local = np.array([0.0, -flange_to_tip_m, 0.0, 1.0], dtype=np.float64)
            T_l = chain.forward_kinematics(
                "Arm_L_gripper_base",
                {n: math.radians(d) for n, d in zip(arm_joint_names("left"), q_left, strict=True)},
            )
            T_r = chain.forward_kinematics(
                "Arm_R_gripper_base",
                {n: math.radians(d) for n, d in zip(arm_joint_names("right"), q_right, strict=True)},
            )
            p_l = (T_l @ p_tip_local)[:3]
            p_r = (T_r @ p_tip_local)[:3]
            delta_mm = (p_l - p_r) * 1000.0
            entry = {
                "pair_index": idx,
                "flange_to_tip_m": float(flange_to_tip_m),
                "left_joints_deg": q_left,
                "right_joints_deg": q_right,
                "recorded_at_unix_s": round(time.time(), 3),
            }
            existing.append(entry)
            touch_path.parent.mkdir(parents=True, exist_ok=True)
            touch_path.write_text(
                "\n".join(json.dumps(e) for e in existing) + "\n",
                encoding="utf-8",
            )
            print(
                f"  [CHECK] FK(left - right) = {[round(float(v), 2) for v in delta_mm.tolist()]} mm "
                f"(norm={float(np.linalg.norm(delta_mm)):.2f} mm)"
            )

    doc["segments"]["touch_common"] = {
        "file": touch_path.name,
        "pair_count": len(existing),
        "flange_to_tip_m": float(flange_to_tip_m),
        "recorded_at_unix_s": round(time.time(), 3),
    }
    _save_session(session_dir, doc)
    print(f"[record:touch_common] saved {len(existing)} pairs to {touch_path}")


def _record_table_touch(
    cfg: Any,
    urdf_path: Path,
    session_dir: Path,
    doc: dict[str, Any],
    *,
    flange_to_tip_m: float,
    settle_ptp_deg: float = 0.15,
    settle_window_s: float = 0.6,
    timeout_s: float = 60.0,
) -> None:
    """Record stationary tabletop contact joint pose for left and/or right arm."""
    from robot_backend_hardware.tianji.apex_sdk import ApexClient

    chain = UrdfArmChain(urdf_path)
    doc.setdefault("table_plane_touches", {})
    print(
        f"[record:table_touch] session={session_dir} flange_to_tip={flange_to_tip_m:.4f}m "
        f"settle={settle_window_s:.2f}s/ptp<={settle_ptp_deg:.2f}deg"
    )
    with ApexClient(cfg.arms.host, timeout=cfg.arms.connect_timeout_s, enable_udp=False) as client:
        for side in ("left", "right"):
            cmd = input(f"[record:table_touch] Place {side.upper()} tip flat on tabletop ([Enter]=capture, 's'=skip): ").strip().lower()
            if cmd == "s":
                continue
            arm_name = cfg.arms.left_arm if side == "left" else cfg.arms.right_arm
            captured = _wait_steady_joints(
                client,
                arm_name,
                side,
                settle_ptp_deg=settle_ptp_deg,
                settle_window_s=settle_window_s,
                timeout_s=timeout_s,
            )
            gripper_link = f"Arm_{'L' if side == 'left' else 'R'}_gripper_base"
            T_bg = chain.forward_kinematics(
                gripper_link,
                {n: math.radians(d) for n, d in zip(arm_joint_names(side), captured, strict=True)},
            )
            p_tip = (T_bg @ np.array([0.0, -flange_to_tip_m, 0.0, 1.0], dtype=np.float64))[:3]
            doc["table_plane_touches"][side] = {
                "joints_deg": captured,
                "flange_to_tip_m": float(flange_to_tip_m),
            }
            print(f"  [OK] {side} tip_xyz={[round(float(v), 4) for v in p_tip.tolist()]}")
    _save_session(session_dir, doc)


def record_calibration_segment(
    config_path: Path,
    urdf_path: Path,
    spec: CharucoBoardSpec,
    session_dir: Path,
    mode: str,
    *,
    duration_s: float | None = None,
    record_fps: float | None = None,
    flange_to_tip_m: float = 0.244,
    preview_port: int = 8765,
) -> Path:
    """Step-1 online recorder: capture raw MJPG video(s) + high-rate joint motion JSONL into session_dir."""
    from robot_backend_hardware.tianji.config import load_config

    cfg = load_config(config_path)
    session_dir.mkdir(parents=True, exist_ok=True)
    doc = _load_or_init_session(session_dir, spec)

    if mode == "touch_common":
        _record_touch_common(cfg, urdf_path, session_dir, doc, flange_to_tip_m=flange_to_tip_m)
        return session_dir / "session.json"
    if mode == "table_touch":
        _record_table_touch(cfg, urdf_path, session_dir, doc, flange_to_tip_m=flange_to_tip_m)
        return session_dir / "session.json"

    if mode == "high":
        cam_names = ("cam_high",)
        default_dur, default_fps = 10.0, 10.0
        log_motion = False
    elif mode in ("left", "right"):
        cam_names = (f"cam_{mode}_wrist",)
        default_dur, default_fps = 120.0, 15.0
        log_motion = True
    elif mode == "dual_check":
        cam_names = ("cam_high", "cam_left_wrist", "cam_right_wrist")
        default_dur, default_fps = 12.0, 10.0
        log_motion = True
    else:
        raise ValueError(f"Unsupported record mode: {mode!r}")

    eff_duration_s = float(duration_s if duration_s is not None else default_dur)
    eff_fps = float(record_fps if record_fps is not None else default_fps)
    min_frame_interval_s = 1.0 / max(1.0, eff_fps)

    print(
        f"[record:{mode}] session={session_dir} cameras={list(cam_names)} "
        f"duration<={eff_duration_s:.1f}s target_fps={eff_fps:.1f} motion_log={log_motion}",
        flush=True,
    )

    streams: dict[str, Any] = {}
    intrinsics_map: dict[str, tuple[np.ndarray, np.ndarray]] = {}
    segment_cam_meta: dict[str, dict[str, Any]] = {}
    writers: dict[str, cv2.VideoWriter] = {}
    frame_files: dict[str, Any] = {}
    video_names: dict[str, str] = {}
    frames_jsonl_names: dict[str, str] = {}
    frame_counts: dict[str, int] = {name: 0 for name in cam_names}
    last_seq: dict[str, int] = {name: -1 for name in cam_names}
    last_write_t: dict[str, float] = {name: 0.0 for name in cam_names}

    motion_logger: _JointMotionLogger | None = None
    motion_file_name = f"motion_{mode}.jsonl"
    preview: _LivePreviewServer | None = None
    stop_event, prev_handlers = _install_stop_handlers()
    is_tty = sys.stdout.isatty()
    printed_progress = False
    motion_count_final = 0
    motion_error: Exception | None = None

    try:
        for cam_name in cam_names:
            cam_cfg = next(c for c in cfg.cameras if c.name == cam_name)
            prefer_hd = cam_name == "cam_high"
            stream = _open_realsense_raw(cam_cfg, prefer_hd=prefer_hd)
            streams[cam_name] = stream
        time.sleep(0.8)

        prefix = "dual_check_" if mode == "dual_check" else ""
        for cam_name, stream in streams.items():
            cam_cfg = next(c for c in cfg.cameras if c.name == cam_name)
            meta = _camera_metadata_dict(stream, cam_cfg)
            segment_cam_meta[cam_name] = meta
            if mode != "dual_check" or cam_name not in doc["cameras"]:
                doc["cameras"][cam_name] = meta
            K = np.asarray(meta["camera_matrix"], dtype=np.float64)
            D = np.asarray(meta["distortion_coefficients"], dtype=np.float64)
            intrinsics_map[cam_name] = (K, D)
            w = int(meta["width"])
            h = int(meta["height"])
            vname = f"{prefix}{cam_name}.avi"
            fname = f"{prefix}{cam_name}_frames.jsonl"
            writer = cv2.VideoWriter(
                str(session_dir / vname),
                cv2.VideoWriter_fourcc(*"MJPG"),
                eff_fps,
                (w, h),
            )
            if not writer.isOpened():
                raise RuntimeError(f"Failed to open MJPG VideoWriter for {session_dir / vname}")
            writers[cam_name] = writer
            frame_files[cam_name] = (session_dir / fname).open("w", encoding="utf-8")
            video_names[cam_name] = vname
            frames_jsonl_names[cam_name] = fname

        if log_motion:
            motion_logger = _JointMotionLogger(
                cfg.arms.host,
                cfg.arms.connect_timeout_s,
                cfg.arms.left_arm,
                cfg.arms.right_arm,
                session_dir / motion_file_name,
            )
            motion_logger.start()

        if preview_port > 0:
            preview = _LivePreviewServer(preview_port, title=f"record:{mode}")
            preview.start()
            print(f"[record:{mode}] live HUD: http://localhost:{preview_port}/ (Ctrl+C to finish)", flush=True)

        chain = UrdfArmChain(urdf_path) if mode in ("left", "right") else None
        j_names = arm_joint_names(mode) if mode in ("left", "right") else ()
        gripper_link = f"Arm_{'L' if mode == 'left' else 'R'}_gripper_base" if mode in ("left", "right") else ""
        max_corners = (spec.squares_x - 1) * (spec.squares_y - 1)
        board, hud_detector = create_charuco_detector(spec)

        recorded_steady_T: list[np.ndarray] = []
        j1_vals: list[float] = []
        j7_vals: list[float] = []
        t_start = time.monotonic()
        deadline = t_start + eff_duration_s
        last_hud_t = 0.0
        last_print_t = 0.0
        primary_cam = cam_names[0]

        while not stop_event.is_set() and time.monotonic() < deadline:
            if motion_logger is not None and motion_logger.error is not None:
                raise RuntimeError("APEX motion logger failed during recording") from motion_logger.error
            now = time.monotonic()
            latest_primary_rgb: np.ndarray | None = None

            for cam_name, stream in streams.items():
                frame_rgb, seq, t_frame = stream.get_frame_with_meta()
                if frame_rgb is None or t_frame is None or seq == last_seq[cam_name]:
                    continue
                if (now - last_write_t[cam_name]) < min_frame_interval_s:
                    continue
                last_seq[cam_name] = seq
                last_write_t[cam_name] = now
                bgr = cv2.cvtColor(frame_rgb, cv2.COLOR_RGB2BGR)
                writers[cam_name].write(bgr)
                idx = frame_counts[cam_name]
                frame_files[cam_name].write(
                    json.dumps(
                        {
                            "frame_idx": idx,
                            "seq": int(seq),
                            "t_mono_s": round(float(t_frame), 6),
                            "t_wall_s": round(time.time(), 6),
                        }
                    )
                    + "\n"
                )
                frame_counts[cam_name] += 1
                if cam_name == primary_cam:
                    latest_primary_rgb = frame_rgb

            if (now - last_hud_t) >= 0.2 and latest_primary_rgb is not None:
                last_hud_t = now
                elapsed_s = now - t_start
                remaining_s = deadline - now
                K_hud, D_hud = intrinsics_map[primary_cam]
                bgr_hud = cv2.cvtColor(latest_primary_rgb, cv2.COLOR_RGB2BGR)
                gray = cv2.cvtColor(bgr_hud, cv2.COLOR_BGR2GRAY)
                cc, cid, _, _ = hud_detector.detectBoard(gray)
                n_corners = 0 if (cc is None or cid is None) else int(len(cid))
                rms_px: float | None = None
                if n_corners > 0 and cc is not None and cid is not None:
                    cv2.aruco.drawDetectedCornersCharuco(bgr_hud, cc, cid, (0, 255, 0))
                    if n_corners >= 6:
                        try:
                            det = solve_charuco_pnp(board, cc, cid, K_hud, D_hud)
                            rms_px = float(det["reproj_rms_px"])
                        except Exception:
                            rms_px = None

                motion_count = 0
                ptp_deg: float | None = None
                q_latest: list[float] | None = None
                if motion_logger is not None:
                    hud_side = mode if mode in ("left", "right") else "left"
                    motion_count, q_latest, ptp_deg = motion_logger.snapshot(hud_side, window_s=0.6)

                if mode in ("left", "right") and q_latest is not None and chain is not None:
                    if ptp_deg is not None and ptp_deg <= 0.20 and n_corners >= 12 and rms_px is not None and rms_px <= 1.5:
                        T_bg = chain.forward_kinematics(
                            gripper_link,
                            {n: math.radians(d) for n, d in zip(j_names, q_latest, strict=True)},
                        )
                        is_new = all(
                            float(np.linalg.norm(T_bg[:3, 3] - Tp[:3, 3])) >= 0.035
                            or _geodesic_angle_deg(T_bg[:3, :3], Tp[:3, :3]) >= 10.0
                            for Tp in recorded_steady_T
                        )
                        if is_new:
                            recorded_steady_T.append(T_bg)
                            j1_vals.append(float(q_latest[0]))
                            j7_vals.append(float(q_latest[6]))

                if n_corners < 10:
                    hud_state = "no_board"
                    hud_msg = f"角点不足 ({n_corners}/{max_corners}) — 请将标定板移入画面中央"
                elif ptp_deg is not None and ptp_deg <= 0.15:
                    hud_state = "steady"
                    hud_msg = f"静止良好 ({ptp_deg:.2f}°)！保持 1s 后换下一个大角度姿态 (Ctrl+C 结束)"
                elif ptp_deg is not None:
                    hud_state = "moving"
                    hud_msg = f"移动中 ({ptp_deg:.2f}°) — 到位后完全松手停稳 ~1s"
                else:
                    hud_state = "steady"
                    hud_msg = f"正在录制 {primary_cam} ({frame_counts[primary_cam]} 帧，Ctrl+C 可提前结束)"

                j1_span = (max(j1_vals) - min(j1_vals)) if len(j1_vals) >= 2 else (0.0 if j1_vals else None)
                j7_span = (max(j7_vals) - min(j7_vals)) if len(j7_vals) >= 2 else (0.0 if j7_vals else None)

                if preview is not None:
                    preview.update(
                        bgr_hud,
                        {
                            "title": f"record:{mode}",
                            "elapsed_s": round(elapsed_s, 1),
                            "steady_poses": len(recorded_steady_T),
                            "frames": frame_counts[primary_cam],
                            "motion_samples": motion_count,
                            "state": hud_state,
                            "message": hud_msg,
                            "corners": n_corners,
                            "max_corners": max_corners,
                            "rms_px": round(rms_px, 3) if rms_px is not None else None,
                            "ptp_deg": round(ptp_deg, 3) if ptp_deg is not None else None,
                            "j1_span_deg": round(j1_span, 1) if j1_span is not None else None,
                            "j7_span_deg": round(j7_span, 1) if j7_span is not None else None,
                            "remaining_s": round(remaining_s, 1),
                        },
                    )

                if is_tty and (now - last_print_t) >= 0.5:
                    last_print_t = now
                    ptp_s = f"{ptp_deg:.2f}deg" if ptp_deg is not None else "-"
                    sys.stdout.write(
                        f"\r[record:{mode}] t={elapsed_s:5.1f}/{eff_duration_s:5.1f}s "
                        f"frames={frame_counts[primary_cam]:4d} motion={motion_count:4d} "
                        f"corners={n_corners:2d}/{max_corners} ptp={ptp_s:<8s} "
                        f"est_poses={len(recorded_steady_T):2d}"
                    )
                    sys.stdout.flush()
                    printed_progress = True

            time.sleep(0.005)
    finally:
        _restore_stop_handlers(prev_handlers)
        if printed_progress:
            sys.stdout.write("\n")
            sys.stdout.flush()
        if preview is not None:
            try:
                preview.stop()
            except Exception:
                pass
        for writer in writers.values():
            try:
                writer.release()
            except Exception:
                pass
        for fh in frame_files.values():
            try:
                fh.flush()
                fh.close()
            except Exception:
                pass
        for stream in streams.values():
            try:
                stream.stop()
            except Exception:
                pass
        if motion_logger is not None:
            try:
                motion_count_final = motion_logger.stop()
            finally:
                motion_error = motion_logger.error

    if motion_error is not None:
        raise RuntimeError("APEX motion logger failed during recording") from motion_error

    doc["segments"][mode] = {
        "cameras": {
            cam_name: {
                "video": video_names[cam_name],
                "frames_jsonl": frames_jsonl_names[cam_name],
                "frame_count": frame_counts[cam_name],
                "intrinsics": segment_cam_meta[cam_name],
            }
            for cam_name in cam_names
        },
        "motion_jsonl": motion_file_name if log_motion else None,
        "motion_sample_count": motion_count_final,
        "record_fps": eff_fps,
        "recorded_at_unix_s": round(time.time(), 3),
    }
    session_path = _save_session(session_dir, doc)
    print(
        f"[record:{mode}] finished: frames={frame_counts} motion_samples={motion_count_final} "
        f"-> {session_path}",
        flush=True,
    )
    return session_path
