"""Real2Sim live comparison HUD: 3-camera side-by-side / alpha blend / sim-edge overlay,
real-time joint/gripper/TCP error metrics, and one-click debug snapshot export.
"""

from __future__ import annotations

import argparse
import json
import math
import signal
import sys
import threading
import time
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any
from urllib.parse import parse_qs, urlparse

import cv2
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from robot_api_msgs.msg import CameraFrame, RobotState
from robot_contracts.binding import load_binding, resolve_binding_path
from robot_contracts.profiles import load_profile
from robot_contracts.project_paths import container_data_root, debug_root, resolve_shared_root
from robot_contracts.robot_manifest import load_robot_manifest
from robot_ros_support.qos import EVENT_QOS, SENSOR_QOS
from robot_teleop.config import TeleopSettings, load_teleop_settings
from robot_teleop.kinematics import UrdfChain, rotation_error
from std_msgs.msg import String


def _decode_camera_rgb(message: CameraFrame) -> np.ndarray:
    array = np.frombuffer(bytes(message.image.data), dtype=np.uint8).reshape(
        message.image.height, -1
    )
    return array[:, : message.image.width * 3].reshape(
        message.image.height, message.image.width, 3
    ).copy()


def _resize_to_match(image: np.ndarray, target_hw: tuple[int, int]) -> np.ndarray:
    h, w = target_hw
    if image.shape[0] == h and image.shape[1] == w:
        return image
    return cv2.resize(image, (w, h), interpolation=cv2.INTER_AREA)


def compose_comparison_image(
    real_rgb: np.ndarray | None,
    sim_rgb: np.ndarray | None,
    *,
    mode: str,
    alpha: float = 0.5,
) -> np.ndarray | None:
    """Compose BGR image for side_by_side, blend, or edge overlay."""
    if real_rgb is None and sim_rgb is None:
        return None
    if real_rgb is None:
        assert sim_rgb is not None
        sim_bgr = cv2.cvtColor(sim_rgb, cv2.COLOR_RGB2BGR)
        cv2.putText(sim_bgr, "SIM ONLY", (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 220, 120), 2)
        return sim_bgr
    real_bgr = cv2.cvtColor(real_rgb, cv2.COLOR_RGB2BGR)
    if sim_rgb is None:
        cv2.putText(real_bgr, "REAL ONLY", (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 200, 255), 2)
        return real_bgr

    sim_matched = _resize_to_match(sim_rgb, (real_rgb.shape[0], real_rgb.shape[1]))
    sim_bgr = cv2.cvtColor(sim_matched, cv2.COLOR_RGB2BGR)
    if mode == "blend":
        a = max(0.0, min(1.0, float(alpha)))
        out = cv2.addWeighted(real_bgr, 1.0 - a, sim_bgr, a, 0.0)
        cv2.putText(
            out, f"BLEND alpha={a:.2f}", (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (255, 255, 255), 2
        )
        return out
    if mode == "edge":
        gray = cv2.cvtColor(sim_bgr, cv2.COLOR_BGR2GRAY)
        edges = cv2.Canny(gray, 50, 140)
        out = real_bgr.copy()
        out[edges > 0] = (40, 255, 80)  # bright green sim contours on real image
        cv2.putText(
            out, "REAL + SIM EDGE", (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (40, 255, 80), 2
        )
        return out
    # default: side_by_side
    left = real_bgr.copy()
    right = sim_bgr.copy()
    cv2.putText(left, "REAL", (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (0, 200, 255), 2)
    cv2.putText(right, "SIM", (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (40, 255, 80), 2)
    divider = np.full((left.shape[0], 2, 3), 60, dtype=np.uint8)
    return np.concatenate((left, divider, right), axis=1)


def compute_state_metrics(
    real_q: tuple[float, ...] | None,
    sim_q: tuple[float, ...] | None,
    joint_names: tuple[str, ...],
    settings: TeleopSettings,
    chains: dict[str, UrdfChain],
) -> dict[str, Any]:
    """Compute real-vs-sim joint (deg), gripper (mm) and FK TCP (mm/deg) metrics."""
    if real_q is None or sim_q is None:
        return {
            "ready": False,
            "has_real": real_q is not None,
            "has_sim": sim_q is not None,
        }
    real_arr = np.asarray(real_q, dtype=float)
    sim_arr = np.asarray(sim_q, dtype=float)
    name_to_idx = {name: i for i, name in enumerate(joint_names)}

    arms_out: dict[str, Any] = {}
    all_arm_deltas_deg: list[float] = []
    grippers_out: dict[str, Any] = {}
    for arm_name, arm_cfg in settings.arms.items():
        idxs = [name_to_idx[j] for j in arm_cfg.joints]
        q_r = real_arr[idxs]
        q_s = sim_arr[idxs]
        delta_deg = np.degrees(q_r - q_s)
        all_arm_deltas_deg.extend(float(v) for v in delta_deg)
        t_r = chains[arm_name].evaluate(q_r)[0]
        t_s = chains[arm_name].evaluate(q_s)[0]
        pos_diff_mm = (t_r[:3, 3] - t_s[:3, 3]) * 1000.0
        pos_err_mm = float(np.linalg.norm(pos_diff_mm))
        rot_err_deg = float(math.degrees(float(np.linalg.norm(rotation_error(t_r[:3, :3], t_s[:3, :3])))))
        arms_out[arm_name] = {
            "max_joint_err_deg": round(float(np.max(np.abs(delta_deg))), 3),
            "rms_joint_err_deg": round(float(np.sqrt(np.mean(delta_deg**2))), 3),
            "joint_deltas_deg": [round(float(v), 3) for v in delta_deg],
            "real_joints_deg": [round(float(v), 2) for v in np.degrees(q_r)],
            "sim_joints_deg": [round(float(v), 2) for v in np.degrees(q_s)],
            "tcp_pos_err_mm": round(pos_err_mm, 2),
            "tcp_delta_xyz_mm": [round(float(v), 2) for v in pos_diff_mm],
            "tcp_rot_err_deg": round(rot_err_deg, 3),
            "real_tcp_xyz_m": [round(float(v), 4) for v in t_r[:3, 3]],
            "sim_tcp_xyz_m": [round(float(v), 4) for v in t_s[:3, 3]],
        }
        g_idx = name_to_idx[arm_cfg.gripper_joint]
        g_r_mm = float(real_arr[g_idx]) * 1000.0
        g_s_mm = float(sim_arr[g_idx]) * 1000.0
        grippers_out[arm_name] = {
            "real_mm": round(g_r_mm, 2),
            "sim_mm": round(g_s_mm, 2),
            "delta_mm": round(g_r_mm - g_s_mm, 2),
            "abs_err_mm": round(abs(g_r_mm - g_s_mm), 2),
        }

    arr_deg = np.asarray(all_arm_deltas_deg, dtype=float)
    return {
        "ready": True,
        "has_real": True,
        "has_sim": True,
        "overall": {
            "max_joint_err_deg": round(float(np.max(np.abs(arr_deg))), 3),
            "rms_joint_err_deg": round(float(np.sqrt(np.mean(arr_deg**2))), 3),
            "max_gripper_err_mm": round(
                max(item["abs_err_mm"] for item in grippers_out.values()), 2
            ),
            "max_tcp_pos_err_mm": round(
                max(item["tcp_pos_err_mm"] for item in arms_out.values()), 2
            ),
            "max_tcp_rot_err_deg": round(
                max(item["tcp_rot_err_deg"] for item in arms_out.values()), 3
            ),
        },
        "arms": arms_out,
        "grippers": grippers_out,
    }


def _resolve_assets(
    robot: str, backend: str | None, task: str | None, shared_root: Path | None
) -> tuple[Any, TeleopSettings, Path, Path, Path]:
    shared = resolve_shared_root(shared_root)
    schemas = shared / "common/interfaces/schemas"
    if task is None:
        manifest = load_robot_manifest(robot, shared)
        profile_path = manifest.profiles["robot"]
        profile = load_profile(profile_path, schemas)
        settings = load_teleop_settings(manifest.teleop_config, manifest.manifest.teleop.overrides)
        default_snapshot_dir = container_data_root() / "_system" / "debug" / "real2sim_compare"
        return profile, settings, default_snapshot_dir, manifest.path, profile_path
    if not backend:
        raise ValueError("--task requires --backend")
    binding = load_binding(
        resolve_binding_path(shared, robot, backend, task), shared_root=shared
    )
    profile_path = binding.references["profiles.robot"].path
    profile = load_profile(profile_path, schemas)
    manifest = load_robot_manifest(robot, shared)
    settings = load_teleop_settings(manifest.teleop_config, dict(binding.binding.teleop))
    default_snapshot_dir = (
        debug_root(container_data_root(), robot, backend, task) / "real2sim_compare"
    )
    return profile, settings, default_snapshot_dir, binding.path, profile_path


def _build_html(camera_names: tuple[str, ...], real_ns: str, sim_ns: str) -> bytes:
    cards = "".join(
        f'<figure><figcaption>{name}</figcaption><img data-camera="{name}" alt="{name}"></figure>'
        for name in camera_names
    )
    html = f"""<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<title>Real2Sim 实时对照 HUD</title>
<style>
  :root {{ --bg:#0f1116; --panel:#181c24; --border:#2a3140; --fg:#e6edf3; --muted:#8b949e; --ok:#3fb950; --warn:#d29922; --bad:#f85149; --accent:#58a6ff; }}
  * {{ box-sizing:border-box; }}
  body {{ margin:0; padding:12px 16px; background:var(--bg); color:var(--fg); font:14px/1.45 -apple-system,BlinkMacSystemFont,Segoe UI,sans-serif; }}
  header {{ display:flex; flex-wrap:wrap; align-items:center; justify-content:space-between; gap:10px; padding:10px 14px; background:var(--panel); border:1px solid var(--border); border-radius:8px; margin-bottom:12px; }}
  .title {{ font-weight:700; font-size:16px; }}
  .sub {{ color:var(--muted); font-size:12px; }}
  .controls {{ display:flex; flex-wrap:wrap; align-items:center; gap:8px; }}
  button {{ background:#222834; color:var(--fg); border:1px solid var(--border); border-radius:6px; padding:6px 12px; cursor:pointer; font-size:13px; }}
  button.active {{ background:var(--accent); color:#0b1018; border-color:var(--accent); font-weight:600; }}
  button.snap {{ background:#238636; border-color:#2ea043; color:#fff; font-weight:600; }}
  button.snap:hover {{ background:#2ea043; }}
  .slider {{ display:flex; align-items:center; gap:6px; font-size:12px; color:var(--muted); }}
  .grid {{ display:grid; grid-template-columns:repeat(3, 1fr); gap:10px; margin-bottom:12px; }}
  figure {{ margin:0; background:var(--panel); border:1px solid var(--border); border-radius:8px; overflow:hidden; }}
  figcaption {{ padding:6px 10px; font-weight:600; font-size:13px; border-bottom:1px solid var(--border); display:flex; justify-content:space-between; }}
  img {{ display:block; width:100%; background:#000; min-height:180px; object-fit:contain; }}
  .metrics {{ display:grid; grid-template-columns:repeat(auto-fit, minmax(260px, 1fr)); gap:10px; }}
  .card {{ background:var(--panel); border:1px solid var(--border); border-radius:8px; padding:10px 12px; }}
  .card h3 {{ margin:0 0 8px 0; font-size:13px; color:var(--accent); text-transform:uppercase; letter-spacing:0.4px; }}
  .kv {{ display:flex; justify-content:space-between; padding:2px 0; border-bottom:1px dashed #232a36; }}
  .kv:last-child {{ border-bottom:none; }}
  .ok {{ color:var(--ok); font-weight:600; }}
  .warn {{ color:var(--warn); font-weight:600; }}
  .bad {{ color:var(--bad); font-weight:600; }}
  .snap-msg {{ font-size:12px; color:var(--ok); margin-left:6px; }}
  pre {{ margin:0; font-size:12px; color:#c9d1d9; white-space:pre-wrap; }}
</style>
</head>
<body>
<header>
  <div>
    <div class="title">Real2Sim 实时对照 HUD</div>
    <div class="sub">REAL: <code>{real_ns}</code> &nbsp;|&nbsp; SIM: <code>{sim_ns}</code></div>
  </div>
  <div class="controls">
    <button data-mode="side_by_side" class="active">并排 Side-by-Side</button>
    <button data-mode="blend">半透明叠图 Alpha</button>
    <button data-mode="edge">仿真边缘叠加 Edge</button>
    <label class="slider">Alpha <input id="alpha" type="range" min="0" max="1" step="0.05" value="0.5"><span id="alphaVal">0.50</span></label>
    <button id="snapBtn" class="snap">一键抓拍对照快照</button>
    <span id="snapMsg" class="snap-msg"></span>
  </div>
</header>
<section class="grid">{cards}</section>
<section class="metrics" id="metrics"><div class="card"><h3>状态</h3><div>等待双端状态与相机帧...</div></div></section>
<script>
let viewMode = 'side_by_side';
let alpha = 0.5;
document.querySelectorAll('button[data-mode]').forEach(btn => {{
  btn.addEventListener('click', () => {{
    viewMode = btn.dataset.mode;
    document.querySelectorAll('button[data-mode]').forEach(b => b.classList.toggle('active', b === btn));
  }});
}});
const alphaEl = document.getElementById('alpha');
const alphaVal = document.getElementById('alphaVal');
alphaEl.addEventListener('input', () => {{ alpha = parseFloat(alphaEl.value); alphaVal.textContent = alpha.toFixed(2); }});
document.getElementById('snapBtn').addEventListener('click', async () => {{
  const msg = document.getElementById('snapMsg');
  msg.textContent = '抓拍中...';
  try {{
    const res = await fetch('/snapshot?alpha=' + alpha.toFixed(2), {{ method: 'POST' }});
    const data = await res.json();
    msg.textContent = data.ok ? ('已保存: ' + data.path) : ('失败: ' + data.error);
  }} catch (e) {{ msg.textContent = '请求失败: ' + e; }}
}});
function cls(val, okMax, warnMax) {{ return val <= okMax ? 'ok' : (val <= warnMax ? 'warn' : 'bad'); }}
function kv(k, v, c='') {{ return `<div class="kv"><span>${{k}}</span><span class="${{c}}">${{v}}</span></div>`; }}
async function tick() {{
  const ts = Date.now();
  document.querySelectorAll('img[data-camera]').forEach(img => {{
    img.src = `/camera/${{img.dataset.camera}}?mode=${{viewMode}}&alpha=${{alpha.toFixed(2)}}&t=${{ts}}`;
  }});
  try {{
    const s = await (await fetch('/status')).json();
    const m = s.metrics || {{}};
    let html = '';
    const streamCard = `<div class="card"><h3>双端链路与遥操状态</h3>` +
      kv('REAL 状态 / 年龄', `${{s.real_status || '-'}} / ${{s.real_age_ms ?? '-'}} ms`) +
      kv('SIM 状态 / 年龄', `${{s.sim_status || '-'}} / ${{s.sim_age_ms ?? '-'}} ms`) +
      kv('双端到达差', `${{s.wall_skew_ms ?? '-'}} ms`) +
      kv('激活臂 / 速度 / 精细', `${{s.teleop?.arm ?? '-'}} / ${{s.teleop?.speed_scale ?? '-'}} / ${{s.teleop?.fine ? 'ON' : 'OFF'}}`) +
      kv('LT 使能 / 软停', `${{s.teleop?.deadman ? 'MOVING' : 'IDLE'}} / ${{s.teleop?.estop ? 'ESTOP' : 'OK'}}`) +
      `</div>`;
    html += streamCard;
    if (m.ready) {{
      const o = m.overall;
      html += `<div class="card"><h3>总体 Real vs Sim 误差</h3>` +
        kv('最大关节偏差', `${{o.max_joint_err_deg}} °`, cls(o.max_joint_err_deg, 1.0, 3.0)) +
        kv('关节 RMS 偏差', `${{o.rms_joint_err_deg}} °`, cls(o.rms_joint_err_deg, 0.5, 2.0)) +
        kv('最大夹爪偏差', `${{o.max_gripper_err_mm}} mm`, cls(o.max_gripper_err_mm, 2.0, 5.0)) +
        kv('最大 TCP 位置差', `${{o.max_tcp_pos_err_mm}} mm`, cls(o.max_tcp_pos_err_mm, 3.0, 10.0)) +
        kv('最大 TCP 姿态差', `${{o.max_tcp_rot_err_deg}} °`, cls(o.max_tcp_rot_err_deg, 1.0, 3.0)) +
        `</div>`;
      for (const [arm, a] of Object.entries(m.arms || {{}})) {{
        const g = (m.grippers || {{}})[arm] || {{}};
        html += `<div class="card"><h3>${{arm.toUpperCase()}} 臂 & 夹爪</h3>` +
          kv('关节 Max / RMS', `${{a.max_joint_err_deg}}° / ${{a.rms_joint_err_deg}}°`, cls(a.max_joint_err_deg, 1.0, 3.0)) +
          kv('TCP 位置 / 姿态差', `${{a.tcp_pos_err_mm}} mm / ${{a.tcp_rot_err_deg}}°`, cls(a.tcp_pos_err_mm, 3.0, 10.0)) +
          kv('TCP Δxyz (mm)', `[${{a.tcp_delta_xyz_mm.join(', ')}}]`) +
          kv('夹爪 REAL / SIM / Δ', `${{g.real_mm}} / ${{g.sim_mm}} / ${{g.delta_mm}} mm`, cls(g.abs_err_mm ?? 99, 2.0, 5.0)) +
          kv('各轴 Δdeg (J1..J7)', `[${{a.joint_deltas_deg.join(', ')}}]`) +
          `</div>`;
      }}
    }} else {{
      html += `<div class="card"><h3>Real vs Sim 误差</h3>` +
        kv('REAL 状态', m.has_real ? '已收到' : '等待中') +
        kv('SIM 状态', m.has_sim ? '已收到' : '等待中') +
        `</div>`;
    }}
    document.getElementById('metrics').innerHTML = html;
  }} catch (_e) {{}}
}}
setInterval(tick, 200);
tick();
</script>
</body>
</html>
"""
    return html.encode("utf-8")


class CompareHudNode(Node):
    """Subscribe to real & sim namespaces and expose live comparison data & snapshots."""

    def __init__(
        self,
        *,
        profile: Any,
        settings: TeleopSettings,
        real_namespace: str,
        sim_namespace: str,
        snapshot_root: Path,
    ) -> None:
        super().__init__("real2sim_compare_hud")
        self._profile = profile
        self._settings = settings
        self._real_ns = real_namespace.rstrip("/")
        self._sim_ns = sim_namespace.rstrip("/")
        self._snapshot_root = snapshot_root
        self._chains = {
            name: UrdfChain(
                Path(settings.urdf), settings.root_link, arm.tip_link, arm.urdf_joints, arm.tcp_xyz
            )
            for name, arm in settings.arms.items()
        }
        self._lock = threading.Lock()
        self._frames: dict[str, dict[str, np.ndarray]] = {"real": {}, "sim": {}}
        self._states: dict[str, tuple[float, tuple[float, ...], str] | None] = {
            "real": None,
            "sim": None,
        }
        self._teleop: dict[str, Any] = {}

        for side, ns in (("real", self._real_ns), ("sim", self._sim_ns)):
            self.create_subscription(
                RobotState,
                f"{ns}/state",
                lambda msg, s=side: self._on_state(s, msg),
                SENSOR_QOS,
            )
            for name in profile.camera_names:
                self.create_subscription(
                    CameraFrame,
                    f"{ns}/cameras/{name}/frame",
                    lambda msg, s=side, cam=name: self._on_frame(s, cam, msg),
                    SENSOR_QOS,
                )
        self.create_subscription(String, "/runtime/teleop_state", self._on_teleop, EVENT_QOS)

    def _on_state(self, side: str, message: RobotState) -> None:
        names = tuple(message.joints.name)
        positions = tuple(float(v) for v in message.joints.position)
        if len(names) != len(positions):
            return
        by_name = dict(zip(names, positions, strict=True))
        try:
            ordered = tuple(by_name[name] for name in self._profile.joint_names)
        except KeyError:
            return
        if not all(math.isfinite(v) for v in ordered):
            return
        with self._lock:
            self._states[side] = (time.monotonic(), ordered, str(message.status))

    def _on_frame(self, side: str, camera: str, message: CameraFrame) -> None:
        rgb = _decode_camera_rgb(message)
        with self._lock:
            self._frames[side][camera] = rgb

    def _on_teleop(self, message: String) -> None:
        try:
            data = json.loads(message.data)
        except json.JSONDecodeError:
            return
        if isinstance(data, dict):
            with self._lock:
                self._teleop = data

    def status_payload(self) -> dict[str, Any]:
        now = time.monotonic()
        with self._lock:
            real_s = self._states["real"]
            sim_s = self._states["sim"]
            teleop = dict(self._teleop)
        real_q = None if real_s is None else real_s[1]
        sim_q = None if sim_s is None else sim_s[1]
        metrics = compute_state_metrics(
            real_q, sim_q, self._profile.joint_names, self._settings, self._chains
        )
        return {
            "real_namespace": self._real_ns,
            "sim_namespace": self._sim_ns,
            "real_status": None if real_s is None else real_s[2],
            "sim_status": None if sim_s is None else sim_s[2],
            "real_age_ms": None if real_s is None else round((now - real_s[0]) * 1000.0, 1),
            "sim_age_ms": None if sim_s is None else round((now - sim_s[0]) * 1000.0, 1),
            "wall_skew_ms": (
                None
                if (real_s is None or sim_s is None)
                else round(abs(real_s[0] - sim_s[0]) * 1000.0, 1)
            ),
            "teleop": teleop,
            "metrics": metrics,
        }

    def render_camera_jpeg(self, camera: str, *, mode: str, alpha: float) -> bytes | None:
        with self._lock:
            real_rgb = self._frames["real"].get(camera)
            sim_rgb = self._frames["sim"].get(camera)
        composed = compose_comparison_image(real_rgb, sim_rgb, mode=mode, alpha=alpha)
        if composed is None:
            return None
        ok, jpeg = cv2.imencode(".jpg", composed, [int(cv2.IMWRITE_JPEG_QUALITY), 88])
        return jpeg.tobytes() if ok else None

    def save_snapshot(self, *, alpha: float = 0.5) -> Path:
        stamp_str = datetime.now().strftime("%Y%m%d_%H%M%S")
        target = self._snapshot_root / stamp_str
        suffix = 2
        while target.exists():
            target = self._snapshot_root / f"{stamp_str}_{suffix}"
            suffix += 1
        target.mkdir(parents=True, exist_ok=False)

        with self._lock:
            real_frames = {k: v.copy() for k, v in self._frames["real"].items()}
            sim_frames = {k: v.copy() for k, v in self._frames["sim"].items()}
        payload = self.status_payload()

        saved_files: list[str] = []
        for name in self._profile.camera_names:
            real_rgb = real_frames.get(name)
            sim_rgb = sim_frames.get(name)
            if real_rgb is not None:
                p = target / f"{name}_real.png"
                cv2.imwrite(str(p), cv2.cvtColor(real_rgb, cv2.COLOR_RGB2BGR))
                saved_files.append(p.name)
            if sim_rgb is not None:
                p = target / f"{name}_sim.png"
                cv2.imwrite(str(p), cv2.cvtColor(sim_rgb, cv2.COLOR_RGB2BGR))
                saved_files.append(p.name)
            for mode in ("side_by_side", "blend", "edge"):
                img = compose_comparison_image(real_rgb, sim_rgb, mode=mode, alpha=alpha)
                if img is not None:
                    p = target / f"{name}_{mode}.png"
                    cv2.imwrite(str(p), img)
                    saved_files.append(p.name)

        payload["saved_at"] = stamp_str
        payload["alpha"] = alpha
        payload["files"] = saved_files
        (target / "metrics.json").write_text(
            json.dumps(payload, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
        )
        print(f"已保存 Real2Sim 对照快照: {target}", flush=True)
        return target


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robot", required=True, help="robot id")
    parser.add_argument(
        "--backend",
        default=None,
        help="backend id (required when --task is set)",
    )
    parser.add_argument(
        "--task",
        default=None,
        help="optional task id; omit to use robot-level profile and output/_system/debug/",
    )
    parser.add_argument("--shared-root", type=Path, default=None, help="override shared root")
    parser.add_argument(
        "--real-namespace", default="/real", help="real backend ROS namespace (default: /real)"
    )
    parser.add_argument(
        "--sim-namespace", default="/sim", help="sim/mirror backend ROS namespace (default: /sim)"
    )
    parser.add_argument("--port", type=int, default=8766, help="HTTP HUD port (default: 8766)")
    parser.add_argument(
        "--snapshot-dir",
        type=Path,
        default=None,
        help="override debug snapshot output directory",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    args = _parser().parse_args(argv)
    try:
        profile, settings, default_snapshot_dir, config_path, profile_path = _resolve_assets(
            args.robot, args.backend, args.task, args.shared_root
        )
    except Exception as error:
        print(f"错误: 无法加载 Real2Sim 对照 HUD 配置: {error}", file=sys.stderr, flush=True)
        return 2

    snapshot_dir = (args.snapshot_dir or default_snapshot_dir).resolve()
    html_bytes = _build_html(profile.camera_names, args.real_namespace, args.sim_namespace)

    stop_requested = False

    def handle_signal(_signum: int, _frame: object) -> None:
        nonlocal stop_requested
        stop_requested = True

    previous = {
        sig: signal.signal(sig, handle_signal) for sig in (signal.SIGINT, signal.SIGTERM)
    }

    rclpy.init(args=None, signal_handler_options=SignalHandlerOptions.NO)
    node = CompareHudNode(
        profile=profile,
        settings=settings,
        real_namespace=args.real_namespace,
        sim_namespace=args.sim_namespace,
        snapshot_root=snapshot_dir,
    )

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self) -> None:
            parsed = urlparse(self.path)
            if parsed.path == "/status":
                body = json.dumps(node.status_payload(), ensure_ascii=False).encode("utf-8")
                self._send(200, "application/json; charset=utf-8", body)
                return
            if parsed.path.startswith("/camera/"):
                cam = parsed.path.removeprefix("/camera/")
                query = parse_qs(parsed.query)
                mode = query.get("mode", ["side_by_side"])[0]
                try:
                    alpha = float(query.get("alpha", ["0.5"])[0])
                except ValueError:
                    alpha = 0.5
                jpeg = node.render_camera_jpeg(cam, mode=mode, alpha=alpha)
                if jpeg is None:
                    self.send_error(503)
                    return
                self._send(200, "image/jpeg", jpeg)
                return
            self._send(200, "text/html; charset=utf-8", html_bytes)

        def do_POST(self) -> None:
            parsed = urlparse(self.path)
            if parsed.path == "/snapshot":
                query = parse_qs(parsed.query)
                try:
                    alpha = float(query.get("alpha", ["0.5"])[0])
                except ValueError:
                    alpha = 0.5
                try:
                    saved = node.save_snapshot(alpha=alpha)
                    body = json.dumps({"ok": True, "path": str(saved)}).encode("utf-8")
                    self._send(200, "application/json; charset=utf-8", body)
                except Exception as error:
                    body = json.dumps({"ok": False, "error": str(error)}).encode("utf-8")
                    self._send(500, "application/json; charset=utf-8", body)
                return
            self.send_error(404)

        def _send(self, code: int, content_type: str, payload: bytes) -> None:
            self.send_response(code)
            self.send_header("Content-Type", content_type)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(payload)))
            self.end_headers()
            self.wfile.write(payload)

        def log_message(self, _format: str, *args: object) -> None:
            pass

    server = ThreadingHTTPServer(("127.0.0.1", args.port), Handler)
    http_thread = threading.Thread(target=server.serve_forever, daemon=True)
    http_thread.start()

    print(
        "=== Real2Sim 实时对照 HUD ===\n"
        f"Binding/Manifest: {config_path}\n"
        f"Profile: {profile_path}\n"
        f"地址: http://127.0.0.1:{args.port}\n"
        f"REAL 命名空间: {args.real_namespace} | SIM 命名空间: {args.sim_namespace}\n"
        f"抓拍目录: {snapshot_dir}\n"
        "按 Ctrl-C 退出",
        flush=True,
    )

    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        while rclpy.ok() and not stop_requested:
            executor.spin_once(timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        for sig, handler in previous.items():
            signal.signal(sig, handler)
        server.shutdown()
        server.server_close()
        executor.shutdown(timeout_sec=1.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
