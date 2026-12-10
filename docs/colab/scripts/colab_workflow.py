"""Colab dataset conversion and training orchestration: setup, conversion, probe, training, plots, and backup."""

from __future__ import annotations

import json
import math
import os
import shlex
import shutil
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Any
from uuid import uuid4

_CONTRACTS_SRC = Path(__file__).resolve().parents[3] / "shared" / "common" / "python" / "contracts" / "src"
if _CONTRACTS_SRC.is_dir() and str(_CONTRACTS_SRC) not in sys.path:
    sys.path.insert(0, str(_CONTRACTS_SRC))

from robot_contracts.hardware import (  # noqa: E402
    can_stage_in_shm,
    detect_hardware,
    format_environment_summary,
    memory_and_shm_hints,
    read_ram_and_shm,
    resolve_training_hardware,
)

from robot_contracts.project_paths import DEFAULT_DATASET_NAME  # noqa: E402

from .drive_sync import SyncContext, download_dataset, remote_file_modtimes, upload_dataset
from .loss_plot import display_loss_plot, load_metrics, render_loss_plot


def compute_scaled_steps(
    base_steps: int,
    target_batch_size: int,
    *,
    reference_batch_size: int = 32,
    step_multiple: int = 1000,
    auto_scale: bool = True,
) -> int:
    """Scale training steps inversely with batch size and round UP to a multiple of `step_multiple`.

    When `auto_scale` is False, returns `int(base_steps)` unchanged.
    """
    if base_steps <= 0:
        raise ValueError(f"base_steps 必须大于 0: {base_steps}")
    if target_batch_size <= 0:
        raise ValueError(f"target_batch_size 必须大于 0: {target_batch_size}")
    if reference_batch_size <= 0:
        raise ValueError(f"reference_batch_size 必须大于 0: {reference_batch_size}")
    if step_multiple <= 0:
        raise ValueError(f"step_multiple 必须大于 0: {step_multiple}")

    if not auto_scale:
        return int(base_steps)

    numerator = int(base_steps) * int(reference_batch_size)
    denominator = int(target_batch_size) * int(step_multiple)
    units = (numerator + denominator - 1) // denominator
    return max(int(step_multiple), units * int(step_multiple))


def _stream_cmd(cmd: list[str], *, cwd: Path | None = None, shell_prefix: str | None = None) -> None:
    if shell_prefix:
        cmd_str = f"{shell_prefix} && exec {shlex.join(cmd)}"
        popen_args = ["bash", "-lc", cmd_str]
    else:
        popen_args = cmd
    proc = subprocess.Popen(
        popen_args,
        cwd=str(cwd) if cwd is not None else None,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        bufsize=1,
    )
    assert proc.stdout is not None
    for line in proc.stdout:
        print(line, end="", flush=True)
    ret = proc.wait()
    if ret != 0:
        raise subprocess.CalledProcessError(ret, cmd)


def setup_learning_env(
    *,
    work_dir: Path | str,
    rclone_remote: str,
    use_drive_cache: bool = True,
    torch_index_url: str = "",
) -> None:
    """Bootstrap `.venv`, `third_party`, Policy SDK, and `.env.learning`, syncing `_cache` via rclone."""
    work = Path(work_dir)
    remote_cache = f"{rclone_remote.rstrip('/')}/_cache"
    cache_local = Path("/tmp/sda_rclone_cache")

    script_path = work / "docs" / "colab" / "scripts" / "setup_colab_learning.sh"
    args = ["bash", str(script_path), "--repo-root", str(work)]

    if use_drive_cache:
        cache_local.mkdir(parents=True, exist_ok=True)
        print(f"从 {remote_cache} 拉取缓存...")
        subprocess.run(["rclone", "copy", remote_cache, str(cache_local), "--transfers", "4"], check=False)
        args.extend(["--cache-dir", str(cache_local)])

    if torch_index_url.strip():
        args.extend(["--torch-index-url", torch_index_url.strip()])

    _stream_cmd(args, cwd=work)

    if use_drive_cache:
        print(f"回传新增缓存到 {remote_cache}...")
        subprocess.run(["rclone", "copy", str(cache_local), remote_cache, "--transfers", "4"], check=False)


def _remove_path(path: Path) -> None:
    if path.is_symlink() or path.is_file():
        path.unlink()
    elif path.exists():
        shutil.rmtree(path)


def _read_partial_episode_counts(dataset: Path) -> tuple[int, int]:
    candidates = sorted(
        (p for p in dataset.parent.glob(f".{dataset.name}.partial-*") if p.is_dir()),
        key=lambda p: p.stat().st_mtime,
        reverse=True,
    )
    target = candidates[0] if candidates else dataset
    if not target.is_dir():
        return 0, 0

    def _split_count(split_name: str) -> int:
        info = target / split_name / "meta" / "info.json"
        if not info.is_file():
            return 0
        try:
            doc = json.loads(info.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError):
            return 0
        val = doc.get("total_episodes", 0)
        return int(val) if isinstance(val, int) and not isinstance(val, bool) else 0

    return _split_count("train"), _split_count("validation")


def _sync_context(
    *,
    work_dir: Path | str,
    rclone_remote: str,
    robot: str,
    backend: str,
    task: str,
    dataset_name: str = DEFAULT_DATASET_NAME,
    dataset_archive: str = "lerobot.tar",
    raw_archive: str = "raw_exports.tar",
) -> SyncContext:
    work = Path(work_dir).resolve()
    remote_root = rclone_remote.rstrip("/")
    return SyncContext(
        repo_root=work,
        robot=robot,
        backend=backend,
        task=task,
        rclone_remote=remote_root,
        dataset_name=dataset_name,
        dataset_archive=dataset_archive,
        raw_archive=raw_archive,
        local_task_dir=work / "output" / robot / backend / task,
        remote_task_dir=f"{remote_root}/{robot}/{backend}/{task}",
    )


def _has_complete_manifest(dataset_dir: Path) -> bool:
    manifest_file = dataset_dir / "manifest.json"
    if not manifest_file.is_file():
        return False
    try:
        return json.loads(manifest_file.read_text(encoding="utf-8")).get("status") == "complete"
    except (OSError, json.JSONDecodeError):
        return False


def fetch_dataset(
    *,
    work_dir: Path | str,
    rclone_remote: str,
    robot: str,
    backend: str,
    task: str,
    dataset_name: str = DEFAULT_DATASET_NAME,
    dataset_archive: str = "lerobot.tar",
) -> Path:
    """Fetch and unpack the selected LeRobot dataset slot into `datasets/lerobot/<dataset_name>`."""
    ctx = _sync_context(
        work_dir=work_dir,
        rclone_remote=rclone_remote,
        robot=robot,
        backend=backend,
        task=task,
        dataset_name=dataset_name,
        dataset_archive=dataset_archive,
    )
    return download_dataset(ctx, overwrite_local=True)


def convert_dataset(
    *,
    work_dir: Path | str,
    rclone_remote: str,
    robot: str,
    backend: str,
    task: str,
    dataset_name: str = DEFAULT_DATASET_NAME,
    raw_archive: str = "raw_exports.tar",
    dataset_archive: str = "lerobot.tar",
    use_shm: bool = True,
    cleanup_raw: bool = True,
    sync_to_drive: bool = True,
) -> Path:
    """Download `raw_exports.tar`, run `convert.sh` (preferring `/dev/shm`), and sync the archive back."""
    ctx = _sync_context(
        work_dir=work_dir,
        rclone_remote=rclone_remote,
        robot=robot,
        backend=backend,
        task=task,
        dataset_name=dataset_name,
        dataset_archive=dataset_archive,
        raw_archive=raw_archive,
    )
    work = ctx.repo_root
    local_out = ctx.local_task_dir
    datasets_dir = local_out / "datasets"
    raw_dir = datasets_dir / "raw"
    lerobot_dir = ctx.local_dataset_dir

    snapshot = detect_hardware()
    print(f"[转换环境] {format_environment_summary(snapshot)}")
    for hint in memory_and_shm_hints(snapshot):
        print(f"[提示] {hint}")

    remote_datasets = f"{ctx.remote_task_dir}/datasets"
    if raw_archive not in remote_file_modtimes(remote_datasets):
        raise FileNotFoundError(
            f"云端未找到 {remote_datasets}/{raw_archive}，"
            "请先在本机运行 docs/colab/sync_drive_rclone.ipynb 第 3 节上传原始导出数据。"
        )

    tmp_tar = Path("/tmp") / f"{robot}_{backend}_{task}_{raw_archive}"
    shm_dir: Path | None = None

    try:
        remote_raw_archive = f"{remote_datasets}/{raw_archive}"
        print(f"正在通过 rclone 下载原始导出压缩包: {remote_raw_archive} -> {tmp_tar}")
        subprocess.run(["rclone", "copyto", remote_raw_archive, str(tmp_tar), "--progress"], check=True)

        tar_bytes = tmp_tar.stat().st_size
        can_use_shm = use_shm and can_stage_in_shm(tar_bytes, detect_hardware())

        _remove_path(raw_dir)
        datasets_dir.mkdir(parents=True, exist_ok=True)
        if can_use_shm:
            shm_dir = Path("/dev/shm") / f"sda_raw_{robot}_{backend}_{task}"
            _remove_path(shm_dir)
            shm_dir.mkdir(parents=True, exist_ok=True)
            print(f"[大内存加速] 正在解压原始导出到内存盘 /dev/shm: {shm_dir}")
            subprocess.run(["tar", "-xf", str(tmp_tar), "-C", str(shm_dir)], check=True)
            raw_dir.symlink_to(shm_dir)
        else:
            raw_dir.mkdir(parents=True, exist_ok=True)
            print(f"[本地盘模式] 正在解压原始导出到本地磁盘: {raw_dir}")
            subprocess.run(["tar", "-xf", str(tmp_tar), "-C", str(raw_dir)], check=True)

        tmp_tar.unlink(missing_ok=True)

        select_file = raw_dir / "formal-select.json"
        if not select_file.is_file():
            raise FileNotFoundError(f"原始导出解压后缺少 formal-select.json: {select_file}")
        select_doc = json.loads(select_file.read_text(encoding="utf-8"))
        total_qualified = int(select_doc.get("qualified") or 0)
        print(f"原始导出就绪: qualified={total_qualified} 条")

        _remove_path(lerobot_dir)

        convert_args = [
            "bash",
            "learning/lerobot/scripts/convert.sh",
            "--robot",
            robot,
            "--backend",
            backend,
            "--task",
            task,
        ]
        if dataset_name != DEFAULT_DATASET_NAME:
            convert_args.extend(["--dataset", dataset_name])
        cmd_str = f"cd {shlex.quote(str(work))} && source .env.learning && exec {shlex.join(convert_args)}"
        stop_event = threading.Event()
        io_lock = threading.Lock()
        started_t = time.monotonic()

        def _watch_convert() -> None:
            last_done = -1
            last_report_t = started_t
            while not stop_event.wait(15.0):
                tr_ep, va_ep = _read_partial_episode_counts(lerobot_dir)
                done_ep = tr_ep + va_ep
                now_t = time.monotonic()
                if done_ep == last_done and (now_t - last_report_t) < 30.0:
                    continue
                last_done = done_ep
                last_report_t = now_t
                mem_cur = read_ram_and_shm()
                used_gb = max(0, mem_cur["mem_total"] - mem_cur["mem_avail"]) / (1024**3)
                total_gb = mem_cur["mem_total"] / (1024**3)
                elapsed = now_t - started_t
                if total_qualified > 0 and done_ep > 0:
                    pct = min(100.0, done_ep / total_qualified * 100.0)
                    eta = elapsed * max(0, total_qualified - done_ep) / done_ep
                    prog_text = f"{done_ep}/{total_qualified} 条 ({pct:5.1f}%)"
                else:
                    eta = None
                    prog_text = f"{done_ep}/{total_qualified or '?'} 条"
                with io_lock:
                    print(
                        f"[转换进度] {prog_text} | train={tr_ep}, val={va_ep} | "
                        f"内存 {used_gb:.1f}/{total_gb:.1f} GiB | "
                        f"用时 {_fmt_hms(elapsed)} | 预计剩余 {_fmt_hms(eta)}",
                        flush=True,
                    )

        with io_lock:
            print("执行命令:", shlex.join(convert_args), flush=True)

        watcher = threading.Thread(target=_watch_convert, name="colab-convert-progress", daemon=True)
        watcher.start()
        proc = subprocess.Popen(
            ["bash", "-lc", cmd_str],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
        )
        try:
            assert proc.stdout is not None
            for line in proc.stdout:
                with io_lock:
                    print(line, end="", flush=True)
            ret = proc.wait()
        finally:
            stop_event.set()
            watcher.join(timeout=2.0)

        if ret != 0:
            raise subprocess.CalledProcessError(ret, convert_args)
    finally:
        if tmp_tar.exists():
            tmp_tar.unlink()
        if cleanup_raw:
            _remove_path(raw_dir)
            if shm_dir is not None:
                _remove_path(shm_dir)
            print("[清理] 已释放原始导出临时目录与内存盘空间。")

    if sync_to_drive:
        upload_dataset(ctx)
        convert_logs = local_out / "logs" / "convert"
        if convert_logs.is_dir():
            remote_convert_logs = f"{ctx.remote_task_dir}/logs/convert"
            subprocess.run(["rclone", "mkdir", remote_convert_logs], check=True)
            subprocess.run(
                ["rclone", "copy", str(convert_logs), remote_convert_logs, "--transfers", "4"],
                check=True,
            )
            print(f"转换日志已同步至 Google Drive: {remote_convert_logs}")

    return lerobot_dir


def prepare_dataset(
    *,
    work_dir: Path | str,
    rclone_remote: str,
    robot: str,
    backend: str,
    task: str,
    dataset_name: str = DEFAULT_DATASET_NAME,
    convert_mode: str = "auto",
    raw_archive: str = "raw_exports.tar",
    dataset_archive: str = "lerobot.tar",
    use_shm_for_convert: bool = True,
    cleanup_raw_after_convert: bool = True,
    sync_converted_to_drive: bool = True,
) -> Path:
    """Prepare `datasets/lerobot/<dataset_name>` in Colab via auto freshness routing or explicit convert/fetch."""
    if convert_mode not in {"auto", "convert", "fetch"}:
        raise ValueError(f"不支持的 convert_mode: {convert_mode!r}（可选 auto / convert / fetch）")

    ctx = _sync_context(
        work_dir=work_dir,
        rclone_remote=rclone_remote,
        robot=robot,
        backend=backend,
        task=task,
        dataset_name=dataset_name,
        dataset_archive=dataset_archive,
        raw_archive=raw_archive,
    )
    work = ctx.repo_root
    local_lerobot = ctx.local_dataset_dir
    remote_datasets = ctx.remote_dataset_archive_dir

    convert_kwargs = {
        "work_dir": work,
        "rclone_remote": rclone_remote,
        "robot": robot,
        "backend": backend,
        "task": task,
        "dataset_name": dataset_name,
        "raw_archive": raw_archive,
        "dataset_archive": dataset_archive,
        "use_shm": use_shm_for_convert,
        "cleanup_raw": cleanup_raw_after_convert,
        "sync_to_drive": sync_converted_to_drive,
    }
    fetch_kwargs = {
        "work_dir": work,
        "rclone_remote": rclone_remote,
        "robot": robot,
        "backend": backend,
        "task": task,
        "dataset_name": dataset_name,
        "dataset_archive": dataset_archive,
    }

    if convert_mode == "convert":
        return convert_dataset(**convert_kwargs)

    if convert_mode == "fetch":
        return fetch_dataset(**fetch_kwargs)

    if dataset_name != DEFAULT_DATASET_NAME:
        if _has_complete_manifest(local_lerobot):
            print(f"[自动选择] 本地已存在完成的命名数据集，直接复用: {local_lerobot}")
            return local_lerobot
        print(f"[自动选择] 拉取命名数据集 {dataset_name} ({remote_datasets}/{dataset_archive})...")
        return fetch_dataset(**fetch_kwargs)

    modtimes = remote_file_modtimes(remote_datasets)
    has_raw = raw_archive in modtimes
    has_lerobot = dataset_archive in modtimes

    if has_raw and has_lerobot:
        if modtimes[raw_archive] > modtimes[dataset_archive]:
            print(
                f"[自动选择] 云端 {raw_archive} ({modtimes[raw_archive].isoformat()}) "
                f"更新于 {dataset_archive} ({modtimes[dataset_archive].isoformat()})，执行云端大内存转换..."
            )
            return convert_dataset(**convert_kwargs)

        if _has_complete_manifest(local_lerobot):
            print(f"[自动选择] 本地已存在完成的数据集且云端无更新的原始数据，直接复用: {local_lerobot}")
            return local_lerobot
        print(f"[自动选择] 云端 {dataset_archive} 已是最新，直接拉取转换后数据集...")
        return fetch_dataset(**fetch_kwargs)

    if has_raw:
        print(f"[自动选择] 云端仅存在 {raw_archive}，执行云端大内存转换...")
        return convert_dataset(**convert_kwargs)

    return fetch_dataset(**fetch_kwargs)


def probe_hardware(
    *,
    work_dir: Path | str,
    robot: str,
    backend: str,
    task: str,
    dataset_name: str = DEFAULT_DATASET_NAME,
    mode: str = "full",
    auto_probe: bool = True,
    max_batch_size: int = 256,
    vram_target_ratio: float = 0.85,
    ram_target_ratio: float = 0.70,
) -> dict[str, Any] | None:
    """Run `probe_colab_training.py` and write `colab_probe_result.json`."""
    if not auto_probe:
        print("AUTO_PROBE=False，跳过硬件吞吐探测。")
        return None

    work = Path(work_dir).resolve()
    probe_script = work / "docs" / "colab" / "scripts" / "probe_colab_training.py"
    probe_output = work / "output" / robot / backend / task / "debug" / "colab_probe_result.json"
    probe_args = [
        "python3",
        str(probe_script),
        "--robot",
        robot,
        "--backend",
        backend,
        "--task",
        task,
        "--dataset",
        dataset_name,
        "--mode",
        mode,
        "--max-batch-size",
        str(int(max_batch_size)),
        "--vram-target",
        str(float(vram_target_ratio)),
        "--ram-target",
        str(float(ram_target_ratio)),
        "--output",
        str(probe_output),
    ]
    _stream_cmd(
        probe_args,
        shell_prefix=f"cd {shlex.quote(str(work))} && source .env.learning",
    )
    report = json.loads(probe_output.read_text(encoding="utf-8"))
    print("已保存探测推荐参数:", json.dumps(report["recommended"], ensure_ascii=False))
    return report


def _fmt_hms(seconds: float | None) -> str:
    if seconds is None:
        return "--:--:--"
    total = max(0, round(seconds))
    hours, rem = divmod(total, 3600)
    minutes, secs = divmod(rem, 60)
    return f"{hours:02d}:{minutes:02d}:{secs:02d}"


def _read_base_training_config(venv_python: Path, src_cfg: Path, mode: str) -> dict[str, Any]:
    snippet = (
        "import json, sys, yaml; "
        "doc = yaml.safe_load(open(sys.argv[1], encoding='utf-8')); "
        "tr = doc['training']; "
        "va = tr.get('visual_augmentation') or {}; "
        "print(json.dumps({"
        "'amp_dtype': tr.get('amp_dtype', 'bfloat16'), "
        "'batch_size': int(tr['batch_size']), "
        "'gradient_accumulation_steps': int(tr.get('gradient_accumulation_steps', 1)), "
        "'num_workers': int(tr.get('num_workers', 4)), "
        "'prefetch_factor': int(tr.get('prefetch_factor', 2)), "
        "'pin_memory': bool(tr.get('pin_memory', True)), "
        "'lr': float(tr['lr']), "
        "'lr_backbone': None if tr.get('lr_backbone') is None else float(tr['lr_backbone']), "
        "'visual_aug_enabled': bool(va.get('enabled', False)), "
        "'camera_dropout_prob': float(va.get('camera_dropout_prob', 0.10)), "
        "'default_steps': int(doc['modes'][sys.argv[2]]['steps'])"
        "}))"
    )
    proc = subprocess.run(
        [str(venv_python), "-c", snippet, str(src_cfg), mode],
        check=True,
        capture_output=True,
        text=True,
    )
    return json.loads(proc.stdout.strip())


def _act_training_baseline(venv_python: Path, binding: Path) -> Path:
    snippet = (
        "import sys, yaml; "
        "with_binding = yaml.safe_load(open(sys.argv[1], encoding='utf-8')); "
        "print(with_binding['learning']['act']['training'])"
    )
    value = subprocess.run(
        [str(venv_python), "-c", snippet, str(binding)],
        check=True,
        capture_output=True,
        text=True,
    ).stdout.strip()
    return (binding.parent / value).resolve(strict=True)


def _write_training_variant(
    recipe: Path, debug_recipes: Path, prefix: str, overlay: dict[str, Any]
) -> Path:
    """Write a YAML-compatible overlay at an auditable, per-launch debug path."""
    debug_recipes.mkdir(parents=True, exist_ok=True)
    variant = debug_recipes / f"{prefix}-{uuid4().hex}.yaml"
    document = {"extends": os.path.relpath(recipe.resolve(), variant.parent.resolve()), **overlay}
    with variant.open("x", encoding="utf-8") as stream:
        json.dump(document, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write("\n")
    return variant


def _act_training_overlay(mode: str, overrides: dict[str, Any]) -> dict[str, Any]:
    training = {
        key: overrides[key]
        for key in ("amp_dtype", "batch_size", "num_workers", "prefetch_factor", "lr", "lr_backbone")
    }
    for optional_key in ("gradient_accumulation_steps", "pin_memory"):
        if optional_key in overrides and overrides[optional_key] is not None:
            training[optional_key] = overrides[optional_key]
    training["visual_augmentation"] = {
        "enabled": overrides["visual_aug_enabled"],
        "camera_dropout_prob": overrides["camera_dropout_prob"],
    }
    document = {"training": training}
    if overrides["steps"] is not None:
        document["modes"] = {mode: {"steps": overrides["steps"]}}
    return document


def run_training(
    *,
    work_dir: Path | str,
    robot: str,
    backend: str,
    task: str,
    dataset_name: str = DEFAULT_DATASET_NAME,
    tag: str | None = None,
    mode: str = "full",
    base_steps: int | None = 20000,
    reference_batch_size: int = 32,
    auto_scale_steps: bool = True,
    step_multiple: int = 1000,
    plot_every_steps: int = 1000,
    max_steps: int | None = None,
    auto_probe: bool = True,
    hardware: str | None = None,
    batch_size: int | None = None,
    gradient_accumulation_steps: int | None = None,
    num_workers: int | None = None,
    prefetch_factor: int | None = None,
    scale_lr_sqrt: bool = False,
    visual_augment: bool | None = None,
    camera_dropout_prob: float | None = None,
) -> Path | None:
    """Launch ACT training with batch-based step scaling and periodic loss-curve rendering."""
    work = Path(work_dir).resolve()
    venv_python = work / ".venv" / "bin" / "python"
    binding = work / "shared" / "scenarios" / robot / backend / task / "binding.yaml"
    src_cfg = _act_training_baseline(venv_python, binding)
    probe_output = work / "output" / robot / backend / task / "debug" / "colab_probe_result.json"

    base_info = _read_base_training_config(venv_python, src_cfg, mode)
    base_amp_dtype = base_info["amp_dtype"]
    base_batch_size = int(base_info["batch_size"])
    base_grad_accum = int(base_info.get("gradient_accumulation_steps", 1))
    base_num_workers = int(base_info["num_workers"])
    base_prefetch_factor = int(base_info["prefetch_factor"])
    base_pin_memory = bool(base_info.get("pin_memory", True))
    base_lr = float(base_info["lr"])
    base_lr_backbone = base_info["lr_backbone"]
    base_aug_enabled = bool(base_info["visual_aug_enabled"])
    base_cam_dropout = float(base_info["camera_dropout_prob"])
    default_steps = int(base_info["default_steps"])

    hardware_hints: tuple[str, ...] = ()
    target_pin_memory = base_pin_memory
    if hardware is None and auto_probe and probe_output.is_file():
        rec = json.loads(probe_output.read_text(encoding="utf-8"))["recommended"]
        target_amp_dtype = str(rec["amp_dtype"])
        target_batch_size = int(rec["batch_size"])
        target_grad_accum = int(rec.get("gradient_accumulation_steps", base_grad_accum))
        target_num_workers = int(rec["num_workers"])
        target_prefetch_factor = int(rec["prefetch_factor"])
        param_source = f"硬件探测 ({probe_output.name})"
    else:
        hw_spec = "auto" if hardware is None else hardware
        resolved_hw = resolve_training_hardware(
            hw_spec,
            family="act",
            base_batch_size=base_batch_size,
            base_grad_accum=base_grad_accum,
        )
        hw = resolved_hw.overrides
        target_amp_dtype = str(hw.get("amp_dtype", base_amp_dtype))
        target_batch_size = int(hw["batch_size"])
        target_grad_accum = int(hw["gradient_accumulation_steps"])
        target_num_workers = int(hw["num_workers"])
        target_prefetch_factor = int(hw["prefetch_factor"])
        target_pin_memory = bool(hw["pin_memory"])
        hardware_hints = resolved_hw.hints
        param_source = (
            f"自动硬件档位 ({resolved_hw.profile_name})"
            if hardware is None
            else f"硬件档位 ({resolved_hw.profile_name}, 请求={resolved_hw.requested})"
        )
        print(f"[训练环境] {format_environment_summary(resolved_hw.snapshot)}")

    if batch_size is not None:
        target_batch_size = int(batch_size)
    if gradient_accumulation_steps is not None:
        target_grad_accum = int(gradient_accumulation_steps)
    if num_workers is not None:
        target_num_workers = int(num_workers)
    if prefetch_factor is not None:
        target_prefetch_factor = int(prefetch_factor)

    base_effective_batch = base_batch_size * base_grad_accum
    effective_batch = target_batch_size * target_grad_accum
    target_lr = base_lr
    target_lr_backbone = base_lr_backbone
    if scale_lr_sqrt and effective_batch != base_effective_batch:
        lr_scale = math.sqrt(effective_batch / base_effective_batch)
        target_lr = base_lr * lr_scale
        if base_lr_backbone is not None:
            target_lr_backbone = base_lr_backbone * lr_scale

    target_aug_enabled = base_aug_enabled if visual_augment is None else bool(visual_augment)
    target_cam_dropout = base_cam_dropout if camera_dropout_prob is None else float(camera_dropout_prob)

    if max_steps is not None:
        target_steps = int(max_steps)
        step_desc = f"手动 MAX_STEPS={target_steps}"
    elif mode == "full":
        effective_base_steps = int(base_steps) if base_steps is not None else default_steps
        target_steps = compute_scaled_steps(
            effective_base_steps,
            effective_batch,
            reference_batch_size=reference_batch_size,
            step_multiple=step_multiple,
            auto_scale=auto_scale_steps,
        )
        if auto_scale_steps:
            step_desc = (
                f"基准 {effective_base_steps} @ batch={reference_batch_size} -> "
                f"eff_batch={target_batch_size}x{target_grad_accum}={effective_batch} "
                f"向上取整至 {step_multiple} 的倍数 = {target_steps}"
            )
        else:
            step_desc = f"固定基准步数 {target_steps}（已禁用按 batch 缩放）"
    else:
        target_steps = default_steps
        step_desc = f"{mode} 模式默认步数 {target_steps}"

    steps_differ_from_default = target_steps != default_steps
    needs_temp_cfg = (
        target_amp_dtype != base_amp_dtype
        or target_batch_size != base_batch_size
        or target_grad_accum != base_grad_accum
        or target_num_workers != base_num_workers
        or target_prefetch_factor != base_prefetch_factor
        or target_pin_memory != base_pin_memory
        or target_lr != base_lr
        or target_lr_backbone != base_lr_backbone
        or target_aug_enabled != base_aug_enabled
        or target_cam_dropout != base_cam_dropout
        or steps_differ_from_default
    )

    print(f"参数来源: {param_source}")
    for hint in hardware_hints:
        print(f"[提示] {hint}")
    print(f"步数策略: {step_desc}")
    print(
        f"有效训练参数: dataset={dataset_name} | tag={tag or '<none>'} | "
        f"batch_size={target_batch_size} | grad_accum={target_grad_accum} "
        f"(eff={effective_batch}) | num_workers={target_num_workers} | "
        f"prefetch_factor={target_prefetch_factor} | pin_memory={target_pin_memory} | "
        f"amp_dtype={target_amp_dtype} | lr={target_lr:g} | lr_backbone={target_lr_backbone} | "
        f"steps={target_steps} | visual_aug={target_aug_enabled} | "
        f"camera_dropout_prob={target_cam_dropout:g}"
    )

    train_args = [
        "bash", "learning/lerobot/scripts/train.sh",
        "--robot", robot, "--backend", backend, "--task", task,
        "--dataset", dataset_name,
    ]
    if tag:
        train_args.extend(["--tag", tag])
    if needs_temp_cfg:
        debug_recipes = work / "output" / robot / backend / task / "debug" / "recipes"
        overrides: dict[str, Any] = {
            "amp_dtype": target_amp_dtype,
            "batch_size": target_batch_size,
            "num_workers": target_num_workers,
            "prefetch_factor": target_prefetch_factor,
            "lr": target_lr,
            "lr_backbone": target_lr_backbone,
            "visual_aug_enabled": target_aug_enabled,
            "camera_dropout_prob": target_cam_dropout,
            "steps": target_steps if steps_differ_from_default else None,
        }
        if target_grad_accum != base_grad_accum:
            overrides["gradient_accumulation_steps"] = target_grad_accum
        if target_pin_memory != base_pin_memory:
            overrides["pin_memory"] = target_pin_memory
        variant = _write_training_variant(
            src_cfg, debug_recipes, "act-colab", _act_training_overlay(mode, overrides)
        )
        print(f"已写入训练变体: {variant}")
        train_args.extend(["--variant", str(variant)])
    else:
        print("使用方案默认训练配方。")

    train_args.extend(["--mode", mode, "--max-steps", str(target_steps)])

    logs_root = work / "output" / robot / backend / task / "logs" / "training"
    existing_runs = (
        {p.name for p in logs_root.iterdir() if p.is_dir() and p.name.startswith("act_")}
        if logs_root.is_dir()
        else set()
    )

    stop_event = threading.Event()
    io_lock = threading.Lock()
    state: dict[str, Any] = {"metrics_path": None, "plot_path": None, "display_id": None}
    batch_label = (
        f"{target_batch_size}x{target_grad_accum}" if target_grad_accum > 1 else str(target_batch_size)
    )
    plot_title = f"{robot}/{backend}/{task} ({mode}, batch={batch_label}, steps={target_steps})"

    def _find_active_metrics() -> Path | None:
        if state["metrics_path"] is not None:
            return state["metrics_path"]
        if not logs_root.is_dir():
            return None
        new_runs = sorted(
            (p for p in logs_root.iterdir() if p.is_dir() and p.name.startswith("act_") and p.name not in existing_runs),
            key=lambda p: p.name,
        )
        if not new_runs:
            return None
        candidate = new_runs[-1] / "metrics.jsonl"
        if candidate.is_file():
            state["metrics_path"] = candidate
            return candidate
        return None

    def _refresh_plot(metrics_path: Path) -> Path | None:
        out_path = metrics_path.parent / "loss_curve.png"
        rendered = render_loss_plot(metrics_path, out_path, title=plot_title)
        if rendered is not None:
            state["plot_path"] = rendered
            with io_lock:
                state["display_id"] = display_loss_plot(rendered, display_id=state["display_id"])
        return rendered

    def _watch_progress() -> None:
        last_train_step = 0
        last_val_step = -1
        last_plot_bucket = 0
        best_val: float | None = None

        while not stop_event.wait(15.0):
            metrics_path = _find_active_metrics()
            if metrics_path is None:
                continue
            train_rows, val_rows = load_metrics(metrics_path)
            if not train_rows and not val_rows:
                continue

            should_plot = False
            if val_rows:
                val_vals = [float(r["val_l1"]) for r in val_rows if r.get("val_l1") is not None]
                if val_vals:
                    best_val = min(val_vals)
                latest_val = val_rows[-1]
                val_step = int(latest_val["step"])
                if val_step > last_val_step:
                    last_val_step = val_step
                    if plot_every_steps > 0 and val_step >= plot_every_steps:
                        should_plot = True
                    with io_lock:
                        best_str = f"{best_val:.5f}" if best_val is not None else "--"
                        print(
                            f"[验证] step={val_step} | val_l1={float(latest_val['val_l1']):.5f} | best_val={best_str}",
                            flush=True,
                        )

            if train_rows:
                latest_train = train_rows[-1]
                step = int(latest_train["step"])
                if plot_every_steps > 0:
                    bucket = step // plot_every_steps
                    if bucket > last_plot_bucket:
                        last_plot_bucket = bucket
                        should_plot = True
                if step > last_train_step:
                    last_train_step = step
                    elapsed = float(latest_train.get("elapsed_seconds", 0.0))
                    pct = min(100.0, step / max(1, target_steps) * 100.0)
                    eta = (elapsed * max(0, target_steps - step) / step) if step > 0 else None
                    best_part = f" | best_val={best_val:.5f}" if best_val is not None else ""
                    with io_lock:
                        print(
                            f"[进度] {step}/{target_steps} ({pct:5.1f}%) | "
                            f"loss={float(latest_train['loss']):.5f} | "
                            f"l1={float(latest_train.get('l1_loss', 0.0)):.5f} | "
                            f"grad={float(latest_train.get('grad_norm', 0.0)):.2f}{best_part} | "
                            f"用时 {_fmt_hms(elapsed)} | 预计剩余 {_fmt_hms(eta)}",
                            flush=True,
                        )

            if should_plot:
                _refresh_plot(metrics_path)

    cmd_str = f"cd {shlex.quote(str(work))} && source .env.learning && exec {shlex.join(train_args)}"
    with io_lock:
        print("执行命令:", shlex.join(train_args), flush=True)

    watcher = threading.Thread(target=_watch_progress, name="colab-train-progress", daemon=True)
    watcher.start()
    proc = subprocess.Popen(
        ["bash", "-lc", cmd_str],
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        bufsize=1,
    )
    try:
        assert proc.stdout is not None
        for line in proc.stdout:
            with io_lock:
                print(line, end="", flush=True)
        ret = proc.wait()
    finally:
        stop_event.set()
        watcher.join(timeout=2.0)

    final_metrics = _find_active_metrics()
    if final_metrics is not None:
        final_plot = _refresh_plot(final_metrics)
        if final_plot is not None:
            print(f"[完成] 已保存训练/验证损失图: {final_plot}")

    if ret != 0:
        raise subprocess.CalledProcessError(ret, train_args)

    return state["plot_path"]


def sync_results_to_drive(
    *,
    work_dir: Path | str,
    rclone_remote: str,
    robot: str,
    backend: str,
    task: str,
) -> Path:
    """Upload the newest trained ACT model, training logs (including loss_curve.png), and probe files."""
    local_out = Path(work_dir) / "output" / robot / backend / task
    models_dir = local_out / "models"
    candidates = sorted(
        (p for p in models_dir.iterdir() if p.is_dir() and p.name.startswith("act_")),
        key=lambda p: p.name,
        reverse=True,
    )
    if not candidates:
        raise FileNotFoundError(f"未找到训练产出的模型目录: {models_dir}")

    latest_model = candidates[0]
    if not (latest_model / "model.safetensors").is_file():
        raise FileNotFoundError(f"模型目录缺少 model.safetensors: {latest_model}")

    remote_task_root = f"{rclone_remote.rstrip('/')}/{robot}/{backend}/{task}"
    remote_model = f"{remote_task_root}/models/{latest_model.name}"
    subprocess.run(
        ["rclone", "copy", str(latest_model), remote_model, "--transfers", "4", "--progress"],
        check=True,
    )

    src_log = local_out / "logs" / "training" / latest_model.name
    remote_log = f"{remote_task_root}/logs/training/{latest_model.name}"
    if src_log.is_dir():
        metrics_file = src_log / "metrics.jsonl"
        loss_png = src_log / "loss_curve.png"
        if metrics_file.is_file() and not loss_png.is_file():
            render_loss_plot(
                metrics_file,
                loss_png,
                title=f"{robot}/{backend}/{task} ({latest_model.name})",
            )
        subprocess.run(
            ["rclone", "copy", str(src_log), remote_log, "--transfers", "4", "--progress"],
            check=True,
        )

    debug_dir = local_out / "debug"
    probe_file = debug_dir / "colab_probe_result.json"
    if probe_file.is_file():
        subprocess.run(
            ["rclone", "copyto", str(probe_file), f"{remote_log}/{probe_file.name}"],
            check=True,
        )

    print(f"模型已同步至 Google Drive: {remote_model}")
    for item in sorted(latest_model.iterdir()):
        if item.is_file():
            size_mb = item.stat().st_size / (1024 * 1024)
            print(f"  - {item.name}: {size_mb:.2f} MiB")
    print(f"训练日志与探测记录已同步至 Google Drive: {remote_log}")
    print("\n在本机运行 docs/colab/sync_drive_rclone.ipynb 第 6 节即可一键下载模型至:")
    print(f"  output/{robot}/{backend}/{task}/models/{latest_model.name}/")
    return latest_model
