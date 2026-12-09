"""Scenario-agnostic hardware detection, orthogonal resource profiles, and hints.

Pure Python stdlib only so host scripts (`./record_parallel.sh`, `./eval_parallel.sh`),
containerized learning/runtime entry points, and Colab workflows share one SSOT.
Never import ROS 2, Pydantic, PyYAML, or PyTorch at module level.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
import math
import os
from pathlib import Path
import shutil
import subprocess
from typing import Any, Literal

MIB = 1024 * 1024
GIB = 1024 * 1024 * 1024

MAX_PARALLEL_WORKERS = 16
PI05_DEFAULT_EFFECTIVE_BATCH = 8
PI05_MIN_RECOMMENDED_VRAM_MIB = 20 * 1024
LOW_RAM_HINT_BYTES = 20 * GIB
MIN_SHM_FOR_WORKERS_BYTES = 256 * MIB
SHM_RESERVE_BYTES = 192 * MIB
RAM_WORKER_RESERVE_BYTES = 2 * GIB
RAM_PER_DATALOADER_WORKER_BYTES = int(1.5 * GIB)
MIN_SHM_PER_WORKER_BYTES = 256 * MIB
EST_BYTES_PER_SAMPLE_SHM = 4 * MIB

AmpDtype = Literal["bfloat16", "float16"]

RESOURCE_OVERRIDE_KEYS = frozenset(
    {
        "batch_size",
        "gradient_accumulation_steps",
        "amp_dtype",
        "num_workers",
        "prefetch_factor",
        "pin_memory",
        "gradient_checkpointing",
        "parallel_workers",
    }
)


@dataclass(frozen=True)
class GpuInfo:
    """Detected NVIDIA CUDA GPU capability and memory snapshot."""

    name: str
    memory_total_mib: int
    memory_free_mib: int
    compute_major: int
    compute_minor: int

    @property
    def compute_capability(self) -> tuple[int, int]:
        return (self.compute_major, self.compute_minor)

    @property
    def compute_cap_str(self) -> str:
        return f"{self.compute_major}.{self.compute_minor}"

    @property
    def supports_bfloat16(self) -> bool:
        return self.compute_major >= 8

    def to_dict(self) -> dict[str, Any]:
        return {
            "name": self.name,
            "memory_total_mib": self.memory_total_mib,
            "memory_free_mib": self.memory_free_mib,
            "compute_capability": self.compute_cap_str,
            "supports_bfloat16": self.supports_bfloat16,
        }


@dataclass(frozen=True)
class HardwareSnapshot:
    """Host or container CPU, RAM, `/dev/shm`, and primary GPU snapshot."""

    cpu_count: int
    mem_total_bytes: int
    mem_available_bytes: int
    shm_total_bytes: int
    shm_free_bytes: int
    gpu: GpuInfo | None
    gpu_query_failed: bool = False

    def to_dict(self) -> dict[str, Any]:
        return {
            "cpu_count": self.cpu_count,
            "mem_total_bytes": self.mem_total_bytes,
            "mem_available_bytes": self.mem_available_bytes,
            "shm_total_bytes": self.shm_total_bytes,
            "shm_free_bytes": self.shm_free_bytes,
            "gpu": None if self.gpu is None else self.gpu.to_dict(),
        }


@dataclass(frozen=True)
class FamilyResourcePreset:
    """Per-policy-family resource bounds for a hardware tier."""

    max_batch_size: int
    num_workers: int
    prefetch_factor: int
    pin_memory: bool
    gradient_checkpointing: bool | None = None


@dataclass(frozen=True)
class HardwareProfile:
    """Orthogonal, scenario-agnostic compute resource tier."""

    name: str
    description: str
    amp_dtype: AmpDtype | None
    parallel_workers: int
    act: FamilyResourcePreset
    pi05: FamilyResourcePreset

    def family_preset(self, family: str) -> FamilyResourcePreset:
        if family == "act":
            return self.act
        if family == "pi05":
            return self.pi05
        raise ValueError(f"unsupported policy family for hardware profile: {family!r}")


HARDWARE_PROFILES: dict[str, HardwareProfile] = {
    "cpu": HardwareProfile(
        name="cpu",
        description="CPU-only fallback (no CUDA GPU)",
        amp_dtype=None,
        parallel_workers=2,
        act=FamilyResourcePreset(max_batch_size=4, num_workers=0, prefetch_factor=2, pin_memory=False),
        pi05=FamilyResourcePreset(
            max_batch_size=1,
            num_workers=0,
            prefetch_factor=2,
            pin_memory=False,
            gradient_checkpointing=True,
        ),
    ),
    "gpu_6g": HardwareProfile(
        name="gpu_6g",
        description="Entry GPU <=10 GiB VRAM (e.g. RTX 4050 6G / 4060 8G laptop)",
        amp_dtype="bfloat16",
        parallel_workers=4,
        act=FamilyResourcePreset(max_batch_size=4, num_workers=2, prefetch_factor=2, pin_memory=True),
        pi05=FamilyResourcePreset(
            max_batch_size=1,
            num_workers=0,
            prefetch_factor=2,
            pin_memory=True,
            gradient_checkpointing=True,
        ),
    ),
    "t4_16g": HardwareProfile(
        name="t4_16g",
        description="Pre-Ampere (< sm_80) 12-20 GiB GPU using float16 AMP (e.g. Colab T4 16G)",
        amp_dtype="float16",
        parallel_workers=4,
        act=FamilyResourcePreset(max_batch_size=16, num_workers=2, prefetch_factor=2, pin_memory=True),
        pi05=FamilyResourcePreset(
            max_batch_size=1,
            num_workers=2,
            prefetch_factor=2,
            pin_memory=True,
            gradient_checkpointing=True,
        ),
    ),
    "gpu_16g": HardwareProfile(
        name="gpu_16g",
        description="Ampere+ (>= sm_80) 12-20 GiB GPU using bfloat16 AMP",
        amp_dtype="bfloat16",
        parallel_workers=8,
        act=FamilyResourcePreset(max_batch_size=16, num_workers=4, prefetch_factor=2, pin_memory=True),
        pi05=FamilyResourcePreset(
            max_batch_size=1,
            num_workers=2,
            prefetch_factor=2,
            pin_memory=True,
            gradient_checkpointing=True,
        ),
    ),
    "gpu_24g": HardwareProfile(
        name="gpu_24g",
        description="24 GiB GPU (e.g. Colab L4 / AutoDL RTX 3090, 4090)",
        amp_dtype="bfloat16",
        parallel_workers=12,
        act=FamilyResourcePreset(max_batch_size=32, num_workers=4, prefetch_factor=2, pin_memory=True),
        pi05=FamilyResourcePreset(
            max_batch_size=1,
            num_workers=4,
            prefetch_factor=2,
            pin_memory=True,
            gradient_checkpointing=True,
        ),
    ),
    "gpu_32g": HardwareProfile(
        name="gpu_32g",
        description="32 GiB GPU (e.g. RTX 5090 D workstation / AutoDL RTX 5090)",
        amp_dtype="bfloat16",
        parallel_workers=16,
        act=FamilyResourcePreset(max_batch_size=32, num_workers=8, prefetch_factor=4, pin_memory=True),
        pi05=FamilyResourcePreset(
            max_batch_size=2,
            num_workers=4,
            prefetch_factor=2,
            pin_memory=True,
            gradient_checkpointing=True,
        ),
    ),
    "gpu_40g": HardwareProfile(
        name="gpu_40g",
        description="40 GiB datacenter GPU (e.g. Colab / cloud A100 40G)",
        amp_dtype="bfloat16",
        parallel_workers=16,
        act=FamilyResourcePreset(max_batch_size=32, num_workers=8, prefetch_factor=4, pin_memory=True),
        pi05=FamilyResourcePreset(
            max_batch_size=4,
            num_workers=6,
            prefetch_factor=2,
            pin_memory=True,
            gradient_checkpointing=True,
        ),
    ),
    "gpu_80g": HardwareProfile(
        name="gpu_80g",
        description="80 GiB datacenter GPU (e.g. Colab / cloud A100, H100 80G)",
        amp_dtype="bfloat16",
        parallel_workers=16,
        act=FamilyResourcePreset(max_batch_size=32, num_workers=8, prefetch_factor=4, pin_memory=True),
        pi05=FamilyResourcePreset(
            max_batch_size=8,
            num_workers=8,
            prefetch_factor=4,
            pin_memory=True,
            gradient_checkpointing=False,
        ),
    ),
}

HARDWARE_CHOICES: tuple[str, ...] = ("auto", *HARDWARE_PROFILES.keys())


@dataclass(frozen=True)
class ResolvedHardwareOverride:
    """In-memory resource override resolved from `--hardware auto|<profile>`."""

    requested: str
    profile_name: str
    family: str
    snapshot: HardwareSnapshot
    overrides: dict[str, Any]
    effective_batch_size: int | None = None
    target_effective_batch_size: int | None = None
    hints: tuple[str, ...] = ()

    def to_record(self) -> dict[str, Any]:
        record: dict[str, Any] = {
            "requested": self.requested,
            "profile": self.profile_name,
            "family": self.family,
            "overrides": dict(self.overrides),
            "detected": self.snapshot.to_dict(),
        }
        if self.effective_batch_size is not None:
            record["effective_batch_size"] = self.effective_batch_size
        if self.target_effective_batch_size is not None:
            record["target_effective_batch_size"] = self.target_effective_batch_size
        if self.hints:
            record["hints"] = list(self.hints)
        return record


def available_cpu_count() -> int:
    """Return usable CPU thread count respecting process affinity."""
    if hasattr(os, "sched_getaffinity"):
        try:
            count = len(os.sched_getaffinity(0))
            if count > 0:
                return count
        except OSError:
            pass
    return max(1, os.cpu_count() or 1)


def read_ram_and_shm(
    *,
    meminfo_path: Path = Path("/proc/meminfo"),
    shm_path: Path = Path("/dev/shm"),
) -> dict[str, int]:
    """Read system RAM (`/proc/meminfo`) and `/dev/shm` capacity in bytes."""
    mem_total = 0
    mem_avail = 0
    try:
        for line in meminfo_path.read_text(encoding="utf-8").splitlines():
            if line.startswith("MemTotal:"):
                mem_total = int(line.split(":", 1)[1].strip().split()[0]) * 1024
            elif line.startswith("MemAvailable:"):
                mem_avail = int(line.split(":", 1)[1].strip().split()[0]) * 1024
    except (OSError, ValueError, IndexError):
        pass
    shm_total = 0
    shm_free = 0
    try:
        if shm_path.exists():
            usage = shutil.disk_usage(shm_path)
            shm_total = int(usage.total)
            shm_free = int(usage.free)
    except OSError:
        pass
    return {
        "mem_total": mem_total,
        "mem_avail": mem_avail,
        "shm_total": shm_total,
        "shm_free": shm_free,
    }


def _parse_int_mib(raw: str) -> int | None:
    text = raw.strip()
    if not text or text.upper() in {"N/A", "[N/A]", "[NOT SUPPORTED]"}:
        return None
    try:
        return max(0, int(round(float(text))))
    except ValueError:
        return None


def _parse_compute_cap(raw: str) -> tuple[int, int] | None:
    text = raw.strip()
    if not text or "." not in text:
        return None
    parts = text.split(".", 1)
    try:
        return (int(parts[0]), int(parts[1]))
    except ValueError:
        return None


def _selected_gpu_row(lines: list[str], visible_devices: str | None) -> str | None:
    non_empty = [line.strip() for line in lines if line.strip()]
    if not non_empty:
        return None
    if visible_devices is None:
        return non_empty[0]
    tokens = [item.strip() for item in visible_devices.split(",") if item.strip()]
    if not tokens:
        return None
    first = tokens[0]
    if first.isdigit():
        index = int(first)
        if 0 <= index < len(non_empty):
            return non_empty[index]
        return None
    for line in non_empty:
        if first in line:
            return line
    return non_empty[0]


def probe_nvidia_smi(*, run: Callable[..., Any] = subprocess.run) -> tuple[GpuInfo | None, bool]:
    """Query primary NVIDIA GPU via `nvidia-smi`; returns `(gpu, query_failed)`."""
    visible = os.environ.get("CUDA_VISIBLE_DEVICES")
    if visible is not None and visible.strip() in {"", "-1"}:
        return None, False
    try:
        result = run(
            [
                "nvidia-smi",
                "--query-gpu=name,memory.total,memory.free,compute_cap,uuid",
                "--format=csv,noheader,nounits",
            ],
            capture_output=True,
            text=True,
            timeout=5,
            check=False,
        )
    except (OSError, subprocess.TimeoutExpired):
        return None, True
    if result.returncode != 0:
        return None, True
    row = _selected_gpu_row((result.stdout or "").splitlines(), visible)
    if row is None:
        return None, True
    parts = [part.strip() for part in row.split(",")]
    if len(parts) < 4:
        return None, True
    name = parts[0] or "CUDA GPU"
    total_mib = _parse_int_mib(parts[1])
    free_mib = _parse_int_mib(parts[2])
    cap = _parse_compute_cap(parts[3])
    if total_mib is None and free_mib is None:
        return None, True
    resolved_total = total_mib if total_mib is not None else (free_mib or 0)
    resolved_free = free_mib if free_mib is not None else resolved_total
    major, minor = cap if cap is not None else (0, 0)
    return GpuInfo(name, resolved_total, resolved_free, major, minor), False


def detect_hardware(
    *,
    gpu_probe: Callable[[], GpuInfo | None] | None = None,
    run: Callable[..., Any] = subprocess.run,
    meminfo_path: Path = Path("/proc/meminfo"),
    shm_path: Path = Path("/dev/shm"),
) -> HardwareSnapshot:
    """Detect current CPU, RAM, `/dev/shm`, and primary GPU capabilities."""
    cpus = available_cpu_count()
    mem = read_ram_and_shm(meminfo_path=meminfo_path, shm_path=shm_path)
    gpu: GpuInfo | None = None
    query_failed = False
    if gpu_probe is not None:
        gpu = gpu_probe()
    if gpu is None:
        gpu, query_failed = probe_nvidia_smi(run=run)
    return HardwareSnapshot(
        cpu_count=cpus,
        mem_total_bytes=mem["mem_total"],
        mem_available_bytes=mem["mem_avail"],
        shm_total_bytes=mem["shm_total"],
        shm_free_bytes=mem["shm_free"],
        gpu=gpu,
        gpu_query_failed=query_failed,
    )


def select_auto_profile_name(snapshot: HardwareSnapshot) -> str:
    """Map a detected hardware snapshot to its orthogonal hardware tier name."""
    gpu = snapshot.gpu
    if gpu is None:
        return "cpu"
    vram = gpu.memory_total_mib
    if vram >= 70 * 1024:
        return "gpu_80g"
    if vram >= 36 * 1024:
        return "gpu_40g"
    if vram >= 28 * 1024:
        return "gpu_32g"
    if vram >= 20 * 1024:
        return "gpu_24g"
    if vram >= 11 * 1024:
        return "gpu_16g" if gpu.supports_bfloat16 else "t4_16g"
    return "gpu_6g"


def get_hardware_profile(name: str) -> HardwareProfile:
    """Validate and return a named hardware profile."""
    profile = HARDWARE_PROFILES.get(name)
    if profile is None:
        allowed = ", ".join(HARDWARE_CHOICES)
        raise ValueError(f"unknown hardware profile {name!r}; expected one of: {allowed}")
    return profile


def validate_hardware_spec(value: str) -> str:
    """Validate a `--hardware` CLI value (`auto` or a known profile name)."""
    text = value.strip()
    if text not in HARDWARE_CHOICES:
        allowed = ", ".join(HARDWARE_CHOICES)
        raise ValueError(f"unknown hardware profile {value!r}; expected one of: {allowed}")
    return text


def split_effective_batch(target_effective: int, max_batch_size: int) -> tuple[int, int]:
    """Return `(micro_batch_size, gradient_accumulation_steps)` matching `target_effective`.

    Prefers an exact divisor in `[max(1, max_batch_size // 2), max_batch_size]`.
    """
    if target_effective < 1 or max_batch_size < 1:
        raise ValueError("target_effective and max_batch_size must be positive")
    if target_effective <= max_batch_size:
        return target_effective, 1
    lower = max(1, max_batch_size // 2)
    for candidate in range(max_batch_size, lower - 1, -1):
        if target_effective % candidate == 0:
            return candidate, target_effective // candidate
    return max_batch_size, math.ceil(target_effective / max_batch_size)


def clamp_num_workers(
    desired: int,
    snapshot: HardwareSnapshot,
    *,
    batch_size: int,
    prefetch_factor: int,
) -> tuple[int, list[str]]:
    """Clamp DataLoader `num_workers` to safe CPU, RAM, and `/dev/shm` headroom."""
    if desired <= 0:
        return 0, []
    hints: list[str] = []
    workers = desired

    cpu_cap = max(1, snapshot.cpu_count - 2) if snapshot.cpu_count >= 4 else max(0, snapshot.cpu_count - 1)
    if workers > cpu_cap:
        workers = cpu_cap

    if snapshot.mem_available_bytes > 0:
        if snapshot.mem_available_bytes < 4 * GIB:
            ram_cap = 0
        else:
            ram_cap = max(
                1,
                (snapshot.mem_available_bytes - RAM_WORKER_RESERVE_BYTES)
                // RAM_PER_DATALOADER_WORKER_BYTES,
            )
        if workers > ram_cap:
            hints.append(
                f"可用内存 {snapshot.mem_available_bytes / GIB:.1f} GiB，已将 num_workers 由 {workers} 下调至 {ram_cap}"
            )
            workers = ram_cap

    if snapshot.shm_total_bytes > 0:
        if snapshot.shm_free_bytes < MIN_SHM_FOR_WORKERS_BYTES:
            if workers > 0:
                hints.append(
                    f"/dev/shm 空闲仅 {snapshot.shm_free_bytes / MIB:.0f} MiB（< 256 MiB），"
                    "已将 num_workers 降为 0；建议增大容器 shm_size（如 >= 4gb）"
                )
            workers = 0
        else:
            per_worker = max(
                MIN_SHM_PER_WORKER_BYTES,
                batch_size * prefetch_factor * EST_BYTES_PER_SAMPLE_SHM,
            )
            shm_cap = max(1, (snapshot.shm_free_bytes - SHM_RESERVE_BYTES) // per_worker)
            if workers > shm_cap:
                hints.append(
                    f"/dev/shm 空闲 {snapshot.shm_free_bytes / GIB:.1f} GiB，"
                    f"已将 num_workers 由 {workers} 下调至 {shm_cap}；"
                    "若需更高数据加载吞吐请增大容器 shm_size（如 >= 4gb）"
                )
                workers = shm_cap

    return max(0, workers), hints


def compute_parallel_workers(
    snapshot: HardwareSnapshot,
    *,
    max_workers: int = MAX_PARALLEL_WORKERS,
) -> int:
    """Compute safe parallel headless simulation worker count (`1..max_workers`)."""
    limits = [max(1, max_workers), max(1, (snapshot.cpu_count - 2) // 2)]
    if snapshot.mem_available_bytes > 0:
        avail_kib = snapshot.mem_available_bytes // 1024
        limits.append(max(1, (avail_kib - 1024 * 1024) // (1536 * 1024)))
    if snapshot.gpu is not None:
        limits.append(max(1, (snapshot.gpu.memory_free_mib - 512) // 1024))
    else:
        limits.append(2)
    return max(1, min(limits))


def can_stage_in_shm(
    payload_bytes: int,
    snapshot: HardwareSnapshot,
    *,
    expansion_factor: float = 1.3,
    shm_headroom_bytes: int = 8 * GIB,
    ram_headroom_bytes: int = 10 * GIB,
) -> bool:
    """Return whether unpacking an archive of `payload_bytes` fits comfortably in `/dev/shm`."""
    needed = int(payload_bytes * expansion_factor)
    return (
        snapshot.shm_free_bytes >= needed + shm_headroom_bytes
        and snapshot.mem_available_bytes >= needed + ram_headroom_bytes
    )


def memory_and_shm_hints(snapshot: HardwareSnapshot) -> list[str]:
    """Return human-readable low-RAM and low-`/dev/shm` resource hints."""
    hints: list[str] = []
    if 0 < snapshot.mem_total_bytes < LOW_RAM_HINT_BYTES:
        hints.append(
            f"当前总内存 {snapshot.mem_total_bytes / GIB:.1f} GiB（低于 20 GiB），"
            "若数据量较大建议使用高 RAM 环境或减小并发。"
        )
    if 0 < snapshot.shm_total_bytes < 2 * GIB:
        hints.append(
            f"当前 /dev/shm 总容量 {snapshot.shm_total_bytes / GIB:.1f} GiB（偏小），"
            "多 worker 加载 640x480 图像时建议将容器 shm_size 提升至 >= 4gb。"
        )
    return hints


def format_environment_summary(snapshot: HardwareSnapshot) -> str:
    """Format a concise single-line summary of detected hardware resources."""
    gpu_text = (
        f"{snapshot.gpu.name} ({snapshot.gpu.memory_free_mib}/{snapshot.gpu.memory_total_mib} MiB, "
        f"sm_{snapshot.gpu.compute_major}{snapshot.gpu.compute_minor})"
        if snapshot.gpu is not None
        else "无 CUDA GPU"
    )
    return (
        f"GPU: {gpu_text} | CPU: {snapshot.cpu_count} 核 | "
        f"RAM: {snapshot.mem_available_bytes / GIB:.1f}/{snapshot.mem_total_bytes / GIB:.1f} GiB | "
        f"/dev/shm: {snapshot.shm_free_bytes / GIB:.1f}/{snapshot.shm_total_bytes / GIB:.1f} GiB"
    )


def resolve_training_hardware(
    spec: str,
    *,
    family: Literal["act", "pi05"],
    base_batch_size: int,
    base_grad_accum: int = 1,
    snapshot: HardwareSnapshot | None = None,
    gpu_probe: Callable[[], GpuInfo | None] | None = None,
) -> ResolvedHardwareOverride:
    """Resolve in-memory training resource overrides for ACT or Pi05."""
    requested = validate_hardware_spec(spec)
    detected = detect_hardware(gpu_probe=gpu_probe) if snapshot is None else snapshot
    profile_name = select_auto_profile_name(detected) if requested == "auto" else requested
    profile = get_hardware_profile(profile_name)
    preset = profile.family_preset(family)

    recipe_effective = max(1, int(base_batch_size)) * max(1, int(base_grad_accum))
    target_effective = (
        max(PI05_DEFAULT_EFFECTIVE_BATCH, recipe_effective) if family == "pi05" else recipe_effective
    )
    micro_batch, grad_accum = split_effective_batch(target_effective, preset.max_batch_size)
    actual_effective = micro_batch * grad_accum

    hints: list[str] = []
    if actual_effective != target_effective:
        hints.append(
            f"目标等效 batch={target_effective} 无法在 max_batch_size={preset.max_batch_size} 内整除，"
            f"实际采用 {micro_batch}x{grad_accum}={actual_effective}"
        )

    if requested == "auto" and detected.gpu is not None:
        amp_dtype: AmpDtype | None = "bfloat16" if detected.gpu.supports_bfloat16 else "float16"
        if not detected.gpu.supports_bfloat16:
            hints.append(
                f"检测到 GPU 算力 sm_{detected.gpu.compute_major}{detected.gpu.compute_minor} (< sm_80)，"
                "已自动切换 amp_dtype=float16"
            )
    else:
        amp_dtype = profile.amp_dtype
        if (
            amp_dtype == "bfloat16"
            and detected.gpu is not None
            and not detected.gpu.supports_bfloat16
        ):
            hints.append(
                f"显式档位 {profile_name} 指定 amp_dtype=bfloat16，"
                f"但当前 GPU 算力为 sm_{detected.gpu.compute_major}{detected.gpu.compute_minor} (< sm_80)"
            )

    prefetch_factor = preset.prefetch_factor
    if requested == "auto":
        num_workers, worker_hints = clamp_num_workers(
            preset.num_workers,
            detected,
            batch_size=micro_batch,
            prefetch_factor=prefetch_factor,
        )
        hints.extend(worker_hints)
    else:
        num_workers = preset.num_workers

    if family == "pi05":
        if profile_name in {"cpu", "gpu_6g", "t4_16g", "gpu_16g"} or (
            detected.gpu is not None
            and requested == "auto"
            and detected.gpu.memory_total_mib < PI05_MIN_RECOMMENDED_VRAM_MIB
        ):
            hints.append(
                "Pi05 3B 微调建议 >= 24 GiB 且 >= sm_80 的 GPU（如 L4 / 5090 D / A100）；"
                "当前档位仅适合轻量/合成测试，可能显存不足"
            )
        if amp_dtype == "float16":
            hints.append(
                "Pi05 在 float16 AMP 下将以 float32 权重 + GradScaler 运行以兼容内置 LeRobot 配置，"
                "显存占用高于 bfloat16"
            )

    overrides: dict[str, Any] = {
        "batch_size": micro_batch,
        "gradient_accumulation_steps": grad_accum,
        "num_workers": num_workers,
        "prefetch_factor": prefetch_factor,
        "pin_memory": preset.pin_memory,
    }
    if amp_dtype is not None:
        overrides["amp_dtype"] = amp_dtype
    if preset.gradient_checkpointing is not None:
        overrides["gradient_checkpointing"] = preset.gradient_checkpointing

    return ResolvedHardwareOverride(
        requested=requested,
        profile_name=profile_name,
        family=family,
        snapshot=detected,
        overrides=overrides,
        effective_batch_size=actual_effective,
        target_effective_batch_size=target_effective,
        hints=tuple(hints),
    )


def resolve_parallel_hardware(
    spec: str = "auto",
    *,
    snapshot: HardwareSnapshot | None = None,
    max_workers: int = MAX_PARALLEL_WORKERS,
) -> ResolvedHardwareOverride:
    """Resolve `parallel_workers` for host headless recording/evaluation pools."""
    requested = validate_hardware_spec(spec)
    detected = detect_hardware() if snapshot is None else snapshot
    dynamic_workers = compute_parallel_workers(detected, max_workers=max_workers)
    hints: list[str] = []
    if requested == "auto":
        profile_name = select_auto_profile_name(detected)
        workers = dynamic_workers
    else:
        profile_name = requested
        profile = get_hardware_profile(profile_name)
        workers = max(1, min(profile.parallel_workers, max_workers))
        if workers > dynamic_workers:
            hints.append(
                f"显式档位 {profile_name} 建议 parallel_workers={workers}，"
                f"高于当前实时空闲资源估算值 {dynamic_workers}"
            )
    return ResolvedHardwareOverride(
        requested=requested,
        profile_name=profile_name,
        family="parallel",
        snapshot=detected,
        overrides={"parallel_workers": workers},
        hints=tuple(hints),
    )


__all__ = [
    "AmpDtype",
    "FamilyResourcePreset",
    "GIB",
    "GpuInfo",
    "HARDWARE_CHOICES",
    "HARDWARE_PROFILES",
    "HardwareProfile",
    "HardwareSnapshot",
    "MAX_PARALLEL_WORKERS",
    "MIB",
    "PI05_DEFAULT_EFFECTIVE_BATCH",
    "PI05_MIN_RECOMMENDED_VRAM_MIB",
    "RESOURCE_OVERRIDE_KEYS",
    "ResolvedHardwareOverride",
    "available_cpu_count",
    "can_stage_in_shm",
    "clamp_num_workers",
    "compute_parallel_workers",
    "detect_hardware",
    "format_environment_summary",
    "get_hardware_profile",
    "memory_and_shm_hints",
    "probe_nvidia_smi",
    "read_ram_and_shm",
    "resolve_parallel_hardware",
    "resolve_training_hardware",
    "select_auto_profile_name",
    "split_effective_batch",
    "validate_hardware_spec",
]
