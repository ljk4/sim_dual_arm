"""Unit tests for shared hardware profiles, resource clamping, and training CLI wiring."""

from __future__ import annotations

import json
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

REPO_ROOT = Path(__file__).resolve().parents[3]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from robot_contracts.hardware import (  # noqa: E402
    GIB,
    HARDWARE_PROFILES,
    MIB,
    RESOURCE_OVERRIDE_KEYS,
    GpuInfo,
    HardwareSnapshot,
    can_stage_in_shm,
    clamp_num_workers,
    compute_parallel_workers,
    detect_hardware,
    format_environment_summary,
    memory_and_shm_hints,
    probe_nvidia_smi,
    read_ram_and_shm,
    resolve_parallel_hardware,
    resolve_training_hardware,
    select_auto_profile_name,
    split_effective_batch,
)


def _snapshot(
    *,
    cpus: int = 16,
    mem_total_gib: float = 56.0,
    mem_avail_gib: float = 48.0,
    shm_total_gib: float = 28.0,
    shm_free_gib: float = 28.0,
    gpu: GpuInfo | None = None,
) -> HardwareSnapshot:
    return HardwareSnapshot(
        cpu_count=cpus,
        mem_total_bytes=int(mem_total_gib * GIB),
        mem_available_bytes=int(mem_avail_gib * GIB),
        shm_total_bytes=int(shm_total_gib * GIB),
        shm_free_bytes=int(shm_free_gib * GIB),
        gpu=gpu,
    )


@pytest.mark.parametrize(
    ("gpu", "expected_profile", "expected_amp"),
    [
        (None, "cpu", None),
        (GpuInfo("RTX 4050 Laptop", 6141, 5600, 8, 9), "gpu_6g", "bfloat16"),
        (GpuInfo("Tesla T4", 15360, 14800, 7, 5), "t4_16g", "float16"),
        (GpuInfo("RTX 4060 Ti", 16380, 15500, 8, 9), "gpu_16g", "bfloat16"),
        (GpuInfo("NVIDIA L4", 23034, 22000, 8, 9), "gpu_24g", "bfloat16"),
        (GpuInfo("RTX 5090 D", 32607, 31000, 12, 0), "gpu_32g", "bfloat16"),
        (GpuInfo("NVIDIA A100-SXM4-40GB", 40960, 39500, 8, 0), "gpu_40g", "bfloat16"),
        (GpuInfo("NVIDIA A100-SXM4-80GB", 81920, 80000, 8, 0), "gpu_80g", "bfloat16"),
        # Pre-Ampere 32G GPU (e.g. V100 sm_70) still auto-selects float16 AMP.
        (GpuInfo("Tesla V100-32GB", 32768, 31000, 7, 0), "gpu_32g", "float16"),
    ],
)
def test_auto_profile_and_amp_dtype_detection(
    gpu: GpuInfo | None, expected_profile: str, expected_amp: str | None
) -> None:
    snap = _snapshot(gpu=gpu)
    assert select_auto_profile_name(snap) == expected_profile
    resolved = resolve_training_hardware("auto", family="act", base_batch_size=32, snapshot=snap)
    assert resolved.profile_name == expected_profile
    assert resolved.overrides.get("amp_dtype") == expected_amp
    assert set(resolved.overrides) <= RESOURCE_OVERRIDE_KEYS
    assert resolved.effective_batch_size == 32
    if expected_profile == "gpu_6g":
        assert (resolved.overrides["batch_size"], resolved.overrides["gradient_accumulation_steps"]) == (4, 8)


@pytest.mark.parametrize(
    ("profile_name", "expected_batch", "expected_accum", "expected_ckpt"),
    [
        ("gpu_24g", 1, 8, True),
        ("gpu_32g", 2, 4, True),
        ("gpu_40g", 4, 2, True),
        ("gpu_80g", 8, 1, False),
        ("t4_16g", 1, 8, True),
        ("gpu_6g", 1, 8, True),
        ("cpu", 1, 8, True),
    ],
)
def test_pi05_hardware_profiles_keep_effective_batch_eight(
    profile_name: str, expected_batch: int, expected_accum: int, expected_ckpt: bool
) -> None:
    snap = _snapshot()
    resolved = resolve_training_hardware(
        profile_name, family="pi05", base_batch_size=1, base_grad_accum=1, snapshot=snap
    )
    assert resolved.overrides["batch_size"] == expected_batch
    assert resolved.overrides["gradient_accumulation_steps"] == expected_accum
    assert resolved.overrides["gradient_checkpointing"] is expected_ckpt
    assert resolved.effective_batch_size == 8
    assert set(resolved.overrides) <= RESOURCE_OVERRIDE_KEYS
    if profile_name in {"cpu", "gpu_6g", "t4_16g"}:
        assert any("24 GiB" in hint for hint in resolved.hints)
    if profile_name == "t4_16g":
        assert resolved.overrides["amp_dtype"] == "float16"
        assert any("float32" in hint for hint in resolved.hints)


@pytest.mark.parametrize(
    ("target", "max_batch", "expected"),
    [
        (32, 8, (8, 4)),
        (32, 16, (16, 2)),
        (32, 32, (32, 1)),
        (16, 32, (16, 1)),
        (12, 8, (6, 2)),
        (13, 8, (8, 2)),
        (8, 2, (2, 4)),
    ],
)
def test_split_effective_batch(target: int, max_batch: int, expected: tuple[int, int]) -> None:
    assert split_effective_batch(target, max_batch) == expected


def test_shm_and_ram_clamp_num_workers_with_hints() -> None:
    tiny_shm = _snapshot(shm_total_gib=0.0625, shm_free_gib=0.0625)
    workers, hints = clamp_num_workers(8, tiny_shm, batch_size=32, prefetch_factor=4)
    assert workers == 0
    assert any("shm_size" in hint for hint in hints)

    docker_1g_shm = _snapshot(shm_total_gib=1.0, shm_free_gib=1.0)
    workers_5090, hints_5090 = clamp_num_workers(8, docker_1g_shm, batch_size=32, prefetch_factor=4)
    assert workers_5090 == 1
    assert any("/dev/shm" in hint for hint in hints_5090)

    workers_4050, hints_4050 = clamp_num_workers(2, docker_1g_shm, batch_size=8, prefetch_factor=2)
    assert workers_4050 == 2
    assert hints_4050 == []

    low_ram = _snapshot(mem_total_gib=12.0, mem_avail_gib=3.5, shm_total_gib=6.0, shm_free_gib=6.0)
    workers_low, hints_low = clamp_num_workers(4, low_ram, batch_size=8, prefetch_factor=2)
    assert workers_low == 0
    assert any("可用内存" in hint for hint in hints_low)
    assert memory_and_shm_hints(low_ram)


def test_probe_nvidia_smi_respects_cuda_visible_devices(monkeypatch: pytest.MonkeyPatch) -> None:
    csv = (
        "RTX 4050, 6141, 5500, 8.9, GPU-aaa\n"
        "RTX 5090 D, 32607, 31000, 12.0, GPU-bbb\n"
    )
    fake_run = lambda *args, **kwargs: SimpleNamespace(returncode=0, stdout=csv)

    monkeypatch.setenv("CUDA_VISIBLE_DEVICES", "")
    assert probe_nvidia_smi(run=fake_run) == (None, False)

    monkeypatch.setenv("CUDA_VISIBLE_DEVICES", "1")
    gpu, failed = probe_nvidia_smi(run=fake_run)
    assert not failed and gpu is not None
    assert gpu.name == "RTX 5090 D" and gpu.compute_capability == (12, 0)

    monkeypatch.setenv("CUDA_VISIBLE_DEVICES", "GPU-aaa")
    gpu_uuid, failed_uuid = probe_nvidia_smi(run=fake_run)
    assert not failed_uuid and gpu_uuid is not None
    assert gpu_uuid.name == "RTX 4050"

    monkeypatch.delenv("CUDA_VISIBLE_DEVICES", raising=False)
    bad_run = lambda *args, **kwargs: SimpleNamespace(returncode=0, stdout="5600\n")
    assert probe_nvidia_smi(run=bad_run) == (None, True)


def test_read_ram_and_shm_and_staging_helper(tmp_path: Path) -> None:
    meminfo = tmp_path / "meminfo"
    meminfo.write_text("MemTotal: 16777216 kB\nMemAvailable: 12582912 kB\n", encoding="utf-8")
    values = read_ram_and_shm(meminfo_path=meminfo, shm_path=tmp_path)
    assert values["mem_total"] == 16 * GIB
    assert values["mem_avail"] == 12 * GIB
    assert values["shm_total"] > 0

    big = _snapshot(mem_avail_gib=40.0, shm_free_gib=30.0)
    assert can_stage_in_shm(5 * GIB, big) is True
    assert can_stage_in_shm(25 * GIB, big) is False
    assert "CPU: 16 核" in format_environment_summary(big)


def test_parallel_hardware_resolution_and_workstation_scaling() -> None:
    workstation = _snapshot(
        cpus=32,
        mem_total_gib=56.0,
        mem_avail_gib=48.0,
        gpu=GpuInfo("RTX 5090 D", 32607, 30000, 12, 0),
    )
    assert compute_parallel_workers(workstation) == 15
    resolved_auto = resolve_parallel_hardware("auto", snapshot=workstation)
    assert resolved_auto.profile_name == "gpu_32g"
    assert resolved_auto.overrides == {"parallel_workers": 15}

    laptop = _snapshot(
        cpus=16,
        mem_total_gib=14.0,
        mem_avail_gib=6.4,
        gpu=GpuInfo("RTX 4050 Laptop", 6141, 5600, 8, 9),
    )
    assert compute_parallel_workers(laptop) == 3
    resolved_explicit = resolve_parallel_hardware("gpu_32g", snapshot=laptop)
    assert resolved_explicit.overrides == {"parallel_workers": 16}
    assert resolved_explicit.hints


def test_hardware_module_is_scenario_agnostic() -> None:
    source = (
        REPO_ROOT / "shared/common/python/contracts/src/robot_contracts/hardware.py"
    ).read_text(encoding="utf-8").lower()
    for forbidden in ("marvin", "mujoco", "stack", "handover", "tianji"):
        assert forbidden not in source
    assert set(HARDWARE_PROFILES) == {
        "cpu", "gpu_6g", "t4_16g", "gpu_16g", "gpu_24g", "gpu_32g", "gpu_40g", "gpu_80g"
    }


def test_detect_hardware_uses_gpu_probe_when_provided(tmp_path: Path) -> None:
    meminfo = tmp_path / "meminfo"
    meminfo.write_text("MemTotal: 8388608 kB\nMemAvailable: 4194304 kB\n", encoding="utf-8")
    probed = GpuInfo("Fake L4", 23034, 22000, 8, 9)
    snap = detect_hardware(
        gpu_probe=lambda: probed,
        run=lambda *a, **kw: (_ for _ in ()).throw(AssertionError("nvidia-smi should not run")),
        meminfo_path=meminfo,
        shm_path=tmp_path,
    )
    assert snap.gpu == probed
    assert snap.mem_available_bytes == 4 * GIB
    assert MIB == 1024 * 1024


def test_cli_train_applies_hardware_override_in_memory(monkeypatch: pytest.MonkeyPatch) -> None:
    from dual_arm_learning import cli

    captured: dict[str, object] = {}

    def fake_train(config, **kwargs):
        captured["config"] = config
        captured["hardware"] = kwargs.get("hardware")
        captured["overrides"] = kwargs.get("overrides")
        return {
            "reason": "completed",
            "model_name": "act_test",
            "mode": config.mode,
            "steps": 1,
            "device": config.device,
            "best_step": None,
            "best_val_l1": None,
            "duration_seconds": 0.1,
            "model_dir": "/tmp/act_test",
        }

    t4_snap = _snapshot(
        cpus=8,
        mem_total_gib=51.0,
        mem_avail_gib=40.0,
        shm_total_gib=25.0,
        shm_free_gib=25.0,
        gpu=GpuInfo("Tesla T4", 15360, 14900, 7, 5),
    )
    monkeypatch.setattr(cli, "detect_hardware", lambda **_kw: t4_snap)
    import dual_arm_learning.training.engine as engine

    monkeypatch.setattr(engine, "train", fake_train)
    code = cli.main(
        [
            "--project-root",
            str(REPO_ROOT),
            "train",
            "--robot",
            "marvin",
            "--backend",
            "mujoco",
            "--task",
            "stack",
            "--mode",
            "smoke",
            "--max-steps",
            "1",
            "--hardware",
            "auto",
        ]
    )
    assert code == 0
    cfg = captured["config"]
    assert cfg.batch_size == 16
    assert cfg.gradient_accumulation_steps == 2
    assert cfg.amp_dtype == "float16"
    assert cfg.num_workers == 2
    assert cfg.lr == pytest.approx(0.0001)
    assert captured["hardware"]["profile"] == "t4_16g"
    assert captured["hardware"]["effective_batch_size"] == 32
    assert captured["overrides"]["hardware"] == "auto"


def test_pi05_preflight_applies_hardware_without_importing_torch(
    monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    from dual_arm_learning import cli, pi05_training

    seen: dict[str, object] = {}

    def fake_preflight(config, **kwargs):
        seen["training"] = config.training
        return {"training_started": False, "split_overlap": 0, "sources": []}

    monkeypatch.setattr(pi05_training, "preflight_pi05_sources", fake_preflight)
    monkeypatch.setattr(
        cli,
        "_torch_gpu_probe",
        lambda: (_ for _ in ()).throw(AssertionError("preflight must not probe torch")),
    )
    monkeypatch.setattr(
        cli,
        "detect_hardware",
        lambda **_kw: _snapshot(
            gpu=None,
            mem_total_gib=32.0,
            mem_avail_gib=24.0,
        ),
    )
    code = cli.main(
        [
            "--project-root",
            str(REPO_ROOT),
            "train",
            "--policy-family",
            "pi05",
            "--robot",
            "marvin",
            "--backend",
            "mujoco",
            "--task",
            "stack",
            "--preflight-only",
            "--hardware",
            "gpu_32g",
        ]
    )
    assert code == 0
    tr = seen["training"]
    assert tr.batch_size == 2
    assert tr.gradient_accumulation_steps == 4
    assert tr.amp_dtype == "bfloat16"
    assert tr.gradient_checkpointing is True
    payload = json.loads(capsys.readouterr().out)
    assert payload["hardware_profile"]["profile"] == "gpu_32g"
    assert payload["hardware_profile"]["effective_batch_size"] == 8


def test_pi05_precision_uses_float32_weights_for_float16_amp(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    torch = pytest.importorskip("torch")
    from dual_arm_learning.pi05_training import Pi05Training, _pi05_precision

    cfg_fp16 = SimpleNamespace(
        device="cuda",
        training=Pi05Training(amp_dtype="float16", gradient_accumulation_steps=4),
    )
    monkeypatch.setattr(torch.cuda, "is_available", lambda: True)
    dev_type, dtype, enabled, policy_dtype, scaler = _pi05_precision(cfg_fp16)
    assert dev_type == "cuda"
    assert dtype is torch.float16
    assert enabled is True
    assert policy_dtype == "float32"
    assert scaler.is_enabled() is True

    cfg_bf16 = SimpleNamespace(device="cuda", training=Pi05Training(amp_dtype="bfloat16"))
    dev_type, dtype, enabled, policy_dtype, scaler = _pi05_precision(cfg_bf16)
    assert dev_type == "cuda"
    assert dtype is torch.bfloat16
    assert enabled is True
    assert policy_dtype == "bfloat16"
    assert scaler.is_enabled() is False


def test_colab_workflow_uses_shared_hardware_without_probe_file(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    from docs.colab.scripts import colab_workflow

    scenario = tmp_path / "shared/scenarios/marvin/mujoco/stack"
    scenario.mkdir(parents=True)
    baseline = scenario / "selected_training.yaml"
    baseline.write_text("training: {batch_size: 32, lr: 0.0001}\nmodes: {full: {steps: 20000}}\n")
    (scenario / "binding.yaml").write_text("learning: {act: {training: selected_training.yaml}}\n")
    venv_bin = tmp_path / ".venv/bin"
    venv_bin.mkdir(parents=True)
    (venv_bin / "python").symlink_to(sys.executable)

    t4_snap = _snapshot(
        cpus=4,
        mem_total_gib=12.7,
        mem_avail_gib=10.0,
        shm_total_gib=6.0,
        shm_free_gib=6.0,
        gpu=GpuInfo("Tesla T4", 15360, 14800, 7, 5),
    )
    captured: dict[str, object] = {}

    class _FakeProc:
        stdout = ()

        def wait(self) -> int:
            return 0

    def fake_popen(command, **_kwargs):
        import shlex

        captured["args"] = shlex.split(command[-1].split("&& exec ", 1)[1])
        return _FakeProc()

    monkeypatch.setattr(colab_workflow.subprocess, "Popen", fake_popen)
    monkeypatch.setattr(
        colab_workflow, "_act_training_baseline", lambda _py, _b: baseline
    )
    monkeypatch.setattr(
        colab_workflow,
        "_read_base_training_config",
        lambda *_args: {
            "amp_dtype": "bfloat16",
            "batch_size": 32,
            "gradient_accumulation_steps": 1,
            "num_workers": 4,
            "prefetch_factor": 2,
            "pin_memory": True,
            "lr": 0.0001,
            "lr_backbone": 0.0001,
            "visual_aug_enabled": True,
            "camera_dropout_prob": 0.1,
            "default_steps": 20000,
        },
    )
    monkeypatch.setattr(
        colab_workflow,
        "resolve_training_hardware",
        lambda spec, **kw: resolve_training_hardware(spec, snapshot=t4_snap, **kw),
    )
    colab_workflow.run_training(
        work_dir=tmp_path,
        robot="marvin",
        backend="mujoco",
        task="stack",
        mode="full",
        auto_probe=False,
    )
    args = captured["args"]
    variant = Path(args[args.index("--variant") + 1])
    overlay = json.loads(variant.read_text(encoding="utf-8"))
    assert overlay["training"]["amp_dtype"] == "float16"
    assert overlay["training"]["batch_size"] == 16
    assert overlay["training"]["gradient_accumulation_steps"] == 2
    # Effective batch stays 32, so full steps stay 20000 without rescaling.
    assert args[args.index("--max-steps") + 1] == "20000"
    assert "modes" not in overlay
