"""Direct pinned Hugging Face asset download and ROS-free Pi05 cloud training commands."""

from __future__ import annotations

import getpass
import hashlib
import json
import os
import shlex
import shutil
import subprocess
import sys
from pathlib import Path
from typing import Any

import yaml

from .colab_workflow import _stream_cmd, _write_training_variant
from .drive_sync import create_context, download_dataset, upload_model

_HF_DOWNLOAD_SCRIPT = """
import json
import os
import sys
from pathlib import Path

from huggingface_hub import hf_hub_download

plan = json.loads(sys.argv[1])
token = os.environ["HF_TOKEN"]
for item in plan:
    target = Path(item["target"])
    target.mkdir(parents=True, exist_ok=True)
    print(
        f"[下载] {item['repo_id']}@{item['revision']} "
        f"({len(item['files'])} 个文件) -> {target}",
        flush=True,
    )
    for filename in item["files"]:
        hf_hub_download(
            repo_id=item["repo_id"],
            filename=filename,
            revision=item["revision"],
            local_dir=str(target),
            token=token,
        )
""".strip()


def _asset_spec(repo_root: Path) -> dict[str, dict[str, Any]]:
    return json.loads((repo_root / "learning/lerobot/docker/pi05-assets.json").read_text())


def verify_pi05_assets(repo_root: Path, weights_root: Path) -> None:
    """Verify the pinned base identity and completeness of local tokenizer assets."""
    for name, spec in _asset_spec(repo_root).items():
        for filename in spec["files"]:
            path = weights_root / name / filename
            if not path.is_file():
                raise FileNotFoundError(path)
        if "model_sha256" in spec:
            with (weights_root / name / "model.safetensors").open("rb") as stream:
                digest = hashlib.file_digest(stream, "sha256").hexdigest()
            if digest != spec["model_sha256"]:
                raise ValueError(f"{name}: model SHA-256 does not match the pinned base")


def has_verified_pi05_assets(repo_root: Path) -> bool:
    """Return True when pinned Pi05 weights and tokenizer already exist and verify cleanly."""
    try:
        verify_pi05_assets(repo_root, repo_root / "third_party/weights")
    except (FileNotFoundError, ValueError):
        return False
    return True


def prompt_hf_token(env_var: str = "HF_TOKEN") -> str:
    """Read a Hugging Face token from env or prompt interactively without echoing."""
    token = os.environ.get(env_var, "").strip()
    if not token:
        token = getpass.getpass(
            "请输入 Hugging Face 只读 HF_TOKEN（需先同意 google/paligemma-3b-pt-224 条款，输入不回显）: "
        ).strip()
    if not token:
        raise ValueError(
            "HF_TOKEN 不能为空；请在 https://huggingface.co/google/paligemma-3b-pt-224 "
            "同意许可条款后输入只读 token。"
        )
    return token


def download_pi05_assets(*, repo_root: Path, hf_token: str | None = None) -> Path:
    """Download pinned Pi05 base weights and tokenizer directly from Hugging Face, then verify."""
    weights = repo_root / "third_party/weights"
    if has_verified_pi05_assets(repo_root):
        print(f"[跳过] 本地 Pi05 离线资产已就绪且校验通过: {weights}")
        return weights

    token = (hf_token if hf_token is not None else prompt_hf_token()).strip()
    if not token:
        raise ValueError("HF_TOKEN 不能为空。")

    weights.mkdir(parents=True, exist_ok=True)
    free_gib = shutil.disk_usage(weights).free / (1024**3)
    print(f"[磁盘] {weights} 当前可用空间: {free_gib:.1f} GiB（Pi05 权重约 14.5 GB）")

    plan = [
        {
            "repo_id": spec["repo_id"],
            "revision": spec["revision"],
            "files": list(spec["files"]),
            "target": str(weights / name),
        }
        for name, spec in _asset_spec(repo_root).items()
    ]
    env = os.environ.copy()
    env["HF_HUB_OFFLINE"] = "0"
    env["HF_DATASETS_OFFLINE"] = "0"
    env["TRANSFORMERS_OFFLINE"] = "0"
    env["HF_TOKEN"] = token

    venv_python = repo_root / ".venv/bin/python"
    executable = str(venv_python) if venv_python.is_file() else sys.executable
    subprocess.run(
        [executable, "-c", _HF_DOWNLOAD_SCRIPT, json.dumps(plan)],
        env=env,
        check=True,
    )
    verify_pi05_assets(repo_root, weights)
    print(f"[完成] Pi05 基础权重 SHA-256 与 tokenizer 完整性校验通过: {weights}")
    return weights


def fetch_pi05_dataset(
    *,
    repo_root: Path,
    robot: str,
    backend: str,
    task: str,
    rclone_remote: str = "gdrive:sim_dual_arm",
) -> Path:
    context = create_context(
        robot=robot, backend=backend, task=task, rclone_remote=rclone_remote, repo_root=repo_root
    )
    download_dataset(context)
    return context.local_task_dir / "datasets/lerobot/base"


def run_pi05_cloud_training(
    *,
    repo_root: Path,
    robot: str,
    backend: str,
    task: str,
    mode: str = "smoke",
    max_steps: int | None = 2,
    batch_size: int | None = 1,
    gradient_accumulation_steps: int | None = None,
    hardware: str | None = None,
    sources: dict | None = None,
    visual_augment: bool = True,
) -> Path:
    """Run the same train.sh entry as the learning container and return its model."""
    scenario = repo_root / "shared/scenarios" / robot / backend / task
    binding = yaml.safe_load((scenario / "binding.yaml").read_text())
    recipe = scenario / binding["learning"]["pi05"]["training"]
    document = yaml.safe_load(recipe.read_text())
    task_output = repo_root / "output" / robot / backend / task
    command = [
        str(repo_root / "learning/lerobot/scripts/train.sh"),
        "--policy-family", "pi05", "--mode", mode,
    ]
    if sources is None:
        training_overlay: dict[str, Any] = {
            "visual_augmentation": {"enabled": visual_augment},
        }
        if batch_size is not None:
            training_overlay["batch_size"] = batch_size
        if gradient_accumulation_steps is not None:
            training_overlay["gradient_accumulation_steps"] = int(gradient_accumulation_steps)
        overlay = {"training": training_overlay}
        variant = _write_training_variant(
            recipe, task_output / "debug" / "recipes", "pi05-colab", overlay
        )
        command.extend([
            "--robot", robot, "--backend", backend, "--task", task, "--variant", str(variant),
        ])
        report_pattern = task_output / "logs" / "training"
    else:
        document["mode"] = mode
        if batch_size is not None:
            document["training"]["batch_size"] = batch_size
        if gradient_accumulation_steps is not None:
            document["training"]["gradient_accumulation_steps"] = int(gradient_accumulation_steps)
        document["training"]["visual_augmentation"]["enabled"] = visual_augment
        document["sources"] = sources
        debug = task_output / "debug" / "pi05-colab"
        debug.mkdir(parents=True, exist_ok=True)
        config_path = debug / "training.yaml"
        config_path.write_text(yaml.safe_dump(document, sort_keys=False))
        command.extend(["--config", str(config_path)])
        report_pattern = repo_root / document["logging_root"]
    if hardware is not None:
        command.extend(["--hardware", hardware])
    previous_reports = set(report_pattern.glob("pi05_*/report.json"))
    if max_steps is not None:
        command.extend(["--max-steps", str(max_steps)])
    _stream_cmd(
        command,
        cwd=repo_root,
        shell_prefix=f"source {shlex.quote(str(repo_root / '.env.learning'))}",
    )
    reports = sorted(set(report_pattern.glob("pi05_*/report.json")) - previous_reports)
    if not reports:
        raise FileNotFoundError("Pi05 training did not produce a successful report")
    report = json.loads(reports[-1].read_text())
    return Path(report["model_dir"])


def backup_pi05_model(
    *,
    repo_root: Path,
    robot: str,
    backend: str,
    task: str,
    model: str,
    rclone_remote: str = "gdrive:sim_dual_arm",
) -> None:
    context = create_context(
        robot=robot, backend=backend, task=task, rclone_remote=rclone_remote, repo_root=repo_root
    )
    upload_model(context, model_name=model, policy_family="pi05", sync_training_logs=True)
