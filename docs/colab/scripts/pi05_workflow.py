"""Explicit Drive asset transfer and ROS-free Pi05 cloud training commands."""

from __future__ import annotations

import hashlib
import json
import shlex
import subprocess
import tarfile
import tempfile
from pathlib import Path
from typing import Any

import yaml

from .colab_workflow import _stream_cmd, _write_training_variant
from .drive_sync import create_context, download_dataset, upload_model


def _asset_spec(repo_root: Path) -> dict[str, dict[str, Any]]:
    return json.loads((repo_root / "learning/lerobot/docker/pi05-assets.json").read_text())


def upload_pi05_source(*, repo_root: Path, rclone_remote: str = "gdrive:sim_dual_arm") -> None:
    """Send current working source to Colab without a Git commit or push."""
    result = subprocess.run(
        ["git", "ls-files", "-z", "--cached", "--others", "--exclude-standard"],
        cwd=repo_root,
        check=True,
        capture_output=True,
    )
    with tempfile.TemporaryDirectory(prefix="pi05-source-") as temporary:
        archive = Path(temporary) / "pi05-source.tar"
        with tarfile.open(archive, "w") as stream:
            for raw in result.stdout.split(b"\0"):
                if not raw:
                    continue
                path = Path(raw.decode())
                if path.parts[0] in {"third_party", "output", ".git"}:
                    continue
                if (repo_root / path).is_file():
                    stream.add(repo_root / path, arcname=path, recursive=False)
        subprocess.run(
            [
                "rclone",
                "copyto",
                str(archive),
                f"{rclone_remote.rstrip('/')}/_cache/pi05-source.tar",
                "--progress",
            ],
            check=True,
        )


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


def upload_pi05_assets(
    *, repo_root: Path, weights_root: Path, rclone_remote: str = "gdrive:sim_dual_arm"
) -> None:
    """Upload raw assets explicitly; immutable copy refuses differing remote files."""
    verify_pi05_assets(repo_root, weights_root)
    for name, spec in _asset_spec(repo_root).items():
        destination = f"{rclone_remote.rstrip('/')}/third_party/weights/{name}"
        command = [
            "rclone",
            "copy",
            str(weights_root / name),
            destination,
            "--copy-links",
            "--immutable",
            "--checksum",
            "--transfers",
            "2",
            "--progress",
        ]
        for filename in spec["files"]:
            command.extend(["--include", f"/{filename}"])
        subprocess.run(command, check=True)
        check = ["rclone", "check", str(weights_root / name), destination, "--one-way"]
        for filename in spec["files"]:
            check.extend(["--include", f"/{filename}"])
        subprocess.run(check, check=True)


def download_pi05_assets(*, repo_root: Path, rclone_remote: str = "gdrive:sim_dual_arm") -> Path:
    """Fetch prepared Drive assets into a cloud checkout before entering offline mode."""
    weights = repo_root / "third_party/weights"
    for name, spec in _asset_spec(repo_root).items():
        command = [
            "rclone",
            "copy",
            f"{rclone_remote.rstrip('/')}/third_party/weights/{name}",
            str(weights / name),
            "--immutable",
            "--checksum",
            "--transfers",
            "2",
            "--progress",
        ]
        for filename in spec["files"]:
            command.extend(["--include", f"/{filename}"])
        subprocess.run(command, check=True)
    verify_pi05_assets(repo_root, weights)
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
    batch_size: int = 1,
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
            "batch_size": batch_size,
            "visual_augmentation": {"enabled": visual_augment},
        }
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
        # Explicit cloud sources historically replace the entire mapping. Keep
        # the old direct path for this opt-in; scenario variants deep-merge maps
        # and enforce the binding's primary dataset recipe.
        document["mode"] = mode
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
