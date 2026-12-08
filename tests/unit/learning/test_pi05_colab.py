"""Offline asset transfer and standard-entry dispatch for Pi05 Colab workflows."""

from __future__ import annotations

import hashlib
import json
import shlex
import shutil
import subprocess
import sys
from pathlib import Path
from typing import Any

import pytest
import yaml

REPO_ROOT = Path(__file__).resolve().parents[3]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from docs.colab.scripts import pi05_workflow  # noqa: E402


@pytest.fixture
def pi05_assets(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> tuple[Path, Path, dict[str, dict[str, Any]]]:
    repo = tmp_path / "cloud checkout"
    weights = tmp_path / "prepared weights"
    spec = pi05_workflow._asset_spec(REPO_ROOT)
    for name, asset in spec.items():
        target = weights / name
        target.mkdir(parents=True)
        for filename in asset["files"]:
            content = b"{}" if filename.endswith(".json") else b"small offline asset"
            (target / filename).write_bytes(content)
        (target / "unrelated.bin").write_bytes(b"excluded from transfer")
    spec["pi05_base"]["model_sha256"] = hashlib.sha256(
        (weights / "pi05_base/model.safetensors").read_bytes()
    ).hexdigest()
    monkeypatch.setattr(pi05_workflow, "_asset_spec", lambda _root: spec)
    return repo, weights, spec


def test_verify_pi05_assets_accepts_complete_pinned_assets(pi05_assets) -> None:
    repo, weights, _spec = pi05_assets
    pi05_workflow.verify_pi05_assets(repo, weights)


def test_verify_pi05_assets_rejects_incomplete_tokenizer(pi05_assets) -> None:
    repo, weights, _spec = pi05_assets
    missing = weights / "paligemma-3b-pt-224-tokenizer/tokenizer.json"
    missing.unlink()
    with pytest.raises(FileNotFoundError, match="tokenizer.json"):
        pi05_workflow.verify_pi05_assets(repo, weights)


def test_upload_rejects_wrong_model_hash_before_transfer(
    pi05_assets, monkeypatch: pytest.MonkeyPatch
) -> None:
    repo, weights, _spec = pi05_assets
    (weights / "pi05_base/model.safetensors").write_bytes(b"different model")
    calls: list[list[str]] = []
    monkeypatch.setattr(
        pi05_workflow.subprocess, "run", lambda command, **_kwargs: calls.append(command)
    )
    with pytest.raises(ValueError, match="SHA-256"):
        pi05_workflow.verify_pi05_assets(repo, weights)
    with pytest.raises(ValueError, match="SHA-256"):
        pi05_workflow.upload_pi05_assets(repo_root=repo, weights_root=weights)
    assert calls == []


def _included_files(command: list[str]) -> list[str]:
    return [command[index + 1] for index, value in enumerate(command[:-1]) if value == "--include"]


def test_upload_uses_immutable_filtered_copy_and_checks_each_asset(
    pi05_assets, monkeypatch: pytest.MonkeyPatch
) -> None:
    repo, weights, spec = pi05_assets
    calls: list[tuple[list[str], dict[str, Any]]] = []

    def fake_run(command: list[str], **kwargs: Any) -> subprocess.CompletedProcess[str]:
        calls.append((list(command), kwargs))
        return subprocess.CompletedProcess(command, 0)

    monkeypatch.setattr(pi05_workflow.subprocess, "run", fake_run)
    pi05_workflow.upload_pi05_assets(
        repo_root=repo, weights_root=weights, rclone_remote="gdrive:pi05-offline/"
    )

    assert len(calls) == 2 * len(spec)
    for index, (name, asset) in enumerate(spec.items()):
        copy, copy_kwargs = calls[index * 2]
        check, check_kwargs = calls[index * 2 + 1]
        remote = f"gdrive:pi05-offline/third_party/weights/{name}"
        assert copy[:4] == ["rclone", "copy", str(weights / name), remote]
        assert {"--immutable", "--checksum", "--copy-links"}.issubset(copy)
        assert _included_files(copy) == [f"/{filename}" for filename in asset["files"]]
        assert copy_kwargs["check"] is True
        assert check[:5] == ["rclone", "check", str(weights / name), remote, "--one-way"]
        assert _included_files(check) == [f"/{filename}" for filename in asset["files"]]
        assert check_kwargs["check"] is True


@pytest.mark.parametrize("corrupt_model", [False, True])
def test_download_filters_files_and_verifies_the_received_model(
    pi05_assets, monkeypatch: pytest.MonkeyPatch, corrupt_model: bool
) -> None:
    repo, prepared, spec = pi05_assets
    calls: list[tuple[list[str], dict[str, Any]]] = []

    def fake_run(command: list[str], **kwargs: Any) -> subprocess.CompletedProcess[str]:
        calls.append((list(command), kwargs))
        assert command[:2] == ["rclone", "copy"]
        name = command[2].rsplit("/", 1)[-1]
        destination = Path(command[3])
        destination.mkdir(parents=True)
        for filename in spec[name]["files"]:
            content = (prepared / name / filename).read_bytes()
            if corrupt_model and filename == "model.safetensors":
                content = b"corrupted in transfer"
            (destination / filename).write_bytes(content)
        return subprocess.CompletedProcess(command, 0)

    monkeypatch.setattr(pi05_workflow.subprocess, "run", fake_run)
    if corrupt_model:
        with pytest.raises(ValueError, match="SHA-256"):
            pi05_workflow.download_pi05_assets(repo_root=repo, rclone_remote="gdrive:pi05-offline/")
    else:
        assert (
            pi05_workflow.download_pi05_assets(repo_root=repo, rclone_remote="gdrive:pi05-offline/")
            == repo / "third_party/weights"
        )

    assert len(calls) == len(spec)
    for (name, asset), (command, kwargs) in zip(spec.items(), calls, strict=True):
        assert command[:4] == [
            "rclone",
            "copy",
            f"gdrive:pi05-offline/third_party/weights/{name}",
            str(repo / "third_party/weights" / name),
        ]
        assert {"--immutable", "--checksum"}.issubset(command)
        assert _included_files(command) == [f"/{filename}" for filename in asset["files"]]
        assert kwargs["check"] is True
        assert not (repo / "third_party/weights" / name / "unrelated.bin").exists()


@pytest.mark.parametrize("operation", ["upload", "download"])
def test_asset_transfer_propagates_subprocess_failure(
    pi05_assets, monkeypatch: pytest.MonkeyPatch, operation: str
) -> None:
    repo, weights, _spec = pi05_assets

    def fail(command: list[str], **kwargs: Any) -> None:
        assert kwargs["check"] is True
        raise subprocess.CalledProcessError(1, command)

    monkeypatch.setattr(pi05_workflow.subprocess, "run", fail)
    with pytest.raises(subprocess.CalledProcessError):
        if operation == "upload":
            pi05_workflow.upload_pi05_assets(repo_root=repo, weights_root=weights)
        else:
            pi05_workflow.download_pi05_assets(repo_root=repo)


@pytest.fixture
def stack_cloud_checkout(tmp_path: Path) -> tuple[Path, Path, dict[str, Any]]:
    repo = tmp_path / "cloud checkout"
    relative = Path("shared/scenarios/marvin/mujoco/stack")
    source = REPO_ROOT / relative
    scenario = repo / relative
    scenario.mkdir(parents=True)
    shutil.copyfile(source / "binding.yaml", scenario / "binding.yaml")
    binding = yaml.safe_load((source / "binding.yaml").read_text())
    declared = binding["learning"]["pi05"]["training"]
    recipe = scenario / declared
    recipe.parent.mkdir(parents=True)
    shutil.copyfile(source / declared, recipe)
    return repo, recipe, yaml.safe_load(recipe.read_text())


def _write_training_report(repo: Path, document: dict[str, Any], name: str) -> Path:
    model = repo / document["output_root"] / name
    model.mkdir(parents=True)
    (model / "model.safetensors").write_bytes(b"mock trained model")
    log = repo / document["logging_root"] / name
    log.mkdir(parents=True)
    (log / "report.json").write_text(
        json.dumps(
            {
                "reason": "completed",
                "model_name": name,
                "model_dir": str(model),
                "mode": document["mode"],
                "steps": 2,
                "offline_reload_shape": [1, 50, 16],
            }
        )
    )
    return model


@pytest.mark.parametrize("max_steps", [7, None])
def test_cloud_training_uses_pi05_binding_and_standard_entry_overrides(
    stack_cloud_checkout, monkeypatch: pytest.MonkeyPatch, max_steps: int | None
) -> None:
    repo, recipe, original = stack_cloud_checkout
    original_text = recipe.read_text()
    old_model = _write_training_report(repo, original, "pi05_20261204_010000")
    sources = {
        "sim": {"dataset": "sim.yaml", "root": "sim-data", "domain": "sim", "weight": 0.75},
        "real": {"dataset": "real.yaml", "root": "real-data", "domain": "real", "weight": 0.25},
    }
    captured: dict[str, Any] = {}

    def mock_stream_cmd(command: list[str], *, cwd: Path, shell_prefix: str) -> None:
        captured.update(command=command, cwd=cwd, shell_prefix=shell_prefix)
        config = Path(command[command.index("--config") + 1])
        document = yaml.safe_load(config.read_text())
        captured["document"] = document
        captured["model"] = _write_training_report(repo, document, "pi05_20261205_020000")

    monkeypatch.setattr(pi05_workflow, "_stream_cmd", mock_stream_cmd)
    model = pi05_workflow.run_pi05_cloud_training(
        repo_root=repo,
        robot="marvin",
        backend="mujoco",
        task="stack",
        mode="overfit",
        max_steps=max_steps,
        batch_size=3,
        sources=sources,
        visual_augment=False,
    )

    assert model == captured["model"]
    assert model != old_model
    command = captured["command"]
    assert command[0] == str(repo / "learning/lerobot/scripts/train.sh")
    assert command[command.index("--policy-family") + 1] == "pi05"
    assert command[command.index("--mode") + 1] == "overfit"
    if max_steps is None:
        assert "--max-steps" not in command
    else:
        assert command[command.index("--max-steps") + 1] == str(max_steps)
    assert captured["cwd"] == repo
    assert captured["shell_prefix"] == f"source {shlex.quote(str(repo / '.env.learning'))}"
    document = captured["document"]
    assert document["mode"] == "overfit"
    assert document["training"]["batch_size"] == 3
    assert document["training"]["visual_augmentation"]["enabled"] is False
    assert document["sources"] == sources
    assert document["base_dir"] == original["base_dir"]
    assert document["tokenizer_dir"] == original["tokenizer_dir"]
    assert recipe.read_text() == original_text


def test_cloud_training_rejects_old_report_without_current_output(
    stack_cloud_checkout, monkeypatch: pytest.MonkeyPatch
) -> None:
    repo, _recipe, document = stack_cloud_checkout
    _write_training_report(repo, document, "pi05_20261204_010000")
    monkeypatch.setattr(pi05_workflow, "_stream_cmd", lambda *_args, **_kwargs: None)
    with pytest.raises(FileNotFoundError):
        pi05_workflow.run_pi05_cloud_training(
            repo_root=repo, robot="marvin", backend="mujoco", task="stack"
        )


def test_pi05_colab_notebook_code_cells_compile() -> None:
    path = REPO_ROOT / "docs/colab/train_pi05_colab.ipynb"
    notebook = json.loads(path.read_text(encoding="utf-8"))
    code_cells = [cell for cell in notebook["cells"] if cell["cell_type"] == "code"]
    assert code_cells
    for index, cell in enumerate(code_cells):
        compile("".join(cell.get("source", [])), f"{path}:cell-{index}", "exec")


def test_cloud_training_default_keeps_binding_with_one_layer_variant(
    stack_cloud_checkout, monkeypatch: pytest.MonkeyPatch
) -> None:
    repo, recipe, document = stack_cloud_checkout
    captured = {}

    def fake_stream(command, **kwargs):
        assert "--config" not in command
        for flag, value in (
            ("--robot", "marvin"), ("--backend", "mujoco"), ("--task", "stack"),
            ("--mode", "smoke"),
        ):
            assert command[command.index(flag) + 1] == value
        variant = Path(command[command.index("--variant") + 1])
        overlay = yaml.safe_load(variant.read_text())
        assert (variant.parent / overlay["extends"]).resolve() == recipe.resolve()
        assert variant.parent == repo / "output/marvin/mujoco/stack/debug/recipes"
        assert set(overlay) == {"extends", "training"}
        assert overlay["training"] == {
            "batch_size": 4, "visual_augmentation": {"enabled": False},
        }
        captured["model"] = _write_training_report(repo, document, "pi05_20261205_020000")

    monkeypatch.setattr(pi05_workflow, "_stream_cmd", fake_stream)
    assert pi05_workflow.run_pi05_cloud_training(
        repo_root=repo, robot="marvin", backend="mujoco", task="stack",
        batch_size=4, visual_augment=False,
    ) == captured["model"]
