"""Direct pinned Hugging Face asset download and standard-entry dispatch for Pi05 Colab workflows."""

from __future__ import annotations

import hashlib
import json
import os
import re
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
    (weights / "paligemma-3b-pt-224-tokenizer/tokenizer.json").unlink()
    with pytest.raises(FileNotFoundError, match="tokenizer.json"):
        pi05_workflow.verify_pi05_assets(repo, weights)


def test_verify_pi05_assets_rejects_wrong_model_hash(pi05_assets) -> None:
    repo, weights, _spec = pi05_assets
    (weights / "pi05_base/model.safetensors").write_bytes(b"different model")
    with pytest.raises(ValueError, match="SHA-256"):
        pi05_workflow.verify_pi05_assets(repo, weights)


def test_prompt_hf_token_uses_env_or_masked_prompt(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setenv("HF_TOKEN", "  token-from-env  ")
    monkeypatch.setattr(
        pi05_workflow.getpass,
        "getpass",
        lambda _msg: pytest.fail("getpass should not be called when HF_TOKEN is already set"),
    )
    assert pi05_workflow.prompt_hf_token() == "token-from-env"

    monkeypatch.delenv("HF_TOKEN", raising=False)
    monkeypatch.setattr(pi05_workflow.getpass, "getpass", lambda _msg: "  token-from-prompt \n")
    assert pi05_workflow.prompt_hf_token() == "token-from-prompt"

    monkeypatch.setattr(pi05_workflow.getpass, "getpass", lambda _msg: "   ")
    with pytest.raises(ValueError, match="HF_TOKEN"):
        pi05_workflow.prompt_hf_token()


@pytest.mark.parametrize("corrupt_model", [False, True])
def test_download_fetches_pinned_hf_files_via_env_token_and_verifies_hash(
    pi05_assets, monkeypatch: pytest.MonkeyPatch, corrupt_model: bool
) -> None:
    repo, prepared, spec = pi05_assets
    venv_python = repo / ".venv/bin/python"
    venv_python.parent.mkdir(parents=True)
    venv_python.write_text("", encoding="utf-8")
    monkeypatch.setenv("HF_HUB_OFFLINE", "1")
    monkeypatch.setenv("TRANSFORMERS_OFFLINE", "1")
    monkeypatch.delenv("HF_TOKEN", raising=False)
    secret = "fake-readonly-token-value"
    calls: list[tuple[list[str], dict[str, Any]]] = []

    def fake_run(command: list[str], **kwargs: Any) -> subprocess.CompletedProcess[str]:
        calls.append((list(command), kwargs))
        assert all(secret not in arg for arg in command)
        plan = json.loads(command[3])
        assert len(plan) == len(spec)
        for (name, asset), item in zip(spec.items(), plan, strict=True):
            assert item["repo_id"] == asset["repo_id"]
            assert item["revision"] == asset["revision"]
            assert item["files"] == asset["files"]
            destination = Path(item["target"])
            assert destination == repo / "third_party/weights" / name
            destination.mkdir(parents=True, exist_ok=True)
            for filename in item["files"]:
                content = (prepared / name / filename).read_bytes()
                if corrupt_model and filename == "model.safetensors":
                    content = b"corrupted in transfer"
                (destination / filename).write_bytes(content)
        return subprocess.CompletedProcess(command, 0)

    monkeypatch.setattr(pi05_workflow.subprocess, "run", fake_run)
    if corrupt_model:
        with pytest.raises(ValueError, match="SHA-256"):
            pi05_workflow.download_pi05_assets(repo_root=repo, hf_token=f" {secret} ")
    else:
        assert (
            pi05_workflow.download_pi05_assets(repo_root=repo, hf_token=f" {secret} ")
            == repo / "third_party/weights"
        )

    assert len(calls) == 1
    command, kwargs = calls[0]
    assert command[0] == str(venv_python)
    assert command[1] == "-c"
    assert kwargs["check"] is True
    assert kwargs["env"]["HF_TOKEN"] == secret
    assert kwargs["env"]["HF_HUB_OFFLINE"] == "0"
    assert kwargs["env"]["HF_DATASETS_OFFLINE"] == "0"
    assert kwargs["env"]["TRANSFORMERS_OFFLINE"] == "0"
    assert "HF_TOKEN" not in os.environ
    for name in spec:
        assert not (repo / "third_party/weights" / name / "unrelated.bin").exists()


def test_download_skips_prompt_and_network_when_assets_already_verified(
    pi05_assets, monkeypatch: pytest.MonkeyPatch
) -> None:
    repo, prepared, spec = pi05_assets
    weights = repo / "third_party/weights"
    for name, asset in spec.items():
        target = weights / name
        target.mkdir(parents=True)
        for filename in asset["files"]:
            shutil.copyfile(prepared / name / filename, target / filename)

    monkeypatch.setattr(
        pi05_workflow, "prompt_hf_token", lambda: pytest.fail("should not prompt when verified")
    )
    monkeypatch.setattr(
        pi05_workflow.subprocess,
        "run",
        lambda *_args, **_kwargs: pytest.fail("should not run download when verified"),
    )
    assert pi05_workflow.has_verified_pi05_assets(repo) is True
    assert pi05_workflow.download_pi05_assets(repo_root=repo) == weights


def test_download_propagates_subprocess_failure_and_rejects_blank_token(
    pi05_assets, monkeypatch: pytest.MonkeyPatch
) -> None:
    repo, _weights, _spec = pi05_assets
    with pytest.raises(ValueError, match="HF_TOKEN"):
        pi05_workflow.download_pi05_assets(repo_root=repo, hf_token="   ")

    def fail(command: list[str], **kwargs: Any) -> None:
        assert kwargs["check"] is True
        raise subprocess.CalledProcessError(1, command)

    monkeypatch.setattr(pi05_workflow.subprocess, "run", fail)
    with pytest.raises(subprocess.CalledProcessError):
        pi05_workflow.download_pi05_assets(repo_root=repo, hf_token="fake-token")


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
        hardware="auto",
        sources=sources,
        visual_augment=False,
    )

    assert model == captured["model"]
    assert model != old_model
    command = captured["command"]
    assert command[0] == str(repo / "learning/lerobot/scripts/train.sh")
    assert command[command.index("--policy-family") + 1] == "pi05"
    assert command[command.index("--mode") + 1] == "overfit"
    assert command[command.index("--hardware") + 1] == "auto"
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


def test_cloud_training_default_keeps_binding_with_one_layer_variant(
    stack_cloud_checkout, monkeypatch: pytest.MonkeyPatch
) -> None:
    repo, recipe, document = stack_cloud_checkout
    captured: dict[str, Any] = {}

    def fake_stream(command, **_kwargs):
        assert "--config" not in command
        for flag, value in (
            ("--robot", "marvin"),
            ("--backend", "mujoco"),
            ("--task", "stack"),
            ("--mode", "smoke"),
            ("--hardware", "auto"),
        ):
            assert command[command.index(flag) + 1] == value
        variant = Path(command[command.index("--variant") + 1])
        overlay = yaml.safe_load(variant.read_text())
        assert (variant.parent / overlay["extends"]).resolve() == recipe.resolve()
        assert variant.parent == repo / "output/marvin/mujoco/stack/debug/recipes"
        assert set(overlay) == {"extends", "training"}
        assert overlay["training"] == {"visual_augmentation": {"enabled": False}}
        captured["model"] = _write_training_report(repo, document, "pi05_20261205_020000")

    monkeypatch.setattr(pi05_workflow, "_stream_cmd", fake_stream)
    assert (
        pi05_workflow.run_pi05_cloud_training(
            repo_root=repo,
            robot="marvin",
            backend="mujoco",
            task="stack",
            batch_size=None,
            hardware="auto",
            visual_augment=False,
        )
        == captured["model"]
    )


def test_pi05_and_sync_colab_notebooks_compile_and_match_hf_direct_flow() -> None:
    pi05_path = REPO_ROOT / "docs/colab/train_pi05_colab.ipynb"
    pi05_notebook = json.loads(pi05_path.read_text(encoding="utf-8"))
    pi05_code = "\n".join(
        "".join(cell.get("source", []))
        for cell in pi05_notebook["cells"]
        if cell["cell_type"] == "code"
    )
    assert "pi05-source.tar" not in pi05_code
    assert 'HARDWARE = "auto"' in pi05_code
    assert "prompt_hf_token()" in pi05_code
    assert not re.search(r"\bhf_[A-Za-z0-9]{10,}\b", pi05_path.read_text(encoding="utf-8"))

    for path in (pi05_path, REPO_ROOT / "docs/colab/sync_drive_rclone.ipynb"):
        notebook = json.loads(path.read_text(encoding="utf-8"))
        code_cells = [cell for cell in notebook["cells"] if cell["cell_type"] == "code"]
        assert code_cells
        for index, cell in enumerate(code_cells):
            compile("".join(cell.get("source", [])), f"{path}:cell-{index}", "exec")
