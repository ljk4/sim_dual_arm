"""M4 gates and offline conversion -> real ACT smoke -> strict model reload."""

import hashlib
import json
import os
import socket
import subprocess
import time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import yaml

from dual_arm_learning import cli
from dual_arm_learning.config import load_dataset_config
from dual_arm_learning.dataset.dataset import convert
from dual_arm_learning.dataset.transforms import transform_configs
from dual_arm_learning.scenario import ScenarioSelectionError, select_policy_model
from dual_arm_learning.training import engine
from dual_arm_learning.training.bundle import load_model, read_model_metadata
from dual_arm_learning.training.versioning import (
    LINEAGE_FIELDS, CheckpointExports, git_commit, lineage_metadata, reserve_run_name, validate_tag,
)
from learning_fixtures import make_select
from learning_scenario_fixtures import make_tree

ROOT = Path(__file__).resolve().parents[3]
RECIPES = ROOT / "shared/scenarios/marvin/mujoco/stack/configs/learning"


@pytest.mark.parametrize("tag", ("", ".hidden", "..", "a..b", "a/b", "a b", "\tfoo"))
def test_invalid_tags(tag):
    with pytest.raises(ValueError, match="tag"):
        validate_tag(tag)


def test_git_commit_no_checkout_and_override(tmp_path, monkeypatch):
    monkeypatch.delenv("TRAINING_GIT_COMMIT", raising=False)
    assert git_commit(tmp_path) == "unknown"
    monkeypatch.setenv("TRAINING_GIT_COMMIT", "0123456")
    assert git_commit(tmp_path) == "0123456"


def test_run_uses_unique_timestamp_across_tags(tmp_path):
    logs, models = tmp_path / "logs", tmp_path / "models"
    one = reserve_run_name("act", "test", models, logs)
    two = reserve_run_name("act", "test_best", models, logs)
    assert one[:19] != two[:19]
    assert one.endswith("_test") and two.endswith("_test_best")


def test_cli_switches_and_best_gate(tmp_path, monkeypatch, capsys):
    recipe = yaml.safe_load((RECIPES / "act_training.yaml").read_text())
    path = tmp_path / "train.yaml"
    path.write_text(yaml.safe_dump(recipe))
    train = Mock(return_value={
        "reason": "completed", "model_name": "act-test", "mode": "smoke",
        "steps": 1, "device": "cpu", "best_step": None, "best_val_l1": None,
        "duration_seconds": 1.0, "model_dir": str(tmp_path / "mock"),
    })
    monkeypatch.setattr(engine, "train", train)
    invocation = ["--project-root", str(ROOT), "train", "--config", str(path)]
    assert cli.main([*invocation, "--mode", "full", "--tag", "my-run", "--sample-filter", str(tmp_path / "rule.yaml")]) == 0
    assert train.call_args.args[0].sample_filter == tmp_path / "rule.yaml"
    assert train.call_args.args[0].tag == "my-run"
    assert cli.main([*invocation, "--no-sample-filter"]) == 0
    assert train.call_args.args[0].sample_filter is None
    assert cli.main([*invocation, "--sample-filter", "rule.yaml", "--no-sample-filter"]) == 2
    assert cli.main([*invocation, "--policy-family", "pi05", "--no-sample-filter"]) == 1
    assert "ACT-only" in capsys.readouterr().err
    recipe["checkpoint"]["export"] = ["best", "last"]
    path.write_text(yaml.safe_dump(recipe))
    assert cli.main(invocation) == 1
    assert "best requires validation" in capsys.readouterr().err
    assert train.call_count == 2


def test_best_only_saves_actual_improvement(monkeypatch):
    save = Mock()
    monkeypatch.setattr(engine, "_save_model", save)
    monkeypatch.setattr(engine, "_emit", Mock())
    monkeypatch.setattr(engine, "_validation", Mock(side_effect=[
        {"val_l1": 2.0}, {"val_l1": 1.0}, {"val_l1": 1.5},
    ]))
    cfg = SimpleNamespace(checkpoint=CheckpointExports(export=("best", "last")), val_every_steps=1, val_batches=1)
    context = SimpleNamespace(
        config=cfg, validation_dataset=object(), validation_loader=None, policy=None,
        pre=None, steps_total=3, progress=None, metrics=Mock(), logger=None, best_val=None,
        best_step=None,
    )
    for step in range(1, 4):
        context.step = step
        engine._maybe_validate(context)
    assert [call.kwargs for call in save.call_args_list] == [
        {"kind": "best", "step": 1}, {"kind": "best", "step": 2}
    ]
    assert context.best_step == 2


@pytest.mark.skipif(os.environ.get("M4_OFFLINE_SMOKE") != "1", reason="opt-in real ACT CPU training")
def test_three_named_tagged_act_smokes_and_model_selection(tmp_path, monkeypatch):
    import torch

    torch.set_num_threads(1)
    debug = tmp_path / "debug"
    config = load_dataset_config(RECIPES / "act_dataset.yaml", ROOT)
    config = config.model_copy(update={
        "pinned_validation_ids": ("synthetic-001",), "cache_root": debug / "cache",
    })
    source = make_select(debug, config, first_frames=8, episodes=2)
    names = [item["name"] for item in json.loads(config.profile_path.read_text())["joints"]]
    velocity = {name: 0.01 for name in names}
    displacement = {name: 0.002 for name in names}
    transforms = {
        "base": [],
        "trim_static": [{"type": "trim_static_physical", "velocity_threshold_si": velocity,
                         "position_threshold_si": displacement}],
        "slow_ds2x": [{"type": "temporal_resample", "mode": "adaptive_slow", "stride": 2,
                       "velocity_threshold_si": velocity, "control_constraints": {"max_step_si": displacement}}],
    }
    fixture = make_tree(debug / "serving")
    ids = ("synthetic_sim", "mujoco", "stack")
    models = fixture.repo / "output" / "/".join(ids) / "models"
    packages = {}
    for name, steps in transforms.items():
        data = debug / "datasets/lerobot" / name
        recipe = config.model_copy(update={
            "dataset_name": name, "output_root": data, "transforms": tuple(transform_configs(steps)),
        })
        manifest = convert(config=recipe, select_path=source, synthetic=True)
        assert manifest["fps"] == 30
        assert manifest["splits"]["validation"]["episode_count"] == 1
        training = yaml.safe_load((RECIPES / "act_training.yaml").read_text())
        training["data"]["root"] = str(data)
        training["device"] = "cpu"
        training["cache_root"] = str(debug / "cache")
        training["model"].update(
            dim_model=16, n_heads=4, dim_feedforward=32, n_encoder_layers=1,
            n_decoder_layers=1, use_vae=False, dropout=0.0,
        )
        training["training"].update(batch_size=1, num_workers=0, pin_memory=False, use_amp=False)
        training["checkpoint"]["root"] = str(models)
        if name == "slow_ds2x":
            training["modes"]["smoke"]["validation"] = True
            training["training"]["val_batches"] = 1
            training["checkpoint"].update(export=["best", "last"], save_every_steps=1)
        logs = debug / "logs" / name
        training["logging"]["root"] = str(logs)
        training_path = debug / f"train_{name}.yaml"
        training_path.write_text(yaml.safe_dump(training))
        result = subprocess.run(
            ["bash", str(ROOT / "learning/lerobot/scripts/train.sh"), "--config", str(training_path),
             "--allow-synthetic", "--mode", "smoke", "--max-steps", "1", "--tag", name,
             "--no-sample-filter", "--no-visual-augment", "--log-file", str(debug / f"{name}.log")],
            capture_output=True, text=True, cwd=ROOT, timeout=120,
            env=os.environ | {"OMP_NUM_THREADS": "1", "MKL_NUM_THREADS": "1", "TRAINING_GIT_COMMIT": "0123456789abcdef"},
        )
        assert result.returncode == 0, result.stdout + "\n" + result.stderr + (debug / f"{name}.log").read_text()
        report_path, = logs.glob("*/training_report.json")
        report = json.loads(report_path.read_text())
        assert report["reason"] == "completed"
        assert set(report["checkpoints"]) == ({"s1", "best", "last"} if name == "slow_ds2x" else {"last"})
        packages[name] = Path(report["model_dir"])
        if name == "slow_ds2x":
            assert report["best_step"] == 1 and isinstance(report["best_val_l1"], float)
        for item in report["checkpoints"].values():
            root = Path(item)
            assert {child.name for child in root.iterdir()} == {"model.safetensors", "training_args.yaml"}
            memo = yaml.safe_load((root / "training_args.yaml").read_text())
            _, metadata = read_model_metadata(root)
            assert {field: metadata[field] for field in LINEAGE_FIELDS} == lineage_metadata(memo)
            assert memo["tag"] == name and memo["dataset_name"] == name
            assert memo["sample_filter"] == "disabled"
            assert memo["git_commit"] == "0123456789abcdef"
            assert memo["saved_step"] == 1
            assert memo["dataset_manifest_sha256"] == hashlib.sha256((data / "manifest.json").read_bytes()).hexdigest()
            assert load_model(root, device="cpu").root == root
    monkeypatch.setenv("PROJECT_CONTAINER", "0")
    with pytest.raises(ScenarioSelectionError, match="multiple act models") as error:
        select_policy_model(*ids, fixture.repo, policy_family="act")
    assert all(path.name in str(error.value) for path in packages.values())
    assert select_policy_model(*ids, fixture.repo, policy_family="act", requested=packages["trim_static"].name)[0] == packages["trim_static"]
    assert select_policy_model(*ids, fixture.repo, policy_family="act", latest=True)[0] == packages["slow_ds2x"]

    if os.environ.get("POLICY_SDK_ROOT"):
        _service_smoke(fixture, ids, packages, debug)


def _service_smoke(fixture, ids, packages, debug):
    service = yaml.safe_load(fixture.service_recipe.read_text())
    service["model"]["require_formal"] = False  # Copy only: synthetic test admission, not production.
    service["service"]["port"] = 0
    fixture.service_recipe.write_text(yaml.safe_dump(service))
    argv = [
        "bash", str(ROOT / "learning/lerobot/scripts/serve_policy.sh"),
        "--robot", ids[0], "--backend", ids[1], "--task", ids[2],
        "--shared-root", str(fixture.shared), "--device", "cpu",
    ]
    env = os.environ | {
        "PROJECT_CONTAINER": "1", "DATA_ROOT": str(fixture.repo / "output"),
        "OMP_NUM_THREADS": "1", "MKL_NUM_THREADS": "1",
    }
    ambiguous = subprocess.run(
        [*argv, "--output-dir", str(debug / "ambiguous")],
        env=env, cwd=ROOT, capture_output=True, text=True, timeout=30,
    )
    assert ambiguous.returncode != 0 and "multiple act models" in ambiguous.stderr
    assert all(path.name in ambiguous.stderr for path in packages.values())
    for source, options, expected in (
        ("short", ["--model", packages["trim_static"].name], packages["trim_static"]),
        ("latest", ["--latest"], packages["slow_ds2x"]),
    ):
        log_dir = debug / f"service-{source}"
        trace = debug / f"serve-{source}.log"
        with trace.open("w") as output:
            process = subprocess.Popen(
                [*argv, "--output-dir", str(log_dir), *options],
                cwd=ROOT, env=env, stdout=output, stderr=subprocess.STDOUT,
            )
            try:
                deadline = time.monotonic() + 35
                while process.poll() is None and time.monotonic() < deadline:
                    if "listening on" in trace.read_text():
                        break
                    time.sleep(0.1)
                content = trace.read_text()
                assert "listening on" in content, content
                saved = json.loads((log_dir / "resolved_contract.json").read_text())
                selected_path = Path(saved["model_source"]["path"])
                assert (selected_path.parent if selected_path.is_file() else selected_path) == expected
                assert saved["model_source"]["source"] == ("cli" if source == "short" else "latest")
            finally:
                if process.poll() is None:
                    process.terminate()
                    try:
                        process.wait(timeout=10)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        process.wait(timeout=5)
    _parallel_port_smoke(argv, env, fixture, ids, packages, debug)


def _parallel_port_smoke(argv, env, fixture, ids, packages, debug):
    import grpc

    # Reserve two distinct ports in this container's private network namespace.
    with socket.socket() as first, socket.socket() as second:
        for sock in (first, second):
            sock.bind(("127.0.0.1", 0))
        ports = [sock.getsockname()[1] for sock in (first, second)]
    env = env | {"ACT_OUTPUT_DIR": "", "ACT_RUN_ID": ""}
    logs_root = fixture.repo / "output" / "/".join(ids) / "logs" / "policy-service"
    running = {}
    model = packages["trim_static"]
    try:
        for port in ports:
            trace = debug / f"serve-port-{port}.log"
            with trace.open("w") as output:
                running[port] = subprocess.Popen(
                    [*argv, "--model", model.name, "--port", str(port)],
                    cwd=ROOT, env=env, stdout=output, stderr=subprocess.STDOUT,
                )
        for port, process in running.items():
            trace = debug / f"serve-port-{port}.log"
            listening = f"listening on 127.0.0.1:{port}"
            deadline = time.monotonic() + 35
            while process.poll() is None and time.monotonic() < deadline:
                if listening in trace.read_text():
                    break
                time.sleep(0.1)
            assert listening in trace.read_text(), trace.read_text()
            with grpc.insecure_channel(f"127.0.0.1:{port}") as channel:
                grpc.channel_ready_future(channel).result(timeout=5)
            (log_dir,) = logs_root.glob(f"*_p{port}")
            saved = json.loads((log_dir / "resolved_contract.json").read_text())
            assert saved["service"]["port"] == port
            assert saved["overrides"]["port"] == {"value": port, "source": "argument"}
        assert all(process.poll() is None for process in running.values())
    finally:
        for process in running.values():
            if process.poll() is None:
                process.terminate()
        for process in running.values():
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=5)
