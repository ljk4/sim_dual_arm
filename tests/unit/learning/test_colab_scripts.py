"""Unit tests for Colab workflow helpers, loss plotting, rclone auth, and path resolution."""

from __future__ import annotations

import ast
import base64
import json
import shutil
import subprocess
import sys
from datetime import UTC, datetime
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[3]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from docs.colab.scripts import colab_workflow, drive_sync, probe_colab_training  # noqa: E402
from docs.colab.scripts.colab_workflow import compute_scaled_steps  # noqa: E402
from docs.colab.scripts.loss_plot import load_metrics, render_loss_plot  # noqa: E402
from docs.colab.scripts.rclone_auth import decode_rclone_conf  # noqa: E402


@pytest.mark.parametrize(
    ("base_steps", "batch_size", "expected"),
    [
        (20000, 32, 20000),
        (20000, 64, 10000),
        (20000, 48, 14000),
        (20000, 128, 5000),
        (20000, 256, 3000),
        (500, 256, 1000),
    ],
)
def test_compute_scaled_steps_ceiling_to_1000(
    base_steps: int, batch_size: int, expected: int
) -> None:
    assert compute_scaled_steps(base_steps, batch_size) == expected


def test_compute_scaled_steps_disabled() -> None:
    assert compute_scaled_steps(20000, 64, auto_scale=False) == 20000


def test_render_loss_plot_creates_valid_png(tmp_path: Path) -> None:
    metrics_path = tmp_path / "metrics.jsonl"
    out_png = tmp_path / "loss_curve.png"

    assert render_loss_plot(metrics_path, out_png) is None

    rows = [
        {"step": 10, "phase": "train", "loss": 1.20, "l1_loss": 0.90, "kl_loss": 0.030},
        {"step": 500, "phase": "train", "loss": 0.65, "l1_loss": 0.50, "kl_loss": 0.015},
        {"step": 1000, "phase": "train", "loss": 0.42, "l1_loss": 0.34, "kl_loss": 0.008},
        {"step": 1000, "phase": "validation", "val_l1": 0.38},
        {"step": 1500, "phase": "train", "loss": 0.31, "l1_loss": 0.25, "kl_loss": 0.006},
        {"step": 2000, "phase": "train", "loss": 0.24, "l1_loss": 0.19, "kl_loss": 0.005},
        {"step": 2000, "phase": "validation", "val_l1": 0.22},
    ]
    metrics_path.write_text("\n".join(json.dumps(r) for r in rows) + "\n", encoding="utf-8")

    train_rows, val_rows = load_metrics(metrics_path)
    assert len(train_rows) == 5
    assert len(val_rows) == 2

    rendered = render_loss_plot(metrics_path, out_png, title="marvin/mujoco/handover (full)")
    assert rendered == out_png
    assert out_png.is_file()
    assert not out_png.with_suffix(".tmp.png").exists()
    assert out_png.read_bytes().startswith(b"\x89PNG\r\n\x1a\n")


def test_decode_rclone_conf_accepts_ini_and_base64() -> None:
    sample_ini = "[gdrive]\ntype = drive\nscope = drive\n"
    assert decode_rclone_conf(sample_ini, "gdrive").startswith("[gdrive]\n")

    encoded = base64.b64encode(sample_ini.encode("utf-8")).decode("ascii")
    with_spaces = f"  {encoded[:12]}\n{encoded[12:]}  "
    assert decode_rclone_conf(with_spaces, "gdrive") == sample_ini

    with pytest.raises(ValueError, match="\\[other\\]"):
        decode_rclone_conf(encoded, "other")

    with pytest.raises(ValueError, match="有效的 base64"):
        decode_rclone_conf("not-valid-b64!!!", "gdrive")


def test_probe_default_project_root_points_to_repo_root(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.delenv("PROJECT_ROOT", raising=False)
    assert probe_colab_training._default_project_root() == REPO_ROOT


def test_drive_model_selection_defaults_to_act_and_isolates_policy_families() -> None:
    candidates = [
        "act_20261204_010000",
        "act_20261205_020000",
        "pi05_20261205_030000",
        "act_post_20990101_000000",
        "act_20261205_040000_2",
        "act_20261205_050000_bad/tag",
        "act_20261205_050000_bad..tag",
        "act_2026125_050000",
    ]
    assert drive_sync.resolve_model_name("latest", candidates) == "act_20261205_040000_2"
    assert (
        drive_sync.resolve_model_name("latest", candidates, policy_family="pi05")
        == "pi05_20261205_030000"
    )
    assert (
        drive_sync.resolve_model_name("pi05_20261205_030000", candidates, policy_family="pi05")
        == "pi05_20261205_030000"
    )
    for requested in ("pi05_20261205_030000", "act_post_20990101_000000", "act_20261205_050000_bad/tag", "act_20261205_050000_bad..tag"):
        with pytest.raises(FileNotFoundError):
            drive_sync.resolve_model_name(requested, candidates)
    with pytest.raises(FileNotFoundError, match="pi05"):
        drive_sync.resolve_model_name("latest", candidates[:2], policy_family="pi05")


def test_drive_pi05_model_transfer_and_status_use_selected_family(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    task_dir = tmp_path / "task"
    remote_root = tmp_path / "remote"
    ctx = drive_sync.SyncContext(
        repo_root=tmp_path,
        robot="test_robot",
        backend="test_backend",
        task="test_task",
        rclone_remote="gdrive:test",
        dataset_archive="lerobot.tar",
        local_task_dir=task_dir,
        remote_task_dir="gdrive:test/test_robot/test_backend/test_task",
    )
    names = ["act_20261205_010000", "pi05_20261205_020000_trim-static_s120", "act_post_20990101_000000"]
    for name in names:
        model = task_dir / "models" / name
        model.mkdir(parents=True)
        (model / "model.safetensors").write_bytes(name.encode())
        (model / "training_args.yaml").write_text("policy: test\n", encoding="utf-8")

    def remote_path(spec: str) -> Path:
        prefix = ctx.remote_task_dir + "/"
        assert spec.startswith(prefix)
        return remote_root / spec.removeprefix(prefix)

    def fake_rclone(args: list[str], *, capture: bool = False) -> subprocess.CompletedProcess[str]:
        if args[0] == "mkdir":
            remote_path(args[1]).mkdir(parents=True, exist_ok=True)
        elif args[0] == "copy":
            source, destination = args[1:3]
            if source.startswith("gdrive:"):
                shutil.copytree(remote_path(source), destination)
            else:
                shutil.copytree(source, remote_path(destination))
        else:
            raise AssertionError(args)
        return subprocess.CompletedProcess(args, 0, stdout="", stderr="")

    monkeypatch.setattr(drive_sync, "_run_rclone", fake_rclone)
    monkeypatch.setattr(
        drive_sync,
        "list_remote_dirs",
        lambda spec: (
            [p.name for p in remote_path(spec).iterdir() if p.is_dir()]
            if remote_path(spec).is_dir()
            else []
        ),
    )
    monkeypatch.setattr(
        drive_sync.subprocess,
        "run",
        lambda args, **kwargs: subprocess.CompletedProcess(args, 0, stdout="", stderr=""),
    )

    drive_sync.upload_model(ctx, policy_family="pi05", sync_training_logs=False)
    remote_model = remote_root / "models" / names[1]
    assert sorted(path.name for path in remote_model.iterdir()) == [
        "model.safetensors",
        "training_args.yaml",
    ]
    shutil.rmtree(task_dir / "models" / names[1])
    downloaded = drive_sync.download_model(ctx, policy_family="pi05", sync_training_logs=False)
    assert downloaded.name == names[1]
    assert (downloaded / "model.safetensors").read_bytes() == names[1].encode()
    assert (downloaded / "training_args.yaml").is_file()

    capsys.readouterr()
    drive_sync.show_status(ctx, policy_family="pi05")
    status = capsys.readouterr().out
    assert names[1] in status
    assert names[0] not in status
    assert names[2] not in status


def test_upload_and_download_raw_dataset_packs_only_selected_exports(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    repo = tmp_path / "repo"
    task_dir = repo / "output" / "marvin" / "mujoco" / "stack"
    raw_dir = task_dir / "datasets" / "raw"
    remote_dir = tmp_path / "drive" / "marvin" / "mujoco" / "stack"

    for idx in range(2):
        attempt = raw_dir / f"formal-0000{idx}"
        (attempt / "export" / "rgb" / "0").mkdir(parents=True)
        (attempt / "export" / "labels.json").write_text('{"labels": []}', encoding="utf-8")
        (attempt / "export" / "rgb" / "0" / "global.png").write_bytes(b"png")
        (attempt / "raw").mkdir(parents=True)
        (attempt / "raw" / "episode.mcap").write_bytes(b"mcap-data")

    pilot = raw_dir / "pilot-99999"
    (pilot / "export").mkdir(parents=True)
    (pilot / "export" / "labels.json").write_text("{}", encoding="utf-8")

    select_doc = {
        "status": "SELECTED",
        "qualified": 2,
        "selected": [
            {
                "attempt_id": "formal:0",
                "seed": 0,
                "attempt_dir": "/data/marvin/mujoco/stack/datasets/raw/formal-00000",
            },
            {
                "attempt_id": "formal:1",
                "seed": 1,
                "attempt_dir": "/data/marvin/mujoco/stack/datasets/raw/formal-00001",
            },
        ],
    }
    (raw_dir / "formal-select.json").write_text(json.dumps(select_doc), encoding="utf-8")

    ctx = drive_sync.SyncContext(
        repo_root=repo,
        robot="marvin",
        backend="mujoco",
        task="stack",
        rclone_remote="gdrive:sim_dual_arm",
        dataset_archive="lerobot.tar",
        local_task_dir=task_dir,
        remote_task_dir="gdrive:sim_dual_arm/marvin/mujoco/stack",
        raw_archive="raw_exports.tar",
    )

    def _map_remote(spec: str) -> Path:
        prefix = "gdrive:sim_dual_arm/marvin/mujoco/stack/"
        assert spec.startswith(prefix)
        return remote_dir / spec.removeprefix(prefix)

    def _fake_rclone(args: list[str], *, capture: bool = False) -> subprocess.CompletedProcess[str]:
        op = args[0]
        if op == "mkdir":
            _map_remote(args[1]).mkdir(parents=True, exist_ok=True)
            return subprocess.CompletedProcess(args, 0, stdout="", stderr="")
        if op == "copyto":
            src, dst = args[1], args[2]
            if src.startswith("gdrive:"):
                shutil.copy2(_map_remote(src), dst)
            else:
                target = _map_remote(dst)
                target.parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(src, target)
            return subprocess.CompletedProcess(args, 0, stdout="", stderr="")
        if op == "lsl":
            target = _map_remote(args[1])
            return subprocess.CompletedProcess(
                args, 0, stdout=f"{target.stat().st_size} {target.name}\n", stderr=""
            )
        raise AssertionError(f"unexpected rclone op: {args}")

    monkeypatch.setattr(drive_sync, "_run_rclone", _fake_rclone)
    monkeypatch.setattr(
        drive_sync,
        "_remote_files",
        lambda remote: (
            {p.name for p in _map_remote(remote).iterdir() if p.is_file()}
            if _map_remote(remote).is_dir()
            else set()
        ),
    )

    drive_sync.upload_raw_dataset(ctx)
    archive = remote_dir / "datasets" / "raw_exports.tar"
    assert archive.is_file()

    unpacked = tmp_path / "colab_raw"
    drive_sync.download_raw_dataset(ctx, target_dir=unpacked)
    assert (unpacked / "formal-select.json").is_file()
    assert (unpacked / "formal-00000" / "export" / "labels.json").is_file()
    assert (unpacked / "formal-00001" / "export" / "rgb" / "0" / "global.png").is_file()
    assert not (unpacked / "formal-00000" / "raw").exists()
    assert not (unpacked / "pilot-99999").exists()


def test_prepare_dataset_auto_routing_by_modtimes(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    calls: list[str] = []

    monkeypatch.setattr(
        colab_workflow,
        "convert_dataset",
        lambda **kwargs: calls.append("convert") or (tmp_path / "converted"),
    )
    monkeypatch.setattr(
        colab_workflow,
        "fetch_dataset",
        lambda **kwargs: calls.append("fetch") or (tmp_path / "fetched"),
    )

    t_old = datetime(2026, 11, 26, 10, 0, tzinfo=UTC)
    t_new = datetime(2026, 11, 26, 12, 0, tzinfo=UTC)

    monkeypatch.setattr(
        colab_workflow,
        "remote_file_modtimes",
        lambda _remote: {"raw_exports.tar": t_new, "lerobot.tar": t_old},
    )
    colab_workflow.prepare_dataset(
        work_dir=tmp_path,
        rclone_remote="gdrive:sim_dual_arm",
        robot="marvin",
        backend="mujoco",
        task="stack",
    )

    monkeypatch.setattr(
        colab_workflow,
        "remote_file_modtimes",
        lambda _remote: {"raw_exports.tar": t_old, "lerobot.tar": t_new},
    )
    colab_workflow.prepare_dataset(
        work_dir=tmp_path,
        rclone_remote="gdrive:sim_dual_arm",
        robot="marvin",
        backend="mujoco",
        task="stack",
    )

    monkeypatch.setattr(
        colab_workflow,
        "remote_file_modtimes",
        lambda _remote: {"raw_exports.tar": t_old},
    )
    colab_workflow.prepare_dataset(
        work_dir=tmp_path,
        rclone_remote="gdrive:sim_dual_arm",
        robot="marvin",
        backend="mujoco",
        task="stack",
    )

    assert calls == ["convert", "fetch", "convert"]


def test_colab_notebooks_and_setup_script_syntax() -> None:
    for rel in ("docs/colab/train_act_colab.ipynb", "docs/colab/sync_drive_rclone.ipynb"):
        nb = json.loads((REPO_ROOT / rel).read_text(encoding="utf-8"))
        for cell in nb["cells"]:
            if cell.get("cell_type") == "code":
                ast.parse("".join(cell.get("source", [])), filename=rel)

    res = subprocess.run(
        ["bash", "-n", str(REPO_ROOT / "docs/colab/scripts/setup_colab_learning.sh")],
        check=False,
        capture_output=True,
        text=True,
    )
    assert res.returncode == 0, res.stderr


def test_act_colab_writes_only_a_single_layer_variant(tmp_path):
    scenario = tmp_path / "shared/scenarios/marvin/mujoco/stack"
    baseline = scenario / "selected_training.yaml"
    baseline.parent.mkdir(parents=True)
    baseline.write_text("training: {lr: 0.001}\n")
    binding = scenario / "binding.yaml"
    binding.write_text("learning: {act: {training: selected_training.yaml}}\n")
    config = colab_workflow._act_training_baseline(Path(sys.executable), binding)
    assert config == baseline
    overrides = {
        "amp_dtype": "bfloat16", "batch_size": 3, "num_workers": 0,
        "prefetch_factor": 2, "lr": 0.001, "lr_backbone": None,
        "visual_aug_enabled": True, "camera_dropout_prob": 0.2, "steps": 7,
    }
    destination = tmp_path / "output/marvin/mujoco/stack/debug/recipes"
    path = colab_workflow._write_training_variant(
        config, destination, "act-colab", colab_workflow._act_training_overlay("smoke", overrides),
    )
    document = json.loads(path.read_text())
    assert (path.parent / document["extends"]).resolve() == baseline
    assert set(document) == {"extends", "training", "modes"}
    assert document["training"]["lr_backbone"] is None
    assert document["modes"] == {"smoke": {"steps": 7}}
    assert baseline.read_text() == "training: {lr: 0.001}\n"


def test_act_cloud_training_uses_binding_and_variant_when_overridden(tmp_path, monkeypatch):
    scenario = tmp_path / "shared/scenarios/marvin/mujoco/stack"
    scenario.mkdir(parents=True)
    baseline = scenario / "selected_training.yaml"
    baseline.write_text("training: {batch_size: 2, lr: 0.001}\nmodes: {smoke: {steps: 4}}\n")
    (scenario / "binding.yaml").write_text("learning: {act: {training: selected_training.yaml}}\n")
    venv_bin = tmp_path / ".venv/bin"
    venv_bin.mkdir(parents=True)
    (venv_bin / "python").symlink_to(sys.executable)
    debug = tmp_path / "output/marvin/mujoco/stack/debug"
    debug.mkdir(parents=True)
    (debug / "colab_probe_result.json").write_text(json.dumps({"recommended": {
        "amp_dtype": "bfloat16", "batch_size": 2, "num_workers": 4, "prefetch_factor": 2,
    }}))
    captured = {}

    class FakeProcess:
        stdout = ()

        def wait(self):
            return 0

    def no_launch(command, **kwargs):
        import shlex

        captured["args"] = shlex.split(command[-1].split("&& exec ", 1)[1])
        return FakeProcess()

    monkeypatch.setattr(colab_workflow.subprocess, "Popen", no_launch)
    # subprocess.run needs Popen for the read-only parser helpers; these are
    # covered by the real parser test above.
    monkeypatch.setattr(
        colab_workflow, "_act_training_baseline", lambda _python, _binding: baseline
    )
    monkeypatch.setattr(colab_workflow, "_read_base_training_config", lambda *args: {
        "amp_dtype": "bfloat16", "batch_size": 2, "num_workers": 4, "prefetch_factor": 2,
        "lr": 0.001, "lr_backbone": None, "visual_aug_enabled": False,
        "camera_dropout_prob": 0.1, "default_steps": 4,
    })
    assert colab_workflow.run_training(
        work_dir=tmp_path, robot="marvin", backend="mujoco", task="stack",
        mode="smoke", batch_size=3, max_steps=5,
    ) is None
    args = captured["args"]
    assert "--config" not in args
    for flag, value in (("--robot", "marvin"), ("--backend", "mujoco"), ("--task", "stack")):
        assert args[args.index(flag) + 1] == value
    variant = Path(args[args.index("--variant") + 1])
    overlay = json.loads(variant.read_text())
    assert (variant.parent / overlay["extends"]).resolve() == baseline
    assert overlay["training"]["batch_size"] == 3
    assert overlay["modes"] == {"smoke": {"steps": 5}}


def test_drive_dataset_archive_roundtrip_keeps_named_siblings(tmp_path, monkeypatch):
    import tarfile

    ctx = drive_sync.SyncContext(
        repo_root=tmp_path, robot="fake", backend="mock", task="job",
        rclone_remote="fake:", dataset_archive="m2-fixture.tar",
        local_task_dir=tmp_path / "debug/source", remote_task_dir="fake:job",
    )
    base = ctx.local_task_dir / "datasets/lerobot/base"
    for child in ("train", "validation", "processors"):
        (base / child).mkdir(parents=True)
    manifest = base / "manifest.json"
    manifest.write_text('{"dataset_name": "base"}', encoding="utf-8")
    (base / "train/marker").write_bytes(b"payload")
    sibling = base.parent / "variant"
    sibling.mkdir()
    (sibling / "manifest.json").write_text('{"dataset_name": "variant"}', encoding="utf-8")
    archive = tmp_path / "isolated-drive.tar"

    def transfer(args, *, capture=False):
        if args[0] == "copyto":
            if args[1].startswith("fake:"):
                shutil.copyfile(archive, args[2])
            else:
                shutil.copyfile(args[1], archive)
        return subprocess.CompletedProcess(args, 0, stdout="", stderr="")

    monkeypatch.setattr(drive_sync, "_run_rclone", transfer)
    monkeypatch.setattr(drive_sync, "_remote_files", lambda _: {ctx.dataset_archive})
    drive_sync.upload_dataset(ctx)
    with tarfile.open(archive) as bundle:
        assert {member.split("/")[0] for member in bundle.getnames()} == {"base"}
    assert drive_sync.download_dataset(ctx, overwrite_local=True) == base
    assert (base / "train/marker").read_bytes() == b"payload"
    assert (sibling / "manifest.json").read_text() == '{"dataset_name": "variant"}'


@pytest.mark.parametrize("name", ["train", "VALIDATION", "processors", "../base", "x/y", ".hidden", "a b", ""])
def test_drive_rejects_unsafe_dataset_name(tmp_path, name):
    with pytest.raises(ValueError, match="dataset name"):
        drive_sync.SyncContext(
            tmp_path, "fake", "mock", "job", "fake:", "lerobot.tar", tmp_path, "fake:job",
            dataset_name=name,
        )


def test_drive_roundtrip_keeps_named_dataset_archives_separate(tmp_path, monkeypatch):
    from dataclasses import replace
    import tarfile

    base_ctx = drive_sync.SyncContext(
        tmp_path, "fake", "mock", "job", "fake:", "lerobot.tar", tmp_path / "job", "fake:job"
    )
    alt_ctx = replace(base_ctx, dataset_name="trim_static")
    uploads = {}

    def transfer(args, *, capture=False):
        if args[0] == "copyto":
            src, dst = args[1:3]
            if src.startswith("fake:"):
                Path(dst).write_bytes(uploads[src])
            else:
                uploads[dst] = Path(src).read_bytes()
        return subprocess.CompletedProcess(args, 0, stdout="", stderr="")

    def remote_files(directory):
        return {
            key.removeprefix(directory + "/") for key in uploads
            if key.startswith(directory + "/") and "/" not in key.removeprefix(directory + "/")
        }

    monkeypatch.setattr(drive_sync, "_run_rclone", transfer)
    monkeypatch.setattr(drive_sync, "_remote_files", remote_files)
    for ctx in (base_ctx, alt_ctx):
        for child in ("train", "validation", "processors"):
            (ctx.local_dataset_dir / child).mkdir(parents=True)
        (ctx.local_dataset_dir / "manifest.json").write_text(
            json.dumps({"dataset_name": ctx.dataset_name}), encoding="utf-8"
        )
        (ctx.local_dataset_dir / "train" / "marker").write_text(ctx.dataset_name, encoding="utf-8")
        drive_sync.upload_dataset(ctx)

    base_key = "fake:job/datasets/lerobot.tar"
    alt_key = "fake:job/datasets/lerobot/trim_static/lerobot.tar"
    assert set(uploads) == {base_key, alt_key}
    for ctx in (base_ctx, alt_ctx):
        shutil.rmtree(ctx.local_dataset_dir)
        downloaded = drive_sync.download_dataset(ctx)
        assert downloaded == ctx.local_dataset_dir
        assert (downloaded / "train" / "marker").read_text(encoding="utf-8") == ctx.dataset_name

    archive = tmp_path / "mislabeled.tar"
    manifest = alt_ctx.local_dataset_dir / "manifest.json"
    manifest.write_text('{"dataset_name": "base"}', encoding="utf-8")
    with pytest.raises(ValueError, match="dataset_name"):
        drive_sync.upload_dataset(alt_ctx)
    with tarfile.open(archive, "w") as bundle:
        bundle.add(alt_ctx.local_dataset_dir, arcname=alt_ctx.dataset_name)
    uploads[alt_key] = archive.read_bytes()
    manifest.write_text('{"dataset_name": "trim_static"}', encoding="utf-8")
    with pytest.raises(ValueError, match="dataset_name"):
        drive_sync.download_dataset(alt_ctx, overwrite_local=True)
    assert (alt_ctx.local_dataset_dir / "train" / "marker").read_text(encoding="utf-8") == "trim_static"
    assert (base_ctx.local_dataset_dir / "train" / "marker").read_text(encoding="utf-8") == "base"


def test_colab_named_dataset_prepare_probe_and_training_forwarding(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    import shlex
    from docs.colab.scripts import probe_colab_training

    fetched: list[str] = []
    monkeypatch.setattr(
        colab_workflow,
        "fetch_dataset",
        lambda **kwargs: fetched.append(kwargs["dataset_name"]) or (tmp_path / "fetched"),
    )
    colab_workflow.prepare_dataset(
        work_dir=tmp_path,
        rclone_remote="gdrive:sim_dual_arm",
        robot="marvin",
        backend="tianji",
        task="paixian",
        dataset_name="paixian1126_cam2",
    )
    assert fetched == ["paixian1126_cam2"]

    ready_dir = tmp_path / "output/marvin/tianji/paixian/datasets/lerobot/paixian1126_cam2"
    ready_dir.mkdir(parents=True)
    (ready_dir / "manifest.json").write_text(json.dumps({"status": "complete"}), encoding="utf-8")
    reused = colab_workflow.prepare_dataset(
        work_dir=tmp_path,
        rclone_remote="gdrive:sim_dual_arm",
        robot="marvin",
        backend="tianji",
        task="paixian",
        dataset_name="paixian1126_cam2",
    )
    assert reused == ready_dir
    assert fetched == ["paixian1126_cam2"]

    probe_cmds: list[list[str]] = []
    probe_out = tmp_path / "output/marvin/tianji/paixian/debug/colab_probe_result.json"

    def fake_stream(args, **_kwargs):
        probe_cmds.append(list(args))
        probe_out.parent.mkdir(parents=True, exist_ok=True)
        probe_out.write_text(
            json.dumps({"recommended": {"amp_dtype": "bfloat16", "batch_size": 32, "num_workers": 4, "prefetch_factor": 2}}),
            encoding="utf-8",
        )

    monkeypatch.setattr(colab_workflow, "_stream_cmd", fake_stream)
    colab_workflow.probe_hardware(
        work_dir=tmp_path,
        robot="marvin",
        backend="tianji",
        task="paixian",
        dataset_name="paixian1126_cam2",
    )
    assert probe_cmds[0][probe_cmds[0].index("--dataset") + 1] == "paixian1126_cam2"

    scenario = tmp_path / "shared/scenarios/marvin/tianji/paixian"
    scenario.mkdir(parents=True)
    baseline = scenario / "act_training.yaml"
    baseline.write_text("training: {batch_size: 32, lr: 0.0001}\nmodes: {full: {steps: 20000}}\n", encoding="utf-8")
    (scenario / "binding.yaml").write_text("learning: {act: {training: act_training.yaml}}\n", encoding="utf-8")
    captured: list[str] = []

    class FakeProcess:
        stdout = ()

        def wait(self):
            return 0

    monkeypatch.setattr(colab_workflow, "_act_training_baseline", lambda _py, _b: baseline)
    monkeypatch.setattr(colab_workflow, "_read_base_training_config", lambda *_: {
        "amp_dtype": "bfloat16", "batch_size": 32, "num_workers": 4, "prefetch_factor": 2,
        "lr": 0.0001, "lr_backbone": 0.0001, "visual_aug_enabled": True,
        "camera_dropout_prob": 0.0, "default_steps": 20000,
    })
    monkeypatch.setattr(
        colab_workflow.subprocess,
        "Popen",
        lambda cmd, **_kw: captured.extend(shlex.split(cmd[-1].split("&& exec ", 1)[1])) or FakeProcess(),
    )
    colab_workflow.run_training(
        work_dir=tmp_path,
        robot="marvin",
        backend="tianji",
        task="paixian",
        dataset_name="paixian1126_cam2",
        tag="cam2",
        mode="full",
    )
    assert captured[captured.index("--dataset") + 1] == "paixian1126_cam2"
    assert captured[captured.index("--tag") + 1] == "cam2"

    parsed = probe_colab_training._parse_args([
        "--project-root", str(REPO_ROOT),
        "--robot", "marvin",
        "--backend", "tianji",
        "--task", "paixian",
        "--dataset", "paixian1126_cam2",
    ])
    resolved_cfg, _sel = probe_colab_training._resolve_config(parsed)
    assert resolved_cfg.data_root == (REPO_ROOT / "output/marvin/tianji/paixian/datasets/lerobot/paixian1126_cam2").resolve()
    assert resolved_cfg.selected_dataset_name == "paixian1126_cam2"
