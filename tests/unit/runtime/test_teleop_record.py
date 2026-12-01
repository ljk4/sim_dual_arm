"""Resolve teleop budgets from their campaign while isolating output paths."""

from __future__ import annotations

from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml
from dual_arm_runtime.offline.collection import record
from dual_arm_runtime.offline.collection.campaign_ledger import CampaignError
from dual_arm_runtime.scenario_runtime import resolve_scenario_runtime
from dual_arm_runtime.teleop import record as teleop_record

ROOT = Path(__file__).resolve().parents[3]


class _Reserved(Exception):
    """End an offline preflight after the real seed reservation succeeds."""


def _capture_reservation(monkeypatch, tmp_path):
    observed = {}
    reserve = teleop_record._reserve

    def capture(ledger, config, args, output, run_id):
        observed.update(config=config, output=output, ledger=ledger.path)
        observed["attempt"] = reserve(ledger, config, args, output, run_id)
        raise _Reserved

    (tmp_path / "output").mkdir()
    monkeypatch.setenv("DATA_ROOT", str(tmp_path / "output"))
    monkeypatch.setattr(record, "check_ros_sdk", lambda *a, **k: 0)
    monkeypatch.setattr(teleop_record, "_reserve", capture)
    monkeypatch.setattr(teleop_record.shutil, "disk_usage", lambda _path: SimpleNamespace(free=10**12))
    return observed


@pytest.mark.parametrize("backend", ("mujoco", "tianji"))
@pytest.mark.parametrize(
    "task,pilot_seed,formal_seed", (("stack", 1000, 2000), ("handover", 3100, 4100))
)
@pytest.mark.parametrize("purpose", ("pilot", "formal"))
def test_scenario_uses_its_campaign_budget_and_selected_backend_paths(
    monkeypatch, tmp_path, backend, task, pilot_seed, formal_seed, purpose
):
    observed = _capture_reservation(monkeypatch, tmp_path)
    with pytest.raises(_Reserved):
        record.main(
            [
                "--project-root",
                str(ROOT),
                "teleop",
                "--shared-root",
                str(ROOT / "shared"),
                "--robot",
                "marvin",
                "--backend",
                backend,
                "--task",
                task,
                "--purpose",
                purpose,
                "--external-joy",
            ]
        )
    budget = observed["config"]["budget"]
    assert budget["pilot_seed_first"] == pilot_seed
    assert budget["formal_seed_first"] == formal_seed
    assert budget["min_free_bytes"] == 5368709120
    assert observed["attempt"].seed == (pilot_seed if purpose == "pilot" else formal_seed)
    assert observed["attempt"].mode == "teleop_gamepad"
    selected = tmp_path / "output" / "marvin" / backend / task
    assert observed["output"] == selected / "datasets/raw"
    assert observed["ledger"] == selected / "logs/collection/attempts.jsonl"
    assert (
        Path(observed["config"]["paths"]["formal_select"]).name == "formal-select.json"
        and observed["config"]["paths"]["formal_select"]
        == f"output/marvin/{backend}/{task}/datasets/raw/formal-select.json"
    )


def test_hardware_status_works_with_isolated_tianji_ledger(monkeypatch, tmp_path, capsys):
    observed = _capture_reservation(monkeypatch, tmp_path)
    with pytest.raises(_Reserved):
        record.main(
            [
                "--project-root",
                str(ROOT),
                "teleop",
                "--shared-root",
                str(ROOT / "shared"),
                "--robot",
                "marvin",
                "--backend",
                "tianji",
                "--task",
                "stack",
                "--purpose",
                "pilot",
                "--external-joy",
            ]
        )
    assert observed["ledger"].is_file()
    capsys.readouterr()
    assert record.main(
        [
            "--project-root",
            str(ROOT),
            "status",
            "--shared-root",
            str(ROOT / "shared"),
            "--robot",
            "marvin",
            "--backend",
            "tianji",
            "--task",
            "stack",
        ]
    ) == 0
    out = capsys.readouterr().out
    assert "marvin/tianji/stack" in out
    assert "teleop_gamepad 0/1" in out


@pytest.mark.parametrize(
    "arguments,message",
    (
        (["--runtime-config", "runtime.yaml"], "--campaign-config is required"),
        (["--campaign-config", "campaign.yaml"], "--runtime-config is required"),
        (
            [
                "--robot",
                "marvin",
                "--backend",
                "mujoco",
                "--task",
                "stack",
                "--campaign-config",
                "campaign.yaml",
            ],
            "cannot be combined",
        ),
    ),
)
def test_campaign_selection_errors_precede_runtime_loading(arguments, message, capsys):
    with pytest.raises(SystemExit) as error:
        record.main(["teleop", *arguments, "--purpose", "pilot", "--external-joy"])
    assert error.value.code == 2
    assert message in capsys.readouterr().err


def test_direct_config_consumes_only_the_explicit_campaign_budget(monkeypatch, tmp_path):
    selected = resolve_scenario_runtime(
        robot="marvin",
        backend="mujoco",
        task="stack",
        role="teleop",
        project_root=ROOT,
        shared_root=ROOT / "shared",
    )
    document = selected.document
    for field in ("control_constraints", "follower_config"):
        document[field] = str((selected.base_dir / document[field]).resolve())
    document["teleop"]["config"] = str((selected.base_dir / document["teleop"]["config"]).resolve())
    runtime = tmp_path / "runtime.yaml"
    runtime.write_text(yaml.safe_dump(document), encoding="utf-8")
    campaign = tmp_path / "explicit-campaign.yaml"
    budget = {"pilot_seed_first": 71, "formal_seed_first": 91, "min_free_bytes": 12345}
    campaign.write_text(
        yaml.safe_dump(
            {
                "budget": budget,
                "paths": {"ledger": "/unused/ledger.jsonl", "formal_select": "/unused/formal.json"},
            }
        ),
        encoding="utf-8",
    )
    observed = _capture_reservation(monkeypatch, tmp_path)
    with pytest.raises(_Reserved):
        record.main(
            [
                "--project-root",
                str(ROOT),
                "teleop",
                "--runtime-config",
                str(runtime),
                "--campaign-config",
                str(campaign),
                "--purpose",
                "pilot",
                "--external-joy",
            ]
        )
    assert observed["config"]["budget"] == budget
    assert observed["attempt"].seed == 71
    direct = tmp_path / "output/_direct"
    assert observed["output"] == direct / "datasets/raw"
    assert observed["ledger"] == direct / "logs/collection/attempts.jsonl"


def test_missing_campaign_budget_file_has_no_default_fallback(tmp_path):
    with pytest.raises(CampaignError, match="cannot read campaign config"):
        record._scenario_campaign_config(
            tmp_path / "missing.yaml", robot=None, backend=None, task=None, source="teleop"
        )
