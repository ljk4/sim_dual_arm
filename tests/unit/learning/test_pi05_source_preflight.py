"""Read-only Pi05 source compatibility and CLI admission tests."""

from pathlib import Path
from unittest.mock import Mock

import pytest
from robot_contracts.profiles import load_profile

from dual_arm_learning import cli, pi05_training as pi05
from dual_arm_learning.dataset import source_provenance as origins
from dual_arm_learning.training.support import TrainingError

ROOT = Path(__file__).resolve().parents[3]
SCENE = ROOT / "shared/scenarios/marvin/mujoco/stack"
PROFILE = SCENE / "profiles/robot/profile.json"


@pytest.fixture
def audit_inputs(tmp_path, monkeypatch):
    config = pi05.load_pi05_training_config(SCENE / "configs/learning/pi05_training.yaml", ROOT)
    source = config.sources["sim"]
    a = source.model_copy(update={"root": tmp_path / "source-a"})
    b = source.model_copy(update={"root": tmp_path / "source-b"})
    config = config.model_copy(update={"sources": {"a": a, "b": b}})
    recipe = pi05.load_dataset_config(source.dataset, ROOT)
    profile = load_profile(PROFILE, ROOT / "shared/common/interfaces/schemas")
    manifests = {}
    for name, item in config.sources.items():
        manifests[item.root] = {
            "synthetic": False,
            "profile": {
                "profile_id": profile.profile_id,
                "semantic_sha256": profile.digest,
                "interface_digest": profile.interface_digest,
                "joint_names": profile.joint_names,
                "camera_names": profile.camera_names,
            },
            "splits": {
                split: {
                    "episodes": [{
                        "attempt_id": f"{name}-{split}",
                        "source_facts": {"episode_id": f"{name}-raw-{split}"},
                    }]
                }
                for split in ("training", "validation")
            },
        }
    monkeypatch.setattr(pi05, "load_dataset_config", lambda *_: recipe)
    monkeypatch.setattr(pi05, "verify_source_identity", lambda _recipe, root, **_: manifests[root])
    offline_loader = Mock(side_effect=AssertionError("preflight must not load rows or train"))
    monkeypatch.setattr(pi05, "load_local_dataset", offline_loader)
    return config, manifests, profile, offline_loader


def test_preflight_uses_ordered_interface_without_loading_dataset_images(audit_inputs):
    config, _, profile, offline_loader = audit_inputs
    report = pi05.preflight_pi05_sources(config)
    assert report["training_started"] is False and report["split_overlap"] == 0
    assert len(report["sources"]) == 2
    for source in report["sources"]:
        assert source["interface_digest"] == profile.interface_digest
        assert source["joint_axes"] == [[axis.name, axis.unit] for axis in profile.joints]
        assert source["camera_order"] == list(profile.camera_names)
        assert source["camera_size"] == [640, 480] and source["fps"] == 30
    offline_loader.assert_not_called()


@pytest.mark.parametrize("field", ["camera_names", "joint_names", "interface_digest"])
def test_preflight_rejects_order_or_interface_mismatch(audit_inputs, field):
    config, manifests, _, _ = audit_inputs
    profile = manifests[config.sources["b"].root]["profile"]
    profile[field] = profile[field][::-1]
    with pytest.raises(TrainingError, match="ordered cameras"):
        pi05.preflight_pi05_sources(config)


def test_preflight_rejects_attested_copy_even_with_distinct_ids(audit_inputs, monkeypatch):
    config, manifests, _, _ = audit_inputs

    def provenance(root, _manifest, **_kwargs):
        split = "training" if root == config.sources["a"].root else "validation"
        attempt = manifests[root]["splits"][split]["episodes"][0]["attempt_id"]
        return {"episode_content_ids": {attempt: ["a" * 64]}}

    monkeypatch.setattr(origins, "verify_source_provenance", provenance)
    with pytest.raises(TrainingError, match="overlap across mixed"):
        pi05.preflight_pi05_sources(config)


@pytest.mark.parametrize("audit_raw", [False, True])
def test_preflight_cli_returns_before_training(monkeypatch, capsys, audit_raw):
    monkeypatch.setattr(pi05, "train_pi05", Mock(side_effect=AssertionError("training called")))
    preflight = Mock(return_value={"training_started": False})
    monkeypatch.setattr(pi05, "preflight_pi05_sources", preflight)
    argv = [
        "--project-root", str(ROOT), "train", "--config",
        str(SCENE / "configs/learning/pi05_training.yaml"),
        "--policy-family", "pi05", "--preflight-only",
    ]
    if audit_raw:
        argv.append("--audit-raw-recordings")
    assert cli.main(argv) == 0
    assert preflight.call_args.kwargs == {"allow_synthetic": False, "audit_raw": audit_raw}
    assert '"training_started": false' in capsys.readouterr().out


def test_training_cli_rejects_raw_audit_without_preflight(monkeypatch, capsys):
    monkeypatch.setattr(pi05, "train_pi05", Mock(side_effect=AssertionError("training called")))
    assert cli.main([
        "--project-root", str(ROOT), "train", "--config",
        str(SCENE / "configs/learning/pi05_training.yaml"),
        "--policy-family", "pi05", "--audit-raw-recordings",
    ]) != 0
    assert "requires Pi05 --preflight-only" in capsys.readouterr().err
