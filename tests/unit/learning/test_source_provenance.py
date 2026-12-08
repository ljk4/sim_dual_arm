"""Exercise integrity and admission rules, not physical provenance of these fixtures."""

from __future__ import annotations

import hashlib
import json
import shutil
from pathlib import Path

import pytest

from dual_arm_learning.dataset.source_provenance import (
    SourceProvenanceError,
    verify_source_provenance,
)

PROFILE = "0" * 64
RECORDING = {"complete": True, "failure_reason": ""}
TASK = {"outcome": "succeeded", "reason": "TASK_SUCCEEDED"}
RUNTIME = {"outcome": "stopped", "reason": "TASK_SUCCEEDED"}


def _write(path: Path, value: dict) -> str:
    path.parent.mkdir(parents=True, exist_ok=True)
    raw = json.dumps(value, sort_keys=True).encode()
    path.write_bytes(raw)
    return hashlib.sha256(raw).hexdigest()


@pytest.fixture
def source(tmp_path):
    root = tmp_path / "dataset"
    receipt_path = tmp_path / "operator-reviewed-receipt.json"
    manifests, labels, entries, contents, bags = {}, {}, {}, {}, {}
    for index in (1, 2):
        attempt = f"attempt-{index}"
        attempt_dir = tmp_path / "collection" / attempt
        raw_dir, export_dir = attempt_dir / "raw", attempt_dir / "export"
        recording = raw_dir / "recording"
        recording.mkdir(parents=True)
        # Only a fake payload for exercising byte integrity, never device proof.
        mcap = b"\x89MCAP0\r\n" + bytes([index])
        bag_path = recording / "part.mcap"
        bag_path.write_bytes(mcap)
        bags[attempt] = bag_path
        contents[attempt] = hashlib.sha256(mcap).hexdigest()
        metadata = b"synthetic test fixture"
        (recording / "metadata.yaml").write_bytes(metadata)
        facts = {
            "episode_id": attempt,
            "recording": RECORDING.copy(),
            "task": TASK.copy(),
            "runtime": RUNTIME.copy(),
        }
        manifests[attempt] = {
            **facts,
            "source": "hardware",
            "control_source": "future_drag_capture",
            "test_only": False,
            "robot_profile_hash": PROFILE,
            "files": {
                "recording/part.mcap": contents[attempt],
                "recording/metadata.yaml": hashlib.sha256(metadata).hexdigest(),
            },
            "configuration": {
                "source": "hardware",
                "action_source": "future_drag_capture",
                "recipe": {"action_source": "future_drag_capture"},
                "test_only": False,
                "task_id": "sort-prism",
                "profile_hash": PROFILE,
                "configuration_source": "scenario:future_robot/lab_backend/sort-prism/teleop",
                "selection": {
                    "robot": "future_robot", "backend": "lab_backend", "mode": "scenario",
                    "role": "teleop", "task": "sort-prism", "scenario_id": "future_robot/lab_backend/sort-prism",
                },
                "run_context": {
                    "episode_id": attempt, "robot_id": "future_robot", "backend_instance_id": "fresh-instance",
                    "robot_profile_hash": PROFILE, "time_domain_id": "future-clock",
                },
                "reset_seed": index,
            },
        }
        labels[attempt] = {
            **facts, "test_only": False, "robot_profile_hash": PROFILE,
            "action_source": "future_drag_capture", "seed": index,
            "labels": [{"reference_source": "execution_feedback"}],
        }
        entries[attempt] = {
            "attempt_id": attempt, "attempt_dir": str(attempt_dir), "export_dir": str(export_dir),
            "seed": index, "frame_count": 1, "source_facts": {**facts, "quality_qualified": True},
        }
    manifest = {
        "synthetic": False,
        "status": "complete",
        "profile": {"semantic_sha256": PROFILE},
        "splits": {
            "training": {"episodes": [entries["attempt-1"]]},
            "validation": {"episodes": [entries["attempt-2"]]},
        },
    }
    parquet = {}
    for split in ("train", "validation"):
        shard = root / split / "data/000.parquet"
        shard.parent.mkdir(parents=True)
        shard.write_bytes(split.encode())
        parquet[shard.relative_to(root).as_posix()] = hashlib.sha256(shard.read_bytes()).hexdigest()
        for filename in ("info.json", "stats.json"):
            path = root / split / "meta" / filename
            parquet[path.relative_to(root).as_posix()] = _write(path, {"test_fixture": True})

    def pin(*, omit_episode=False, alter_lineage=None, version=2):
        pins = {}
        for attempt, ep in entries.items():
            pins[attempt] = {
                "runtime_manifest_sha256": _write(
                    Path(ep["attempt_dir"]) / "raw/manifest.json", manifests[attempt]
                ),
                "labels_sha256": _write(Path(ep["export_dir"]) / "labels.json", labels[attempt]),
                "lineage": {
                    "schema": "runtime-capture-v1",
                    "backend_kind": "hardware",
                    "role": "teleop",
                    "test_only": False,
                    "action_source": "future_drag_capture",
                    "reference_source": "execution_feedback",
                    "robot_profile_hash": PROFILE,
                    "episode_id": attempt,
                    "robot_id": "future_robot",
                    "backend_id": "lab_backend",
                    "task_id": "sort-prism",
                    "time_domain_id": "future-clock",
                    "seed": ep["seed"],
                    "frame_count": 1,
                    "recording": RECORDING.copy(),
                    "task": TASK.copy(),
                    "runtime": RUNTIME.copy(),
                    "mcap_sha256": [manifests[attempt]["files"]["recording/part.mcap"]],
                },
            }
        if alter_lineage is not None:
            alter_lineage(pins["attempt-1"]["lineage"])
        if omit_episode:
            pins.pop("attempt-2")
        receipt = {
            "version": version,
            "dataset_manifest_sha256": _write(root / "manifest.json", manifest),
            "episodes": pins,
            "dataset_data_sha256": parquet,
        }
        return _write(receipt_path, receipt)

    return root, manifest, receipt_path, manifests, labels, bags, contents, pin


def _verify(source, receipt_sha=None, *, audit_raw=False):
    root, manifest, path, *_ = source
    return verify_source_provenance(
        root, manifest, domain="real", attestation=path, attestation_sha256=receipt_sha,
        audit_raw=audit_raw,
    )


def test_real_attestation_binds_original_mcap_export_and_parquet(source):
    *_, contents, pin = source
    reviewed = pin()
    result = _verify(source, reviewed)
    assert _verify(source, reviewed, audit_raw=True) == result
    assert result["real_verified"] is True
    assert result["attested_episodes"] == 2
    assert result["episode_content_ids"] == {attempt: [digest] for attempt, digest in contents.items()}


def test_domain_label_and_unpinned_receipt_are_not_proof(source):
    *_, pin = source
    pin()
    with pytest.raises(SourceProvenanceError, match="pinned"):
        _verify(source)
    with pytest.raises(SourceProvenanceError, match="SHA-256 mismatch"):
        _verify(source, "f" * 64)


@pytest.mark.parametrize("marker", [True, None, "false", 0])
def test_real_rejects_synthetic_or_malformed_dataset_marker(source, marker):
    _, manifest, *_, pin = source
    manifest["synthetic"] = marker
    with pytest.raises(SourceProvenanceError, match="non-synthetic"):
        _verify(source, pin())


@pytest.mark.parametrize(
    ("where", "field", "value", "reason"),
    [
        ("raw", "source", "simulation", "hardware Runtime"),
        ("raw", "test_only", True, "test_only"),
        ("raw", "test_only", None, "test_only"),
        ("labels", "test_only", True, "test_only"),
        ("labels", "test_only", None, "test_only"),
        ("labels", "episode_id", "substituted", "episode_id differ"),
        ("labels", "action_source", "alternate", "action source differ"),
    ],
)
def test_pinned_receipt_cannot_override_bad_producer_facts(source, where, field, value, reason):
    _, _, _, originals, labels, *_, pin = source
    (originals if where == "raw" else labels)["attempt-1"][field] = value
    with pytest.raises(SourceProvenanceError, match=reason):
        _verify(source, pin(), audit_raw=True)


@pytest.mark.parametrize("changed", ["receipt", "manifest", "raw", "labels", "mcap", "parquet", "info", "stats"])
def test_hashes_detect_changes_after_operator_review(source, changed):
    root, manifest, receipt, _, _, bags, _, pin = source
    reviewed = pin()
    entry = manifest["splits"]["training"]["episodes"][0]
    files = {
        "receipt": receipt, "manifest": root / "manifest.json",
        "raw": Path(entry["attempt_dir"]) / "raw/manifest.json",
        "labels": Path(entry["export_dir"]) / "labels.json", "mcap": bags["attempt-1"],
        "parquet": root / "train/data/000.parquet",
        "info": root / "train/meta/info.json",
        "stats": root / "validation/meta/stats.json",
    }
    path = files[changed]
    path.write_bytes(path.read_bytes() + b" ")
    with pytest.raises(SourceProvenanceError, match="SHA-256 mismatch"):
        _verify(source, reviewed, audit_raw=changed in {"raw", "labels", "mcap"})


def test_receipt_must_cover_both_dataset_splits(source):
    *_, pin = source
    with pytest.raises(SourceProvenanceError, match="exact source episode set"):
        _verify(source, pin(omit_episode=True))


def test_duplicate_mcap_detected_even_with_renamed_attempt_metadata(source):
    _, _, _, raws, _, bags, contents, pin = source
    bags["attempt-2"].write_bytes(bags["attempt-1"].read_bytes())
    raws["attempt-2"]["files"]["recording/part.mcap"] = contents["attempt-1"]
    with pytest.raises(SourceProvenanceError, match="same original MCAP"):
        _verify(source, pin())


def test_legacy_sim_is_unverified_and_cannot_relabel_hardware(source):
    root, manifest, *_, pin = source
    assert verify_source_provenance(root, manifest, domain="sim") == {
        "domain": "sim", "real_verified": False, "episode_content_ids": {},
    }
    pin()
    with pytest.raises(SourceProvenanceError, match="cannot be declared sim"):
        verify_source_provenance(root, manifest, domain="sim", audit_raw=True)


def test_sim_missing_bag_retains_legacy_support(source):
    root, manifest, _, originals, _, bags, _, pin = source
    for attempt, bag in bags.items():
        originals[attempt]["source"] = "custom_simulator"
        bag.unlink()
    pin()
    assert verify_source_provenance(root, manifest, domain="sim", audit_raw=True)["episode_content_ids"] == {}


def test_real_refuses_export_symlink_outside_attempt(source, tmp_path):
    _, manifest, *_, pin = source
    receipt = pin()
    entry = manifest["splits"]["training"]["episodes"][0]
    path = Path(entry["export_dir"]) / "labels.json"
    outside = tmp_path / "copied-labels.json"
    path.rename(outside)
    path.symlink_to(outside)
    with pytest.raises(SourceProvenanceError, match="evidence escapes"):
        _verify(source, receipt, audit_raw=True)


def test_converted_only_package_admits_without_any_raw_or_export_access(source):
    root, _, *_, pin = source
    reviewed = pin()
    shutil.rmtree(root.parent / "collection")
    assert _verify(source, reviewed)["real_verified"]
    with pytest.raises(SourceProvenanceError, match="cannot read provenance evidence"):
        _verify(source, reviewed, audit_raw=True)


def test_default_does_not_rehash_mutated_original_mcap(source):
    _, _, _, _, _, bags, _, pin = source
    reviewed = pin()
    bags["attempt-1"].write_bytes(b"MCAP intentionally no longer retained intact")
    assert _verify(source, reviewed)["real_verified"]
    with pytest.raises(SourceProvenanceError, match="SHA-256 mismatch"):
        _verify(source, reviewed, audit_raw=True)


@pytest.mark.parametrize(("key", "value", "reason"), [
    ("schema", "unknown", "unknown captured lineage"),
    ("backend_kind", "simulation", "hardware Runtime"),
    ("test_only", True, "test_only"),
    ("test_only", None, "test_only"),
    ("role", "policy", "human demonstration"),
    ("role", None, "human demonstration"),
    ("reference_source", "requested_trajectory", "actual execution feedback"),
    ("robot_id", "", "captured robot_id"),
    ("time_domain_id", None, "captured time_domain_id"),
    ("episode_id", "substitute", "episode IDs differ"),
    ("seed", 999, "seed metadata differ"),
    ("frame_count", 2, "frame counts differ"),
    ("mcap_sha256", [], "lacks original MCAP"),
    ("mcap_sha256", ["a" * 64, "a" * 64], "same original MCAP"),
])
def test_portable_lineage_rejects_bad_evidence_even_if_pinned(source, key, value, reason):
    *_, pin = source
    with pytest.raises(SourceProvenanceError, match=reason):
        _verify(source, pin(alter_lineage=lambda item: item.update({key: value})))


def test_raw_audit_compares_generic_identity_metadata_and_human_role(source):
    _, _, _, originals, *_, pin = source
    originals["attempt-1"]["configuration"]["selection"]["role"] = "policy"
    with pytest.raises(SourceProvenanceError, match="Runtime role differs"):
        _verify(source, pin(), audit_raw=True)
    originals["attempt-1"]["configuration"]["selection"]["role"] = "teleop"
    originals["attempt-1"]["configuration"]["recipe"]["policy"] = {"enabled": True}
    with pytest.raises(SourceProvenanceError, match="policy control"):
        _verify(source, pin(), audit_raw=True)
    originals["attempt-1"]["configuration"]["recipe"]["policy"] = None
    originals["attempt-1"]["configuration"]["run_context"]["time_domain_id"] = "other-clock"
    with pytest.raises(SourceProvenanceError, match="Runtime time_domain_id differs"):
        _verify(source, pin(), audit_raw=True)


def test_legacy_receipt_lacks_independently_reviewed_lineage(source):
    *_, pin = source
    with pytest.raises(SourceProvenanceError, match="receipt version"):
        _verify(source, pin(version=1))


def test_raw_audit_refuses_intended_action_references(source):
    _, _, _, _, labels, *_, pin = source
    labels["attempt-1"]["labels"][0]["reference_source"] = "requested_trajectory"
    with pytest.raises(SourceProvenanceError, match="raw export actions.*actual execution feedback"):
        _verify(source, pin(), audit_raw=True)
