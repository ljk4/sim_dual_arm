"""Verify operator-attested Real inputs offline, without trusting domain labels."""

from __future__ import annotations

import hashlib
import json
import re
from pathlib import Path
from typing import Any, Literal

from robot_contracts.io import sha256_file

_SHA = re.compile(r"[0-9a-f]{64}")
_MCAP = b"\x89MCAP0\r\n"


class SourceProvenanceError(ValueError):
    """The source does not prove its claimed provenance."""


def _object(value: object, where: str) -> dict:
    if not isinstance(value, dict):
        raise SourceProvenanceError(f"{where}: expected an object")
    return value


def _text(value: object, where: str) -> str:
    if not isinstance(value, str) or not value.strip():
        raise SourceProvenanceError(f"{where}: expected a nonempty string")
    return value


def _sha(value: object, where: str) -> str:
    if not isinstance(value, str) or not _SHA.fullmatch(value):
        raise SourceProvenanceError(f"{where}: expected a lowercase SHA-256 digest")
    return value


def _no_duplicates(pairs: list[tuple[str, Any]]) -> dict:
    result = dict(pairs)
    if len(result) != len(pairs):
        raise SourceProvenanceError("duplicate JSON keys in provenance evidence")
    return result


def _load(path: Path, *, digest: str | None = None) -> dict:
    try:
        content = path.read_bytes()
        if digest is not None and hashlib.sha256(content).hexdigest() != digest:
            raise SourceProvenanceError(f"{path}: SHA-256 mismatch")
        return _object(json.loads(content, object_pairs_hook=_no_duplicates), str(path))
    except (OSError, UnicodeError, json.JSONDecodeError) as error:
        raise SourceProvenanceError(f"{path}: cannot read provenance evidence") from error


def _file_digest(path: Path, expected: object) -> str:
    digest = _sha(expected, str(path))
    try:
        actual = sha256_file(path)
    except OSError as error:
        raise SourceProvenanceError(f"{path}: cannot read provenance evidence") from error
    if actual != digest:
        raise SourceProvenanceError(f"{path}: SHA-256 mismatch")
    return digest


def _inside(root: Path, path: Path) -> Path:
    if not path.resolve().is_relative_to(root.resolve()):
        raise SourceProvenanceError(f"{path}: evidence escapes {root}")
    return path


def _episodes(manifest: dict) -> dict[str, dict]:
    episodes = {}
    splits = _object(manifest.get("splits"), "dataset splits")
    for name in ("training", "validation"):
        entries = _object(splits.get(name), name).get("episodes")
        if not isinstance(entries, list) or not entries:
            raise SourceProvenanceError(f"{name}: expected a nonempty episode list")
        for entry in entries:
            episode = _object(entry, name)
            attempt = _text(episode.get("attempt_id"), "episode attempt_id")
            if attempt in episodes:
                raise SourceProvenanceError(f"duplicate source attempt {attempt}")
            episodes[attempt] = episode
    return episodes


def _recording_content_ids(raw_dir: Path, raw: dict) -> list[str]:
    if raw.get("recording") != {"complete": True, "failure_reason": ""}:
        raise SourceProvenanceError("original Runtime recording is incomplete")
    files = _object(raw.get("files"), "Runtime recording file digests")
    mcaps = []
    for name, digest in files.items():
        part = Path(name)
        if (
            part.is_absolute() or ".." in part.parts or len(part.parts) < 2
            or part.parts[0] != "recording" or part.as_posix() != name
        ):
            raise SourceProvenanceError(f"{name!r}: invalid Runtime recording relative path")
        path = _inside(raw_dir / "recording", raw_dir / part)
        if (raw_dir / "recording").is_symlink():
            raise SourceProvenanceError("Runtime recording directory must not be a symlink")
        digest = _file_digest(path, digest)
        if path.suffix == ".mcap":
            try:
                with path.open("rb") as stream:
                    if stream.read(len(_MCAP)) != _MCAP:
                        raise SourceProvenanceError(f"{path}: invalid MCAP header")
            except OSError as error:
                raise SourceProvenanceError(f"{path}: cannot read MCAP") from error
            mcaps.append(digest)
    if not mcaps or "recording/metadata.yaml" not in files:
        raise SourceProvenanceError("original Runtime recording lacks MCAP or bag metadata")
    return sorted(mcaps)


def _integer(value: object, where: str, minimum: int = 0) -> int:
    if type(value) is not int or value < minimum:
        raise SourceProvenanceError(f"{where}: expected an integer >= {minimum}")
    return value


def _verify_lineage(lineage: dict, episode: dict, profile: str) -> list[str]:
    """Check the reviewed receipt facts against the converted episode manifest."""
    if lineage.get("schema") != "runtime-capture-v1":
        raise SourceProvenanceError("unknown captured lineage contract")
    if lineage.get("backend_kind") != "hardware":
        raise SourceProvenanceError("not a hardware Runtime source")
    if lineage.get("role") != "teleop":
        raise SourceProvenanceError("Real requires reviewed human demonstration role")
    if lineage.get("test_only") is not False:
        raise SourceProvenanceError("Real requires explicit test_only=false in captured lineage")
    keys = ("robot_id", "backend_id", "task_id", "time_domain_id")
    identities = {key: _text(lineage.get(key), f"captured {key}") for key in keys}
    action_source = _text(lineage.get("action_source"), "captured action_source")
    reference_source = lineage.get("reference_source")
    if reference_source != "execution_feedback":
        raise SourceProvenanceError("captured actions must come from actual execution feedback")
    facts = _object(episode.get("source_facts"), "dataset source facts")
    repeated = {
        "action_source": action_source, "reference_source": reference_source, "backend_kind": "hardware",
        "role": "teleop", **identities,
    }
    for key, expected in repeated.items():
        if key in facts and facts[key] != expected:
            raise SourceProvenanceError(f"captured and dataset {key} facts differ")
    if "test_only" in facts and facts["test_only"] is not False:
        raise SourceProvenanceError("captured and dataset test_only facts differ")
    if _text(lineage.get("episode_id"), "captured episode_id") != facts.get("episode_id"):
        raise SourceProvenanceError("captured and dataset episode IDs differ")
    if lineage.get("robot_profile_hash") != profile:
        raise SourceProvenanceError("captured and dataset profile hashes differ")
    if _integer(lineage.get("seed"), "captured seed") != _integer(episode.get("seed"), "dataset seed"):
        raise SourceProvenanceError("captured and dataset seed metadata differ")
    if _integer(lineage.get("frame_count"), "captured label frame count", 1) != _integer(
        episode.get("frame_count"), "dataset frame count", 1
    ):
        raise SourceProvenanceError("captured and converted frame counts differ")
    for key in ("recording", "task", "runtime"):
        if lineage.get(key) != facts.get(key):
            raise SourceProvenanceError(f"captured and dataset {key} facts differ")
    recording = _object(lineage.get("recording"), "captured recording")
    runtime = _object(lineage.get("runtime"), "captured runtime")
    if (
        facts.get("quality_qualified") is not True
        or recording.get("complete") is not True or recording.get("failure_reason") != ""
        or lineage.get("task") != {"outcome": "succeeded", "reason": "TASK_SUCCEEDED"}
        or runtime.get("outcome") not in ("stopped", "completed")
        or runtime.get("reason") != "TASK_SUCCEEDED"
    ):
        raise SourceProvenanceError("Real recording is not complete, successful and quality-qualified")
    digests = lineage.get("mcap_sha256")
    if not isinstance(digests, list) or not digests:
        raise SourceProvenanceError("hardware lineage lacks original MCAP digests")
    return sorted(_sha(value, "captured MCAP digest") for value in digests)


def _audit_capture(episode: dict, pins: dict, lineage: dict, expected_ids: list[str]) -> None:
    """Recheck the original recordings on explicit request only."""
    attempt_dir = Path(_text(episode.get("attempt_dir"), "dataset attempt_dir"))
    export_dir = Path(_text(episode.get("export_dir"), "dataset export_dir"))
    if not attempt_dir.is_absolute() or not export_dir.is_absolute():
        raise SourceProvenanceError("original attempt/export directories must be absolute for raw audit")
    raw_dir = _inside(attempt_dir, attempt_dir / "raw")
    raw = _load(
        _inside(raw_dir, raw_dir / "manifest.json"),
        digest=_sha(pins.get("runtime_manifest_sha256"), "receipt Runtime manifest digest"),
    )
    labels = _load(
        _inside(attempt_dir, export_dir / "labels.json"),
        digest=_sha(pins.get("labels_sha256"), "receipt export labels digest"),
    )
    config = _object(raw.get("configuration"), "Runtime configuration")
    recipe = _object(config.get("recipe"), "Runtime recipe")
    context = _object(config.get("run_context"), "Runtime context")
    selection = config.get("selection")
    if selection is None:
        selection = {}
    selection = _object(selection, "Runtime selection")
    _text(context.get("backend_instance_id"), "Runtime context backend_instance_id")
    for key, value in {
        "robot_id": context.get("robot_id"),
        "backend_id": selection.get("backend", config.get("backend_id")),
        "role": selection.get("role", config.get("capture_role")),
        "task_id": config.get("task_id"),
        "time_domain_id": context.get("time_domain_id"),
    }.items():
        if value != lineage[key]:
            raise SourceProvenanceError(f"raw Runtime {key} differs from captured lineage")
    for key, evidence in (
        ("robot_id", selection.get("robot")), ("task_id", selection.get("task")),
        ("backend_id", config.get("backend_id")),
    ):
        if evidence is not None and evidence != lineage[key]:
            raise SourceProvenanceError(f"raw Runtime repeated {key} differs from captured lineage")
    if raw.get("source") != "hardware" or config.get("source") != "hardware":
        raise SourceProvenanceError("original is not a hardware Runtime source")
    if any(document.get("test_only") is not False for document in (raw, config, labels)):
        raise SourceProvenanceError("raw Runtime and export must have explicit test_only=false")
    if recipe.get("policy") is not None:
        raise SourceProvenanceError("recorded policy control does not qualify as human demonstration")
    use_action_source = lineage["action_source"]
    if any(document.get("action_source") != use_action_source for document in (config, recipe, labels)):
        raise SourceProvenanceError("raw Runtime and export action source differ from captured lineage")
    if "control_source" in raw and raw["control_source"] != use_action_source:
        raise SourceProvenanceError("raw Runtime control source differs from captured lineage")
    for key in ("episode_id", "robot_profile_hash"):
        if any(document.get(key) != lineage[key] for document in (raw, context, labels)):
            raise SourceProvenanceError(f"raw Runtime and export {key} differ from captured lineage")
    if config.get("profile_hash") != lineage["robot_profile_hash"]:
        raise SourceProvenanceError("raw Runtime snapshot profile differs from captured lineage")
    if any(_integer(value, "raw/export seed") != lineage["seed"] for value in (
        config.get("reset_seed"), labels.get("seed"),
    )):
        raise SourceProvenanceError("raw Runtime and export seed differ from captured lineage")
    for key in ("recording", "task", "runtime"):
        if raw.get(key) != lineage[key] or labels.get(key) != lineage[key]:
            raise SourceProvenanceError(f"raw Runtime and export {key} facts differ from captured lineage")
    rows = labels.get("labels")
    if not isinstance(rows, list) or len(rows) != lineage["frame_count"] or any(
        not isinstance(row, dict) for row in rows
    ):
        raise SourceProvenanceError("raw export labels do not match captured label structure or count")
    if any(row.get("reference_source") != lineage["reference_source"] for row in rows):
        raise SourceProvenanceError("raw export actions must come from actual execution feedback")
    if _recording_content_ids(raw_dir, raw) != expected_ids:
        raise SourceProvenanceError("raw Runtime MCAP digests differ from captured lineage")


def _dataset_digests(root: Path, expected: dict) -> None:
    actual = {}
    for name in ("train", "validation"):
        split = _inside(root, root / name)
        paths = sorted(split.rglob("*.parquet"))
        if not any(path.is_relative_to(split / "data") for path in paths):
            raise SourceProvenanceError(f"{name}: missing training-format Parquet shards")
        paths.extend(split / item for item in ("meta/info.json", "meta/stats.json"))
        for path in paths:
            actual[path.relative_to(root).as_posix()] = _inside(root, path)
    if set(expected) != set(actual):
        raise SourceProvenanceError("receipt does not cover the exact dataset Parquet and info/stats file set")
    for relative, path in actual.items():
        _file_digest(path, expected[relative])


def _sim_provenance(manifest: dict, *, audit_raw: bool) -> dict:
    content_ids = {}
    for attempt, episode in _episodes(manifest).items():
        facts = _object(episode.get("source_facts"), "dataset source facts")
        if facts.get("backend_kind") == "hardware" or episode.get("source_domain") == "real":
            raise SourceProvenanceError("hardware source cannot be declared sim")
        if not audit_raw:
            continue
        attempt_dir = episode.get("attempt_dir")
        if not isinstance(attempt_dir, str) or not Path(attempt_dir).is_absolute():
            continue
        raw_dir = Path(attempt_dir) / "raw"
        path = raw_dir / "manifest.json"
        if path.is_file():
            raw = _load(_inside(raw_dir, path))
            if raw.get("source") == "hardware":
                raise SourceProvenanceError("hardware Runtime source cannot be declared sim")
            files = raw.get("files")
            # Legacy Sim archives may have no original recordings. Report no
            # content IDs rather than inferring hardware provenance.
            if (
                isinstance(files, dict)
                and any(name.endswith(".mcap") for name in files)
                and all(
                    Path(name).parts[:1] == ("recording",)
                    and ".." not in Path(name).parts
                    and _inside(raw_dir, raw_dir / name).is_file()
                    for name in files
                )
            ):
                content_ids[attempt] = _recording_content_ids(raw_dir, raw)
    return {"domain": "sim", "real_verified": False, "episode_content_ids": content_ids}


def verify_source_provenance(
    root: Path,
    manifest: dict,
    *,
    domain: Literal["sim", "real"],
    attestation: Path | None = None,
    attestation_sha256: str | None = None,
    audit_raw: bool = False,
) -> dict:
    """Verify the pinned converted source, optionally re-auditing original files.

    Version 2 binds the exact converted manifest and Parquet plus split
    info/stats bytes. Each attempt includes original Runtime manifest and label
    digests, and the independently reviewed runtime-capture-v1 lineage (source
    kind, explicit test marker, identity, human role, action and execution-reference sources, frame count, status and
    MCAP digests). A trusted operator pins the reviewed receipt; it is not a
    hardware signature. Normal admission never opens historical raw/export
    paths. Set audit_raw=True to additionally verify local originals.
    """
    if domain == "sim":
        if attestation is not None or attestation_sha256 is not None:
            raise SourceProvenanceError("simulation must not use a Real attestation")
        return _sim_provenance(manifest, audit_raw=audit_raw)
    if domain != "real":
        raise SourceProvenanceError(f"unknown source domain {domain}")
    if manifest.get("synthetic") is not False or manifest.get("status") != "complete":
        raise SourceProvenanceError("Real source must be complete and explicitly non-synthetic")
    if manifest.get("derived") or manifest.get("transforms"):
        raise SourceProvenanceError("derived dataset cannot reuse original Real v2 provenance")
    if attestation is None or attestation_sha256 is None:
        raise SourceProvenanceError("Real source requires an independently pinned provenance receipt")
    receipt_sha = _sha(attestation_sha256, "provenance receipt pin")
    receipt = _load(attestation, digest=receipt_sha)
    if type(receipt.get("version")) is not int or receipt["version"] != 2:
        raise SourceProvenanceError("unsupported provenance receipt version; requires reviewed v2 lineage")
    manifest_sha = _sha(receipt.get("dataset_manifest_sha256"), "receipt dataset manifest digest")
    if _load(_inside(root, root / "manifest.json"), digest=manifest_sha) != manifest:
        raise SourceProvenanceError("parsed dataset differs from the attested manifest")
    profile = _sha(_object(manifest.get("profile"), "profile").get("semantic_sha256"), "profile digest")
    episodes = _episodes(manifest)
    attested = _object(receipt.get("episodes"), "receipt episodes")
    if set(attested) != set(episodes):
        raise SourceProvenanceError("receipt does not cover the exact source episode set")
    content_ids, used = {}, set()
    for attempt, episode in episodes.items():
        pins = _object(attested[attempt], f"receipt episode {attempt}")
        _sha(pins.get("runtime_manifest_sha256"), "receipt Runtime manifest digest")
        _sha(pins.get("labels_sha256"), "receipt export labels digest")
        lineage = _object(pins.get("lineage"), "receipt hardware lineage")
        digests = _verify_lineage(lineage, episode, profile)
        if len(set(digests)) != len(digests) or used.intersection(digests):
            raise SourceProvenanceError("the same original MCAP appears more than once")
        if audit_raw:
            _audit_capture(episode, pins, lineage, digests)
        used.update(digests)
        content_ids[attempt] = digests
    _dataset_digests(root, _object(receipt.get("dataset_data_sha256"), "receipt dataset file digests"))
    return {
        "domain": "real", "real_verified": True,
        "attestation_sha256": receipt_sha, "dataset_manifest_sha256": manifest_sha,
        "attested_episodes": len(episodes), "episode_content_ids": content_ids,
    }
