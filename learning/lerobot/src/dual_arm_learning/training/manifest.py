"""Dataset-manifest admission checks for ACT training."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

from pydantic import ValidationError
from robot_contracts.project_paths import dataset_name
from robot_dataset_io.errors import ExportError

from ..config import PNG_SHA, DatasetConfig, TrainingConfig
from ..dataset.common import canonical_hash, file_sha256
from ..dataset.sample_filter import SampleFilterMask, build_filter_mask
from ..dataset.split import recording_split
from ..dataset.transforms import effective_contract, structural, transform_configs
from .support import DatasetAudit, TrainingError


def _load_json(path: Path) -> dict[str, Any]:
    try:
        value = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as error:
        raise TrainingError(f"{path}: cannot read JSON: {error}") from error
    if not isinstance(value, dict):
        raise TrainingError(f"{path}: expected an object")
    return value


def _episode_indices(split: dict[str, Any]) -> list[int]:
    episodes = split.get("episodes")
    if not isinstance(episodes, list):
        raise TrainingError("manifest split episodes must be an array")
    result: list[int] = []
    for entry in episodes:
        if not isinstance(entry, dict):
            raise TrainingError("manifest episode must be an object")
        index = entry.get("global_success_index")
        if type(index) is not int or index < 0:
            raise TrainingError("manifest episode global_success_index must be a non-negative integer")
        result.append(index)
    return result


def _load_manifest(
    config: TrainingConfig, allow_synthetic: bool, require_full: bool | None
) -> tuple[Path, dict[str, Any], bool]:
    manifest_path = config.data_root / config.manifest_name
    manifest = _load_json(manifest_path)
    if manifest.get("status") != "complete":
        raise TrainingError(f"{manifest_path}: dataset manifest is not complete")
    synthetic = bool(manifest.get("synthetic"))
    if synthetic and (not allow_synthetic or require_full):
        raise TrainingError("refusing synthetic data for the requested training mode")
    return manifest_path, manifest, synthetic


def _is_digest(value: object) -> bool:
    return isinstance(value, str) and PNG_SHA.fullmatch(value) is not None


def effective_dataset(dataset: DatasetConfig, manifest: dict[str, Any]) -> DatasetConfig:
    """Replay the declared transform contract, without reopening source files."""
    reports = manifest.get("transforms")
    apply_validation = manifest.get("apply_transforms_to_validation")
    if not isinstance(reports, list) or type(apply_validation) is not bool:
        raise TrainingError("manifest has unsupported dataset transforms")
    if reports:
        contract = manifest.get("input_contract")
        if contract != {
            "cameras": list(dataset.camera_names), "fps": dataset.fps,
            "action_lead_ns": dataset.action_lead_ns,
        } or manifest.get("derived") is not True:
            raise TrainingError("manifest transform input contract differs from the recipe")
        try:
            steps = transform_configs([item["config"] for item in reports])
            dataset = effective_contract(dataset, steps)
            for label in ("training", "validation"):
                previous = None
                for item, step in zip(reports, steps, strict=True):
                    stats = item["splits"][label]
                    flag = label == "training" or apply_validation or structural(step)
                    before = stats["frames_before"]
                    after = stats["frames_after"]
                    anchors = stats["anchors_reinserted"]
                    if (
                        stats.get("applied") is not flag
                        or any(type(value) is not int for value in (before, after, anchors))
                        or not 0 < after <= before or not 0 <= anchors <= after
                        or (previous is not None and before != previous)
                        or (not flag and (before != after or anchors))
                    ):
                        raise ValueError("transform statistics contradict the execution policy")
                    previous = after
                if previous != manifest["splits"][label]["frame_count"]:
                    raise ValueError("final transform frame count differs from split")
        except (ExportError, ValidationError, KeyError, TypeError, ValueError) as error:
            raise TrainingError(f"manifest has invalid dataset transforms: {error}") from error
    if (manifest.get("cameras"), manifest.get("fps"), manifest.get("action_lead_ns")) != (
        list(dataset.camera_names), dataset.fps, dataset.action_lead_ns
    ):
        raise TrainingError("manifest source frequency, action lead or ordered cameras differs from recipe")
    return dataset


def _manifest_splits(
    manifest: dict[str, Any], expected_name: str | None
) -> tuple[dict[str, Any], dict[str, Any], list[int], list[int]]:
    name = manifest.get("dataset_name")
    if not isinstance(name, str):
        raise TrainingError("manifest.dataset_name must be a named slot")
    try:
        dataset_name(name)
    except ValueError as error:
        raise TrainingError(str(error)) from error
    if expected_name is not None and name != expected_name:
        raise TrainingError(f"manifest.dataset_name {name!r} does not match {expected_name!r}")
    sources = manifest.get("sources")
    if not isinstance(sources, list) or not sources or any(
        not isinstance(source, dict)
        or not isinstance(source.get("select"), str)
        or not source["select"].strip()
        or not _is_digest(source.get("sha256"))
        for source in sources
    ):
        raise TrainingError("manifest.sources is missing source lineage")
    if not _is_digest(manifest.get("config_sha256")):
        raise TrainingError("manifest.config_sha256 must be a SHA-256 digest")
    expected = manifest.get("expected")
    if not isinstance(expected, dict):
        raise TrainingError("manifest.expected must be an object")
    percent = expected.get("validation_percent")
    seed = manifest.get("split_seed")
    pins = manifest.get("pinned_validation_ids")
    if type(percent) not in (int, float) or not 0 < percent < 100:
        raise TrainingError("manifest validation_percent must be between 0 and 100")
    if type(seed) is not int or seed < 0:
        raise TrainingError("manifest.split_seed must be a non-negative integer")
    if not isinstance(pins, list) or any(not isinstance(pin, str) or not pin.strip() for pin in pins):
        raise TrainingError("manifest.pinned_validation_ids must contain recording IDs")

    splits = manifest.get("splits")
    if not isinstance(splits, dict):
        raise TrainingError("manifest.splits must be an object")
    indices = {}
    identities = {}
    for label, directory in (("training", "train"), ("validation", "validation")):
        split = splits.get(label)
        if not isinstance(split, dict) or split.get("root") != directory:
            raise TrainingError("manifest must have independent train and validation splits")
        indices[label] = _episode_indices(split)
        count = len(indices[label])
        recorded_counts = (split.get("episode_count"), expected.get(f"{label}_episodes"))
        if not count or any(type(value) is not int or value != count for value in recorded_counts):
            raise TrainingError(f"{label} episode count disagrees with manifest or split is empty")
        ids = set()
        for episode in split["episodes"]:
            if "derived" in manifest:
                source_index = episode.get("source_index")
                if (
                    type(source_index) is not int or not 0 <= source_index < len(sources)
                    or episode.get("source_domain") not in ("sim", "real")
                    or episode["source_domain"] != sources[source_index].get("source_domain")
                ):
                    raise TrainingError(f"{label}: episode source_domain differs from its source")
            facts = episode.get("source_facts")
            identity = facts.get("episode_id") if isinstance(facts, dict) else None
            if not isinstance(identity, str) or not identity.strip() or identity in ids:
                raise TrainingError(f"{label}: absent or duplicate original episode_id")
            ids.add(identity)
        identities[label] = ids
    train_indices, validation_indices = indices["training"], indices["validation"]
    all_indices = train_indices + validation_indices
    if len(set(all_indices)) != len(all_indices) or identities["training"] & identities["validation"]:
        raise TrainingError("training and validation splits overlap or contain duplicate indices")
    total = expected.get("formal_episodes")
    if type(total) is not int or total != len(all_indices):
        raise TrainingError("manifest total episode count differs from recorded partitions")
    cap = manifest.get("max_episodes")
    if cap is not None and (type(cap) is not int or cap < total or manifest.get("derived") is not True):
        raise TrainingError("manifest episode count or derivation conflicts with max_episodes")
    try:
        assigned = recording_split(
            identities["training"] | identities["validation"], split_seed=seed,
            validation_percent=percent, pinned_validation_ids=pins,
        )
    except ExportError as error:
        raise TrainingError(str(error)) from error
    if identities["validation"] != assigned:
        raise TrainingError("validation assignments conflict with hashed or pinned original episode IDs")
    return splits["training"], splits["validation"], train_indices, validation_indices


def _verify_profile(dataset: DatasetConfig, manifest: dict[str, Any]) -> None:
    profile_document = _load_json(dataset.profile_path)
    profile = manifest.get("profile")
    if not isinstance(profile, dict) or profile.get("semantic_sha256") != canonical_hash(
        profile_document
    ):
        raise TrainingError("manifest profile hash does not match the configured learning profile")
    if profile.get("profile_id") != profile_document.get("profile_id"):
        raise TrainingError("manifest profile id does not match")
    lerobot = manifest.get("lerobot", {})
    if lerobot.get("source_revision") != dataset.lerobot_source_revision:
        raise TrainingError("manifest LeRobot revision does not match the pinned source")
    declared_archive = dataset.lerobot_source_archive_sha256
    if declared_archive and lerobot.get("source_archive_sha256") != declared_archive:
        raise TrainingError("manifest LeRobot source archive does not match")


def _verify_processors(manifest: dict[str, Any]) -> None:
    processors = manifest.get("processors")
    if not isinstance(processors, dict) or processors.get("training_stats_only") is not True:
        raise TrainingError("manifest does not prove train-only processor statistics")


def _verify_split_metadata(
    config: TrainingConfig, root: Path, split_name: str, split: dict[str, Any]
) -> None:
    split_root = root / str(split.get("root", ""))
    if not split_root.is_dir():
        raise TrainingError(f"{split_name} dataset root is missing: {split_root}")
    info = _load_json(split_root / "meta/info.json")
    if info.get("total_episodes") != split.get("episode_count"):
        raise TrainingError(f"{split_name} meta total_episodes disagrees with manifest")
    features = info.get("features")
    if not isinstance(features, dict):
        raise TrainingError(f"{split_name} meta features are missing")
    expected_images = {
        f"observation.images.{camera}" for camera in config.dataset.camera_names
    }
    if {key for key in features if key.startswith("observation.images.")} != expected_images:
        raise TrainingError(f"{split_name} camera features disagree with manifest")
    for key in expected_images:
        if features[key].get("dtype") != "image" or features[key].get("shape") != [
            config.dataset.camera_height, config.dataset.camera_width, 3
        ]:
            raise TrainingError(f"{split_name} is missing the expected lossless image shape for {key}")
    if ("fps" in info or "source_domain" in features) and info.get("fps") != config.dataset.fps:
        raise TrainingError(f"{split_name} frequency disagrees with manifest")
    if features.get("action", {}).get("shape") != [config.dataset.state_dim]:
        raise TrainingError(f"{split_name} action shape is not {config.dataset.state_dim}")
    if features.get("observation.state", {}).get("shape") != [config.dataset.state_dim]:
        raise TrainingError(
            f"{split_name} observation.state shape is not {config.dataset.state_dim}"
        )
    if not (split_root / "meta/stats.json").is_file():
        raise TrainingError(f"{split_name} meta/stats.json is missing")


def _verify_episode_facts(split_name: str, episode: dict[str, Any]) -> None:
    facts = episode.get("source_facts")
    if not isinstance(facts, dict):
        raise TrainingError(f"{split_name} episode has no source task/runtime facts")
    if (
        facts.get("task", {}).get("outcome") != "succeeded"
        or facts.get("task", {}).get("reason") != "TASK_SUCCEEDED"
    ):
        raise TrainingError(f"{split_name} source task did not succeed")
    if (
        facts.get("runtime", {}).get("outcome") not in {"stopped", "completed"}
        or facts.get("runtime", {}).get("reason") != "TASK_SUCCEEDED"
    ):
        raise TrainingError(f"{split_name} source runtime did not stop successfully")
    if facts.get("recording", {}).get("complete") is not True:
        raise TrainingError(f"{split_name} source recording is incomplete")
    if facts.get("quality_qualified") is not True:
        raise TrainingError(f"{split_name} source quality is not qualified")


def _verify_split_episodes(split_name: str, split: dict[str, Any]) -> None:
    for episode in split.get("episodes", []):
        if not isinstance(episode, dict):
            raise TrainingError(f"{split_name} episode entry is not an object")
        _verify_episode_facts(split_name, episode)


def _verify_full_lengths(
    config: TrainingConfig,
    require_full: bool | None,
    training: dict[str, Any],
    validation: dict[str, Any],
) -> None:
    if not (require_full or (require_full is None and config.mode == "full")):
        return
    for split_name, split in (("training", training), ("validation", validation)):
        for episode in split.get("episodes", []):
            if int(episode.get("frame_count", 0)) < config.dataset.chunk_size:
                raise TrainingError(
                    f"full training refuses {split_name} episode shorter than one action chunk"
                )


def _audit(
    *,
    root: Path,
    training: dict[str, Any],
    validation: dict[str, Any],
    train_indices: list[int],
    validation_indices: list[int],
    manifest_path: Path,
    synthetic: bool,
    effective_config: DatasetConfig,
    dataset_name: str,
) -> DatasetAudit:
    return DatasetAudit(
        train_root=root / str(training["root"]),
        validation_root=root / str(validation["root"]),
        train_episodes=tuple(range(len(train_indices))),
        validation_episodes=tuple(range(len(validation_indices))),
        training_global_indices=tuple(train_indices),
        validation_global_indices=tuple(validation_indices),
        train_frames=int(training.get("frame_count", 0)),
        validation_frames=int(validation.get("frame_count", 0)),
        manifest_sha256=file_sha256(manifest_path),
        synthetic=synthetic,
        dataset=effective_config,
        dataset_name=dataset_name,
    )


def verify_dataset_manifest(
    config: TrainingConfig,
    *,
    allow_synthetic: bool = False,
    require_full: bool | None = None,
) -> DatasetAudit:
    """Verify the recorded dataset split and source facts."""
    manifest_path, manifest, synthetic = _load_manifest(config, allow_synthetic, require_full)
    training, validation, train_indices, validation_indices = _manifest_splits(
        manifest, config.selected_dataset_name
    )
    dataset = effective_dataset(config.dataset, manifest)
    config = config.model_copy(update={"dataset": dataset})
    _verify_profile(dataset, manifest)
    recorded = manifest.get("lerobot", {})
    if "derived" in manifest and (
        recorded.get("fps"), recorded.get("action_lead_ns"), recorded.get("image_encoding")
    ) != (dataset.fps, dataset.action_lead_ns, "PNG_RGB8"):
        raise TrainingError("dataset LeRobot frequency, lead or encoding differs from the effective contract")
    _verify_processors(manifest)
    root = config.data_root
    for split_name, split in (("training", training), ("validation", validation)):
        _verify_split_metadata(config, root, split_name, split)
        _verify_split_episodes(split_name, split)
    _verify_full_lengths(config, require_full, training, validation)
    return _audit(
        root=root,
        training=training,
        validation=validation,
        train_indices=train_indices,
        validation_indices=validation_indices,
        manifest_path=manifest_path,
        synthetic=synthetic,
        effective_config=dataset,
        dataset_name=manifest["dataset_name"],
    )


def verify_source_identity(
    dataset: DatasetConfig, root: Path, *, expected_name: str | None = None
) -> dict[str, Any]:
    """Admit a local PNG source before calibrating or training a Pi05 policy."""
    manifest = _load_json(root / "manifest.json")
    if manifest.get("status") != "complete":
        raise TrainingError("source dataset manifest is not complete")
    _verify_profile(dataset, manifest)
    dataset = effective_dataset(dataset, manifest)
    _verify_processors(manifest)
    profile = _load_json(dataset.profile_path)
    names = [joint["name"] for joint in profile["joints"]]
    recorded = manifest["lerobot"]
    if (recorded.get("fps"), recorded.get("action_lead_ns"), recorded.get("image_encoding")) != (
        dataset.fps,
        dataset.action_lead_ns,
        "PNG_RGB8",
    ):
        raise TrainingError("source frequency, action lead or image encoding differs from recipe")
    _manifest_splits(manifest, expected_name)
    splits = manifest["splits"]
    for label, directory in (("training", "train"), ("validation", "validation")):
        split = splits[label]
        if split["root"] != directory or split["episode_count"] < 1:
            raise TrainingError("source must have independent train and validation splits")
        _verify_split_episodes(label, split)
        info = _load_json(root / directory / "meta/info.json")
        if info["fps"] != dataset.fps or info["total_episodes"] != split["episode_count"]:
            raise TrainingError("source split frequency or episode count differs from manifest")
        features = info["features"]
        for key in ("observation.state", "action"):
            if features[key]["shape"] != [len(names)] or features[key]["names"] != names:
                raise TrainingError(f"source {key} axes differ from the configured SI profile")
        expected_cameras = {f"observation.images.{name}" for name in dataset.camera_names}
        cameras = {key for key in features if key.startswith("observation.images.")}
        if cameras != expected_cameras:
            raise TrainingError("source camera names differ from recipe")
        for key in cameras:
            if features[key]["dtype"] != "image" or features[key]["shape"] != [
                dataset.camera_height,
                dataset.camera_width,
                3,
            ]:
                raise TrainingError(f"source {key} is not the configured lossless RGB shape")
    return manifest


def sample_filter(config: TrainingConfig, audit: DatasetAudit) -> SampleFilterMask | None:
    """Return the full-mode anchor mask, computing it in memory from the rule YAML."""
    if config.sample_filter is None or config.mode != "full":
        return None
    if config.sample_filter.suffix.lower() not in {".yaml", ".yml"}:
        raise TrainingError("data.sample_filter must be a rule YAML")
    mask = build_filter_mask(rule_path=config.sample_filter, dataset_root=config.data_root)
    if mask.manifest_sha256 != audit.manifest_sha256:
        raise TrainingError("sample filter was generated from a different dataset manifest")
    if mask.source_frames != audit.train_frames:
        raise TrainingError("sample filter source frame count differs from the training split")
    return mask


__all__ = ["effective_dataset", "sample_filter", "verify_dataset_manifest", "verify_source_identity"]
