"""ROS-free conversion from accepted episode exports to two LeRobot datasets."""

from __future__ import annotations

import json
import os
import shutil
import time
import uuid
from dataclasses import replace as replace_episode
from pathlib import Path
from typing import Any

from robot_contracts.profiles import load_profile
from robot_contracts.project_paths import resolve_shared_root
from robot_dataset_io.errors import ExportError

from ..config import DatasetConfig
from ..console_progress import ConsoleProgress
from .common import (
    canonical_hash,
    configure_local_caches,
    file_sha256,
    load_json_document,
    resolve_export_dir,
    source_archive_sha256,
)
from .export import (  # noqa: F401 - re-exported for tests and callers
    SourceEpisode,
    _predict_episode,
    _profile_document,
    _select_entries,
    _validate_export,
    _validate_row,
)
from .manifest import _write_processors, _write_split, build_manifest
from .split import recording_split
from .transforms import apply_pipeline


def _read_source_episodes(
    select: dict[str, Any], config: DatasetConfig, profile_hash: str,
    progress: ConsoleProgress | None = None, *, synthetic: bool = False,
    source_index: int | None = None,
) -> list[SourceEpisode]:
    kwargs = {} if source_index is None else {"minimum": 1}
    entries = _select_entries(select, config, **kwargs)
    source = config.sources[0 if source_index is None else source_index]
    if progress is not None:
        progress.phase("校验源数据", len(entries), unit="条")
    episodes = []
    seeds: dict[int, str] = {}
    for entry in entries:
        episode = (
            _predict_episode(entry, config, profile_hash, synthetic=True)
            if synthetic else _predict_episode(entry, config, profile_hash)
        )
        identity = episode.source_facts.get("episode_id")
        if not isinstance(identity, str) or not identity.strip():
            raise ExportError(f"{episode.attempt_id}: missing original episode_id")
        if seeds.setdefault(episode.seed, identity) != identity:
            raise ExportError(f"select: duplicate seed {episode.seed} for distinct episodes in {source.select}")
        if source_index is not None or config.transforms or source.source_domain == "real":
            raw = episode.attempt_dir / "raw/manifest.json"
            recording = load_json_document(raw) if raw.is_file() else {}
            kind = recording.get("source")
            if source.source_domain == "real" and (
                synthetic or kind != "hardware" or recording.get("test_only") is not False
                or recording.get("episode_id") != identity
            ):
                raise ExportError("Real domain requires original hardware recording facts")
            if source.source_domain == "sim" and kind == "hardware":
                raise ExportError("hardware recording cannot be relabelled as Sim")
        if source_index is not None:
            episode = replace_episode(
                episode, attempt_id=f"{source_index}:{episode.attempt_id}",
                source_domain=source.source_domain, source_index=source_index,
            )
        elif source.source_domain != "sim":
            episode = replace_episode(episode, source_domain=source.source_domain)
        episodes.append(episode)
        if progress is not None:
            progress.advance()
    return episodes


def _partition_episodes(
    episodes: list[SourceEpisode], config: DatasetConfig
) -> tuple[list[SourceEpisode], list[SourceEpisode]]:
    unique: dict[str, SourceEpisode] = {}
    for episode in episodes:
        identity = episode.source_facts["episode_id"]
        previous = unique.setdefault(identity, episode)
        if (previous.seed, previous.source_facts, previous.source_domain) != (
            episode.seed, episode.source_facts, episode.source_domain,
        ):
            raise ExportError(f"conflicting source facts for episode_id {identity!r}")
    held = recording_split(
        unique, split_seed=config.split_seed, validation_percent=config.validation_percent,
        pinned_validation_ids=config.pinned_validation_ids,
    )
    return (
        [episode for identity, episode in unique.items() if identity not in held],
        [episode for identity, episode in unique.items() if identity in held],
    )


def _cap_partitions(
    config: DatasetConfig, training: list[SourceEpisode], validation: list[SourceEpisode]
) -> tuple[list[SourceEpisode], list[SourceEpisode]]:
    if config.max_episodes is None or len(training) + len(validation) <= config.max_episodes:
        return training, validation

    def identity(episode: SourceEpisode) -> str:
        return episode.source_facts["episode_id"]
    pins = set(config.pinned_validation_ids)
    kept = pins | {min(map(identity, training)), min(pins or set(map(identity, validation)))}
    if len(kept) > config.max_episodes:
        raise ExportError("max_episodes cannot preserve all pinned IDs plus nonempty train/validation")
    remainder = sorted({identity(ep) for ep in [*training, *validation]} - kept)
    kept.update(remainder[:config.max_episodes - len(kept)])
    return (
        [ep for ep in training if identity(ep) in kept],
        [ep for ep in validation if identity(ep) in kept],
    )


def _check_sibling_splits(
    output: Path, training: list[SourceEpisode], validation: list[SourceEpisode], *, synthetic: bool = False
) -> None:
    """Keep shared recording IDs on their established side in this named collection."""
    parent = output.parent
    if parent.name != "lerobot":
        return
    assigned = {
        label: {episode.source_facts["episode_id"] for episode in episodes}
        for label, episodes in (("training", training), ("validation", validation))
    }
    for sibling in sorted(parent.glob("*/manifest.json")):
        if sibling.parent == output or sibling.parent.is_symlink() or sibling.is_symlink():
            continue
        manifest = load_json_document(sibling)
        if manifest.get("status") != "complete" or manifest.get("synthetic") is not synthetic:
            continue
        for label, opposite in (("training", "validation"), ("validation", "training")):
            other = {
                episode["source_facts"]["episode_id"]
                for episode in manifest["splits"][label]["episodes"]
            }
            if conflicts := other & assigned[opposite]:
                raise ExportError(
                    f"recording split conflicts with {sibling}: {sorted(conflicts)}; "
                    "keep the same split_seed, validation threshold and pins"
                )


def _validate_output_target(config: DatasetConfig, replace: bool, synthetic: bool) -> Path:
    output = config.output_root
    if output.exists():
        if not replace:
            raise ExportError(f"{output}: output root already exists; refusing to overwrite")
        if not output.is_dir():
            raise ExportError(f"{output}: output root is not a directory")
        manifest_path = output / "manifest.json"
        if not manifest_path.is_file():
            try:
                non_empty = any(output.iterdir())
            except OSError as error:
                raise ExportError(f"{output}: cannot inspect output root: {error}") from error
            if non_empty:
                raise ExportError(
                    f"{output}: not an owned dataset output (no manifest.json); refusing to delete"
                )
        existing = load_json_document(manifest_path) if manifest_path.is_file() else {}
        if existing.get("status") == "complete" and not synthetic:
            raise ExportError(f"{output}: complete dataset exists; refusing to overwrite")
    return output


def _prepare_output(config: DatasetConfig, replace: bool, synthetic: bool) -> Path:
    output = _validate_output_target(config, replace, synthetic)
    if output.exists():
        shutil.rmtree(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    return output


def _write_datasets(
    *,
    temp: Path,
    output_name: str,
    train_eps: list[SourceEpisode],
    validation_eps: list[SourceEpisode],
    config: DatasetConfig,
    joint_names: tuple[str, ...],
    profile_id: str,
    progress: ConsoleProgress | None = None,
) -> None:
    force_presence = {
        "contact_force" in row["_vectors"]
        for episode in (*train_eps, *validation_eps)
        for row in episode.rows
    }
    if len(force_presence) != 1:
        raise ExportError(
            "contact force must be present in every source frame or absent throughout"
        )
    if progress is not None:
        progress.phase("转换数据集", len(train_eps) + len(validation_eps), unit="条")
    _write_split(
        root=temp / "train",
        repo_id=f"local/{output_name}-train",
        episodes=train_eps,
        config=config,
        joint_names=joint_names,
        profile_id=profile_id,
        progress=progress,
        progress_label="训练集 ",
        include_source_domain=True,
    )
    if progress is not None and validation_eps:
        progress.detail(f"训练集完成，编码验证集 {len(validation_eps)} 条")
    _write_split(
        root=temp / "validation",
        repo_id=f"local/{output_name}-validation",
        episodes=validation_eps,
        config=config,
        joint_names=joint_names,
        profile_id=profile_id,
        progress=progress,
        progress_label="验证集 ",
        include_source_domain=True,
    )


def _write_failure_marker(temp: Path, synthetic: bool) -> None:
    marker = temp / "FAILED.json"
    try:
        marker.write_text(
            json.dumps(
                {
                    "status": "failed",
                    "synthetic": bool(synthetic),
                    "failed_wall_time_ns": time.time_ns(),
                },
                indent=2,
            )
            + "\n",
            encoding="utf-8",
        )
    except OSError:
        pass


def convert(
    *,
    select_path: Path | None = None,
    config: DatasetConfig,
    config_path: Path | None = None,
    replace: bool = False,
    synthetic: bool = False,
    progress: ConsoleProgress | None = None,
    selection: dict[str, Any] | None = None,
    overrides: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Materialise the two independent datasets and return the manifest."""
    _validate_output_target(config, replace, synthetic)
    if select_path is not None:
        if len(config.sources) != 1:
            raise ExportError("select_path cannot override a multi-source recipe")
        config = config.model_copy(update={
            "sources": (config.sources[0].model_copy(update={"select": select_path}),)
        })
    profile_doc, joint_names, _ = _profile_document(config)
    profile_hash = canonical_hash(profile_doc)
    profile_id = profile_doc.get("profile_id")
    if not isinstance(profile_id, str) or not profile_id:
        raise ExportError(f"{config.profile_path}: profile has no profile_id")
    source_notes = []
    all_episodes = []
    multi = len(config.sources) > 1
    schemas = resolve_shared_root(project_root=config.project_root) / "common/interfaces/schemas"
    primary = load_profile(config.profile_path, schemas) if any(src.profile for src in config.sources) else None
    for index, source in enumerate(config.sources):
        select = load_json_document(source.select)
        source_config = config
        source_hash = profile_hash
        if source.profile is not None:
            other = load_profile(source.profile, schemas)
            if other.interface_digest != primary.interface_digest:
                raise ExportError(f"{source.select}: source Profile interface differs from recipe")
            source_config = config.model_copy(update={"profile_path": source.profile})
            source_hash = other.digest
        episodes = _read_source_episodes(
            select, source_config, source_hash, progress, synthetic=synthetic,
            source_index=index if multi else None,
        )
        if multi:
            episodes = [
                replace_episode(ep, global_index=len(all_episodes) + offset)
                for offset, ep in enumerate(episodes)
            ]
        all_episodes.extend(episodes)
        source_notes.append({
            "select": str(source.select.resolve()), "sha256": file_sha256(source.select),
            "source_domain": source.source_domain, "profile_sha256": source_hash,
            "status": select.get("status"), "qualified": select.get("qualified"),
            "rule": select.get("rule", ""),
        })
    train_eps, validation_eps = _partition_episodes(all_episodes, config)
    _check_sibling_splits(config.output_root, train_eps, validation_eps, synthetic=synthetic)
    train_eps, validation_eps = _cap_partitions(config, train_eps, validation_eps)
    recipe = config
    joint_units = {joint["name"]: joint["unit"] for joint in profile_doc["joints"]}
    config, train_eps, validation_eps, transform_report = apply_pipeline(
        recipe, train_eps, validation_eps, joint_units=joint_units
    )
    output = _prepare_output(config, replace, synthetic)
    configure_local_caches(config.cache_root, data_root=config.output_root)
    free = shutil.disk_usage(output.parent).free
    if free < 1024 * 1024 * 1024:
        raise ExportError(f"{output.parent}: less than 1 GiB free for conversion")
    temp = output.parent / f".{output.name}.partial-{os.getpid()}-{uuid.uuid4().hex[:8]}"
    temp.mkdir(parents=True, exist_ok=False)
    started = time.time_ns()
    try:
        _write_datasets(
            temp=temp,
            output_name=output.name,
            train_eps=train_eps,
            validation_eps=validation_eps,
            config=config,
            joint_names=joint_names,
            profile_id=profile_id,
            progress=progress,
        )
        if progress is not None:
            progress.phase("保存训练统计")
        _write_processors(temp, output.name, config)
        if progress is not None:
            progress.phase("核对哈希并生成清单")
        manifest = build_manifest(
            temp=temp,
            config=config,
            recipe=recipe,
            sources=source_notes,
            transform_report=transform_report,
            config_path=config_path,
            train_eps=train_eps,
            validation_eps=validation_eps,
            joint_names=joint_names,
            profile_camera_names=tuple(row["name"] for row in profile_doc["cameras"]),
            profile_hash=profile_hash,
            profile_id=profile_id,
            started=started,
            synthetic=synthetic,
            selection=selection,
            overrides=overrides,
        )
        temp.replace(output)
        return manifest
    except Exception:
        _write_failure_marker(temp, synthetic)
        raise


__all__ = [
    "SourceEpisode",
    "canonical_hash",
    "configure_local_caches",
    "convert",
    "file_sha256",
    "resolve_export_dir",
    "source_archive_sha256",
]
