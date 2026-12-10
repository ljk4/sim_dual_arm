"""Scenario-agnostic offline importer from external LeRobot v3.0 datasets."""

from __future__ import annotations

import argparse
import os
import shutil
import sys
import time
import uuid
from pathlib import Path
from typing import Any, Literal

import numpy as np
from pydantic import BaseModel, ConfigDict, Field
from robot_contracts.capture_clock import sample_duration_ns
from robot_contracts.io import read_yaml_unique_mapping
from robot_contracts.project_paths import dataset_name as validate_dataset_name
from robot_contracts.project_paths import named_dataset_root
from robot_dataset_io.errors import ExportError

from ..config import DatasetConfig, load_dataset_config, normalize_dataset_recipe, parse_dataset_config
from ..console_progress import ConsoleProgress
from ..scenario import artifact_paths
from .common import canonical_hash, configure_local_caches, file_sha256, load_json_document
from .dataset import (
    _cap_partitions,
    _check_sibling_splits,
    _partition_episodes,
    _prepare_output,
    _validate_output_target,
    _write_datasets,
    _write_failure_marker,
)
from .export import SourceEpisode, _profile_document
from .manifest import _write_processors, build_manifest
from .transforms import apply_pipeline


class StateGroupMapping(BaseModel):
    model_config = ConfigDict(extra="forbid", frozen=True)

    column: str = Field(min_length=1)
    axes: tuple[str, ...] = Field(min_length=1)
    scale: float = 1.0
    offset: float = 0.0
    valid_column: str | None = None


class ExternalLeRobotMapping(BaseModel):
    model_config = ConfigDict(extra="forbid", frozen=True)

    format: Literal["lerobot_v3"] = "lerobot_v3"
    source_domain: Literal["real", "sim"] = "real"
    source_id: str = Field(min_length=1)
    expected_robot_type: str | None = None
    action_source: Literal["next_state"] = "next_state"
    timestamp_column: str = "observation.timestamp_utc"
    state_groups: tuple[StateGroupMapping, ...] = Field(min_length=1)
    cameras: dict[str, str] = Field(min_length=1)


def load_mapping(path: Path) -> ExternalLeRobotMapping:
    raw = read_yaml_unique_mapping(path, label="external dataset mapping", error_cls=ExportError)
    return ExternalLeRobotMapping.model_validate(raw)


def _column_2d(table: Any, column: str, *, where: str) -> np.ndarray:
    if column not in table.column_names:
        raise ExportError(f"{where}: missing required column {column!r}")
    array = np.asarray(table.column(column).to_pylist(), dtype=np.float64)
    if array.ndim == 1:
        array = array[:, None]
    if array.ndim != 2:
        raise ExportError(f"{where}: column {column!r} must be 1-D or 2-D, got shape {array.shape}")
    if not np.all(np.isfinite(array)):
        raise ExportError(f"{where}: column {column!r} contains non-finite values")
    return array


def _validate_mapping_axes(
    mapping: ExternalLeRobotMapping,
    joint_names: tuple[str, ...],
    camera_names: tuple[str, ...],
) -> None:
    mapped_axes = [axis for group in mapping.state_groups for axis in group.axes]
    if len(set(mapped_axes)) != len(mapped_axes) or set(mapped_axes) != set(joint_names):
        raise ExportError(
            f"mapping state axes {mapped_axes} must cover profile joint_names {list(joint_names)} exactly once"
        )
    missing_cams = [cam for cam in camera_names if cam not in mapping.cameras]
    if missing_cams:
        raise ExportError(f"mapping cameras missing required recipe cameras: {missing_cams}")


def _load_task_map(source_dir: Path) -> dict[int, str]:
    import pyarrow.parquet as pq

    tasks_parquet = source_dir / "meta/tasks.parquet"
    if tasks_parquet.is_file():
        table = pq.read_table(tasks_parquet)
        if "task_index" in table.column_names and "task" in table.column_names:
            return {
                int(row["task_index"]): str(row["task"])
                for row in table.to_pylist()
            }
    return {}


def _read_external_episodes(
    source_dir: Path,
    mapping: ExternalLeRobotMapping,
    config: DatasetConfig,
    joint_names: tuple[str, ...],
    profile_hash: str,
    progress: ConsoleProgress | None = None,
) -> tuple[list[SourceEpisode], dict[str, Any]]:
    import pyarrow.compute as pc
    import pyarrow.parquet as pq

    info_path = source_dir / "meta/info.json"
    info = load_json_document(info_path)
    if info.get("codebase_version") != "v3.0":
        raise ExportError(f"{info_path}: expected codebase_version 'v3.0', got {info.get('codebase_version')!r}")
    if int(info.get("fps", -1)) != config.fps:
        raise ExportError(f"{info_path}: source fps {info.get('fps')!r} != recipe fps {config.fps}")
    if mapping.expected_robot_type and info.get("robot_type") != mapping.expected_robot_type:
        raise ExportError(
            f"{info_path}: robot_type {info.get('robot_type')!r} != expected {mapping.expected_robot_type!r}"
        )

    data_template = str(info["data_path"])
    video_template = str(info["video_path"])
    episode_meta_files = sorted((source_dir / "meta/episodes").rglob("*.parquet"))
    if not episode_meta_files:
        raise ExportError(f"{source_dir}: no episode metadata parquet files under meta/episodes/")

    meta_rows: list[dict[str, Any]] = []
    for meta_file in episode_meta_files:
        meta_rows.extend(pq.read_table(meta_file).to_pylist())
    meta_rows.sort(key=lambda item: int(item["episode_index"]))
    if not meta_rows:
        raise ExportError(f"{source_dir}: meta/episodes contains zero episodes")

    task_map = _load_task_map(source_dir)
    axis_index = {name: idx for idx, name in enumerate(joint_names)}
    period_ns = sample_duration_ns(round(1_000_000_000 / config.fps), 1)
    if period_ns != config.action_lead_ns:
        raise ExportError(
            f"action_source='next_state' requires action_lead_ns={period_ns} for fps={config.fps} "
            f"(got {config.action_lead_ns})"
        )

    needed_columns = {"episode_index", mapping.timestamp_column}
    for group in mapping.state_groups:
        needed_columns.add(group.column)
        if group.valid_column:
            needed_columns.add(group.valid_column)

    parquet_cache: dict[Path, Any] = {}
    episodes: list[SourceEpisode] = []
    dt_samples: list[float] = []
    if progress is not None:
        progress.phase("索引外部数据集", len(meta_rows), unit="条")

    for global_index, meta in enumerate(meta_rows):
        ep_idx = int(meta["episode_index"])
        expected_len = int(meta["length"])
        if expected_len < 2:
            raise ExportError(f"episode {ep_idx}: length {expected_len} < 2 (cannot form next_state action)")
        data_rel = data_template.format(
            chunk_index=int(meta["data/chunk_index"]),
            file_index=int(meta["data/file_index"]),
        )
        data_path = source_dir / data_rel
        if not data_path.is_file():
            raise ExportError(f"episode {ep_idx}: missing data file {data_path}")
        full_table = parquet_cache.get(data_path)
        if full_table is None:
            schema_names = set(pq.read_schema(data_path).names)
            cols = [c for c in needed_columns if c in schema_names]
            if "task_index" in schema_names:
                cols.append("task_index")
            full_table = pq.read_table(data_path, columns=cols)
            if len(parquet_cache) >= 4:
                parquet_cache.clear()
            parquet_cache[data_path] = full_table
        table = full_table.filter(pc.equal(full_table["episode_index"], ep_idx))
        if table.num_rows != expected_len:
            raise ExportError(
                f"episode {ep_idx}: row count {table.num_rows} != metadata length {expected_len} ({data_rel})"
            )

        where = f"episode {ep_idx} ({data_rel})"
        states = np.empty((expected_len, len(joint_names)), dtype=np.float64)
        for group in mapping.state_groups:
            values = _column_2d(table, group.column, where=where)
            if values.shape[1] != len(group.axes):
                raise ExportError(
                    f"{where}: column {group.column!r} width {values.shape[1]} != {len(group.axes)} axes"
                )
            if group.valid_column is not None:
                valid = _column_2d(table, group.valid_column, where=where).ravel()
                bad = np.flatnonzero(valid < 0.5)
                if len(bad):
                    raise ExportError(
                        f"{where}: {group.valid_column} invalid at {len(bad)} frames (first={int(bad[0])})"
                    )
            scaled = values * group.scale + group.offset
            for col_offset, axis_name in enumerate(group.axes):
                states[:, axis_index[axis_name]] = scaled[:, col_offset]

        timestamps_s = _column_2d(table, mapping.timestamp_column, where=where).ravel()
        dts_s = np.diff(timestamps_s)
        if np.any(dts_s <= 0.0) or np.any(dts_s > 5.0 / config.fps):
            raise ExportError(
                f"{where}: timestamp delta out of range (min={dts_s.min():.5f}s, max={dts_s.max():.5f}s)"
            )
        dt_samples.extend(dts_s.tolist())

        camera_refs: dict[str, tuple[str, int]] = {}
        for camera in config.camera_names:
            video_key = mapping.cameras[camera]
            v_chunk = int(meta[f"videos/{video_key}/chunk_index"])
            v_file = int(meta[f"videos/{video_key}/file_index"])
            from_ts = float(meta.get(f"videos/{video_key}/from_timestamp", 0.0))
            v_rel = video_template.format(video_key=video_key, chunk_index=v_chunk, file_index=v_file)
            v_path = source_dir / v_rel
            if not v_path.is_file():
                raise ExportError(f"{where}: missing video file {v_path}")
            camera_refs[camera] = (str(v_path.resolve()), round(from_ts * config.fps))

        task_label = ""
        if "task_index" in table.column_names:
            task_label = task_map.get(int(table.column("task_index")[0].as_py()), "")

        base_ns = int(round(timestamps_s[0] * 1_000_000_000))
        rows: list[dict[str, Any]] = []
        last_pair = expected_len - 2
        for frame_i in range(expected_len - 1):
            measured = states[frame_i].copy()
            applied = states[frame_i + 1].copy()
            velocity = (applied - measured) / dts_s[frame_i]
            obs_ns = base_ns + frame_i * period_ns
            lbl_ns = obs_ns + period_ns
            rows.append(
                {
                    "raw_chunk_seq": 0,
                    "observation_backend_time_ns": obs_ns,
                    "label_backend_time_ns": lbl_ns,
                    "action_lead_ns": period_ns,
                    "applied_velocities": velocity.tolist(),
                    "phase": "demonstration",
                    "gate_state": None,
                    "reward": 1.0 if frame_i == last_pair else 0.0,
                    "done": frame_i == last_pair,
                    "_vectors": {
                        "measured": measured,
                        "velocity": velocity,
                        "applied": applied,
                    },
                    "rgb": {
                        camera: {"video": v_path, "frame_index": start_frame + frame_i}
                        for camera, (v_path, start_frame) in camera_refs.items()
                    },
                }
            )

        episodes.append(
            SourceEpisode(
                attempt_id=f"{mapping.source_id}_ep_{ep_idx:06d}",
                seed=ep_idx,
                attempt_dir=source_dir.resolve(),
                export_dir=source_dir.resolve(),
                global_index=global_index,
                rows=tuple(rows),
                raw_by_chunk={0: {}},
                quality={"qualified": True},
                profile_hash=profile_hash,
                source_facts={
                    "episode_id": f"{mapping.source_id}:ep_{ep_idx:06d}",
                    "origin": "external_lerobot_v3",
                    "source_robot_type": str(info.get("robot_type", "")),
                    "source_task": task_label,
                    "source_data_file": data_rel,
                    "control_grid_ns": 1,
                    "task": {"outcome": "succeeded", "reason": "TASK_SUCCEEDED"},
                    "runtime": {"outcome": "completed", "reason": "TASK_SUCCEEDED"},
                    "recording": {"complete": True, "failure_reason": ""},
                    "quality_qualified": True,
                },
                source_domain=mapping.source_domain,
                source_index=0,
            )
        )
        if progress is not None:
            progress.advance()

    dt_arr = np.asarray(dt_samples, dtype=np.float64)
    summary = {
        "info_path": info_path.resolve(),
        "info_sha256": file_sha256(info_path),
        "episode_count": len(episodes),
        "raw_frames": sum(int(m["length"]) for m in meta_rows),
        "transition_frames": sum(len(ep.rows) for ep in episodes),
        "dt_min_s": float(dt_arr.min()),
        "dt_p50_s": float(np.median(dt_arr)),
        "dt_max_s": float(dt_arr.max()),
    }
    return episodes, summary


def import_external_lerobot(
    *,
    source_dir: Path,
    mapping: ExternalLeRobotMapping,
    config: DatasetConfig,
    config_path: Path | None = None,
    replace: bool = False,
    progress: ConsoleProgress | None = None,
    selection: dict[str, Any] | None = None,
    overrides: dict[str, Any] | None = None,
) -> tuple[dict[str, Any], dict[str, Any]]:
    """Convert an external LeRobot v3.0 dataset into the repository's lossless split layout."""
    _validate_output_target(config, replace, synthetic=False)
    profile_doc, joint_names, _ = _profile_document(config)
    profile_hash = canonical_hash(profile_doc)
    profile_id = str(profile_doc.get("profile_id", ""))
    if not profile_id:
        raise ExportError(f"{config.profile_path}: profile has no profile_id")
    _validate_mapping_axes(mapping, joint_names, config.camera_names)

    all_episodes, source_summary = _read_external_episodes(
        source_dir.resolve(), mapping, config, joint_names, profile_hash, progress=progress
    )
    source_notes = [
        {
            "select": str(source_summary["info_path"]),
            "sha256": source_summary["info_sha256"],
            "source_domain": mapping.source_domain,
            "profile_sha256": profile_hash,
            "status": "IMPORTED",
            "qualified": source_summary["episode_count"],
            "rule": f"external_lerobot_v3:{mapping.source_id}",
        }
    ]
    train_eps, validation_eps = _partition_episodes(all_episodes, config)
    _check_sibling_splits(config.output_root, train_eps, validation_eps, synthetic=False)
    train_eps, validation_eps = _cap_partitions(config, train_eps, validation_eps)
    recipe = config
    joint_units = {joint["name"]: joint["unit"] for joint in profile_doc["joints"]}
    config, train_eps, validation_eps, transform_report = apply_pipeline(
        recipe, train_eps, validation_eps, joint_units=joint_units
    )
    output = _prepare_output(config, replace, synthetic=False)
    configure_local_caches(config.cache_root, data_root=config.output_root)
    if shutil.disk_usage(output.parent).free < 1024 * 1024 * 1024:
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
            progress.phase("生成清单")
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
            synthetic=False,
            selection=selection,
            overrides=overrides,
        )
        temp.replace(output)
        return manifest, source_summary
    except Exception:
        _write_failure_marker(temp, synthetic=False)
        raise


def _parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    from ..cli import _add_selection_arguments

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--project-root", type=Path, default=Path("."))
    _add_selection_arguments(parser)
    parser.add_argument("--source-dir", type=Path, required=True, help="external LeRobot v3.0 dataset root")
    parser.add_argument("--mapping", type=Path, required=True, help="YAML mapping to profile axes and cameras")
    target = parser.add_mutually_exclusive_group()
    target.add_argument("--dataset", type=validate_dataset_name, help="named dataset slot under datasets/lerobot/")
    target.add_argument("--output-root", type=Path, help="explicit output dataset directory")
    parser.add_argument("--max-episodes", type=int, default=None, help="optional deterministic cap (>= 2)")
    parser.add_argument("--replace", action="store_true", help="replace incomplete owned output directory")
    parser.add_argument("--progress", action="store_true", help="render concise TTY progress output")
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    from ..cli import _check_selection, _learning_selection, _resolve, _selection_manifest, _variant_recipe

    args = _parse_args(argv)
    root = args.project_root.resolve()
    config_path, selection = _learning_selection(args, root, recipe_field="dataset")
    document, variant = _variant_recipe(args, root, config_path, selection, normalize_dataset_recipe)
    config = (
        load_dataset_config(config_path, root)
        if document is None else parse_dataset_config(document, root)
    )
    _check_selection(selection, profile_path=config.profile_path)
    source_dir = _resolve(args.source_dir, root)
    mapping_path = _resolve(args.mapping, root)
    mapping = load_mapping(mapping_path)

    name = args.dataset if args.dataset is not None else config.dataset_name
    changes: dict[str, Any] = {
        "dataset_name": name,
        "sources": (config.sources[0].model_copy(update={"select": source_dir / "meta/info.json", "source_domain": mapping.source_domain}),),
    }
    overrides: dict[str, Any] = {
        "source_dir": str(source_dir),
        "mapping": str(mapping_path),
        "dataset": name,
    }
    if selection is not None:
        paths = artifact_paths(selection.robot, selection.backend, selection.task, root)
        changes["cache_root"] = paths["cache"]
        changes["output_root"] = (
            _resolve(args.output_root, root)
            if args.output_root is not None else named_dataset_root(paths["dataset"], name)
        )
    elif args.output_root is not None:
        changes["output_root"] = _resolve(args.output_root, root)
    else:
        changes["output_root"] = named_dataset_root(config.output_root.parent, name)
    if args.max_episodes is not None:
        if args.max_episodes < 2:
            raise ExportError("--max-episodes must be >= 2")
        changes["max_episodes"] = args.max_episodes
        overrides["max_episodes"] = args.max_episodes

    config = config.model_copy(update=changes)
    sel_manifest = _selection_manifest(selection, variant=variant) if selection is not None else None
    variant_label = variant["variant"]["path"] if isinstance(variant, dict) else (variant or "<none>")
    transforms_label = [step.type for step in config.transforms] or "<none>"
    print(
        f"Recipe: {config_path}\n"
        f"Variant: {variant_label}\n"
        f"Source: {source_dir}\n"
        f"Mapping: {mapping_path}\n"
        f"Dataset slot: {config.dataset_name} -> {config.output_root}\n"
        f"Input cameras: {list(config.camera_names)} | Transforms: {transforms_label} | "
        f"FPS: {config.fps} | Max episodes: {config.max_episodes or 'all'} | "
        f"Validation: {config.validation_percent}% (seed={config.split_seed})",
        flush=True,
    )
    progress = ConsoleProgress(sys.stderr) if args.progress else None
    outcome = "失败"
    if progress is not None:
        progress.start()
    try:
        manifest, summary = import_external_lerobot(
            source_dir=source_dir,
            mapping=mapping,
            config=config,
            config_path=config_path,
            replace=args.replace,
            progress=progress,
            selection=sel_manifest,
            overrides=overrides,
        )
        outcome = "完成"
    finally:
        if progress is not None:
            progress.close(outcome)
    tr = manifest["splits"]["training"]
    va = manifest["splits"]["validation"]
    print(
        f"导入完成: {config.output_root}\n"
        f"  源 dt: min={summary['dt_min_s']*1000:.2f}ms p50={summary['dt_p50_s']*1000:.2f}ms "
        f"max={summary['dt_max_s']*1000:.2f}ms | 相机输出={manifest['cameras']}\n"
        f"  train={tr['episode_count']} 条 ({tr['frame_count']} 帧) | "
        f"validation={va['episode_count']} 条 ({va['frame_count']} 帧) | "
        f"用时={manifest['conversion_seconds']:.1f}s",
        flush=True,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
