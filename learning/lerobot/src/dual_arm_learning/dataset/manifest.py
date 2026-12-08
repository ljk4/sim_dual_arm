"""LeRobot split writing and manifest assembly for dataset conversion."""

from __future__ import annotations

import json
import time
from pathlib import Path
from typing import Any


from ..config import DatasetConfig
from ..dataset_recipe import UniformDownsample
from ..console_progress import ConsoleProgress
from .common import canonical_hash, file_sha256, source_archive_sha256
from robot_dataset_io.errors import ExportError
from .export import SourceEpisode

from robot_dataset_io.writer import SHARD_SIZE_MB
from robot_dataset_io.writer import write_split as _write_split


def _episode_filter_metadata(episode: SourceEpisode, state_dim: int) -> dict[str, Any]:
    return {
        "chunk_seq": [int(row["raw_chunk_seq"]) for row in episode.rows],
        "applied_velocities": [
            [float(value) for value in row.get("applied_velocities", [0.0] * state_dim)]
            for row in episode.rows
        ],
        "phase": [
            row.get("phase") if isinstance(row.get("phase"), str) and row.get("phase") else None
            for row in episode.rows
        ],
        "gate_state": [
            row.get("gate_state")
            if isinstance(row.get("gate_state"), str) and row.get("gate_state")
            else None
            for row in episode.rows
        ],
    }


def _split_manifest(
    root: Path, episodes: list[SourceEpisode], config: DatasetConfig
) -> dict[str, Any]:
    records = []
    for dataset_index, episode in enumerate(episodes):
        first = episode.rows[0]
        last = episode.rows[-1]
        records.append(
            {
                "dataset_episode_index": dataset_index,
                "global_success_index": episode.global_index,
                "attempt_id": episode.attempt_id,
                "seed": episode.seed,
                "source_index": episode.source_index,
                "source_domain": episode.source_domain,
                "attempt_dir": str(episode.attempt_dir.resolve()),
                "export_dir": str(episode.export_dir.resolve()),
                "frame_count": len(episode.rows),
                "start_backend_time_ns": first["observation_backend_time_ns"],
                "end_backend_time_ns": last["label_backend_time_ns"],
                "source_facts": episode.source_facts,
                "raw_chunk_count": len(episode.raw_by_chunk),
                "action_lead_ns": config.action_lead_ns,
                "observation_period_ns": round(1e9 / config.fps),
                "filter_metadata": _episode_filter_metadata(episode, config.state_dim),
            }
        )
    return {
        "root": root.name,
        "episode_count": len(episodes),
        "frame_count": sum(len(episode.rows) for episode in episodes),
        "episodes": records,
    }


def _write_processors(temp: Path, output_name: str, config: DatasetConfig) -> None:
    from lerobot.configs import FeatureType, PolicyFeature
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    from lerobot.policies.act.configuration_act import ACTConfig
    from lerobot.policies.act.processor_act import make_act_pre_post_processors

    train_dataset = LeRobotDataset(
        repo_id=f"local/{output_name}-train",
        root=temp / "train",
    )
    stats = train_dataset.meta.stats
    if not stats or "action" not in stats:
        raise ExportError("train dataset has no action stats")
    processors = temp / "processors"
    processors.mkdir(parents=True, exist_ok=False)
    inputs = {"observation.state": PolicyFeature(FeatureType.STATE, (config.state_dim,))}
    for camera in config.camera_names:
        inputs[f"observation.images.{camera}"] = PolicyFeature(
            FeatureType.VISUAL, (3, config.camera_height, config.camera_width)
        )
    policy_config = ACTConfig(
        input_features=inputs,
        output_features={"action": PolicyFeature(FeatureType.ACTION, (config.state_dim,))},
        chunk_size=config.chunk_size,
        n_action_steps=config.chunk_size,
        device="cpu",
        pretrained_backbone_weights=None,
    )
    pre, post = make_act_pre_post_processors(policy_config, stats)
    pre.save_pretrained(processors, config_filename="policy_preprocessor.json")
    post.save_pretrained(processors, config_filename="policy_postprocessor.json")


def _split_sections(
    train_section: dict[str, Any],
    validation_section: dict[str, Any],
    train_eps: list[SourceEpisode],
    validation_eps: list[SourceEpisode],
) -> dict[str, Any]:
    return {
        "training": {
            "root": "train",
            "episode_count": len(train_eps),
            "frame_count": train_section["frame_count"],
            "episodes": train_section["episodes"],
            "stats_source": "train/meta/stats.json",
        },
        "validation": {
            "root": "validation",
            "episode_count": len(validation_eps),
            "frame_count": validation_section["frame_count"],
            "episodes": validation_section["episodes"],
            "stats_source": "validation/meta/stats.json",
        },
    }


def _manifest_body(
    *,
    config: DatasetConfig,
    recipe: DatasetConfig,
    sources: list[dict],
    transform_report: list[dict],
    config_path: Path | None,
    train_section: dict[str, Any],
    validation_section: dict[str, Any],
    train_eps: list[SourceEpisode],
    validation_eps: list[SourceEpisode],
    joint_names: tuple[str, ...],
    profile_camera_names: tuple[str, ...],
    profile_hash: str,
    profile_id: str,
    started: int,
    synthetic: bool,
    selection: dict[str, Any] | None = None,
    overrides: dict[str, Any] | None = None,
) -> dict[str, Any]:
    from robot_contracts.contact_force import (
        CONTACT_FORCE_AXES,
        CONTACT_FORCE_FRAME,
        CONTACT_FORCE_ORDER,
        CONTACT_FORCE_UNIT,
    )

    aggregated_outcomes = any(isinstance(step, UniformDownsample) for step in recipe.transforms)
    manifest = {
        "status": "complete",
        "synthetic": bool(synthetic),
        "created_wall_time_ns": time.time_ns(),
        "conversion_seconds": (time.time_ns() - started) / 1e9,
        "project_root": str(config.project_root),
        "dataset_name": config.dataset_name,
        "sources": sources,
        "derived": bool(
            recipe.transforms or recipe.max_episodes is not None or len(sources) > 1
            or recipe.camera_names != profile_camera_names
        ),
        "max_episodes": recipe.max_episodes,
        "transforms": transform_report,
        "input_contract": {
            "cameras": list(recipe.camera_names), "fps": recipe.fps,
            "action_lead_ns": recipe.action_lead_ns,
        },
        "apply_transforms_to_validation": config.apply_transforms_to_validation,
        "cameras": list(config.camera_names),
        "fps": config.fps,
        "action_lead_ns": config.action_lead_ns,
        "split_seed": config.split_seed,
        "pinned_validation_ids": list(config.pinned_validation_ids),
        "config_sha256": canonical_hash(recipe.model_dump(mode="json")),
        "expected": {
            "formal_episodes": len(train_eps) + len(validation_eps),
            "training_episodes": len(train_eps),
            "validation_episodes": len(validation_eps),
            "validation_percent": config.validation_percent,
        },
        "config": {
            "path": str(config_path.resolve()) if config_path else "",
            "sha256": file_sha256(config_path) if config_path else "",
        },
        "profile": {
            "path": str(config.profile_path.resolve()),
            "file_sha256": file_sha256(config.profile_path),
            "semantic_sha256": profile_hash,
            "profile_id": profile_id,
            "joint_names": list(joint_names),
            "camera_names": list(profile_camera_names),
        },
        "lerobot": {
            "source_revision": config.lerobot_source_revision,
            "source_archive_sha256": source_archive_sha256(config),
            "image_encoding": "PNG_RGB8",
            "data_file_max_bytes": SHARD_SIZE_MB * 1024**2,
            "fps": config.fps,
            "chunk_size": config.chunk_size,
            "action_lead_ns": config.action_lead_ns,
        },
        "splits": _split_sections(train_section, validation_section, train_eps, validation_eps),
        "processors": {
            "root": "processors",
            "training_stats_only": True,
        },
        "diagnostics": {
            "kinematics": str(config.kinematics_path),
            "ee_pose_representation": "urdf_fk_xyz_rotvec_in_root",
            "reward": (
                "max_recorded_reward_in_complete_sample_window" if aggregated_outcomes
                else "one_on_recorded_success_terminal_transition_else_zero"
            ),
            "done": (
                "any_recorded_terminal_in_complete_sample_window" if aggregated_outcomes
                else "recorded_task_terminal_at_action_label_time"
            ),
            "contact_force": {
                "frame": CONTACT_FORCE_FRAME,
                "unit": CONTACT_FORCE_UNIT,
                "fingers": [f"{side}.finger{index}" for side, index in CONTACT_FORCE_ORDER],
                "axes": list(CONTACT_FORCE_AXES),
                "x_component": "signed_closing_axis",
                "sample_time": "observation.backend_time_ns",
            }
            if "contact_force" in train_eps[0].rows[0]["_vectors"]
            else None,
        },
    }
    if selection is not None:
        manifest["selection"] = selection
    if overrides is not None:
        manifest["overrides"] = overrides
    return manifest


def build_manifest(
    *,
    temp: Path,
    config: DatasetConfig,
    recipe: DatasetConfig,
    sources: list[dict],
    transform_report: list[dict],
    config_path: Path | None,
    train_eps: list[SourceEpisode],
    validation_eps: list[SourceEpisode],
    joint_names: tuple[str, ...],
    profile_camera_names: tuple[str, ...],
    profile_hash: str,
    profile_id: str,
    started: int,
    synthetic: bool,
    selection: dict[str, Any] | None = None,
    overrides: dict[str, Any] | None = None,
) -> dict[str, Any]:
    train_section = _split_manifest(temp / "train", train_eps, config)
    validation_section = _split_manifest(temp / "validation", validation_eps, config)
    manifest = _manifest_body(
        config=config,
        recipe=recipe,
        sources=sources,
        transform_report=transform_report,
        config_path=config_path,
        train_section=train_section,
        validation_section=validation_section,
        train_eps=train_eps,
        validation_eps=validation_eps,
        joint_names=joint_names,
        profile_camera_names=profile_camera_names,
        profile_hash=profile_hash,
        profile_id=profile_id,
        started=started,
        synthetic=synthetic,
        selection=selection,
        overrides=overrides,
    )
    (temp / "manifest.json").write_text(
        json.dumps(manifest, indent=2, allow_nan=False) + "\n", encoding="utf-8"
    )
    return manifest


__all__ = ["build_manifest"]
