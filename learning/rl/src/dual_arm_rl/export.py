"""Export only qualified RL frames to the lossless LeRobot dataset."""

from __future__ import annotations

from collections import Counter
from dataclasses import dataclass
from io import BytesIO
import json
from pathlib import Path

import numpy as np
from PIL import Image
from robot_dataset_io.writer import write_split

_VERIFY_BATCH_ROWS = 16


@dataclass(frozen=True, slots=True)
class EpisodeFrames:
    """Bound each source read to a single episode, including during verification."""

    export_dir: Path
    seed: int
    global_index: int

    @property
    def rows(self) -> tuple[dict, ...]:
        rows = json.loads((self.export_dir / "frames.json").read_text())["frames"]
        for row in rows:
            row["_vectors"] = {
                "measured": np.asarray(row["measured_positions"], dtype=np.float64),
                "velocity": np.asarray(row["measured_velocities"], dtype=np.float64),
                "applied": np.asarray(row["applied_positions"], dtype=np.float64),
                "contact_force": np.asarray(row["contact_force"], dtype=np.float64),
            }
            if row["reward"] not in (0, 1) or type(row["done"]) is not bool:
                raise ValueError("dataset reward/done must retain sparse original task semantics")
            if any(not np.isfinite(vector).all() for vector in row["_vectors"].values()):
                raise ValueError("non-finite RL dataset values")
        return tuple(rows)


def export_episodes(directories: list[Path], config, output: Path) -> dict:
    """Keep rejects as raw debug data and write no dataset when every episode fails."""
    if output.exists():
        raise FileExistsError(output)
    accepted: list[EpisodeFrames] = []
    rejected: list[dict] = []
    policies: list[dict] = []
    reason_counts: Counter[str] = Counter()
    for directory in directories:
        metadata = json.loads((directory / "episode.json").read_text())
        if metadata.get("recording_complete") is not True:
            raise ValueError(f"cannot export an incomplete RL recording: {directory}")
        physical = metadata["physical_qualified"] is True
        visible = metadata["visibility"]["qualified"] is True
        if metadata["qualified"] is not (physical and visible):
            raise ValueError(f"inconsistent physical or visibility qualification: {directory}")
        if not (physical and visible):
            if "debug" not in directory.resolve().parts:
                raise ValueError("unqualified RL recordings must stay under debug")
            reasons = []
            if not physical:
                reasons.append("physical")
            if not visible:
                reasons.append("visibility")
            reason_counts.update(reasons)
            rejected.append({
                "seed": metadata["seed"],
                "episode_index": metadata["episode_index"],
                "source": str(directory),
                "gates": reasons,
                "visibility_failure_reasons": metadata["visibility"]["failure_reasons"],
            })
            continue
        accepted.append(EpisodeFrames(directory, metadata["seed"], metadata["episode_index"]))
        policies.append({
            "policy_source": metadata["policy_source"],
            "optimizer_steps": metadata["optimizer_steps"],
            "environment_steps": metadata["environment_steps"],
            **({"training_provenance": metadata["training_provenance"]}
               if "training_provenance" in metadata else {}),
        })
    if accepted:
        profile = json.loads(config.profile_path.read_text())
        write_split(
            root=output,
            repo_id=f"local/{output.name}",
            episodes=accepted,
            config=config,
            joint_names=tuple(joint["name"] for joint in profile["joints"]),
            profile_id=profile["profile_id"],
        )
        report = verify_export(accepted, config, output)
    else:
        report = {"frames": 0, "episodes": 0, "images_verified": 0,
                  "pixels_exact": None, "vectors_exact_float32": None}
    report.update({
        "qualified": bool(accepted),
        "eligible_for_training": bool(accepted),
        "qualified_episodes": len(accepted),
        "rejected_episodes": len(rejected),
        "rejection_gate_counts": dict(reason_counts),
        "rejections": rejected,
        "episode_sources": [str(episode.export_dir) for episode in accepted],
        "policies": policies,
    })
    if accepted:
        (output / "collection.json").write_text(json.dumps(report, indent=2) + "\n")
    return report


def verify_export(sources: list[EpisodeFrames], config, output: Path) -> dict:
    """Read bounded Parquet batches in canonical shard order, never a PNG-filled table."""
    import pyarrow.parquet as pq
    from robot_teleop.config import load_teleop_settings
    from robot_teleop.kinematics import EndEffectorKinematics

    profile = json.loads(config.profile_path.read_text())
    joint_names = tuple(joint["name"] for joint in profile["joints"])
    kinematics = EndEffectorKinematics(load_teleop_settings(config.kinematics_path), joint_names)
    paths = sorted((output / "data").rglob("*.parquet"))
    expected = ((episode, row) for episode in sources for row in episode.rows)
    actual = (
        row
        for path in paths
        for batch in pq.ParquetFile(path).iter_batches(batch_size=_VERIFY_BATCH_ROWS)
        for row in batch.to_pylist()
    )
    frames = 0
    for index, (stored, (episode, row)) in enumerate(zip(actual, expected, strict=True)):
        for column, vector in (
            ("observation.state", "measured"),
            ("observation.velocity", "velocity"),
            ("action", "applied"),
            ("observation.contact_force", "contact_force"),
        ):
            np.testing.assert_array_equal(stored[column], row["_vectors"][vector].astype(np.float32))
        ee = [value for pose in kinematics.poses(row["_vectors"]["measured"]).values() for value in pose]
        np.testing.assert_array_equal(stored["observation.ee_pose"], np.asarray(ee, dtype=np.float32))
        # LeRobot materializes shape-(1,) features as scalar Arrow columns.
        scalars = {
            "index": index,
            "source.seed": episode.seed,
            "source.episode_index": episode.global_index,
            "task": config.task_text,
            "reward": row["reward"],
            "done": row["done"],
            "observation.backend_time_ns": row["observation_backend_time_ns"],
            "action.backend_time_ns": row["label_backend_time_ns"],
        }
        for column, value in scalars.items():
            if stored[column] != value:
                raise AssertionError(f"Parquet {column} differs at row {index}")
        for camera in config.camera_names:
            with Image.open(BytesIO(stored[f"observation.images.{camera}"]["bytes"])) as image:
                with Image.open(episode.export_dir / row["rgb"][camera]["path"]) as original:
                    np.testing.assert_array_equal(np.asarray(image), np.asarray(original))
        frames += 1
    return {"frames": frames, "episodes": len(sources), "images_verified": frames * len(config.camera_names),
            "pixels_exact": True, "vectors_exact_float32": True, "ee_representation": "urdf_fk_xyz_rotvec_in_root"}
