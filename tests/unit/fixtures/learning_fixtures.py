"""Small synthetic export fixtures for Learning component tests.

The generated files are explicitly synthetic.  They reproduce the accepted
flat export shape (labels with camera order and source facts, raw chunks and
quality) without reading or changing the live campaign.
"""

from __future__ import annotations

import hashlib
import json
from pathlib import Path
from typing import Any

import numpy as np
from dual_arm_learning.config import DatasetConfig
from dual_arm_learning.dataset.split import recording_split
from PIL import Image

CONTROL_GRID_NS = 2_000_000


def capture_times_ns(start_ns: int, *, count: int, fps: int) -> list[int]:
    """Generate capture timestamps on the simulated control grid."""
    ticks_per_second = 1_000_000_000 // CONTROL_GRID_NS
    return [
        start_ns + ((index * ticks_per_second + fps - 1) // fps) * CONTROL_GRID_NS
        for index in range(count)
    ]


def sha256_bytes(payload: bytes) -> str:
    return hashlib.sha256(payload).hexdigest()


def write_json(path: Path, value: object) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def profile_hash(config: DatasetConfig) -> str:
    document = json.loads(config.profile_path.read_text(encoding="utf-8"))
    return hashlib.sha256(
        json.dumps(document, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()
    ).hexdigest()


def make_export(
    *,
    attempt_dir: Path,
    config: DatasetConfig,
    episode_id: str,
    seed: int,
    frames: int,
    value: float,
    start_ns: int,
) -> dict[str, Any]:
    export = attempt_dir / "export"
    export.mkdir(parents=True)
    rows: list[dict[str, Any]] = []
    capture_times = capture_times_ns(start_ns, count=frames + 6, fps=config.fps)
    for index in range(frames):
        observation_ns, label_ns = capture_times[index : index + 2]
        rgb: dict[str, dict[str, Any]] = {}
        for camera_index, camera in enumerate(config.camera_names):
            array = np.zeros((config.camera_height, config.camera_width, 3), dtype=np.uint8)
            array[:, :, 0] = 10 + camera_index * 40 + index
            array[:, :, 1] = 20 + camera_index * 10
            array[:, :, 2] = 30 + index * 2
            png = export / "rgb" / f"{index:04d}" / f"{camera}.png"
            png.parent.mkdir(parents=True, exist_ok=True)
            Image.fromarray(array, "RGB").save(png)
            entry = {
                "path": png.relative_to(export).as_posix(),
                "frame_seq": index + 1,
                "observation_id": index + 1,
                "observation_backend_time_ns": observation_ns,
                "png_sha256": sha256_bytes(png.read_bytes()),
                "rgb_sha256": sha256_bytes(array.tobytes()),
            }
            rgb[camera] = entry
        rows.append(
            {
                "observation_id": index + 1,
                "state_seq": index + 1,
                "capture_source": "observation_index",
                "observation_backend_time_ns": observation_ns,
                "label_backend_time_ns": label_ns,
                "observation_period_ns": label_ns - observation_ns,
                "task_state_sample_backend_time_ns": observation_ns,
                "reward": 1.0 if index == frames - 1 else 0.0,
                "done": index == frames - 1,
                "chunk_seq": 1,
                "command_id": "command",
                "started_backend_time_ns": start_ns,
                "block_end_backend_time_ns": capture_times[-1],
                "applied_positions": [value] * config.state_dim,
                "sampled_positions": [value] * config.state_dim,
                "applied_velocities": [0.0] * config.state_dim,
                "measured_positions": [value] * config.state_dim,
                "measured_velocities": [0.0] * config.state_dim,
                "frame_seqs": [index + 1] * len(config.camera_names),
                "raw_chunk_seq": 1,
                "raw_source_observation_id": 1,
                "raw_source_observation_time_ns": start_ns,
                "phase": "transport",
                "gate_state": "RUNNING",
                "rgb": rgb,
            }
        )
    write_json(
        export / "labels.json",
        {
            "episode_id": episode_id,
            "robot_profile_hash": profile_hash(config),
            "seed": seed,
            "camera_order": list(config.camera_names),
            "action_source": "teacher",
            "task": {"outcome": "succeeded", "reason": "TASK_SUCCEEDED"},
            "runtime": {"outcome": "stopped", "reason": "TASK_SUCCEEDED"},
            "recording": {"complete": True, "failure_reason": ""},
            "summary": {
                "labels": frames,
                "observations": frames,
                "rejected": {},
                "lead_ns": config.action_lead_ns,
                "expected_period_ns": round(1_000_000_000 / config.fps),
                "control_grid_ns": CONTROL_GRID_NS,
                "max_labels": 700,
            },
            "labels": rows,
        },
    )
    write_json(
        export / "raw_predictions.json",
        {
            "predictions": [
                {
                    "chunk_seq": 1,
                    "command_id": "command",
                    "source_observation_id": 1,
                    "source_observation_time_ns": start_ns,
                    "times_from_observation_ns": [
                        (offset + 1) * config.action_lead_ns for offset in range(config.chunk_size)
                    ],
                    "positions": [[value] * config.state_dim for _ in range(config.chunk_size)],
                }
            ],
        },
    )
    write_json(
        export / "quality.json",
        {
            "qualified": True,
            "visibility_qualified": True,
            "trajectory_qualified": True,
            "failure_reasons": [],
        },
    )
    return {"attempt_id": episode_id, "seed": seed, "attempt_dir": str(attempt_dir)}


def make_select(
    root: Path, config: DatasetConfig, *, first_frames: int = 61, episodes: int = 50
) -> Path:
    ids = [f"synthetic-{index:03d}" for index in range(episodes)]
    held = recording_split(
        ids, split_seed=config.split_seed, validation_percent=config.validation_percent,
        pinned_validation_ids=config.pinned_validation_ids,
    )
    selected: list[dict[str, Any]] = []
    for index in range(episodes):
        episode_id = ids[index]
        frames = first_frames if index == 0 else 2
        value = 1.01 if episode_id in held else 0.01
        entry = make_export(
            attempt_dir=root / "attempts" / episode_id,
            config=config,
            episode_id=episode_id,
            seed=10_000 + index,
            frames=frames,
            value=value,
            start_ns=1_000_000_000 + index * 10_000_000_000,
        )
        selected.append(entry)
    select = root / "select.json"
    write_json(
        select,
        {
            "status": "SELECTED",
            "qualified": episodes,
            "selected": selected,
        },
    )
    return select
