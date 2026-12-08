"""Validate the offline Runtime fixture in the ROS-free LeRobot image."""

import io
import json
import os
from pathlib import Path

import numpy as np
import pytest
from PIL import Image

from dual_arm_learning.config import load_dataset_config, load_training_config
from dual_arm_learning.dataset import convert
from dual_arm_learning.training.manifest import verify_dataset_manifest
from dual_arm_learning.training.support import TrainingError
from model_helpers import replace
from robot_dataset_io.errors import ExportError

ROOT = Path(__file__).resolve().parents[3]
RECIPE = ROOT / "shared/scenarios/marvin/mujoco/stack/configs/learning"
PILOT_ROOT = os.environ.get("M2_PILOT_ROOT")


def _read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def _verify_episode(split_dir, expected, cameras, seed, config):
    import pyarrow.parquet as pq

    shards = sorted((split_dir / "data").glob("*/*.parquet"))
    assert shards and not (split_dir / "videos").exists()
    rows = [row for shard in shards for row in pq.read_table(shard).to_pylist()]
    assert len(rows) == len(expected["applied_positions"]) == 4
    for index, row in enumerate(rows):
        assert row["episode_index"] == 0 and row["frame_index"] == index
        assert row["timestamp"] == pytest.approx(index / config.fps)
        assert row["observation.backend_time_ns"] == expected["observation_backend_time_ns"][index]
        assert row["action.backend_time_ns"] == expected["label_backend_time_ns"][index]
        assert row["source.seed"] == seed == expected["seed"]
        assert "observation.contact_force" not in row and "phase" not in row
        np.testing.assert_array_equal(
            row["action"], np.asarray(expected["applied_positions"][index], dtype=np.float32)
        )
        np.testing.assert_array_equal(
            row["observation.state"],
            np.asarray(expected["measured_positions"][index], dtype=np.float32),
        )
        assert len(row["action"]) == 16 and row["action"] != row["observation.state"]
        terminal = expected["done"][index]
        assert terminal is (index == len(rows) - 1)
        assert row["done"] is terminal and row["reward"] == float(terminal)
        for camera in cameras:
            payload = row[f"observation.images.{camera}"]["bytes"]
            assert payload.startswith(b"\x89PNG\r\n\x1a\n")
            with Image.open(io.BytesIO(payload)) as image:
                assert image.format == "PNG" and image.mode == "RGB"
                assert image.size == (config.camera_width, config.camera_height)
                pixels = np.asarray(image)
                np.testing.assert_array_equal(
                    pixels,
                    np.broadcast_to(
                        np.asarray(expected["rgb"][camera][index], dtype=np.uint8), pixels.shape
                    ),
                )


@pytest.mark.skipif(not PILOT_ROOT, reason="requires offline Runtime M2_PILOT_ROOT fixture")
def test_runtime_mcap_fixture_requires_synthetic_and_preserves_parquet(tmp_path):
    root = Path(PILOT_ROOT).resolve()
    fixture = _read_json(root / "expected.json")
    config_path = RECIPE / "act_dataset.yaml"
    config = replace(
        load_dataset_config(config_path, ROOT),
        output_root=tmp_path / "dataset",
        cache_root=tmp_path / "cache",
    )
    episodes = fixture["episodes"]
    config = replace(config, pinned_validation_ids=(episodes[1]["episode_id"],))
    cameras = fixture["camera_order"]
    assert len(episodes) == 2 and tuple(cameras) == config.camera_names
    selected = []
    by_id = {}
    for expected in episodes:
        export_dir = root / expected["source"]
        labels = _read_json(export_dir / "labels.json")
        assert labels["test_only"] is True and labels["action_source"] == "teleop_gamepad"
        attempt_id = expected["episode_id"]
        assert labels["episode_id"] == attempt_id and attempt_id not in by_id
        assert [row["is_active"] for row in labels["labels"]] == expected["is_active"]
        assert all(
            row.get("phase") is None and "contact_force" not in row for row in labels["labels"]
        )
        selected.append(
            {
                "attempt_id": attempt_id,
                "attempt_dir": str(export_dir.parent),
                "seed": labels["seed"],
            }
        )
        by_id[attempt_id] = expected
    selection = tmp_path / "selection.json"
    selection.write_text(json.dumps({"status": "SELECTED", "qualified": 2, "selected": selected}))
    with pytest.raises(ExportError, match="teleop_gamepad training data requires test_only=false"):
        convert(select_path=selection, config=config, config_path=config_path)
    assert not config.output_root.exists()

    manifest = convert(
        select_path=selection, config=config, config_path=config_path, synthetic=True
    )
    assert manifest["status"] == "complete" and manifest["synthetic"] is True
    for split in ("training", "validation"):
        section = manifest["splits"][split]
        assert section["frame_count"] == 4 and section["episode_count"] == 1
        (entry,) = section["episodes"]
        expected = by_id.pop(entry["attempt_id"])
        assert entry["start_backend_time_ns"] == expected["observation_backend_time_ns"][0]
        assert entry["end_backend_time_ns"] == expected["label_backend_time_ns"][-1]
        assert entry["filter_metadata"]["phase"] == [None] * 4
        _verify_episode(
            config.output_root / section["root"], expected, cameras, entry["seed"], config
        )
    assert not by_id

    training = replace(
        load_training_config(RECIPE / "act_training.yaml", ROOT), data_root=config.output_root
    )
    with pytest.raises(TrainingError, match="refusing synthetic data"):
        verify_dataset_manifest(training, require_full=True, allow_synthetic=True)
