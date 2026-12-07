"""Optional measured pad forces retain their four-finger layout through conversion."""

import json
from pathlib import Path

import numpy as np
import pytest
from dual_arm_learning.config import load_dataset_config
from dual_arm_learning.dataset import ExportError
from dual_arm_learning.dataset import dataset as dataset_mod
from dual_arm_learning.dataset.export import _predict_episode, _validate_row_vectors
from learning_fixtures import make_export, profile_hash, sha256_bytes, write_json
from model_helpers import replace
from PIL import Image
from robot_contracts.contact_force import CONTACT_FORCE_SHAPE

ROOT = Path(__file__).resolve().parents[3]
SCENARIO = ROOT / "shared/scenarios/marvin/mujoco/stack"
FORCE_KEY = "observation.contact_force"


@pytest.fixture
def config(tmp_path):
    """Use tiny test images while retaining the real robot's SI and FK contracts."""
    configured = load_dataset_config(SCENARIO / "configs/learning/act_dataset.yaml", ROOT)
    return replace(
        configured,
        camera_width=32,
        camera_height=24,
        image_writer_threads=0,
        output_root=tmp_path / "converted",
        cache_root=tmp_path / "cache",
    )


def _force(frame_index=0):
    # Distinct signs and tangents expose absolute-value, flattening and reordering bugs.
    return np.asarray(
        [
            [1.0, 0.25, -0.5],
            [-2.0, -0.75, 1.5],
            [3.0, 2.25, -2.5],
            [-4.0, -3.75, 3.5],
        ],
        dtype=np.float32,
    ) + np.float32(frame_index / 8)


def _row(config):
    return {
        "done": False,
        "reward": 0.0,
        "task_state_sample_backend_time_ns": 1_000_000_000,
        "observation_backend_time_ns": 1_000_000_000,
        "label_backend_time_ns": 1_034_000_000,
        "applied_positions": [0.01] * config.state_dim,
        "measured_positions": [0.02] * config.state_dim,
        "measured_velocities": [-0.03] * config.state_dim,
    }


@pytest.mark.parametrize("force", [_force().tolist(), np.zeros((4, 3)).tolist()])
def test_optional_force_accepts_signed_matrix_and_measured_zero(config, force):
    row = _row(config)
    row.update(
        contact_force=force, contact_force_backend_time_ns=row["observation_backend_time_ns"]
    )

    vectors = _validate_row_vectors(row, "labels[0]", config)

    assert vectors["contact_force"].shape == CONTACT_FORCE_SHAPE == (4, 3)
    assert vectors["contact_force"].dtype == np.float32
    np.testing.assert_array_equal(vectors["contact_force"], np.asarray(force, dtype=np.float32))
    for key, source in (
        ("applied", "applied_positions"),
        ("measured", "measured_positions"),
        ("velocity", "measured_velocities"),
    ):
        np.testing.assert_array_equal(vectors[key], np.asarray(row[source], dtype=np.float32))


def test_optional_force_absence_does_not_create_zero_measurements(config):
    vectors = _validate_row_vectors(_row(config), "labels[0]", config)
    assert set(vectors) == {"applied", "measured", "velocity"}


@pytest.mark.parametrize(
    "force",
    [
        [],
        4.0,
        [0.0] * 12,
        [[0.0] * 3] * 3,
        [[0.0] * 3] * 5,
        [[0.0] * 2] * 4,
        [[0.0] * 4] * 4,
        [[0.0] * 3] * 3 + [None],
        [[True, 0.0, 0.0]] * 4,
        [["1.0", 0.0, 0.0]] * 4,
        [[float("nan"), 0.0, 0.0]] * 4,
        [[0.0, float("inf"), 0.0]] * 4,
        [[0.0, 0.0, -float("inf")]] * 4,
    ],
    ids=[
        "empty",
        "scalar",
        "flat12",
        "three_fingers",
        "five_fingers",
        "two_axes",
        "four_axes",
        "missing_finger",
        "boolean",
        "string",
        "nan",
        "positive_inf",
        "negative_inf",
    ],
)
def test_optional_force_rejects_incomplete_or_non_numeric_matrix(config, force):
    row = _row(config)
    row.update(
        contact_force=force, contact_force_backend_time_ns=row["observation_backend_time_ns"]
    )
    with pytest.raises(ExportError, match="contact_force"):
        _validate_row_vectors(row, "labels[0]", config)


@pytest.mark.parametrize("sampled", [None, True, 1_000_000_000.0, 1_000_000_001, 1_034_000_000])
def test_optional_force_requires_exact_integer_observation_time(config, sampled):
    row = _row(config)
    row["contact_force"] = _force().tolist()
    if sampled is not None:
        row["contact_force_backend_time_ns"] = sampled
    with pytest.raises(ExportError, match="contact.force"):
        _validate_row_vectors(row, "labels[0]", config)


def _episode(config, tmp_path, *, index, with_force, frames=12):
    entry = make_export(
        attempt_dir=tmp_path / f"attempt-{index}",
        config=config,
        episode_id=f"synthetic-force-{index}",
        seed=index + 1,
        frames=frames,
        value=0.01,
        start_ns=1_000_000_000 + index * 10_000_000_000,
    )
    export = Path(entry["attempt_dir"]) / "export"
    document = json.loads((export / "labels.json").read_text())
    random = np.random.default_rng(900 + index)
    for frame_index, row in enumerate(document["labels"]):
        if with_force:
            row["contact_force"] = _force(index * frames + frame_index).tolist()
            row["contact_force_backend_time_ns"] = row["observation_backend_time_ns"]
        for camera in config.camera_names:
            pixels = random.integers(
                0, 256, (config.camera_height, config.camera_width, 3), dtype=np.uint8
            )
            record = row["rgb"][camera]
            path = export / record["path"]
            Image.fromarray(pixels).save(path, format="PNG")
            record["png_sha256"] = sha256_bytes(path.read_bytes())
            record["rgb_sha256"] = sha256_bytes(pixels.tobytes())
    write_json(export / "labels.json", document)
    return _predict_episode(
        {**entry, "attempt_dir": Path(entry["attempt_dir"]), "global_index": index},
        config,
        profile_hash(config),
    )


@pytest.mark.parametrize("missing", ["within_episode", "across_splits"])
def test_dataset_rejects_mixed_optional_force_before_writing(config, tmp_path, missing):
    train = _episode(config, tmp_path, index=0, with_force=True, frames=2)
    validation = _episode(
        config, tmp_path, index=1, with_force=missing != "across_splits", frames=2
    )
    if missing == "within_episode":
        row = train.rows[1]
        row.pop("contact_force")
        row.pop("contact_force_backend_time_ns")
        row["_vectors"].pop("contact_force")
    destination = tmp_path / "rejected"

    with pytest.raises(ExportError, match="present in every source frame or absent throughout"):
        dataset_mod._write_datasets(
            temp=destination,
            output_name="mixed-force",
            train_eps=[train],
            validation_eps=[validation],
            config=config,
            joint_names=(),
            profile_id="test-profile",
        )

    assert not destination.exists()


@pytest.mark.parametrize("with_force", [False, True], ids=["absent", "four_finger_force"])
def test_real_lerobot_writer_and_resharding_preserve_optional_force(
    config, tmp_path, monkeypatch, with_force
):
    """Exercise the actual image writer, finalizer and reader with a tiny shard cap."""
    pa = pytest.importorskip("pyarrow")
    pq = pytest.importorskip("pyarrow.parquet")
    lerobot = pytest.importorskip("lerobot.datasets.lerobot_dataset")
    from dual_arm_learning.dataset import parquet as parquet_mod

    for name, value in {
        "HF_HOME": str(config.cache_root),
        "HF_DATASETS_CACHE": str(config.cache_root / "datasets"),
        "HF_HUB_OFFLINE": "1",
        "HF_DATASETS_OFFLINE": "1",
        "TRANSFORMERS_OFFLINE": "1",
    }.items():
        monkeypatch.setenv(name, value)
    train = _episode(config, tmp_path, index=0, with_force=with_force)
    validation = _episode(config, tmp_path, index=1, with_force=with_force)
    profile = json.loads(config.profile_path.read_text())
    joint_names = tuple(joint["name"] for joint in profile["joints"])
    finalize = parquet_mod.finalize_lossless_parquet
    caps = {}

    def parquet_size(table):
        sink = pa.BufferOutputStream()
        pq.write_table(table, sink, compression="snappy", row_group_size=32)
        return sink.getvalue().size

    def finalize_with_tiny_cap(root, *, task_text, max_bytes):
        # Only lower the byte budget; the production LeRobot writer and finalizer run intact.
        table = pa.concat_tables(
            [pq.read_table(path) for path in sorted((root / "data").glob("*/*.parquet"))]
        )
        table = table.append_column("task", pa.array([task_text] * len(table)))
        cap = max(parquet_size(table.slice(index, 1)) for index in range(len(table))) + 512
        assert cap < parquet_size(table)
        assert cap < max_bytes
        caps[root] = cap
        finalize(root, task_text=task_text, max_bytes=cap)

    monkeypatch.setattr(parquet_mod, "finalize_lossless_parquet", finalize_with_tiny_cap)
    dataset_mod._write_datasets(
        temp=config.output_root,
        output_name="contact-force",
        train_eps=[train],
        validation_eps=[validation],
        config=config,
        joint_names=joint_names,
        profile_id=profile["profile_id"],
    )

    for split, episode in (("train", train), ("validation", validation)):
        root = config.output_root / split
        shards = sorted((root / "data").glob("*/*.parquet"))
        assert len(shards) > 1
        assert all(path.stat().st_size <= caps[root] for path in shards)
        table = pa.concat_tables([pq.read_table(path) for path in shards])
        assert table["index"].to_pylist() == list(range(len(episode.rows)))
        assert table["task"].to_pylist() == [config.task_text] * len(episode.rows)
        info = json.loads((root / "meta/info.json").read_text())
        assert (FORCE_KEY in info["features"]) is with_force
        assert (FORCE_KEY in table.column_names) is with_force
        assert not (root / "videos").exists()
        for camera in config.camera_names:
            assert info["features"][f"observation.images.{camera}"]["dtype"] == "image"
        reader = lerobot.LeRobotDataset(repo_id=f"local/contact-force-{split}", root=root)
        assert len(reader) == len(episode.rows)
        if with_force:
            feature = info["features"][FORCE_KEY]
            assert feature["dtype"] == "float32"
            assert feature["shape"] == list(CONTACT_FORCE_SHAPE)
            expected = np.stack([row["_vectors"]["contact_force"] for row in episode.rows])
            np.testing.assert_array_equal(np.asarray(table[FORCE_KEY].to_pylist()), expected)
            for index, force in enumerate(expected):
                loaded = reader[index][FORCE_KEY]
                assert tuple(loaded.shape) == CONTACT_FORCE_SHAPE
                np.testing.assert_array_equal(loaded.numpy(), force)
        else:
            assert FORCE_KEY not in reader[0]
