"""Embedded PNG shards preserve rows and remain readable across episode boundaries."""

import io
import json

import numpy as np
import pytest
from PIL import Image

pa = pytest.importorskip("pyarrow")
pq = pytest.importorskip("pyarrow.parquet")
datasets = pytest.importorskip("datasets")
io_utils = pytest.importorskip("lerobot.datasets.io_utils")

from dual_arm_learning.dataset.parquet import finalize_lossless_parquet  # noqa: E402

IMAGE_KEY = "observation.images.test_camera"
TASK = "将方块放入盒子。 Place the block in the box."


def _parquet_size(table):
    sink = pa.BufferOutputStream()
    pq.write_table(table, sink, compression="snappy", row_group_size=32)
    return sink.getvalue().size


def test_lossless_shards_preserve_pixels_indices_and_cross_shard_episode_reads(tmp_path):
    root = tmp_path / "dataset"
    data = root / "data/chunk-000/file-000.parquet"
    episodes = root / "meta/episodes/chunk-000/file-000.parquet"
    data.parent.mkdir(parents=True)
    episodes.parent.mkdir(parents=True)
    features = datasets.Features(
        {
            "index": datasets.Value("int64"),
            "episode_index": datasets.Value("int64"),
            "frame_index": datasets.Value("int64"),
            "timestamp": datasets.Value("float32"),
            IMAGE_KEY: datasets.Image(),
        }
    )
    random = np.random.default_rng(123)
    pixels = [random.integers(0, 256, (24, 32, 3), dtype=np.uint8) for _ in range(12)]
    rows = []
    for index, array in enumerate(pixels):
        payload = io.BytesIO()
        Image.fromarray(array).save(payload, format="PNG")
        frame_index = index if index < 7 else index - 7
        rows.append(
            {
                "index": index,
                "episode_index": 0 if index < 7 else 1,
                "frame_index": frame_index,
                "timestamp": frame_index / 30,
                IMAGE_KEY: {"bytes": payload.getvalue(), "path": None},
            }
        )
    table = pa.Table.from_pylist(rows, schema=features.arrow_schema)
    pq.write_table(table, data)
    pq.write_table(
        pa.table(
            {
                "episode_index": [0, 1],
                "dataset_from_index": [0, 7],
                "dataset_to_index": [7, 12],
                "length": [7, 5],
                "data/chunk_index": [0, 0],
                "data/file_index": [0, 0],
            }
        ),
        episodes,
    )
    info = {
        "chunks_size": 2,
        "data_path": "data/chunk-{chunk_index:03d}/file-{file_index:03d}.parquet",
        "features": {IMAGE_KEY: {"dtype": "image", "shape": [24, 32, 3], "names": None}},
    }
    (root / "meta/info.json").write_text(json.dumps(info))
    with_task = table.append_column("task", pa.array([TASK] * len(table)))
    cap = max(_parquet_size(with_task.slice(index, 1)) for index in range(len(table))) + 512
    assert cap < _parquet_size(with_task)

    finalize_lossless_parquet(root, task_text=TASK, max_bytes=cap)

    shards = sorted((root / "data").glob("*/*.parquet"))
    assert len(shards) > 1
    assert all(path.stat().st_size <= cap for path in shards)
    rewritten = pa.concat_tables([pq.read_table(path) for path in shards])
    assert rewritten["index"].to_pylist() == list(range(12))
    assert rewritten["episode_index"].to_pylist() == [0] * 7 + [1] * 5
    assert rewritten["frame_index"].to_pylist() == [*range(7), *range(5)]
    assert rewritten["task"].to_pylist() == [TASK] * 12
    for row, expected in zip(rewritten.to_pylist(), pixels, strict=True):
        assert row[IMAGE_KEY]["path"] is None
        assert row[IMAGE_KEY]["bytes"].startswith(b"\x89PNG\r\n\x1a\n")
        with Image.open(io.BytesIO(row[IMAGE_KEY]["bytes"])) as image:
            np.testing.assert_array_equal(np.asarray(image), expected)
    updated_info = json.loads((root / "meta/info.json").read_text())
    assert updated_info["features"]["task"]["dtype"] == "string"

    stored_episodes = pq.read_table(episodes).to_pylist()
    for episode in stored_episodes:
        location = root / info["data_path"].format(
            chunk_index=episode["data/chunk_index"], file_index=episode["data/file_index"]
        )
        assert episode["dataset_from_index"] in pq.read_table(location)["index"].to_pylist()
    assert sum(0 in pq.read_table(path)["episode_index"].to_pylist() for path in shards) > 1

    all_frames = io_utils.load_nested_dataset(root / "data")
    assert list(all_frames["index"]) == list(range(12))
    for episode_index, start, count in ((0, 0, 7), (1, 7, 5)):
        selected = io_utils.load_nested_dataset(root / "data", episodes=[episode_index])
        assert list(selected["index"]) == list(range(start, start + count))
        assert list(selected["frame_index"]) == list(range(count))
        for index in range(count):
            assert selected[index]["task"] == TASK
            np.testing.assert_array_equal(
                np.asarray(selected[index][IMAGE_KEY]), pixels[start + index]
            )
