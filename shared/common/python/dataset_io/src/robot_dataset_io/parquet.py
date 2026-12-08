"""Finalize embedded PNG shards with literal task text and a strict byte limit."""

from __future__ import annotations

import json
import shutil
from pathlib import Path

import pyarrow as pa
import pyarrow.parquet as pq

from robot_dataset_io.errors import ExportError


def finalize_lossless_parquet(root: Path, *, task_text: str, max_bytes: int) -> None:
    """Keep episode/frame indices intact while splitting even a single large episode."""
    info_path = root / "meta/info.json"
    info = json.loads(info_path.read_text())
    staging = root / ".parquet-staging"
    staging.mkdir()
    spans: list[tuple[int, int, int, int]] = []
    chunks_size = int(info["chunks_size"])

    def write_shard(table: pa.Table) -> None:
        sink = pa.BufferOutputStream()
        pq.write_table(table, sink, compression="snappy", row_group_size=32)
        buffer = sink.getvalue()
        if buffer.size > max_bytes:
            if len(table) == 1:
                raise ExportError("one lossless image frame exceeds the Parquet shard byte limit")
            middle = len(table) // 2
            write_shard(table.slice(0, middle))
            write_shard(table.slice(middle))
            return
        chunk_index, file_index = divmod(len(spans), chunks_size)
        relative = info["data_path"].format(chunk_index=chunk_index, file_index=file_index)
        path = staging / Path(relative).relative_to("data")
        path.parent.mkdir(parents=True, exist_ok=True)
        with path.open("wb") as stream:
            stream.write(buffer)
        indices = table.column("index")
        spans.append((indices[0].as_py(), indices[-1].as_py() + 1, chunk_index, file_index))

    for path in sorted((root / "data").rglob("*.parquet")):
        table = pq.ParquetFile(path).read()
        table = table.append_column("task", pa.array([task_text] * len(table), type=pa.string()))
        metadata = dict(table.schema.metadata or {})
        hf = json.loads(metadata.get(b"huggingface", b"{}"))
        hf.setdefault("info", {}).setdefault("features", {})["task"] = {
            "dtype": "string",
            "_type": "Value",
        }
        metadata[b"huggingface"] = json.dumps(hf).encode()
        table = table.replace_schema_metadata(metadata)
        rows_per_shard = max(1, int(max_bytes * 0.9 * len(table) / max(1, table.nbytes)))
        for offset in range(0, len(table), rows_per_shard):
            write_shard(table.slice(offset, rows_per_shard))

    for path in sorted((root / "meta/episodes").rglob("*.parquet")):
        table = pq.ParquetFile(path).read()
        starts = table.column("dataset_from_index").to_pylist()
        locations = [
            next((chunk, file) for lo, hi, chunk, file in spans if lo <= start < hi)
            for start in starts
        ]
        for axis, column in enumerate(("data/chunk_index", "data/file_index")):
            position = table.schema.get_field_index(column)
            table = table.set_column(
                position,
                column,
                pa.array(
                    [location[axis] for location in locations], type=table.schema.field(column).type
                ),
            )
        pq.write_table(table, path)

    original = root / ".parquet-original"
    (root / "data").rename(original)
    staging.rename(root / "data")
    shutil.rmtree(original)
    info["features"]["task"] = {"dtype": "string", "shape": [1], "names": None}
    info["data_files_size_in_mb"] = max_bytes / 1024**2
    info_path.write_text(json.dumps(info, indent=2) + "\n")
