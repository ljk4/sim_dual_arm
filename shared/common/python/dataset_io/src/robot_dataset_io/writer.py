"""Unified lossless LeRobot split writer shared by recorded and direct RL episodes."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import numpy as np
from PIL import Image
from robot_dataset_io.errors import ExportError

_NORMALIZED_VECTOR_FEATURES = ("observation.state", "observation.velocity", "action")
SHARD_SIZE_MB = 256


def _stable_vector_statistics(values: np.ndarray) -> dict[str, list]:
    vectors = np.asarray(values, dtype=np.float64)
    result = {
        "min": vectors.min(axis=0).tolist(),
        "max": vectors.max(axis=0).tolist(),
        "mean": vectors.mean(axis=0).tolist(),
        "std": vectors.std(axis=0).tolist(),
        "count": [len(vectors)],
    }
    for name, quantile in (("q01", 0.01), ("q10", 0.1), ("q50", 0.5), ("q90", 0.9), ("q99", 0.99)):
        result[name] = np.quantile(vectors, quantile, axis=0).tolist()
    return result


def _write_vector_statistics(root: Path) -> None:
    """Derive normalization statistics from stored rows with centered float64 variance."""
    import pyarrow as pa
    import pyarrow.parquet as pq

    table = pq.ParquetDataset(root / "data").read(
        columns=["episode_index", *_NORMALIZED_VECTOR_FEATURES]
    )
    indices = table.column("episode_index").to_numpy()
    vectors = {
        key: np.asarray(table.column(key).to_pylist(), dtype=np.float64)
        for key in _NORMALIZED_VECTOR_FEATURES
    }
    episodes = {
        int(index): {
            key: _stable_vector_statistics(values[indices == index])
            for key, values in vectors.items()
        }
        for index in np.unique(indices)
    }
    for path in sorted((root / "meta/episodes").rglob("*.parquet")):
        metadata = pq.read_table(path)
        episode_indices = metadata.column("episode_index").to_pylist()
        for key in _NORMALIZED_VECTOR_FEATURES:
            for statistic in episodes[episode_indices[0]][key]:
                name = f"stats/{key}/{statistic}"
                values = [episodes[index][key][statistic] for index in episode_indices]
                column = pa.array(values, type=metadata.schema.field(name).type)
                metadata = metadata.set_column(metadata.schema.get_field_index(name), name, column)
        pq.write_table(metadata, path)
    path = root / "meta/stats.json"
    stats = json.loads(path.read_text(encoding="utf-8"))
    for key, values in vectors.items():
        stats[key] = _stable_vector_statistics(values)
    path.write_text(json.dumps(stats, indent=2, allow_nan=False) + "\n", encoding="utf-8")


class _EpisodeVideoReader:
    """Decode referenced frames sequentially per episode without staging PNG files."""

    def __init__(self) -> None:
        self._streams: dict[str, tuple[Any, Any, int]] = {}

    def read(self, video_path: str, frame_index: int) -> np.ndarray:
        import av

        state = self._streams.get(video_path)
        if state is None or frame_index < state[2]:
            if state is not None:
                state[0].close()
            container = av.open(video_path)
            container.streams.video[0].thread_type = "AUTO"
            iterator = container.decode(video=0)
            current = 0
        else:
            container, iterator, current = state
        try:
            frame = None
            while current <= frame_index:
                frame = next(iterator)
                current += 1
        except StopIteration as error:
            container.close()
            self._streams.pop(video_path, None)
            raise ExportError(f"video {video_path}: missing frame_index {frame_index}") from error
        self._streams[video_path] = (container, iterator, current)
        assert frame is not None
        return frame.to_ndarray(format="rgb24")

    def close(self) -> None:
        for container, _iterator, _current in self._streams.values():
            container.close()
        self._streams.clear()


def write_split(
    *,
    root: Path,
    repo_id: str,
    episodes: list[Any],
    config: Any,
    joint_names: tuple[str, ...],
    profile_id: str,
    progress: Any | None = None,
    progress_label: str = "",
    include_source_domain: bool = False,
) -> None:
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    from robot_teleop.config import load_teleop_settings
    from robot_teleop.kinematics import EndEffectorKinematics

    has_force = "contact_force" in episodes[0].rows[0]["_vectors"]
    features = config.feature_spec(contact_force=has_force)
    if include_source_domain:
        features["source_domain"] = {"dtype": "string", "shape": (1,), "names": None}
    # LeRobot stores task_index while recording; the final Parquet also carries text.
    features.pop("task")
    kinematics = EndEffectorKinematics(load_teleop_settings(config.kinematics_path), joint_names)
    features["observation.ee_pose"]["names"] = [
        f"{arm}.{axis}"
        for arm in kinematics.arm_names
        for axis in ("x", "y", "z", "rx", "ry", "rz")
    ]
    for key in _NORMALIZED_VECTOR_FEATURES:
        features[key]["names"] = list(joint_names)
    for camera in config.camera_names:
        features[f"observation.images.{camera}"]["names"] = ["height", "width", "channels"]
    dataset = LeRobotDataset.create(
        repo_id=repo_id,
        root=root,
        fps=config.fps,
        features=features,
        robot_type=profile_id,
        use_videos=False,
        data_files_size_in_mb=SHARD_SIZE_MB,
        image_writer_threads=config.image_writer_threads,
    )
    try:
        for episode_index, episode in enumerate(episodes):
            rows = episode.rows
            videos = _EpisodeVideoReader()
            try:
                for _index, row in enumerate(rows):
                    if progress is not None and _index % 10 == 0:
                        progress.detail(
                            f"{progress_label}第 {episode_index + 1} 条 · "
                            f"{_index + 1}/{len(rows)} 帧"
                        )
                    frame: dict[str, Any] = {
                        "observation.state": row["_vectors"]["measured"].astype(np.float32),
                        "observation.velocity": row["_vectors"]["velocity"].astype(np.float32),
                        "action": row["_vectors"]["applied"].astype(np.float32),
                        "observation.backend_time_ns": np.asarray(
                            [row["observation_backend_time_ns"]], dtype=np.int64
                        ),
                        "action.backend_time_ns": np.asarray(
                            [row["label_backend_time_ns"]], dtype=np.int64
                        ),
                        "source.episode_index": np.asarray([episode.global_index], dtype=np.int64),
                        "source.seed": np.asarray([episode.seed], dtype=np.int64),
                        "task": config.task_text,
                        "observation.ee_pose": np.asarray(
                            [
                                value
                                for pose in kinematics.poses(row["_vectors"]["measured"]).values()
                                for value in pose
                            ],
                            dtype=np.float32,
                        ),
                        "reward": np.asarray([row["reward"]], dtype=np.float32),
                        "done": np.asarray([row["done"]], dtype=np.bool_),
                    }
                    if include_source_domain:
                        frame["source_domain"] = episode.source_domain
                    if has_force:
                        frame["observation.contact_force"] = row["_vectors"]["contact_force"].astype(
                            np.float32
                        )
                    for camera in config.camera_names:
                        entry = row["rgb"][camera]
                        if "video" in entry:
                            rgb = videos.read(entry["video"], int(entry["frame_index"]))
                            if rgb.shape != (config.camera_height, config.camera_width, 3):
                                raise ExportError(
                                    f"rgb: {entry['video']}[{entry['frame_index']}] shape {rgb.shape} "
                                    f"!= {(config.camera_height, config.camera_width, 3)}"
                                )
                            frame[f"observation.images.{camera}"] = rgb
                        else:
                            with Image.open(episode.export_dir / entry["path"]) as image:
                                image.load()
                                if image.mode != "RGB":
                                    raise ExportError(f"rgb: {entry['path']} is not RGB")
                                frame[f"observation.images.{camera}"] = np.asarray(image, dtype=np.uint8)
                    dataset.add_frame(frame)
            finally:
                videos.close()
            if progress is not None:
                progress.detail(f"{progress_label}第 {episode_index + 1} 条 · 写入无损图像")
            dataset.save_episode()
            if progress is not None:
                progress.advance()
    finally:
        if progress is not None:
            progress.detail("整理数据集文件")
        dataset.finalize()
    from robot_dataset_io.parquet import finalize_lossless_parquet

    finalize_lossless_parquet(root, task_text=config.task_text, max_bytes=SHARD_SIZE_MB * 1024**2)
    _write_vector_statistics(root)
