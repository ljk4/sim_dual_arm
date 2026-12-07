"""Read the project's already converted PNG datasets without a Hub fallback."""

from pathlib import Path
from typing import Any

from .support import TrainingError


def load_local_dataset(root: Path, *, fps: int, chunk_size: int) -> Any:
    """Reject incomplete local metadata/data before invoking the pinned reader."""
    required = ("meta/info.json", "meta/stats.json", "meta/tasks.parquet")
    for name in required:
        if not (root / name).is_file():
            raise TrainingError(f"local dataset file is missing: {root / name}")
    for directory in ("meta/episodes", "data"):
        if not any((root / directory).rglob("*.parquet")):
            raise TrainingError(f"local dataset has no Parquet files: {root / directory}")
    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    class LocalDataset(LeRobotDataset):
        def _download(self, *args: Any, **kwargs: Any) -> None:
            raise TrainingError(f"local dataset is incomplete or unreadable: {root}")

    return LocalDataset(
        repo_id="local/converted-png",
        root=root,
        revision="local",
        force_cache_sync=False,
        delta_timestamps={"action": [i / fps for i in range(chunk_size)]},
        tolerance_s=1e-4,
    )
