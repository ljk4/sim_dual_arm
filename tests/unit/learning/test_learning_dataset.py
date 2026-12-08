import json
import random
from pathlib import Path
from types import SimpleNamespace

import pytest
from dual_arm_learning.config import load_dataset_config
from dual_arm_learning.dataset import _validate_export, configure_local_caches
from robot_dataset_io.errors import ExportError
from dual_arm_learning.dataset import dataset as dataset_mod
from learning_fixtures import make_export, profile_hash
from model_helpers import replace

ROOT = Path(__file__).resolve().parents[3]
SCENARIO = ROOT / "shared/scenarios/marvin/mujoco/stack"


@pytest.fixture
def config(tmp_path):
    value = load_dataset_config(SCENARIO / "configs/learning/act_dataset.yaml", ROOT)
    return replace(value, output_root=tmp_path / "output", cache_root=tmp_path / "cache")


@pytest.mark.parametrize(
    ("count", "percent", "validation_positions"),
    [
        (50, 10, [2, 16, 24, 26, 48]),
        (60, 10, [14, 16, 24, 30, 32, 38]),
        (50, 6, [24, 26, 48]),
        (2, 10, [1]),
    ],
)
def test_ordered_selection_is_partitioned_by_recipe(
    config, tmp_path, monkeypatch, count, percent, validation_positions
):
    config = replace(config, validation_percent=percent)
    entries = [
        {"attempt_id": f"episode-{seed}", "seed": seed, "attempt_dir": str(tmp_path / str(seed))}
        for seed in range(count, 0, -1)
    ]
    visited = []

    def predict(entry, _config, _profile_hash):
        visited.append(entry["attempt_id"])
        return SimpleNamespace(**entry)

    monkeypatch.setattr(dataset_mod, "_predict_episode", predict)
    selection = {"status": "SELECTED", "qualified": count, "selected": entries}
    global_rng_state = random.getstate()
    train, validation = dataset_mod._resolve_episodes(selection, config, "profile")
    assert visited == [entry["attempt_id"] for entry in entries]
    assert dataset_mod._resolve_episodes(selection, config, "profile") == (train, validation)
    assert random.getstate() == global_rng_state
    expected_train, expected_val = config.split_counts(count)
    assert len(train) == expected_train
    assert len(validation) == expected_val
    if count != 60:
        assert [episode.global_index for episode in validation] == validation_positions
    assert len(validation) == len({episode.global_index for episode in validation})
    validation_indices = {episode.global_index for episode in validation}
    assert [episode.global_index for episode in train] == [
        index for index in range(count) if index not in validation_indices
    ]


@pytest.mark.parametrize("count", [2, 50])
def test_selection_requires_complete_unpartitioned_unique_entries(config, count):
    selection = {"status": "SELECTED", "qualified": count}
    with pytest.raises(
        ExportError, match=r"select\.qualified: expected at least 2 episodes, got 1"
    ):
        dataset_mod._select_entries({**selection, "qualified": 1, "selected": []}, config)
    with pytest.raises(ExportError, match=r"select\.selected: expected an array"):
        dataset_mod._select_entries({**selection, "training": [], "validation": []}, config)
    with pytest.raises(ExportError, match=rf"select\.selected: expected {count} entries"):
        dataset_mod._select_entries({**selection, "selected": []}, config)
    entries = [
        {"attempt_id": f"episode-{index}", "seed": index, "attempt_dir": str(index)}
        for index in range(count)
    ]
    entries[1]["seed"] = entries[0]["seed"]
    with pytest.raises(ExportError, match="duplicate seed"):
        dataset_mod._select_entries({**selection, "selected": entries}, config)
    entries[1]["seed"] = 1
    entries[1]["attempt_id"] = entries[0]["attempt_id"]
    with pytest.raises(ExportError, match="duplicate attempt_id"):
        dataset_mod._select_entries({**selection, "selected": entries}, config)


def test_validate_export_accepts_capture_labels_and_checks_png_pixels(config, tmp_path):
    make_export(
        attempt_dir=tmp_path / "attempt",
        config=config,
        episode_id="synthetic-ok",
        seed=1,
        frames=3,
        value=0.01,
        start_ns=1_000_000_000,
    )
    export = tmp_path / "attempt" / "export"
    rows, raw, document, quality, facts = _validate_export(export, config, profile_hash(config))
    assert len(rows) == 3
    assert len(raw) == 1
    assert quality["qualified"] is True
    assert facts["quality_qualified"] is True
    assert document["action_source"] == "teacher"
    assert facts["control_grid_ns"] == 2_000_000
    assert [row["label_backend_time_ns"] - row["observation_backend_time_ns"] for row in rows] == [
        34_000_000,
        34_000_000,
        32_000_000,
    ]


@pytest.mark.parametrize("field", ["reward", "done"])
def test_validate_export_rejects_missing_recorded_task_outcomes(config, tmp_path, field):
    make_export(
        attempt_dir=tmp_path / "attempt",
        config=config,
        episode_id="synthetic-missing-outcome",
        seed=1,
        frames=2,
        value=0.01,
        start_ns=1_000_000_000,
    )
    export = tmp_path / "attempt/export"
    path = export / "labels.json"
    document = json.loads(path.read_text())
    del document["labels"][0][field]
    path.write_text(json.dumps(document))
    with pytest.raises(ExportError, match=rf"\.{field}: requires.*recorded"):
        _validate_export(export, config, profile_hash(config))


@pytest.mark.parametrize("source", ("teleop_gamepad", "policy"))
@pytest.mark.parametrize("test_only", (False, True))
def test_non_teacher_source_is_accepted_only_with_real_backend_provenance(
    config, tmp_path, source, test_only
):
    attempt = tmp_path / f"{source}-attempt"
    make_export(
        attempt_dir=attempt,
        config=config,
        episode_id=f"{source}-example",
        seed=1,
        frames=2,
        value=0.01,
        start_ns=1_000_000_000,
    )
    path = attempt / "export/labels.json"
    labels = json.loads(path.read_text())
    labels.update(action_source=source, test_only=test_only)
    path.write_text(json.dumps(labels))
    entry = {
        "attempt_id": f"{source}-example",
        "seed": 1,
        "attempt_dir": attempt,
        "global_index": 0,
    }
    if test_only:
        with pytest.raises(ExportError, match="test_only=false"):
            dataset_mod._predict_episode(entry, config, profile_hash(config))
    else:
        episode = dataset_mod._predict_episode(entry, config, profile_hash(config))
        assert len(episode.rows) == 2


def test_wrong_label_clock_png_hash_and_raw_times_are_rejected(config, tmp_path):
    make_export(
        attempt_dir=tmp_path / "attempt",
        config=config,
        episode_id="synthetic-bad",
        seed=2,
        frames=2,
        value=0.02,
        start_ns=2_000_000_000,
    )
    export = tmp_path / "attempt" / "export"

    labels = json.loads((export / "labels.json").read_text())
    labels["labels"][1]["label_backend_time_ns"] += 1
    (export / "labels.json").write_text(json.dumps(labels))
    with pytest.raises(ExportError, match="label time differs from the next capture"):
        _validate_export(export, config, profile_hash(config))

    labels["labels"][1]["label_backend_time_ns"] -= 1
    (export / "labels.json").write_text(json.dumps(labels))
    png = export / labels["labels"][1]["rgb"]["cam_high"]["path"]
    png.write_bytes(png.read_bytes() + b"x")
    with pytest.raises(ExportError, match="PNG SHA"):
        _validate_export(export, config, profile_hash(config))

    # Rebuild a clean fixture and corrupt the raw future clock instead.
    import shutil

    shutil.rmtree(tmp_path / "attempt")
    make_export(
        attempt_dir=tmp_path / "attempt",
        config=config,
        episode_id="synthetic-bad",
        seed=2,
        frames=2,
        value=0.02,
        start_ns=2_000_000_000,
    )
    raw = json.loads((export / "raw_predictions.json").read_text())
    raw["predictions"][0]["times_from_observation_ns"][0] = 0
    (export / "raw_predictions.json").write_text(json.dumps(raw))
    with pytest.raises(ExportError, match="future times differ from the configured action grid"):
        _validate_export(export, config, profile_hash(config))


def test_quality_true_but_failed_task_or_runtime_is_rejected(config, tmp_path):
    make_export(
        attempt_dir=tmp_path / "attempt",
        config=config,
        episode_id="synthetic-failed",
        seed=3,
        frames=2,
        value=0.03,
        start_ns=3_000_000_000,
    )
    export = tmp_path / "attempt" / "export"
    labels = json.loads((export / "labels.json").read_text())
    labels["task"] = {"outcome": "failed", "reason": "TASK_FAILED"}
    (export / "labels.json").write_text(json.dumps(labels))
    with pytest.raises(ExportError, match="task outcome"):
        _validate_export(export, config, profile_hash(config))

    labels["task"] = {"outcome": "succeeded", "reason": "TASK_SUCCEEDED"}
    labels["runtime"] = {"outcome": "failed", "reason": "RUNTIME_FAILED"}
    (export / "labels.json").write_text(json.dumps(labels))
    with pytest.raises(ExportError, match="runtime outcome"):
        _validate_export(export, config, profile_hash(config))

    labels["runtime"] = {"outcome": "stopped", "reason": "TASK_SUCCEEDED"}
    labels["recording"] = {"complete": False, "failure_reason": "missing frame"}
    (export / "labels.json").write_text(json.dumps(labels))
    with pytest.raises(ExportError, match="recording is not complete"):
        _validate_export(export, config, profile_hash(config))


def test_cache_must_be_writable_and_outside_readonly_data(config, tmp_path, monkeypatch):
    monkeypatch.delenv("LEARNING_CACHE_ROOT", raising=False)
    monkeypatch.delenv("HF_HOME", raising=False)
    data = tmp_path / "readonly-data"
    data.mkdir()
    data.chmod(0o555)
    try:
        with pytest.raises(ExportError, match="inside data root"):
            configure_local_caches(data / "cache", data_root=data)
        cache = configure_local_caches(tmp_path / "rw-cache", data_root=data)
        assert cache == (tmp_path / "rw-cache").resolve()
        assert cache.is_dir()
        assert not (data / "cache").exists()
    finally:
        data.chmod(0o755)


def test_cache_environment_override_is_also_checked_against_data(tmp_path, monkeypatch):
    data = tmp_path / "accepted"
    data.mkdir()
    monkeypatch.setenv("LEARNING_CACHE_ROOT", str(data / "wrong-cache"))
    with pytest.raises(ExportError, match="inside data root"):
        configure_local_caches(tmp_path / "otherwise-valid", data_root=data)


def test_convert_fails_fast_when_output_root_already_exists(config, tmp_path, monkeypatch):
    config.output_root.mkdir(parents=True)

    def _unexpected_resolve(*_args, **_kwargs):
        raise AssertionError("_resolve_episodes should not run before output_root validation")

    monkeypatch.setattr(dataset_mod, "_resolve_episodes", _unexpected_resolve)
    with pytest.raises(ExportError, match="output root already exists"):
        dataset_mod.convert(select_path=tmp_path / "missing-select.json", config=config)


def test_select_entries_remaps_container_data_mount_when_unmounted(config, tmp_path):
    attempt_dir = tmp_path / "output/marvin/mujoco/stack/datasets/raw/formal-00001"
    (attempt_dir / "export").mkdir(parents=True)
    remapped_config = replace(config, project_root=tmp_path)
    selection = {
        "status": "SELECTED",
        "qualified": 2,
        "selected": [
            {
                "attempt_id": "formal:0",
                "seed": 0,
                "attempt_dir": "/data/marvin/mujoco/stack/datasets/raw/formal-00001",
            },
            {
                "attempt_id": "formal:1",
                "seed": 1,
                "attempt_dir": str(attempt_dir),
            },
        ],
    }

    entries = dataset_mod._select_entries(selection, remapped_config)
    assert entries[0]["attempt_dir"] == attempt_dir.resolve()
    assert entries[1]["attempt_dir"] == attempt_dir.resolve()
