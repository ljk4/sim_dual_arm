import json
from pathlib import Path
from types import SimpleNamespace

import pytest
from dual_arm_learning.config import load_dataset_config
from dual_arm_learning.dataset import _validate_export, configure_local_caches
from robot_dataset_io.errors import ExportError
from dual_arm_learning.dataset import dataset as dataset_mod
from dual_arm_learning.dataset.split import recording_split
from learning_fixtures import make_export, profile_hash
from model_helpers import replace

ROOT = Path(__file__).resolve().parents[3]
SCENARIO = ROOT / "shared/scenarios/marvin/mujoco/stack"


@pytest.fixture
def config(tmp_path):
    value = load_dataset_config(SCENARIO / "configs/learning/act_dataset.yaml", ROOT)
    return replace(value, output_root=tmp_path / "output", cache_root=tmp_path / "cache")


def test_split_uses_original_ids_across_reordering_aliases_and_subsets(config, monkeypatch, tmp_path):
    entries = [
        {"attempt_id": f"attempt-{i}", "seed": i, "attempt_dir": str(tmp_path / str(i))}
        for i in range(50)
    ]

    def predict(entry, _config, _profile_hash):
        return SimpleNamespace(**entry, source_domain="sim", source_facts={"episode_id": f"original-{entry['seed']}"})

    def run(rows, recipe=config):
        select = {"status": "SELECTED", "qualified": len(rows), "selected": rows}
        all_episodes = dataset_mod._read_source_episodes(select, recipe, "profile")
        train, validation = dataset_mod._partition_episodes(all_episodes, recipe)
        return tuple({ep.source_facts["episode_id"] for ep in side} for side in (train, validation))

    monkeypatch.setattr(dataset_mod, "_predict_episode", predict)
    train, val = run(entries)
    assert train.isdisjoint(val)
    assert len(train | val) == 50
    assert val == {"original-1", "original-21", "original-23", "original-38", "original-43", "original-49"}  # independent fixed hash vector
    alias = {**entries[0], "attempt_id": "other-attempt"}
    assert run([alias, *reversed(entries), entries[0]]) == (train, val)
    subset = [entries[0], entries[6], *entries[20:25]]
    left, right = run(subset, replace(config, dataset_name="subset"))
    assert left <= train and right <= val


@pytest.mark.parametrize(
    ("identities", "pins", "error"),
    [
        (["a", "b"], [], "empty train or validation"),
        (["a", "b"], ["a", "b"], "empty train or validation"),
        (["a", "b"], ["a", "a"], "duplicates"),
        (["a", "b"], ["absent"], "not present"),
    ],
)
def test_invalid_split_pins_are_rejected(identities, pins, error):
    with pytest.raises(ExportError, match=error):
        recording_split(identities, split_seed=0, validation_percent=10, pinned_validation_ids=pins)


def test_pinned_two_episode_pilot():
    assert recording_split(
        ["a", "b"], split_seed=0, validation_percent=10, pinned_validation_ids=["b"]
    ) == {"b"}


def test_named_dataset_rejects_conflicting_existing_assignment(tmp_path):
    existing = tmp_path / "lerobot/base/manifest.json"
    existing.parent.mkdir(parents=True)
    existing.write_text(json.dumps({
        "status": "complete", "synthetic": False,
        "splits": {
            "training": {"episodes": [{"source_facts": {"episode_id": "a"}}]},
            "validation": {"episodes": [{"source_facts": {"episode_id": "b"}}]},
        },
    }))
    a = SimpleNamespace(source_facts={"episode_id": "a"})
    b = SimpleNamespace(source_facts={"episode_id": "b"})
    output = existing.parent.parent / "variant"
    dataset_mod._check_sibling_splits(output, [a], [b])
    with pytest.raises(ExportError, match="split conflicts"):
        dataset_mod._check_sibling_splits(output, [b], [a])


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
        raise AssertionError("_read_source_episodes should not run before output_root validation")

    monkeypatch.setattr(dataset_mod, "_read_source_episodes", _unexpected_resolve)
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
