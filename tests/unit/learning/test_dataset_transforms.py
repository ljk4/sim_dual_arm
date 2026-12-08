"""M3 tests over isolated recordings and the real lossless Parquet writer."""

import io
import json
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest
from PIL import Image
from robot_dataset_io.errors import ExportError

from dual_arm_learning.config import load_dataset_config, load_training_config
from dual_arm_learning.dataset.dataset import convert
from dual_arm_learning.dataset.export import SourceEpisode
from dual_arm_learning.dataset.source_provenance import SourceProvenanceError, verify_source_provenance
from dual_arm_learning.dataset.transforms import apply_pipeline, transform_configs
from dual_arm_learning.dataset_recipe import AdaptiveSlow, DatasetSource
from dual_arm_learning.training.manifest import verify_dataset_manifest, verify_source_identity
from dual_arm_learning.training.support import TrainingError
from learning_fixtures import make_export, write_json

ROOT = Path(__file__).resolve().parents[3]
RECIPES = ROOT / "shared/scenarios/marvin/mujoco/stack/configs/learning"


def _config():
    return load_dataset_config(RECIPES / "act_dataset.yaml", ROOT)


def _episode(values, *, period=40_000_000, phases=None, index=0, gripper=()):
    rows = []
    for i, value in enumerate(values):
        rows.append({
            "observation_backend_time_ns": (i + 1) * period,
            "label_backend_time_ns": (i + 2) * period,
            "raw_chunk_seq": 1,
            "reward": float(i == len(values) - 1),
            "done": i == len(values) - 1,
            "phase": phases[i] if phases else "steady",
            "_vectors": {
                "measured": np.array([value, 0.05]),
                "applied": np.array([value, gripper[i] if gripper else 0.05]),
                "velocity": np.zeros(2),
            },
        })
    return SourceEpisode(
        f"attempt-{index}", index, Path("."), Path("."), index, tuple(rows), {}, {}, "none", {},
    )


UNITS = {"a": "rad", "opening": "m"}
VELOCITY = {"a": 0.1, "opening": 0.01}


def _apply(step, train, val, *, config=None, apply_validation=False):
    config = (config or _config()).model_copy(update={
        "transforms": tuple(transform_configs([step])),
        "apply_transforms_to_validation": apply_validation,
    })
    return apply_pipeline(config, [train], [val], joint_units=UNITS)


def test_trim_retains_both_sides_of_generic_phase_transition_and_real_labels():
    train = _episode([0] * 10, phases=["alpha"] * 5 + ["beta"] * 5)
    val = _episode([0] * 10, index=1)
    step = {"type": "trim_static_physical", "velocity_threshold_si": VELOCITY,
            "position_threshold_si": {"a": 0.01, "opening": 0.001}}
    _, train_out, val_out, reports = _apply(step, train, val)
    assert [row["observation_backend_time_ns"] for row in train_out[0].rows] == [
        train.rows[i]["observation_backend_time_ns"] for i in (0, 4, 5, 9)
    ]
    assert train_out[0].rows[-1]["done"]
    assert len(val_out[0].rows) == 10 and reports[0]["splits"]["validation"]["applied"] is False
    _, _, val_out, _ = _apply(step, train, val, apply_validation=True)
    assert len(val_out[0].rows) == 2


def test_adaptive_slow_reinserts_only_real_anchors_and_rejects_unfixable_jump(tmp_path):
    train = _episode([i * 0.008 for i in range(9)])
    val = _episode([0] * 9, index=1)
    limits = tmp_path / "constraints.yaml"
    limits.write_text("max_step_si: {a: 0.018, opening: 0.005}\n")
    step = {"type": "temporal_resample", "mode": "adaptive_slow", "stride": 4,
            "velocity_threshold_si": VELOCITY, "control_constraints": str(limits)}
    config, result, val_out, report = _apply(step, train, val)
    assert (config.fps, config.action_lead_ns) == (30, 33333333)
    assert report[0]["splits"]["training"]["anchors_reinserted"] == 2
    assert len(result[0].rows) == 5 and len(val_out[0].rows) == 9
    actions = [row["_vectors"]["applied"][0] for row in result[0].rows]
    assert np.max(np.diff(actions)) <= 0.018
    assert set(actions) <= {row["_vectors"]["applied"][0] for row in train.rows}
    with pytest.raises(ExportError, match="cannot satisfy step limits"):
        _apply(step, _episode([0.0, 0.5]), val)


def test_adaptive_slow_step_constraints_schema_and_error_distinguish_controller_file(tmp_path):
    schema = AdaptiveSlow.model_json_schema()
    description = schema["properties"]["control_constraints"]["description"]
    assert "max_step_si" in description and "not a controller" in description
    controller = tmp_path / "controller.yaml"
    controller.write_text("max_accel: 2.0\nposition_tolerance: 0.001\n")
    step = {
        "type": "temporal_resample", "mode": "adaptive_slow", "stride": 2,
        "velocity_threshold_si": VELOCITY, "control_constraints": str(controller),
    }
    with pytest.raises(ExportError, match=r"control_constraints .*max_step_si.*not a controller"):
        _apply(step, _episode([0] * 6), _episode([0] * 6, index=1))


@pytest.mark.parametrize(
    ("grid_ns", "expected_intervals"),
    [(10_000_000, {30_000_000, 40_000_000}), (2_000_000, {32_000_000, 34_000_000})],
    ids=["100-hz", "500-hz"],
)
def test_action_align_uses_exact_recorded_labels_on_quantized_grids(grid_ns, expected_intervals):
    # Ceil the 30 Hz deadlines onto the capture tick grid; this is not nanosecond-rounding
    # of the requested action lead.
    ticks = [(index * 1_000_000_000 + 30 * grid_ns - 1) // (30 * grid_ns) for index in range(10)]
    stamps = [1_000_000_000 + tick * grid_ns for tick in ticks]
    assert {after - before for before, after in zip(stamps[:-1], stamps[1:], strict=True)} == expected_intervals
    rows = _episode(list(range(9)))
    rows = replace(rows, rows=tuple(
        dict(row, observation_backend_time_ns=stamps[i], label_backend_time_ns=stamps[i + 1])
        for i, row in enumerate(rows.rows)
    ))
    validation = replace(rows, global_index=1)
    step = {"type": "action_align", "action_lead_ns": 33_333_333}
    with pytest.raises(ExportError, match="no exact recorded label;.*no tick rounding"):
        _apply(step, rows, validation)
    _, train_out, _, _ = _apply({**step, "action_lead_ns": 100_000_000}, rows, validation)
    assert [row["label_backend_time_ns"] for row in train_out[0].rows] == stamps[3:]
    assert [row["_vectors"]["applied"][0] for row in train_out[0].rows] == list(range(2, 9))
    assert train_out[0].rows[-1]["done"]


@pytest.mark.parametrize("apply_validation", [False, True])
def test_action_align_exact_clock_gripper_bounce_and_uniform_contract(apply_validation):
    train = _episode([0, 1, 2, 3, 4, 5], gripper=[0.05, 0.05, 0.08, 0.05, 0.08, 0.08])
    val = _episode([0] * 6, index=1)
    config = _config().model_copy(update={"fps": 25, "action_lead_ns": 40_000_000})
    step = {"type": "action_align", "action_lead_ns": 80_000_000,
            "gripper_debounce": [{"axis": "opening", "deadband_si": 0.01, "min_frames": 2}]}
    effective, train_out, val_out, report = _apply(step, train, val, config=config, apply_validation=apply_validation)
    assert effective.action_lead_ns == 80_000_000
    assert report[0]["splits"]["validation"]["applied"] is True
    assert [row["_vectors"]["applied"].tolist() for row in train_out[0].rows] == [
        [1, 0.05], [2, 0.05], [3, 0.05], [4, 0.05], [5, 0.08],
    ]
    assert len(val_out[0].rows) == 5
    assert train_out[0].rows[-1]["done"]
    with pytest.raises(ExportError, match="no exact recorded label"):
        _apply({**step, "action_lead_ns": 41_000_000}, train, val, config=config)
    down = {"type": "temporal_resample", "mode": "uniform_downsample", "stride": 2}
    with pytest.raises(ExportError, match="stride must divide"):
        _apply(down, train, val, config=config)


def _partition(manifest):
    return {label: {ep["source_facts"]["episode_id"] for ep in split["episodes"]}
            for label, split in manifest["splits"].items()}


def test_named_multi_source_lossless_variants_and_trainer_checks(tmp_path):
    pq = pytest.importorskip("pyarrow.parquet")
    cfg = _config()
    debug = tmp_path / "debug"
    names = list(json.loads(cfg.profile_path.read_text())["joints"])
    velocity = {axis["name"]: 0.01 for axis in names}
    displacement = {axis["name"]: 0.002 for axis in names}
    source_files = []
    exports = {}
    for source_no, ids in enumerate((("a", "c"), ("b", "d"))):
        other_cfg = cfg
        profile = None
        if source_no:
            profile = debug / "other-backend-profile.json"
            doc = json.loads(cfg.profile_path.read_text())
            doc["profile_id"] = "compatible_second_backend"
            write_json(profile, doc)
            other_cfg = cfg.model_copy(update={"profile_path": profile})
        entries = []
        for seed, identity in enumerate(ids):
            attempt = debug / f"recorded-{identity}"
            exports[identity] = attempt / "export"
            entries.append(make_export(
                attempt_dir=attempt, config=other_cfg, episode_id=identity, seed=seed,
                frames=8, value=0.01, start_ns=1_000_000_000,
            ))
        select = debug / f"select{source_no}.json"
        write_json(select, {"status": "SELECTED", "qualified": 2, "selected": entries})
        source_files.append(DatasetSource(select=select, profile=profile))

    base_config = cfg.model_copy(update={
        "sources": tuple(source_files), "cache_root": debug / "cache",
        "pinned_validation_ids": ("b",), "max_episodes": 2,
    })
    experiments = {
        "base": [],
        "trim_static": [{"type": "trim_static_physical", "velocity_threshold_si": velocity,
                         "position_threshold_si": displacement}],
        "slow_ds2x": [{
            "type": "temporal_resample", "mode": "adaptive_slow", "stride": 2,
            "velocity_threshold_si": velocity,
            "control_constraints": {"max_step_si": displacement},
        }],
        "uniform_ds2x": [
            {"type": "camera_subset", "cameras": [cfg.camera_names[1]]},
            {"type": "temporal_resample", "mode": "uniform_downsample", "stride": 2},
        ],
    }
    results = {}
    for name, steps in experiments.items():
        output = debug / "datasets/lerobot" / name
        recipe = base_config.model_copy(update={
            "dataset_name": name, "output_root": output, "transforms": tuple(transform_configs(steps)),
        })
        manifest = convert(config=recipe, synthetic=True)
        results[name] = manifest
        assert _partition(manifest) == {"training": {"a"}, "validation": {"b"}}
        assert verify_source_identity(cfg, output, expected_name=name) == manifest
        train_config = load_training_config(RECIPES / "act_training.yaml", ROOT).model_copy(update={
            "data_root": output, "mode": "smoke",
        })
        audit = verify_dataset_manifest(train_config, allow_synthetic=True)
        assert audit.dataset.fps == manifest["fps"]
        assert audit.dataset.action_lead_ns == manifest["action_lead_ns"]
        for label, side, identity in (("training", "train", "a"), ("validation", "validation", "b")):
            table = pq.read_table(next((output / side / "data").rglob("*.parquet")))
            assert set(table["source_domain"].to_pylist()) == {"sim"}
            assert table["frame_index"].to_pylist() == list(range(len(table)))
            np.testing.assert_allclose(table["timestamp"].to_numpy(), np.arange(len(table)) / manifest["fps"])
            labels = json.loads((exports[identity] / "labels.json").read_text())["labels"]
            original = {row["observation_backend_time_ns"]: row for row in labels}
            for row in table.to_pylist():
                source = original[row["observation.backend_time_ns"]]
                for camera in manifest["cameras"]:
                    payload = row[f"observation.images.{camera}"]["bytes"]
                    assert payload.startswith(b"\x89PNG")
                    with Image.open(io.BytesIO(payload)) as actual, Image.open(exports[identity] / source["rgb"][camera]["path"]) as expected:
                        np.testing.assert_array_equal(np.asarray(actual), np.asarray(expected))
            assert table["done"].to_pylist()[-1] is True
            assert len(table) == manifest["splits"][label]["frame_count"]

    # The unpinned recording b would flip from validation to training, but would
    # be removed by a cap of 2. Conflict must be detected before truncation.
    conflict_root = debug / "datasets/lerobot/repartitioned"
    with pytest.raises(ExportError, match="split conflicts"):
        convert(config=base_config.model_copy(update={
            "output_root": conflict_root, "dataset_name": "repartitioned",
            "pinned_validation_ids": ("d",),
        }), synthetic=True)
    assert not conflict_root.exists()

    trim, slow, uniform = (results[name] for name in ("trim_static", "slow_ds2x", "uniform_ds2x"))
    assert trim["splits"]["training"]["frame_count"] == 2
    assert trim["splits"]["validation"]["frame_count"] == 8
    assert (slow["fps"], slow["action_lead_ns"]) == (30, 33_333_333)
    assert [slow["splits"][label]["frame_count"] for label in ("training", "validation")] == [5, 8]
    assert (uniform["fps"], uniform["action_lead_ns"]) == (15, 66_666_667)
    assert all(r["splits"]["validation"]["applied"] for r in uniform["transforms"])
    assert [ep["source_index"] for ep in uniform["splits"]["validation"]["episodes"]] == [1]
    assert [uniform["splits"][label]["frame_count"] for label in ("training", "validation")] == [4, 4]
    with pytest.raises(SourceProvenanceError, match="derived dataset cannot reuse"):
        verify_source_provenance(debug, dict(slow, synthetic=False), domain="real")
    path = debug / "datasets/lerobot/uniform_ds2x/manifest.json"
    uniform["transforms"][0]["config"]["type"] = "unknown_transform"
    write_json(path, uniform)
    with pytest.raises(TrainingError, match="invalid dataset transforms"):
        verify_source_identity(cfg, path.parent)
