"""Exercise the actual RL Parquet writer without requiring an EGL context."""

import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from PIL import Image

from dual_arm_learning.config import load_dataset_config
from dual_arm_rl import export as rl_export
from dual_arm_rl.collector import resolve_dataset_recipe
from robot_backend_sim.common.rl_env.environment import start_without_repositioning

ROOT = Path(__file__).resolve().parents[3]
RECIPE = ROOT / "shared/scenarios/marvin/mujoco/stack/configs/learning/act_dataset.yaml"


@pytest.fixture
def collection(tmp_path):
    config = load_dataset_config(RECIPE, ROOT).model_copy(update={"image_writer_threads": 0})
    episodes = []
    for index in range(3):
        episode = tmp_path / "debug" / "episodes" / f"episode-{index}"
        episode.mkdir(parents=True)
        episodes.append(episode)
        rows = []
        for frame in range(2):
            rgb = {}
            for camera_index, camera in enumerate(config.camera_names):
                path = f"{camera}-{frame}.png"
                pixels = np.zeros((config.camera_height, config.camera_width, 3), dtype=np.uint8)
                pixels[:, :, :] = (index + 1, camera_index + 20, frame + 40)
                pixels[0, 0] = (250, 100, 3)
                Image.fromarray(pixels).save(episode / path)
                rgb[camera] = {"path": path}
            rows.append({
                "observation_backend_time_ns": frame * 34_000_000,
                "label_backend_time_ns": (frame + 1) * 34_000_000,
                "measured_positions": [index / 10] * config.state_dim,
                "measured_velocities": [-frame / 10] * config.state_dim,
                "applied_positions": [frame / 10] * config.state_dim,
                "contact_force": [[1, -2, 3], [-4, 5, 6], [7, 8, -9], [10, -11, 12]],
                "reward": 0.0,
                "done": False,
                "rgb": rgb,
            })
        (episode / "frames.json").write_text(json.dumps({"frames": rows}))
        (episode / "episode.json").write_text(json.dumps({
            "recording_complete": True,
            "qualified": index != 1,
            "physical_qualified": index != 1,
            "visibility": {"qualified": index != 1, "failure_reasons": [] if index != 1 else ["low pixels"]},
            "seed": 7200 + index,
            "episode_index": index,
            "policy_source": "synthetic_export_fixture",
            "optimizer_steps": 2,
            "environment_steps": 32,
        }))

    return config, episodes


def test_mixed_collection_round_trips_only_qualified_frames(tmp_path, monkeypatch, collection):
    config, episodes = collection
    # Force multiple batches even for tiny fixtures, then inspect the actual dataset.
    monkeypatch.setattr(rl_export, "_VERIFY_BATCH_ROWS", 1)
    output = tmp_path / "parquet"
    report = rl_export.export_episodes(episodes, config, output)
    assert report["qualified"] and report["eligible_for_training"]
    assert report["qualified_episodes"] == 2 and report["rejected_episodes"] == 1
    assert report["rejection_gate_counts"] == {"physical": 1, "visibility": 1}
    assert report["rejections"][0]["visibility_failure_reasons"] == ["low pixels"]
    assert Path(report["rejections"][0]["source"]).is_relative_to(tmp_path / "debug")
    assert report["episode_sources"] == [str(episodes[0]), str(episodes[2])]
    assert episodes[1].is_dir()
    assert report["frames"] == 4 and report["images_verified"] == 12
    assert report["pixels_exact"] and report["vectors_exact_float32"]
    assert json.loads((output / "collection.json").read_text()) == report


def test_all_rejected_produces_no_parquet_and_requires_debug(tmp_path, collection):
    config, episodes = collection
    output = tmp_path / "parquet"
    report = rl_export.export_episodes([episodes[1]], config, output)
    assert not report["qualified"] and not report["eligible_for_training"]
    assert report["rejected_episodes"] == 1
    assert report["frames"] == report["images_verified"] == 0
    assert not output.exists()
    bad_location = episodes[1].rename(tmp_path / "not-debug")
    with pytest.raises(ValueError, match="must stay under debug"):
        rl_export.export_episodes([bad_location], config, output)


def test_selected_slots_never_fall_back_to_act(tmp_path):
    act, pi05 = (tmp_path / name for name in ("act.yaml", "pi05.yaml"))
    references = {
        "learning.act.dataset": SimpleNamespace(path=act),
        "learning.pi05.dataset": SimpleNamespace(path=pi05),
    }
    assert resolve_dataset_recipe(references, "pi05") == pi05
    with pytest.raises(ValueError, match="select --policy-family"):
        resolve_dataset_recipe(references, None)
    with pytest.raises(ValueError, match="declares no dataset"):
        resolve_dataset_recipe(references, "other")
    references["learning.act.dataset"].path = pi05
    assert resolve_dataset_recipe(references, None) == pi05


def test_start_cannot_invalidate_rendered_frame_zero():
    data = SimpleNamespace(qpos=np.zeros(2))
    env = SimpleNamespace(scene=SimpleNamespace(data=data))

    def start(*, seed, episode_id):
        assert seed == 42 and episode_id == "example"

    evaluator = SimpleNamespace(start=start)
    start_without_repositioning(env, evaluator, seed=42, episode_id="example")

    def moved(**kwargs):
        data.qpos[0] = 0.01

    evaluator.start = moved
    with pytest.raises(RuntimeError, match="changed qpos"):
        start_without_repositioning(env, evaluator, seed=42, episode_id="example")
