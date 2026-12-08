"""Convert and train a small real two-camera ACT, then negotiate with Runtime over gRPC."""

import json
import os
import subprocess
from pathlib import Path

import pytest
import yaml

from dual_arm_learning.config import load_dataset_config
from dual_arm_learning.dataset.dataset import convert
from dual_arm_learning.dataset.transforms import transform_configs
from learning_fixtures import make_select

ROOT = Path(__file__).resolve().parents[3]
SCENARIO = ROOT / "shared/scenarios/marvin/mujoco/stack"
RECIPES = SCENARIO / "configs/learning"


@pytest.mark.skipif(os.environ.get("PHASE2_REAL_ACT") != "1", reason="opt-in real CPU ACT smoke")
def test_subset_checkpoint_and_runtime_keep_full_contract_hashes(tmp_path):
    pytest.importorskip("dual_arm_policy.policy_pb2")
    from act_fixtures import ACTION, OBSERVATION, PROFILE
    from dual_arm_learning.adapters.lerobot_act import load_act_adapter
    from dual_arm_learning.policy_config import load_policy_config
    from dual_arm_runtime.policy_client import PolicyClient
    from dual_arm_runtime.runtime_config import load_runtime_configuration
    from policy_serving.server import PolicyServer
    from robot_contracts.models import RunContext

    debug = tmp_path / "debug"
    dataset = debug / "datasets/lerobot/wrist_only"
    cfg = load_dataset_config(RECIPES / "act_dataset.yaml", ROOT)
    assert len(cfg.camera_names) == 3
    cameras = cfg.camera_names[1:]
    cfg = cfg.model_copy(update={
        "dataset_name": "wrist_only",
        "output_root": dataset,
        "pinned_validation_ids": ("synthetic-001",),
        "cache_root": debug / "cache",
        "transforms": tuple(transform_configs([{"type": "camera_subset", "cameras": list(cameras)}])),
    })
    source = make_select(debug, cfg, first_frames=3, episodes=2)
    exported = convert(config=cfg, select_path=source, synthetic=True)
    assert exported["cameras"] == list(cameras)
    recipe = yaml.safe_load((RECIPES / "act_training.yaml").read_text())
    recipe["data"]["root"] = str(dataset)
    recipe["device"] = "cpu"
    recipe["cache_root"] = str(debug / "cache")
    recipe["model"].update(
        dim_model=16, n_heads=4, dim_feedforward=32, n_encoder_layers=1,
        n_decoder_layers=1, use_vae=False, dropout=0.0,
    )
    recipe["training"].update(batch_size=1, num_workers=0, pin_memory=False, use_amp=False)
    models = debug / "models"
    recipe["checkpoint"]["root"] = str(models)
    recipe["logging"]["root"] = str(debug / "logs")
    training_recipe = debug / "train.yaml"
    training_recipe.write_text(yaml.safe_dump(recipe))
    detail = debug / "train.log"
    run = subprocess.run(
        ["bash", str(ROOT / "learning/lerobot/scripts/train.sh"), "--config", str(training_recipe),
         "--allow-synthetic", "--mode", "smoke", "--max-steps", "1", "--tag", "wrist_only",
         "--no-sample-filter", "--no-visual-augment", "--log-file", str(detail)],
        capture_output=True, text=True, cwd=ROOT, timeout=120,
        env=os.environ | {"OMP_NUM_THREADS": "1", "MKL_NUM_THREADS": "1"},
    )
    assert run.returncode == 0, run.stdout + run.stderr + (detail.read_text() if detail.exists() else "")
    primary, = models.iterdir()
    config = load_policy_config(
        RECIPES / "policy.yaml",
        model_path=primary, robot_profile_path=PROFILE, observation_schema_path=OBSERVATION,
        action_schema_path=ACTION, device="cpu", require_formal=False, port=0,
        preprocess={"mask_cameras": [{"camera_name": cameras[0], "mode": "zero"}]},
    )
    assert config.camera_names == cameras
    runtime = load_runtime_configuration(SCENARIO / "configs/runtime/policy_rollout.yaml", ROOT)
    snap = json.loads(runtime.snapshot_json)
    policy = runtime.recipe.policy
    assert policy.observation_schema_hash == config.observation_schema_hash == snap["observation_hash"]
    assert policy.robot_profile_hash == config.robot_profile_hash == snap["profile_hash"]
    assert runtime.profile.camera_names == tuple(snap["observation"]["camera_names"]) == (
        cfg.camera_names
    )
    adapter = load_act_adapter(config)
    assert adapter.camera_names == cameras
    server = PolicyServer(config, adapter)
    port = server.start()
    client = PolicyClient(
        policy.model_copy(update={"endpoint": f"127.0.0.1:{port}"}),
        runtime.profile, snap["profile"], snap["observation"], snap["action"],
    )
    context = RunContext(
        robot_id=runtime.profile.robot_id, robot_profile_hash=runtime.profile.digest,
        backend_instance_id="offline", time_domain_id="isolated", clock_epoch=1,
        episode_id="wrist-smoke", control_epoch=1,
    )
    try:
        client.connect()
        assert client.required_camera_names == cameras
        assert client.open(context, "wrist-open")
        assert client.required_camera_names == cameras
    finally:
        try:
            client.close()
        finally:
            client.shutdown()
            server.stop(0)
