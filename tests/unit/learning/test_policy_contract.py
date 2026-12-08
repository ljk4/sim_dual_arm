import json
from pathlib import Path

import pytest

pytest.importorskip("torch")
pytest.importorskip("lerobot")
import yaml
from act_fixtures import ACTION, CAMERAS, OBSERVATION, PROFILE, make_act_model  # noqa: E402
from dual_arm_learning.policy_config import load_policy_config  # noqa: E402
from dual_arm_learning.training.bundle import deployment_summary  # noqa: E402
from fake_provider import load_fake_config
from policy_serving.config import (  # noqa: E402
    PolicyConfigError,
    PolicyServiceConfig,
    parse_policy_config,
)

ROOT = Path(__file__).resolve().parents[3]
CONFIG = ROOT / "shared/scenarios/marvin/mujoco/stack/configs/learning/policy.yaml"
FAKE = ROOT / "tests/fakes/policy/fake_policy.yaml"


def resolve(model: Path, *, require_formal: bool = False):
    return load_policy_config(
        CONFIG,
        model_path=model,
        robot_profile_path=PROFILE,
        observation_schema_path=OBSERVATION,
        action_schema_path=ACTION,
        require_formal=require_formal,
    )


def test_contract_reports_model_identity_and_rejects_synthetic_formal(tmp_path):
    model = make_act_model(tmp_path / "act_20260101_000000")
    contract = resolve(model)
    summary = deployment_summary(contract)
    assert summary["checkpoint_step"] == 10
    assert summary["synthetic"] is True
    assert summary["state_dim"] == 16
    with pytest.raises(PolicyConfigError, match="synthetic"):
        resolve(model, require_formal=True)


def test_contract_rejects_wrong_observation_schema(tmp_path):
    model = make_act_model(tmp_path / "act_20260101_000000")
    wrong = tmp_path / "observation.json"
    document = json.loads(OBSERVATION.read_text())
    document["joint_names"] = list(reversed(document["joint_names"]))
    wrong.write_text(json.dumps(document) + "\n", encoding="utf-8")
    with pytest.raises(PolicyConfigError, match="joint order"):
        load_policy_config(
            CONFIG,
            model_path=model,
            robot_profile_path=PROFILE,
            observation_schema_path=wrong,
            action_schema_path=ACTION,
            require_formal=False,
        )


def test_contract_rejects_a_missing_model(tmp_path):
    with pytest.raises(PolicyConfigError, match="model.safetensors"):
        resolve(tmp_path / "missing")


def test_postprocess_defaults_to_identity_and_rejects_legacy_service_key(tmp_path):
    base = yaml.safe_load(CONFIG.read_text(encoding="utf-8"))
    assert base["model"]["postprocess"] == []
    assert PolicyServiceConfig.model_fields["postprocess"].default == ()
    base["model"]["temporal_ensemble_coeff"] = 0.2
    path = tmp_path / "retired.yaml"
    path.write_text(yaml.safe_dump(base), encoding="utf-8")
    with pytest.raises(PolicyConfigError, match=r"model.temporal_ensemble_coeff"):
        load_policy_config(path)


@pytest.mark.parametrize("step", [
    {"type": "temporal_ensemble", "coeff": True},
    {"type": "temporal_ensemble", "coeff": -0.01},
    {"type": "temporal_ensemble", "coeff": 1.01},
    {"type": "temporal_ensemble", "coeff": float("nan")},
    {"type": "boundary_blend", "steps": 61},
    {"type": "lowpass_ema", "alpha": 0.5, "joint_names": ["not_a_joint"]},
    {"type": "delta_clamp", "joint_names": ["left_joint1"], "max_step_si": {"other": 0.05}},
    {"type": "misspelled"},
])
def test_postprocess_rejects_invalid_specifications(step):
    service = yaml.safe_load(FAKE.read_text(encoding="utf-8"))["service"]
    with pytest.raises(PolicyConfigError, match="postprocess"):
        parse_policy_config({**service, "postprocess": [step]})


def test_postprocess_rejects_multiple_temporal_ensembles():
    service = yaml.safe_load(FAKE.read_text(encoding="utf-8"))["service"]
    with pytest.raises(PolicyConfigError, match="postprocess.*temporal_ensemble.*at most once"):
        parse_policy_config({
            **service,
            "postprocess": [
                {"type": "temporal_ensemble", "coeff": 0.1},
                {"type": "boundary_blend", "steps": 2},
                {"type": "temporal_ensemble", "coeff": 0.2},
            ],
        })


@pytest.mark.parametrize("mask", [
    {"camera_name": "missing", "mode": "zero"},
    {"camera_name": "cam_high", "mode": "noise"},
    {"camera_name": "cam_high", "mode": "noise", "seed": -1},
    {"camera_name": "cam_high", "mode": "mean", "seed": 0},
])
def test_mask_config_rejects_nonmodel_cameras_and_wrong_seed(mask):
    service = yaml.safe_load(FAKE.read_text(encoding="utf-8"))["service"]
    with pytest.raises(PolicyConfigError, match="preprocess"):
        parse_policy_config({**service, "preprocess": {"mask_cameras": [mask]}})


def test_model_internal_temporal_ensemble_remains_disabled(tmp_path):
    from safetensors import safe_open
    from safetensors.torch import save_file

    model = make_act_model(tmp_path / "act_20260101_000000")
    path = model / "model.safetensors"
    with safe_open(path, framework="pt") as src:
        metadata = src.metadata()
        tensors = {key: src.get_tensor(key).clone() for key in src.keys()}
    contract = json.loads(metadata["act_config_json"])
    contract["temporal_ensemble_coeff"] = 0.2
    metadata["act_config_json"] = json.dumps(contract)
    save_file(tensors, path, metadata=metadata)
    with pytest.raises(PolicyConfigError, match="disable internal temporal"):
        resolve(model)


def test_fake_service_config_is_unchanged_by_model_derivation():
    config, settings = load_fake_config(FAKE)
    assert config.chunk_size == 60
    assert settings.fault == "none"



def test_camera_subset_uses_the_model_order_and_full_public_schema(tmp_path):
    from dual_arm_learning.adapters.lerobot_act import load_act_adapter
    from robot_contracts.io import canonical_sha256

    selected = (CAMERAS[-1], CAMERAS[0])
    config = resolve(make_act_model(tmp_path / "subset", cameras=selected))
    assert config.camera_names == selected
    schema = json.loads(OBSERVATION.read_text())
    assert tuple(schema["camera_names"]) == CAMERAS
    assert config.observation_schema_hash == canonical_sha256(schema)
    assert config.robot_profile_hash == canonical_sha256(json.loads(PROFILE.read_text()))
    assert tuple(load_act_adapter(config.model_copy(update={"device": "cpu"})).camera_names) == selected


@pytest.mark.parametrize("mutated", [[], [CAMERAS[0], CAMERAS[0]], ["unknown_camera"]])
def test_model_camera_list_rejects_empty_duplicate_or_foreign_camera(tmp_path, mutated):
    from safetensors import safe_open
    from safetensors.torch import load_file, save_file

    model = make_act_model(tmp_path / "subset", cameras=(CAMERAS[0],))
    weights = model / "model.safetensors"
    tensors = load_file(weights)
    with safe_open(weights, framework="pt") as bundle:
        metadata = bundle.metadata()
    schema = json.loads(metadata["observation_schema_json"])
    schema["cameras"] = mutated
    metadata["observation_schema_json"] = json.dumps(schema)
    save_file(tensors, weights, metadata)
    with pytest.raises(PolicyConfigError, match="camera"):
        resolve(model)
