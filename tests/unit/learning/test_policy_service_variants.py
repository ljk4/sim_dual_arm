"""Policy recipe overlays preserve scenario, model selection, and binding identity."""

from __future__ import annotations

import json
import os

import pytest
import yaml
from dual_arm_learning import policy_cli, policy_config
from learning_scenario_fixtures import make_tree, sha


@pytest.fixture
def service(tmp_path, monkeypatch):
    tree = make_tree(tmp_path)
    monkeypatch.setenv("PROJECT_ROOT", str(tree.repo))
    monkeypatch.setenv("DATA_ROOT", str(tree.repo / "output"))
    monkeypatch.setenv("ACT_OUTPUT_DIR", "")
    monkeypatch.setenv("ACT_RUN_ID", "")
    model = tmp_path / "model"
    model.mkdir()

    def fixture_contract(values):
        profile = json.loads(values["robot_profile_path"].read_text())
        names = tuple(joint["name"] for joint in profile["joints"])
        return {
            "policy_family": "act",
            "joint_names": names,
            "joint_lower_bounds": tuple(joint["min"] for joint in profile["joints"]),
            "joint_upper_bounds": tuple(joint["max"] for joint in profile["joints"]),
            "action_joint_names": names,
            "camera_names": tuple(camera["name"] for camera in profile["cameras"]),
            "camera_width": profile["cameras"][0]["width"],
            "camera_height": profile["cameras"][0]["height"],
            "action_period_ns": 33_333_333,
            "chunk_size": 60,
        }

    monkeypatch.setattr(policy_config, "resolve_policy_contract", fixture_contract)
    monkeypatch.setattr(policy_cli, "deployment_summary", lambda config: {})
    args = [
        "--robot",
        "synthetic_sim",
        "--backend",
        "mujoco",
        "--task",
        "stack",
        "--shared-root",
        str(tree.shared),
        "--model",
        str(model),
        "--run-id",
        "bound-service",
    ]
    logs = tree.repo / "output/synthetic_sim/mujoco/stack/logs/policy-service/bound-service"
    return tree, model, args, logs


def _variant(tree, fragment):
    recipe = tree.service_recipe.parent / "variants" / "preview.yaml"
    recipe.parent.mkdir(exist_ok=True)
    recipe.write_text(yaml.safe_dump({"extends": f"../{tree.service_recipe.name}", **fragment}))
    return recipe


def test_variant_loads_by_short_name_and_keeps_cli_and_binding(service, monkeypatch):
    tree, model, args, logs = service
    profile = tree.scenario.root / "profiles" / "robot.json"
    variant = _variant(
        tree,
        {
            "service": {"port": 50123},
            "model": {
                "robot_profile_path": os.path.relpath(
                    profile, tree.service_recipe.parent / "variants"
                ),
                "device": "cuda",
                "preprocess": {"mask_cameras": [{"camera_name": "cam_high", "mode": "mean"}]},
                "postprocess": [{"type": "temporal_ensemble", "coeff": 0.2}],
            },
        },
    )
    captured = {}

    class Adapter:
        def summary(self):
            return {}

    monkeypatch.setattr(policy_cli, "load_act_adapter", lambda config: Adapter())

    def fake_serve(config, _adapter, **kwargs):
        captured.update(config=config, snapshot=kwargs["snapshot"], logs=kwargs["log_directory"])
        return 0

    monkeypatch.setattr(policy_cli, "serve_forever", fake_serve)
    assert policy_cli.main([*args, "--variant", "preview", "--device", "cpu"]) == 0
    config = captured["config"]
    assert config.port == 50123
    assert config.device == "cpu"
    assert config.model_path == model.resolve()
    assert config.robot_profile_path == profile.resolve()
    assert config.preprocess.mask_cameras[0].mode == "mean"
    assert config.postprocess[0].coeff == 0.2
    assert captured["logs"] == logs
    snapshot = captured["snapshot"]
    assert snapshot["service"]["port"] == 50123
    assert snapshot["selection"]["binding"]["sha256"] == sha(tree.scenario.binding_path)
    assert snapshot["config"]["variant"] == {
        "baseline": {
            "path": str(tree.service_recipe.resolve()),
            "sha256": sha(tree.service_recipe),
        },
        "variant": {"path": str(variant.resolve()), "sha256": sha(variant)},
    }


@pytest.mark.parametrize(
    ("fragment", "message"),
    [
        ({"postprocess": {}}, "unknown fields"),
        ({"model": {"typo": True}}, "unknown fields"),
        ({"model": {"robot_profile_path": "../alternate.json"}}, "must match the scenario binding"),
        ({"model": {"model_path": "../alternate_model"}}, "existing --model flag"),
        ({"service": {"chunk_size": 15}}, "unknown fields"),
        ({"model": {"require_formal": False}}, "baseline safety guard"),
        ({"model": {"max_prediction_corrections": {"left_joint1": 0.5}}}, "baseline safety guard"),
        ({"model": {"soft_prediction_corrections": {"left_joint1": 0.5}}}, "baseline safety guard"),
        ({"model": {"max_consecutive_soft_overruns": 1}}, "baseline safety guard"),
        ({"service": {"test_only": True}}, "baseline admission"),
    ],
)
def test_variant_rejects_unknown_fields_and_contract_changes_before_serving(
    service, monkeypatch, fragment, message
):
    tree, _, args, logs = service
    _variant(tree, fragment)

    def unexpected_adapter(*args, **kwargs):
        pytest.fail("invalid variant reached adapter loading")

    monkeypatch.setattr(policy_cli, "load_act_adapter", unexpected_adapter)
    assert policy_cli.main([*args, "--variant", "preview"]) == 1
    failure = json.loads((logs / "startup_failure.json").read_text())
    assert failure["stage"] == "config"
    assert message in failure["error"]


def test_direct_policy_recipe_cannot_select_variant():
    with pytest.raises(SystemExit) as error:
        policy_cli.main(["--config", "policy.yaml", "--variant", "preview"])
    assert error.value.code == 2



def test_mode_flags_choose_one_family_and_report_ambiguous_candidates(service, monkeypatch):
    tree, _, args, logs = service
    args = args[:args.index("--model")] + args[args.index("--model") + 2:]
    models = tree.repo / "output/synthetic_sim/mujoco/stack/models"
    original = models / "act_20260101_003030_base"
    def publish(path):
        path.mkdir(parents=True)
        (path / "model.safetensors").touch()
        (path / "training_args.yaml").touch()

    publish(original)
    publish(models / "pi05_20260102_003030_tag")
    publish(models / "act_post_20260103_003030")
    (models / "act_20260105_003030_unfinished").mkdir()
    received = {}

    class Adapter:
        def summary(self):
            return {}

    monkeypatch.setattr(policy_cli, "load_act_adapter", lambda config: Adapter())

    def fake_serve(config, _adapter, **kwargs):
        received.update(config=config, snapshot=kwargs["snapshot"])
        return 0

    monkeypatch.setattr(policy_cli, "serve_forever", fake_serve)
    assert policy_cli.main(args) == 0
    assert received["config"].model_path == original
    assert received["snapshot"]["model_source"]["source"] == "only_candidate"

    for name in ("act_20260102_003030_trim_s9", "act_20260102_003030_trim_s10", "act_20260102_003030_trim_best"):
        publish(models / name)
    assert policy_cli.main(args) == 1
    failure = json.loads((logs / "startup_failure.json").read_text())
    assert "multiple act models" in failure["error"]
    assert "act_20260102_003030_trim_best" in failure["error"]
    assert "act_20260101_003030_base" in failure["error"]
    assert "pi05_" not in failure["error"]
    assert "unfinished" not in failure["error"]

    selected = "act_20260102_003030_trim_s9"
    assert policy_cli.main([*args, "--model", selected]) == 0
    assert received["config"].model_path == models / selected
    assert received["snapshot"]["model_source"]["source"] == "cli"
    assert policy_cli.main([*args, "--latest"]) == 0
    assert received["config"].model_path == models / "act_20260102_003030_trim_best"

    with pytest.raises(SystemExit) as error:
        policy_cli.main([*args, "--model", selected, "--latest"])
    assert error.value.code == 2


@pytest.mark.parametrize("name", [".hidden", "a..b", "white space", "a\\b", ""])
def test_model_short_name_must_be_safe(service, name):
    _, _, args, logs = service
    args[args.index("--model") + 1] = name
    assert policy_cli.main(args) == 1
    failure = json.loads((logs / "startup_failure.json").read_text())
    assert "safe directory segment" in failure["error"]


def test_model_short_name_cannot_follow_symlink_out_of_scenario(service):
    tree, model, args, logs = service
    outside_name = "act_20261208_120000_outside"
    candidate = tree.repo / "output/synthetic_sim/mujoco/stack/models" / outside_name
    candidate.parent.mkdir(parents=True)
    candidate.symlink_to(model, target_is_directory=True)
    args[args.index("--model") + 1] = outside_name
    assert policy_cli.main(args) == 1
    failure = json.loads((logs / "startup_failure.json").read_text())
    assert "escapes the scenario" in failure["error"]



def test_model_short_name_cannot_read_payload_symlink_outside_bundle(service):
    tree, model, args, logs = service
    name = "act_20261208_120000_payload"
    candidate = tree.repo / "output/synthetic_sim/mujoco/stack/models" / name
    candidate.mkdir(parents=True)
    outside = model / "model.safetensors"
    outside.write_bytes(b"outside")
    (candidate / "model.safetensors").symlink_to(outside)
    args[args.index("--model") + 1] = name
    assert policy_cli.main(args) == 1
    failure = json.loads((logs / "startup_failure.json").read_text())
    assert "escapes the scenario" in failure["error"]



def test_direct_config_rejects_latest_before_loading(tmp_path, monkeypatch, capsys):
    from dual_arm_learning import policy_cli

    monkeypatch.setenv("ACT_OUTPUT_DIR", str(tmp_path / "logs"))
    with pytest.raises(SystemExit) as error:
        policy_cli.main(["--config", str(tmp_path / "not-read.yaml"), "--latest"])
    assert error.value.code == 2
    assert "--config cannot be combined with --latest" in capsys.readouterr().err
    assert not (tmp_path / "logs").exists()


@pytest.mark.parametrize("value", ["0", "65536", "-1", "not-a-port", "7.5"])
def test_port_outside_listener_range_is_rejected_by_cli(value, capsys):
    with pytest.raises(SystemExit) as error:
        policy_cli.parse_arguments(["--port", value])
    assert error.value.code == 2
    assert "port must be an integer in 1..65535" in capsys.readouterr().err


def test_scenario_port_wins_variant_and_separates_same_second_logs(service, monkeypatch, capsys):
    tree, _, args, existing_logs = service
    args = args[:args.index("--run-id")]
    _variant(tree, {"service": {"port": 50100}})
    monkeypatch.setattr(policy_cli.time, "strftime", lambda _: "20261208_120000")
    launches = []

    class Adapter:
        def summary(self):
            return {}

    def capture(config, _adapter, **kwargs):
        launches.append((config, kwargs["log_directory"], kwargs["run_id"], kwargs["snapshot"]))
        return 0

    monkeypatch.setattr(policy_cli, "load_act_adapter", lambda config: Adapter())
    monkeypatch.setattr(policy_cli, "serve_forever", capture)
    for port in ("50101", "50102"):
        assert policy_cli.main([*args, "--variant", "preview", "--port", port]) == 0
    assert policy_cli.main([*args, "--variant", "preview"]) == 0
    startup = capsys.readouterr().out
    for (config, logs, run_id, snapshot), port in zip(launches, (50101, 50102, 50100), strict=True):
        assert config.port == port
        assert snapshot["service"]["port"] == port
        suffix = f"_p{port}" if port != 50100 else ""
        assert run_id == f"policy_20261208_120000{suffix}"
        assert logs == existing_logs.parent / run_id
        if port != 50100:
            assert snapshot["overrides"]["port"] == {"value": port, "source": "argument"}
        else:
            assert "port" not in snapshot.get("overrides", {})
        assert f"{config.bind_address}:{port}" in startup


@pytest.mark.parametrize("port", ["1", "65535"])
def test_direct_recipe_accepts_port_endpoints_and_records_the_override(service, monkeypatch, port):
    tree, model, _, _ = service
    launches = []

    class Adapter:
        def summary(self):
            return {}

    def capture(config, _adapter, **kwargs):
        launches.append((config, kwargs["snapshot"], kwargs["log_directory"]))
        return 0

    monkeypatch.setattr(policy_cli, "load_act_adapter", lambda config: Adapter())
    monkeypatch.setattr(policy_cli, "serve_forever", capture)
    logs = tree.repo / "direct-logs"
    assert policy_cli.main([
        "--config", str(tree.service_recipe),
        "--model", str(model),
        "--port", port,
        "--output-dir", str(logs),
        "--robot-profile", str(tree.scenario.root / "profiles" / "robot.json"),
    ]) == 0
    config, snapshot, actual_logs = launches[0]
    assert config.port == snapshot["service"]["port"] == int(port)
    assert snapshot["overrides"]["port"] == {"value": int(port), "source": "argument"}
    assert actual_logs == logs
