"""Convert and offline training select variants of the binding's real recipes only."""

from pathlib import Path
from unittest.mock import Mock

import pytest
import yaml

from dual_arm_learning import cli, pi05_training
from dual_arm_learning.training import engine
from learning_scenario_fixtures import fake_convert, fake_train, make_tree, scenario_args, sha

ROOT = Path(__file__).resolve().parents[3]
TRIPLE = "output/synthetic_sim/mujoco/stack"


def _write(path, document):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(yaml.safe_dump(document, sort_keys=False), encoding="utf-8")
    return path


def test_convert_variant_keeps_binding_profile_and_artifact_routes(tmp_path, monkeypatch):
    tree = make_tree(tmp_path)
    variant = _write(
        tree.dataset_recipe.parent / "variants" / "low.yaml",
        {
            "extends": "../dataset.yaml",
            "profile": "../../profiles/robot.json",
            "validation_percent": 20,
            "output_root": "other",
            "cache_root": "other",
            "sources": [{"select": "other.json"}],
        },
    )
    received = {}
    monkeypatch.setattr(cli, "convert", fake_convert(received))
    assert cli.main(scenario_args(tree, "convert", "--variant", "low")) == 0
    config = received["config"]
    assert config.validation_percent == 20
    assert config.profile_path == tree.scenario.root / "profiles/robot.json"
    assert config.select_path == variant.parent / "other.json"
    assert config.output_root == tree.repo / TRIPLE / "datasets/lerobot/base"
    assert config.cache_root == tree.repo / TRIPLE / "debug/learning-cache"
    assert received["selection"]["recipe_variant"] == {
        "baseline": {"path": str(tree.dataset_recipe), "sha256": sha(tree.dataset_recipe)},
        "variant": {"path": str(variant), "sha256": sha(variant)},
    }
    assert received["selection"]["effective_config"]["validation_percent"] == 20


@pytest.mark.parametrize(("overlay", "expected"), [
    ({"profile": "unbound.json"}, "differs from the scenario robot profile"),
    ({"profile": None}, "profile"),
    ({"misspelled": True}, "misspelled"),
])
def test_convert_variant_still_enforces_profile_and_strict_fields(
    tmp_path, monkeypatch, capsys, overlay, expected,
):
    tree = make_tree(tmp_path)
    _write(tree.dataset_recipe.parent / "variants" / "bad.yaml",
           {"extends": "../dataset.yaml", **overlay})
    convert = Mock(side_effect=AssertionError("must reject before conversion"))
    monkeypatch.setattr(cli, "convert", convert)
    assert cli.main(scenario_args(tree, "convert", "--variant", "bad")) == 1
    assert expected in capsys.readouterr().err
    convert.assert_not_called()


def test_act_variant_uses_layer_local_paths_and_cli_preserves_scenario_roots(
    tmp_path, monkeypatch,
):
    tree = make_tree(tmp_path)
    base = yaml.safe_load(tree.training_recipe.read_text())
    base["data"]["sample_filter"] = "base-rule.yaml"
    _write(tree.training_recipe, base)
    variant = _write(
        tree.training_recipe.parent / "variants" / "compact.yaml",
        {
            "extends": "../training.yaml",
            "mode": "overfit",
            "training": {"batch_size": 1},
            "data": {"sample_filter": None, "root": "not-the-scenario-output"},
            "model": {"weights": {"path": "local.pth"}},
            "checkpoint": {"root": "no-checkpoints-here"},
            "logging": {"root": "no-logs-here"},
        },
    )
    received = {}
    monkeypatch.setattr(engine, "train", fake_train(received))
    assert cli.main(scenario_args(
        tree, "train", "--variant", "compact", "--data-root", str(tmp_path / "custom"),
        "--mode", "smoke", "--no-visual-augment",
    )) == 0
    cfg = received["config"]
    assert cfg.source == tree.training_recipe and cfg.sha256 != sha(tree.training_recipe)
    assert cfg.dataset_config_path == tree.dataset_recipe
    assert cfg.sample_filter is None and cfg.model.weights_path == variant.parent / "local.pth"
    assert cfg.mode == "smoke" and cfg.batch_size == 1 and not cfg.visual_augmentation.enabled
    assert cfg.data_root == tmp_path / "custom"
    assert cfg.cache_root == tree.repo / TRIPLE / "debug/learning-cache"
    assert cfg.checkpoint.root == tree.repo / TRIPLE / "models"
    assert cfg.logging.root == tree.repo / TRIPLE / "logs/training"
    assert received["kwargs"]["selection"]["effective_config"]["mode"] == "smoke"


def test_act_without_variant_explicit_data_root_retains_scenario_artifact_roots(
    tmp_path, monkeypatch,
):
    tree = make_tree(tmp_path)
    received = {}
    monkeypatch.setattr(engine, "train", fake_train(received))
    assert cli.main(scenario_args(tree, "train", "--data-root", str(tmp_path / "custom"))) == 0
    config = received["config"]
    assert config.data_root == tmp_path / "custom"
    assert config.checkpoint.root == tree.repo / TRIPLE / "models"
    assert config.logging.root == tree.repo / TRIPLE / "logs/training"
    assert config.cache_root == tree.repo / TRIPLE / "debug/learning-cache"
    assert config.sha256 == sha(tree.training_recipe)


def test_pi05_variant_preserves_multi_source_list_and_pins_generated_artifacts(
    tmp_path, monkeypatch, capsys,
):
    tree = make_tree(tmp_path)
    recipe = tree.training_recipe.with_name("pi05.yaml")
    original = yaml.safe_load(
        (ROOT / "shared/scenarios/marvin/mujoco/stack/configs/learning/pi05_training.yaml")
        .read_text()
    )
    original["sources"]["sim"]["dataset"] = str(tree.dataset_recipe)
    _write(recipe, original)
    tree.scenario.document["learning"]["pi05"] = {
        **tree.scenario.document["learning"]["act"], "adapter": "pi05",
        "training": "configs/pi05.yaml",
    }
    tree.scenario.write()
    overlay = _write(
        tree.repo / TRIPLE / "debug/recipes/pilot.yaml",
        {
            "extends": str(recipe),
            "sources": {
                "sim": {"root": "conversion", "task_texts": ["variant task only"]},
                "second": {
                    "dataset": str(tree.dataset_recipe), "root": "shared/local-data",
                    "domain": "sim", "weight": 0.5,
                },
            },
            "output_root": "no-models-here",
            "logging_root": "no-logs-here",
        },
    )
    preflight = Mock(return_value={"training_started": False})
    train = Mock(side_effect=AssertionError("must not train"))
    monkeypatch.setattr(pi05_training, "preflight_pi05_sources", preflight)
    monkeypatch.setattr(pi05_training, "train_pi05", train)
    assert cli.main(scenario_args(tree, "train", "--policy-family", "pi05", "--preflight-only",
                                 "--variant", str(overlay))) == 0
    config = preflight.call_args.args[0]
    assert list(config.sources) == ["sim", "second"]
    assert config.sources["sim"].task_texts == ("variant task only",)
    assert config.sources["sim"].root == overlay.parent / "conversion"
    assert config.sources["second"].root == tree.repo / "shared/local-data"
    assert config.output_root == tree.repo / TRIPLE / "models"
    assert config.logging_root == tree.repo / TRIPLE / "logs/training"
    assert config.cache_root == tree.repo / TRIPLE / "debug/learning-cache"
    assert '"recipe_variant"' in capsys.readouterr().out
    train.assert_not_called()
    assert cli.main(scenario_args(
        tree, "train", "--policy-family", "pi05", "--preflight-only",
        "--variant", str(overlay), "--dataset", "small",
    )) == 1
    assert "--dataset requires a single Pi05 source" in capsys.readouterr().err
    assert preflight.call_count == 1
    assert cli.main(scenario_args(
        tree, "train", "--policy-family", "pi05", "--preflight-only", "--dataset", "small",
    )) == 0
    config = preflight.call_args.args[0]
    assert config.sources["sim"].root == tree.repo / TRIPLE / "datasets/lerobot/small"
    assert config.selected_dataset_name == "small"
    assert config.output_root == tree.repo / TRIPLE / "models"
    assert config.logging_root == tree.repo / TRIPLE / "logs/training"
    assert config.cache_root == tree.repo / TRIPLE / "debug/learning-cache"


def test_variant_is_not_a_direct_config_or_external_override(tmp_path, monkeypatch, capsys):
    tree = make_tree(tmp_path)
    outside = _write(tmp_path / "outside.yaml", {"extends": str(tree.dataset_recipe)})
    convert = Mock(side_effect=AssertionError("must reject before conversion"))
    monkeypatch.setattr(cli, "convert", convert)
    assert cli.main(["--project-root", str(tree.repo), "convert",
                     "--config", str(tree.dataset_recipe), "--variant", str(outside)]) == 1
    assert "--variant requires" in capsys.readouterr().err
    assert cli.main(scenario_args(tree, "convert", "--variant", str(outside))) == 1
    assert "outside the binding" in capsys.readouterr().err
    convert.assert_not_called()


def test_act_variant_rejects_a_different_dataset_recipe(tmp_path, monkeypatch, capsys):
    tree = make_tree(tmp_path)
    alternate = tree.training_recipe.with_name("different-dataset.yaml")
    alternate.write_bytes(tree.dataset_recipe.read_bytes())
    _write(
        tree.training_recipe.parent / "variants" / "retarget.yaml",
        {"extends": "../training.yaml", "data": {"config": "../different-dataset.yaml"}},
    )
    train = Mock(side_effect=AssertionError("must reject before training"))
    monkeypatch.setattr(engine, "train", train)
    assert cli.main(scenario_args(tree, "train", "--variant", "retarget")) == 1
    assert "differs from the selected dataset recipe" in capsys.readouterr().err
    train.assert_not_called()


@pytest.mark.parametrize("name", ["train", "validation", "processors", "TRAIN", "../bad", "x/y"])
def test_cli_rejects_reserved_or_unsafe_dataset_on_both_entry_points(tmp_path, name, capsys):
    tree = make_tree(tmp_path)
    for command in ("convert", "train"):
        assert cli.main(scenario_args(tree, command, "--dataset", name)) == 2
        assert "dataset name" in capsys.readouterr().err


@pytest.mark.parametrize(("command", "flag"), [
    ("convert", "--output-root"), ("train", "--data-root"),
])
def test_dataset_conflicts_with_explicit_roots(tmp_path, command, flag, capsys):
    tree = make_tree(tmp_path)
    assert cli.main(scenario_args(tree, command, "--dataset", "small", flag, "/somewhere")) == 2
    assert "not allowed with" in capsys.readouterr().err


def test_convert_act_share_named_scenario_root_and_support_direct_override(tmp_path, monkeypatch):
    tree = make_tree(tmp_path)
    received = {}
    monkeypatch.setattr(cli, "convert", fake_convert(received))
    assert cli.main(scenario_args(tree, "convert", "--dataset", "small")) == 0
    assert received["config"].dataset_name == "small"
    named_root = tree.repo / TRIPLE / "datasets/lerobot/small"
    assert received["config"].output_root == named_root
    trained = {}
    monkeypatch.setattr(engine, "train", fake_train(trained))
    assert cli.main(scenario_args(tree, "train", "--dataset", "small")) == 0
    assert trained["config"].data_root == named_root
    assert trained["config"].selected_dataset_name == "small"
    assert trained["kwargs"]["overrides"]["dataset"] == "small"
    assert cli.main(["--project-root", str(tree.repo), "convert",
                     "--config", str(tree.dataset_recipe), "--dataset", "direct"]) == 0
    assert received["config"].output_root == tmp_path / "direct"


def test_named_slot_must_not_be_a_symlink(tmp_path, monkeypatch, capsys):
    tree = make_tree(tmp_path)
    parent = tree.repo / TRIPLE / "datasets/lerobot"
    parent.mkdir(parents=True)
    outside = tmp_path / "untouched"
    (parent / "small").symlink_to(outside)
    spy = Mock()
    monkeypatch.setattr(cli, "convert", spy)
    assert cli.main(scenario_args(tree, "convert", "--dataset", "small")) == 1
    assert "must not redirect" in capsys.readouterr().err
    spy.assert_not_called()
    assert not outside.exists()


def test_convert_overlay_without_sources_uses_current_scenario_select(tmp_path, monkeypatch):
    tree = make_tree(tmp_path)
    _write(
        tree.dataset_recipe.parent / "variants/only_cap.yaml",
        {"extends": "../dataset.yaml", "max_episodes": 2},
    )
    received = {}
    monkeypatch.setattr(cli, "convert", fake_convert(received))
    assert cli.main(scenario_args(tree, "convert", "--variant", "only_cap")) == 0
    assert received["config"].select_path == tree.repo / TRIPLE / "datasets/raw/formal-select.json"
    assert received["config"].max_episodes == 2



def test_convert_rejects_removed_output_dir_alias(tmp_path, capsys):
    tree = make_tree(tmp_path)
    assert cli.main(scenario_args(tree, "convert", "--output-dir", str(tmp_path / "out"))) == 2
    assert "unrecognized arguments: --output-dir" in capsys.readouterr().err
