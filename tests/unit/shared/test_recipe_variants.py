"""Pure one-layer recipe resolution, including the two authored path bases."""

import os
from pathlib import Path
from typing import Any

import pytest

from robot_contracts.io import sha256_file
from robot_contracts.recipe_variants import load_variant_recipe


@pytest.fixture
def recipe_tree(tmp_path):
    tree = tmp_path / "shared" / "scene"
    config = tree / "configs" / "role"
    debug = tmp_path / "output" / "robot" / "backend" / "task" / "debug" / "recipes"
    (config / "variants").mkdir(parents=True)
    debug.mkdir(parents=True)
    baseline = config / "policy.yaml"
    baseline.write_text(
        "model:\n  profile: ../profile.json\n  weights: ./base.pt\n"
        "  cameras: [high, wrist]\n  settings: {seed: 2, cache: old}\n"
    )

    def load(value, normalize=None):
        return load_variant_recipe(
            baseline, value, project_root=tmp_path,
            source_roots=[tree], debug_recipes=debug, normalize=normalize,
        )

    return tmp_path, baseline, debug, load


def test_cross_directory_paths_merge_before_typed_validation(recipe_tree):
    repo, baseline, debug, load = recipe_tree
    variant_dir = debug / "experiments" / "deep"
    variant_dir.mkdir(parents=True)
    overlay = variant_dir / "custom.yaml"
    overlay.write_text(
        f"extends: {os.path.relpath(baseline, variant_dir)}\n"
        "model:\n  weights: ../../assets/other.pt\n"
        "  cameras: [wrist]\n  settings: {cache: null, extra: true}\n"
    )

    def normalize(document: dict[str, Any], directory: Path) -> dict[str, Any]:
        for key in ("profile", "weights"):
            model = document["model"]
            if key in model:
                model[key] = str((directory / model[key]).resolve())
        return document

    result, sources = load(overlay.relative_to(repo), normalize)
    model = result["model"]
    assert model["profile"] == str((baseline.parent / "../profile.json").resolve())
    assert model["weights"] == str(debug / "assets/other.pt")
    assert model["cameras"] == ["wrist"]
    assert model["settings"] == {"seed": 2, "cache": None, "extra": True}
    assert sources == {
        "baseline": {"path": str(baseline), "sha256": sha256_file(baseline)},
        "variant": {"path": str(overlay), "sha256": sha256_file(overlay)},
    }


def test_short_name_uses_only_selected_recipe_directory(recipe_tree):
    _, baseline, _, load = recipe_tree
    overlay = baseline.parent / "variants" / "alt_mode.yaml"
    overlay.write_text("extends: ../policy.yaml\nmodel: {cameras: []}\n")
    assert load("alt_mode")[0]["model"]["cameras"] == []


@pytest.mark.parametrize(
    "body, message",
    [
        ("model: {}\n", "must declare one extends"),
        ("extends: []\n", "must declare one extends"),
        ("extends: ../../other.yaml\n", "exact binding-selected baseline"),
        ("extends: ./bad.yaml\n", "exact binding-selected baseline"),
        ("extends: ../policy.yaml\nmodel: {}\nmodel: {}\n", "duplicate"),
        ("[]\n", "YAML object"),
    ],
)
def test_rejects_wrong_base_duplicate_and_invalid_layers(recipe_tree, body, message):
    _, baseline, _, load = recipe_tree
    path = baseline.parent / "variants" / "bad.yaml"
    path.write_text(body)
    with pytest.raises(ValueError, match=message):
        load("bad")


def test_rejects_inherited_binding_baseline(recipe_tree):
    _, baseline, _, load = recipe_tree
    baseline.write_text("extends: ./parent.yaml\n")
    path = baseline.parent / "variants" / "alt.yaml"
    path.write_text("extends: ../policy.yaml\n")
    with pytest.raises(ValueError, match="depth exceeds one"):
        load("alt")


def test_rejects_escape_and_named_symlink_outside_role(recipe_tree):
    repo, baseline, debug, load = recipe_tree
    outside = repo / "outside.yaml"
    outside.write_text(f"extends: {baseline}\n")
    (debug / "escape.yaml").symlink_to(outside)
    with pytest.raises(ValueError, match="outside the binding"):
        load(debug / "escape.yaml")
    other_role = baseline.parent / "another.yaml"
    other_role.write_text(f"extends: {baseline}\n")
    (baseline.parent / "variants" / "wrong_role.yaml").symlink_to(other_role)
    with pytest.raises(ValueError, match="escapes the selected recipe"):
        load("wrong_role")
