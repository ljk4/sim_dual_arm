"""Deployment preflight rejects corrupt local bundles before allocating a Pi05 model."""

import json
from pathlib import Path

import numpy as np
import pytest

from dual_arm_learning.pi05_package import verify_pi05_package
from dual_arm_learning.training.bundle import ModelError


@pytest.fixture
def bundle(tmp_path):
    safetensors = pytest.importorskip("safetensors.numpy")
    model = tmp_path / "model"
    model.mkdir()
    (model / "training_args.yaml").write_text("mode: smoke\n")
    tokenizer = tmp_path / "tokenizer"
    tokenizer.mkdir()
    metadata = {
        "policy": "pi05",
        "observation_schema_json": json.dumps({"state_dim": 16}),
        "action_schema_json": json.dumps({"dim": 16}),
        "pi05_config_json": "{}",
        "preprocessor_config_json": "{}",
        "postprocessor_config_json": "{}",
    }
    stats = {
        feature: {"q01": [0.0] * 16, "q99": [1.0] * 16, "count": [20]}
        for feature in ("observation.state", "action")
    }

    def save():
        metadata["stats_json"] = json.dumps(stats)
        weights = model / "model.safetensors"
        safetensors.save_file({"dummy": np.ones(1)}, weights, metadata=metadata)
        return weights

    return model, tokenizer, stats, save


def test_preflight_accepts_degenerate_finite_normalization_axis(bundle):
    model, tokenizer, stats, save = bundle
    stats["action"]["q99"][0] = 0.0
    weights = save()
    assert verify_pi05_package(model, tokenizer)[0] == weights


@pytest.mark.parametrize(
    ("damage", "message"),
    [
        ("missing", "missing q01/q99"),
        ("shape", "invalid shape"),
        ("nan", "non-finite"),
        ("infinite", "non-finite"),
        ("float32_overflow", "non-finite"),
        ("inverted", "inverted normalization quantiles"),
    ],
)
def test_preflight_rejects_invalid_normalization(bundle, damage, message):
    model, tokenizer, stats, save = bundle
    action = stats["action"]
    if damage == "missing":
        del action["q99"]
    elif damage == "shape":
        action["q99"].pop()
    else:
        action["q99"][0] = {
            "nan": float("nan"),
            "infinite": float("inf"),
            "float32_overflow": 1e300,
            "inverted": -1.0,
        }[damage]
    save()
    with pytest.raises(ModelError, match=message):
        verify_pi05_package(model, tokenizer)


def test_preflight_requires_readable_local_metadata_and_tokenizer_dir(bundle):
    model, tokenizer, _, save = bundle
    weights = save()
    with pytest.raises(ModelError, match="local tokenizer directory"):
        verify_pi05_package(model, tokenizer / "absent")
    memo: Path = model / "training_args.yaml"
    memo.write_text("[")
    with pytest.raises(ModelError, match="unreadable Pi05 training arguments"):
        verify_pi05_package(model, tokenizer)
    memo.unlink()
    with pytest.raises(ModelError, match="unreadable Pi05 training arguments"):
        verify_pi05_package(weights, tokenizer)
