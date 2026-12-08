"""Resolve one overlay of a binding-selected recipe; never select a binding here."""

from __future__ import annotations

import re
from collections.abc import Callable, Iterable
from pathlib import Path
from typing import Any

from .io import read_yaml_unique_mapping, sha256_file
from .project_paths import project_path

_SHORT_NAME = re.compile(r"[A-Za-z0-9][A-Za-z0-9_-]*")


def _merge(base: dict, overlay: dict) -> dict:
    merged = dict(base)
    for key, value in overlay.items():
        original = base.get(key)
        if isinstance(original, dict) and isinstance(value, dict):
            merged[key] = _merge(original, value)
        else:
            # This also replaces sequences wholesale and retains explicit null.
            merged[key] = value
    return merged


def load_variant_recipe(
    baseline: Path,
    variant: str | Path,
    *,
    project_root: Path,
    source_roots: Iterable[Path],
    debug_recipes: Path,
    normalize: Callable[[dict, Path], dict] | None = None,
    overlay_fields: set[str] | None = None,
) -> tuple[dict[str, Any], dict[str, Any]]:
    """Load and merge a single YAML variant of exactly the binding baseline.

    Short names resolve next to the selected baseline in `variants/`. Other
    inputs use project paths. A consumer can normalize only its declared path
    fields, separately per layer, before merge. The caller still validates the
    effective document and its binding contract before use. If supplied,
    ``overlay_fields`` records top-level and one-level dotted field names,
    including fields explicitly set to null.
    """
    base = Path(baseline).resolve()
    variant_text = str(variant)
    if not variant_text.strip():
        raise ValueError("recipe variant name or path must not be empty")
    short = _SHORT_NAME.fullmatch(variant_text) is not None
    path = (
        base.parent / "variants" / f"{variant_text}.yaml"
        if short
        else project_path(variant_text, project_root)
    ).resolve()
    roots = (*source_roots, debug_recipes)
    if not any(path.is_relative_to(Path(root).resolve()) for root in roots):
        raise ValueError(f"variant is outside the binding source roots and scenario debug recipes: {path}")
    if short and not path.is_relative_to(base.parent / "variants"):
        raise ValueError(f"named variant escapes the selected recipe variants directory: {path}")
    if path == base:
        raise ValueError("a variant cannot be the selected baseline itself")

    base_doc = read_yaml_unique_mapping(base, label="baseline recipe", error_cls=ValueError)
    if "extends" in base_doc:
        raise ValueError("recipe inheritance depth exceeds one: selected baseline declares extends")
    overlay = read_yaml_unique_mapping(path, label="variant recipe", error_cls=ValueError)
    declared = overlay.pop("extends", None)
    if not isinstance(declared, str) or not declared.strip():
        raise ValueError(f"{path}: variant must declare one extends path")
    if (path.parent / declared).resolve() != base:
        raise ValueError(f"{path}: extends must reference the exact binding-selected baseline {base}")

    if overlay_fields is not None:
        overlay_fields.update(overlay)
        overlay_fields.update(
            f"{parent}.{child}"
            for parent, values in overlay.items()
            if isinstance(values, dict)
            for child in values
        )
    if normalize is not None:
        base_doc = normalize(base_doc, base.parent)
        overlay = normalize(overlay, path.parent)
    return _merge(base_doc, overlay), {
        "baseline": {"path": str(base), "sha256": sha256_file(base)},
        "variant": {"path": str(path), "sha256": sha256_file(path)},
    }
