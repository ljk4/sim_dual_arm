"""Compare local batch and interactive evaluation reports without Docker."""

from __future__ import annotations

import argparse
import csv
import hashlib
import ipaddress
import json
import sys
from collections import Counter
from pathlib import Path

from host.docker_pool import ROOT, scenario_root

_COLUMNS = (
    "批次", "数据集", "模型(tag/step)", "相机", "后处理", "Runtime(录制/归位)",
    "局数", "成功率", "Top 失败原因", "人工标注",
)
_MISSING = "-"


def _mapping(value: object) -> dict:
    return value if isinstance(value, dict) else {}


def _read_json(path: Path) -> dict:
    try:
        return _mapping(json.loads(path.read_text(encoding="utf-8")))
    except (OSError, ValueError):
        return {}


def _paths(root: Path, pattern: str) -> list[Path]:
    # Do not follow artifact links outside the selected scenario.
    return sorted(path for path in root.glob(pattern) if path.resolve().is_relative_to(root))


def _read_training_args(path: Path) -> dict:
    try:
        import yaml
    except ImportError:
        # Reports remain useful on a host without the optional lineage reader.
        return {}
    try:
        return _mapping(yaml.safe_load(path.read_text(encoding="utf-8")))
    except (OSError, ValueError, yaml.YAMLError):
        return {}


def _digest_ids(report: dict) -> tuple[str, ...]:
    episodes = report.get("episodes") or []
    per_episode = {
        str(episode["model_bundle_digest"])
        for episode in episodes
        if isinstance(episode, dict) and episode.get("model_bundle_digest")
    }
    value = report.get("model_bundle_digest")
    if value:
        per_episode.add(str(value))
    return tuple(sorted(per_episode))


def _snapshots(root: Path, wanted: set[str]) -> dict[str, list[dict]]:
    found: dict[str, list[dict]] = {}
    if not wanted:
        return found
    for path in _paths(root, "logs/policy-service/*/resolved_contract.json"):
        snapshot = _read_json(path)
        service = _mapping(snapshot.get("service"))
        digest = service.get("model_bundle_digest")
        if isinstance(digest, str) and digest in wanted:
            found.setdefault(digest, []).append(snapshot)
    return found


def _weight_digest(path: Path) -> str:
    try:
        with path.open("rb") as stream:
            # Same identity as the Policy Service. No tensor deserialization.
            return hashlib.file_digest(stream, "sha256").hexdigest()
    except OSError:
        return ""


def _local_models(
    root: Path, wanted: set[str], snapshots: dict[str, list[dict]],
) -> dict[str, tuple[str, dict]]:
    if not wanted:
        return {}
    bundles = _paths(root, "models/*/model.safetensors")
    # Prefer names evidenced by local service logs, but verify bytes even then:
    # a same-name checkpoint may have been overwritten since service startup.
    hinted_dirs = set()
    for entries in snapshots.values():
        for entry in entries:
            service = _mapping(entry.get("service"))
            source = _mapping(entry.get("source"))
            hint = service.get("model_path") or source.get("model")
            if isinstance(hint, str):
                path = Path(hint)
                hinted_dirs.add(path.parent.name if path.suffix == ".safetensors" else path.name)
    bundles.sort(key=lambda path: path.parent.name not in hinted_dirs)

    models = {}
    for weight in bundles:
        digest = _weight_digest(weight)
        if digest not in wanted or digest in models:
            continue
        lineage = weight.with_name("training_args.yaml")
        if not lineage.resolve().is_relative_to(root) or not lineage.is_file():
            continue
        metadata = _read_training_args(lineage)
        if metadata:
            models[digest] = (weight.parent.name, metadata)
        if models.keys() >= wanted:
            break
    return models


def _host(value: object) -> str:
    return value.lower().strip("[]").rstrip(".") if isinstance(value, str) else ""


def _is_loopback(host: str) -> bool:
    if host == "localhost":
        return True
    try:
        return ipaddress.ip_address(host).is_loopback
    except ValueError:
        return False


def _local_service(entries: list[dict], endpoint: object, processor_digest: object) -> list[dict]:
    if not isinstance(endpoint, str):
        return []
    host_text, separator, port = endpoint.rpartition(":")
    host = _host(host_text)
    if not separator or not host or not port.isdecimal():
        return []

    def matches(entry: dict) -> bool:
        service = _mapping(entry.get("service"))
        processor = service.get("processor_digest")
        if processor_digest and processor and processor != processor_digest:
            return False
        if entry.get("policy_endpoint") == endpoint or service.get("endpoint") == endpoint:
            return True
        if str(service.get("port")) != port:
            return False
        bind_host = _host(service.get("bind_address"))
        if _is_loopback(host):
            return not bind_host or _is_loopback(bind_host) or bind_host in {"0.0.0.0", "::"}
        return bind_host == host and bind_host not in {"0.0.0.0", "::"}

    return [_mapping(entry.get("service")) for entry in entries if matches(entry)]


def _agreed(values: list):
    """Return a field only if matching service snapshots agree on it."""
    return values[0] if values and all(value == values[0] for value in values) else None


def _names(value: object) -> str:
    if isinstance(value, list) and value and all(isinstance(name, str) for name in value):
        return ", ".join(value)
    return value if isinstance(value, str) and value else _MISSING


def _postprocess(steps: object) -> str:
    if not isinstance(steps, list):
        return _MISSING
    rendered = []
    for step in steps:
        if not isinstance(step, dict) or not isinstance(step.get("type"), str):
            return _MISSING
        params = {key: value for key, value in step.items() if key != "type"}
        suffix = f" {json.dumps(params, ensure_ascii=False, sort_keys=True)}" if params else ""
        rendered.append(step["type"] + suffix)
    return " → ".join(rendered) if rendered else "无（仅准入）"


def _runtime(report: dict) -> str:
    record = report.get("record_mode")
    if record is None:
        modes = {
            item["recording_mode"] for item in report.get("episodes") or []
            if isinstance(item, dict) and isinstance(item.get("recording_mode"), str)
        }
        record = _agreed(sorted(modes))
    home = _mapping(report.get("homing"))
    if type(home.get("on_start")) is bool and type(home.get("on_finish")) is bool:
        timings = [label for key, label in (("on_start", "start"), ("on_finish", "finish")) if home[key]]
        homing = "+".join(timings) if timings else "off"
    else:
        homing = _MISSING
    fields = [f"{record or _MISSING} / {homing}"]
    for key in ("runtime_variant", "backend_variant"):
        variant = report.get(key)
        if isinstance(variant, str) and variant:
            fields.append(f"{key.removesuffix('_variant')}={variant}")
    return "; ".join(fields)


def _failures(report: dict) -> str:
    counts: Counter[str] = Counter()
    for group in _mapping(report.get("failure_groups")).values():
        for reason, count in _mapping(_mapping(group).get("reasons")).items():
            if type(count) is int and count > 0:
                counts[reason] += count
    ordered = sorted(counts.items(), key=lambda item: (-item[1], item[0]))[:3]
    return "; ".join(f"{reason} ×{count}" for reason, count in ordered) or _MISSING


def _human_labels(report: dict) -> str:
    counts: Counter[str] = Counter()
    labels = ("succeeded", "failed", "discarded", "unlabeled")
    for item in report.get("episodes") or []:
        label = _mapping(item).get("human_label")
        counts[label if label in labels else "unlabeled"] += 1
    return "; ".join(f"{label}={counts[label]}" for label in labels)


def _comparison_row(
    kind: str,
    name: str,
    report: dict,
    models: dict[str, tuple[str, dict]],
    snapshots: dict[str, list[dict]],
) -> list[str]:
    digests = _digest_ids(report)
    digest = digests[0] if len(digests) == 1 else ""
    dataset = _MISSING
    label = digest[:12] or _MISSING
    if len(digests) > 1:
        label = "混合: " + ", ".join(value[:12] for value in digests)
    lineage = {}
    if digest in models:
        label, lineage = models[digest]
        dataset = _names(lineage.get("dataset_name"))
        tag = lineage.get("tag")
        step = lineage.get("saved_step")
        checkpoint = lineage.get("checkpoint_kind")
        detail = [f"{key}={value}" for key, value in (("tag", tag), ("step", step), ("ckpt", checkpoint))
                  if value is not None and value != ""]
        if detail:
            label += f" ({', '.join(detail)})"

    services = _local_service(
        snapshots.get(digest, []), report.get("policy_endpoint"), report.get("processor_digest")
    )
    camera_source = report.get("required_camera_names") or _agreed(
        [service.get("camera_names") for service in services]
    ) or lineage.get("cameras")
    postprocess = _postprocess(
        report["postprocess"] if "postprocess" in report else _agreed(
            [service.get("postprocess") for service in services]
        )
    )
    attempted = report.get("attempted")
    percent = report.get("success_rate_percent")
    return [
        f"{kind}/{name}",
        dataset,
        label,
        _names(camera_source),
        postprocess,
        _runtime(report),
        str(attempted) if type(attempted) is int else _MISSING,
        f"{percent:.2f}%" if type(percent) in (int, float) else _MISSING,
        _failures(report),
        _human_labels(report) if kind == "eval-sessions" else _MISSING,
    ]


def _markdown_cell(value: str) -> str:
    return value.replace("\\", "\\\\").replace("|", "\\|").replace("\n", " ").replace("\r", " ")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="./eval_summary.sh", description=__doc__)
    for field in ("robot", "backend", "task"):
        parser.add_argument(f"--{field}", required=True)
    parser.add_argument("--project-root", type=Path, default=ROOT)
    formats = parser.add_mutually_exclusive_group()
    formats.add_argument("--output-format", choices=("markdown", "csv"), default="markdown")
    formats.add_argument("--csv", dest="output_format", action="store_const", const="csv")
    args = parser.parse_args(argv)
    try:
        root = scenario_root(args.project_root.resolve() / "output", args.robot, args.backend, args.task)
    except ValueError as error:
        parser.error(str(error))
    reports = []
    for kind in ("batch-policy", "eval-sessions"):
        for path in _paths(root, f"debug/{kind}/*/report.json"):
            report = _read_json(path)
            if not report:
                print(f"跳过不可读报告: {path}", file=sys.stderr)
                continue
            reports.append((kind, path.parent.name, report))
    wanted = {ids[0] for _, _, report in reports if len(ids := _digest_ids(report)) == 1}
    snapshots = _snapshots(root, wanted)
    models = _local_models(root, wanted, snapshots)
    rows = [_comparison_row(kind, name, report, models, snapshots) for kind, name, report in reports]
    if args.output_format == "csv":
        csv.writer(sys.stdout, lineterminator="\n").writerows([_COLUMNS, *rows])
    else:
        for row in (_COLUMNS, ["---"] * len(_COLUMNS), *rows):
            print("| " + " | ".join(map(_markdown_cell, row)) + " |")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
