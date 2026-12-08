"""Shared episode verdict and report aggregation for interactive and batch runs."""

from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from robot_contracts.io import read_yaml_unique_mapping


@dataclass(frozen=True)
class ClassificationStage:
    """One ordered failure stage: label plus the condition names it requires."""

    name: str
    label: str
    conditions: tuple[str, ...] = ()
    succeeded: bool = False


@dataclass(frozen=True)
class ClassificationConfig:
    """Per-scenario failure taxonomy, loaded from a recipe-owned YAML."""

    stages: tuple[ClassificationStage, ...]
    dropped_prefix: str
    dropped_label: str

    @property
    def stage_names(self) -> tuple[str, ...]:
        return tuple(stage.name for stage in self.stages)

    def label(self, name: str) -> str:
        for stage in self.stages:
            if stage.name == name:
                return stage.label
        return name


GENERIC_CLASSIFICATION = ClassificationConfig(
    stages=(ClassificationStage(name="result", label="结果", succeeded=True),),
    dropped_prefix="DROPPED",
    dropped_label="搬运/放置（掉落）",
)


def load_classification(path: Path) -> ClassificationConfig:
    """Load a scenario-owned evaluation taxonomy (plain dataclasses, no Pydantic)."""
    document = read_yaml_unique_mapping(path, label="classification config", error_cls=ValueError)
    raw_stages = document.get("stages")
    if not isinstance(raw_stages, list) or not raw_stages:
        raise ValueError(f"classification config has no stages: {path}")
    stages = tuple(
        ClassificationStage(
            name=str(stage.get("name")),
            label=str(stage.get("label", stage.get("name"))),
            conditions=tuple(str(c) for c in stage.get("conditions", []) or []),
            succeeded=bool(stage.get("succeeded", False)),
        )
        for stage in raw_stages
        if isinstance(stage, dict)
    )
    if not any(stage.succeeded for stage in stages):
        raise ValueError(f"classification config has no succeeded stage: {path}")
    return ClassificationConfig(
        stages=stages,
        dropped_prefix=str(document.get("dropped_prefix", "DROPPED")),
        dropped_label=str(document.get("dropped_label", "搬运/放置（掉落）")),
    )


def _conditions(task: dict[str, Any]) -> dict[str, bool]:
    metrics = task.get("metrics")
    result: dict[str, bool] = {}
    if isinstance(metrics, dict):
        for item in metrics.get("conditions", []):
            if isinstance(item, dict) and isinstance(item.get("name"), str):
                result[item["name"]] = bool(item.get("passed"))
    return result


def _stage_state(
    task: dict[str, Any], config: ClassificationConfig
) -> tuple[str, str, dict[str, bool]]:
    """Return (failure_stage, failure_reason, reached_milestones)."""
    reason = str(task.get("failure_reason") or task.get("reason") or "")
    condition_stages = [stage for stage in config.stages if stage.conditions]
    if not task.get("state") and not reason:
        return (
            "执行异常",
            "未产出有效的 task_result.json",
            {stage.name: False for stage in condition_stages},
        )
    conditions = _conditions(task)
    reached = {
        stage.name: not any(
            conditions.get(name) is False
            for name in stage.conditions
            if name in conditions
        )
        for stage in condition_stages
    }
    if task.get("state") == "SUCCEEDED":
        return "", reason, {stage.name: True for stage in config.stages}
    if config.dropped_prefix and reason.startswith(config.dropped_prefix):
        return config.dropped_label, reason, reached
    for stage in condition_stages:
        if not reached[stage.name]:
            return stage.label, reason, reached
    terminal = next((stage for stage in config.stages if stage.succeeded), None)
    return terminal.label if terminal else "", reason, reached


def read_artifact(path: Path) -> dict[str, Any]:
    """Read a completed JSON artifact, or no facts if it is absent or invalid."""
    try:
        document = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return {}
    return document if isinstance(document, dict) else {}


def _reports_off(document: dict[str, Any]) -> bool:
    return (
        document.get("recording_mode") == "off"
        and "recording_complete" in document
        and document["recording_complete"] is None
        and document.get("recording_failure_reason") == ""
    )


def classify_episode(
    episode_dir: Path,
    exit_code: int,
    config: ClassificationConfig,
    *,
    summary: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Require machine task facts, successful runtime, and expected recording evidence."""
    task = read_artifact(episode_dir / "task_result.json")
    if summary is None:
        summary = read_artifact(episode_dir / "summary.json")
    manifest = read_artifact(episode_dir / "manifest.json")
    task_section = task.get("task") if isinstance(task.get("task"), dict) else {}
    recording = manifest.get("recording") if isinstance(manifest.get("recording"), dict) else {}
    runtime = manifest.get("runtime") if isinstance(manifest.get("runtime"), dict) else {}
    recording_mode = recording.get("mode") or summary.get("recording_mode", "full")
    if recording_mode == "off":
        runtime_outcome = summary.get("runtime_outcome") or ""
        runtime_agrees = runtime_outcome == task.get("runtime_outcome")
        runtime_reason = summary.get("runtime_reason") or ""
        recording_complete = None
        recording_failure = summary.get("recording_failure_reason") or ""
        recording_ok = not manifest and _reports_off(task) and _reports_off(summary)
    else:
        manifest_outcome = runtime.get("outcome") or ""
        runtime_outcome = summary.get("runtime_outcome") or manifest_outcome
        runtime_agrees = manifest_outcome in {"stopped", "completed"}
        runtime_reason = summary.get("runtime_reason") or runtime.get("reason") or ""
        recording_complete = recording.get("complete") is True
        recording_failure = recording.get("failure_reason") or summary.get("recording_failure_reason") or ""
        recording_ok = recording_mode in {"full", "telemetry_only"} and recording_complete
    runtime_ok = (
        exit_code == 0
        and runtime_agrees
        and runtime_outcome in {"stopped", "completed"}
    )
    succeeded = runtime_ok and task_section.get("state") == "SUCCEEDED" and recording_ok
    failure_stage, failure_reason, reached = _stage_state(task_section, config)
    if task_section.get("state") == "SUCCEEDED":
        if not runtime_ok:
            failure_stage = "执行异常"
            failure_reason = runtime_reason or f"运行终态未通过（{runtime_outcome or '缺失'}，退出码 {exit_code}）"
        elif not recording_ok:
            failure_stage = "录制异常"
            failure_reason = recording_failure or "缺少与录制模式一致的产物"
    return {
        "succeeded": succeeded,
        "failure_stage": "" if succeeded else failure_stage,
        "failure_reason": "" if succeeded else failure_reason,
        "milestones": reached,
        "task_outcome": task_section.get("state") or "",
        "runtime_outcome": runtime_outcome,
        "recording_mode": recording_mode,
        "recording_complete": recording_complete,
        "recording_failure_reason": recording_failure,
        "record_directory": str(episode_dir),
        "model_bundle_digest": summary.get("model_bundle_digest"),
        "processor_digest": summary.get("processor_digest"),
        "required_camera_names": summary.get("required_camera_names"),
        "homing": summary.get("homing"),
    }


def summarize_policy_identity(episodes: list[dict[str, Any]]) -> dict[str, Any]:
    """Expose a run-level identity only for unambiguous observed handshake values."""
    identity = dict.fromkeys(("model_bundle_digest", "processor_digest", "required_camera_names"))
    observed = [episode for episode in episodes if episode.get("model_bundle_digest")]
    for key in identity:
        values = [episode[key] for episode in observed if episode.get(key)]
        if values and all(value == values[0] for value in values):
            identity[key] = values[0]
    if not identity["model_bundle_digest"]:
        return dict.fromkeys(identity)
    return identity


def summarize_episodes(
    episodes: list[dict[str, Any]], config: ClassificationConfig
) -> dict[str, Any]:
    """Aggregate machine verdicts independently of any human labels."""
    attempted = len(episodes)
    succeeded = sum(1 for item in episodes if item["succeeded"])
    stages = {
        name: {
            "reached": sum(1 for item in episodes if item.get("milestones", {}).get(name)),
            "total": attempted,
        }
        for name in config.stage_names
    }
    failures: dict[str, dict[str, Any]] = {}
    for item in episodes:
        if item["succeeded"]:
            continue
        key = item.get("failure_stage") or "未分类"
        bucket = failures.setdefault(key, {"count": 0, "reasons": {}, "seeds": []})
        bucket["count"] += 1
        reason = item.get("failure_reason") or "无原因"
        bucket["reasons"][reason] = bucket["reasons"].get(reason, 0) + 1
        bucket["seeds"].append(item["seed"])
    return {
        "attempted": attempted,
        "succeeded": succeeded,
        "failed": attempted - succeeded,
        "success_rate_percent": round(succeeded / attempted * 100.0, 2) if attempted else 0.0,
        "stages": stages,
        "failure_groups": failures,
        "episodes": episodes,
    }
