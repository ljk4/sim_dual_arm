"""Episode cleanup, recording finalization and task-fact freezing."""

from __future__ import annotations

import json
from pathlib import Path

from robot_contracts.episodes import RuntimeOutcome, RuntimeResult, TaskOutcome
from robot_contracts.io import write_json_atomic
from robot_contracts.models import ContractError
from robot_run_logging import EventContext, Scalar

from dual_arm_runtime.episode_runner_io import EpisodeLifecycle
from dual_arm_runtime.recording_queue import RecordingStats
from dual_arm_runtime.simulation.task_result import (
    task_fact_document,
    task_fact_from_message,
    task_result_from_fact,
)


def stat_fields(stats: RecordingStats | None) -> dict[str, Scalar]:
    if stats is None:
        return {}
    return {
        "recording_accepted": stats.accepted,
        "recording_written": stats.written,
        "recording_pending_items": stats.pending_items,
        "recording_pending_bytes": stats.pending_bytes,
        "recording_peak_items": stats.peak_items,
        "recording_peak_bytes": stats.peak_bytes,
        "recording_failure_reason": stats.failure_reason or None,
    }


def _cleanup(runner: EpisodeLifecycle, episode_id: str, clock_epoch: int | None) -> None:
    if runner.failure_reason or runner.shutdown_pending:
        raw_reason = runner.current_runtime_result().reason or "RUNTIME_SHUTDOWN"
        cleanup_reason = " ".join(raw_reason.split())[:128] or "RUNTIME_SHUTDOWN"
    elif runner.managed_runtime is not None:
        cleanup_reason = runner.managed_runtime.reason
    else:
        cleanup_reason = "EPISODE_END" if runner.end_requested else "RUNTIME_SHUTDOWN"
    try:
        runner.control.cleanup(cleanup_reason)
    except Exception as error:
        runner.append_fault(f"CLEANUP_ERROR: {error}")
    sent_command_ids = runner.sent_command_ids
    if not sent_command_ids:
        return
    try:
        runner.io.wait_stop_settled(
            sent_command_ids,
            runner.configuration.recipe.control.stop_timeout_s,
        )
    except Exception as error:
        runner.append_fault(f"TERMINAL_WAIT_ERROR: {error}")
        runner.emit(
            "terminal_wait_failed",
            level="ERROR",
            reason="TERMINAL_WAIT_FAILED",
            context=EventContext(episode_id=episode_id, clock_epoch=clock_epoch),
            fields={"command_count": len(sent_command_ids)},
            exception=error,
        )


def _write_task_fact(
    runner: EpisodeLifecycle,
    path: Path,
    manifest: dict,
    episode_id: str,
    clock_epoch: int | None,
    summary: dict | None = None,
) -> None:
    try:
        document = task_fact_document(
            task_fact_from_message(runner.frozen_task_fact),
            runner.task_result,
            action_source=runner.configuration.recipe.action_source,
            test_only=bool(manifest.get("test_only", False)),
        )
        teleop = runner.configuration.recipe.teleop
        if teleop is not None:
            document["evaluation_source"] = "human"
            document["evaluated"] = runner.task_result.outcome is TaskOutcome.SUCCEEDED
            document["human_accepted"] = document["evaluated"]
        if summary is not None:
            document.update(summary)
        write_json_atomic(path / "task_result.json", document)
    except Exception as error:  # noqa: BLE001 - sidecar must not fake manifest truth
        if summary is not None:
            runner.append_fault(f"TASK_RESULT_WRITE_FAILED: {error}")
        runner.emit(
            "task.result.write_failed",
            level="ERROR",
            reason="TASK_RESULT_WRITE_FAILED",
            context=EventContext(episode_id=episode_id, clock_epoch=clock_epoch),
            exception=error,
        )


def _recorder_stats(recorder: object) -> RecordingStats | None:
    try:
        return recorder.stats()
    except Exception:
        return None


def _recorded_completed(
    runner: EpisodeLifecycle,
    recorder: object,
    path: Path,
    episode_id: str,
    clock_epoch: int | None,
) -> tuple[bool, str, RecordingStats | None]:
    runner.set_record_directory(path)
    manifest = json.loads((path / "manifest.json").read_text())
    _write_task_fact(runner, path, manifest, episode_id, clock_epoch)
    recording_complete = bool(manifest["recording"]["complete"])
    recording_failure = str(manifest["recording"]["failure_reason"])
    if not recording_complete:
        runner.merge_faults(recording_failure)
    manifest_runtime = RuntimeResult(
        RuntimeOutcome(manifest["runtime"]["outcome"]),
        manifest["runtime"]["reason"],
    )
    if manifest_runtime.outcome is RuntimeOutcome.FAILED:
        runner.merge_faults(manifest_runtime.reason)
    stats = _recorder_stats(recorder)
    runner.emit(
        "recording.completed" if recording_complete else "recording.failed",
        level="INFO" if recording_complete else "ERROR",
        reason="RECORDING_COMPLETED" if recording_complete else "RECORDING_INCOMPLETE",
        context=EventContext(episode_id=episode_id, clock_epoch=clock_epoch),
        fields={
            "path": str(path),
            "recording_complete": recording_complete,
            "recording_failure_reason": recording_failure or None,
            **stat_fields(stats),
        },
    )
    return recording_complete, recording_failure, stats


def _finish_recorder(
    runner: EpisodeLifecycle, episode_id: str, clock_epoch: int | None
) -> tuple[bool | None, str, RecordingStats | None]:
    recorder = runner.take_recorder()
    if recorder is None:
        return None, "", None
    runtime = runner.current_runtime_result()
    try:
        path = recorder.finish(
            runtime,
            current_runtime=runner.current_runtime_result,
            task_result=runner.task_result,
        )
        return _recorded_completed(runner, recorder, path, episode_id, clock_epoch)
    except Exception as error:
        recording_failure = str(error)
        stats = _recorder_stats(recorder)
        runner.append_fault(f"RECORDING_ERROR: {error}")
        runner.emit(
            "recording.failed",
            level="ERROR",
            reason="RECORDING_FAILED",
            context=EventContext(episode_id=episode_id, clock_epoch=clock_epoch),
            fields={
                "path": runner.current_path or None,
                "recording_complete": False,
                "recording_failure_reason": recording_failure or None,
                **stat_fields(stats),
            },
            exception=error,
        )
        return False, recording_failure, stats


def _emit_finished(
    runner: EpisodeLifecycle,
    episode_id: str,
    clock_epoch: int | None,
    primary: str,
    recording_complete: bool | None,
    recording_failure: str,
    recording_stats: RecordingStats | None,
) -> RuntimeResult:
    runtime = runner.current_runtime_result()
    runner.emit(
        "episode.finished",
        level="ERROR"
        if runtime.outcome is RuntimeOutcome.FAILED
        else "WARNING"
        if runtime.outcome in {RuntimeOutcome.INTERRUPTED, RuntimeOutcome.STOPPED}
        else "INFO",
        reason=f"EPISODE_{runtime.outcome.value.upper()}",
        context=EventContext(episode_id=episode_id, clock_epoch=clock_epoch),
        fields={
            "task_id": runner.task_id,
            "record_directory": runner.current_path or None,
            "recording_mode": runner.configuration.recipe.recording.mode,
            "recording_complete": recording_complete,
            "recording_failure_reason": recording_failure or None,
            "runtime_outcome": runtime.outcome.value,
            "runtime_reason": runtime.reason or None,
            "task_outcome": runner.task_result.outcome.value,
            "primary_reason": primary or None,
            **stat_fields(recording_stats),
        },
    )
    return runtime


def _print_summary(
    runner: EpisodeLifecycle,
    episode_id: str,
    recording_complete: bool | None,
    recording_failure: str,
) -> None:
    runtime = runner.current_runtime_result()
    task = runner.task_result
    recording = (
        "关闭" if runner.configuration.recipe.recording.mode == "off"
        else "完整" if recording_complete
        else f"不完整（{recording_failure}）"
    )
    print(
        f"本局结束：任务 {task.outcome.value}"
        f"{'' if not task.reason else f'（{task.reason}）'} | "
        f"运行 {runtime.outcome.value}"
        f"{'' if not runtime.reason else f'（{runtime.reason}）'} | "
        f"录制 {recording} | 目录 {runner.record_directory}",
        flush=True,
    )


def _can_home_after(runner: EpisodeLifecycle) -> bool:
    return (
        runner.configuration.recipe.homing.on_finish
        and runner.context is not None
        and bool(runner.control.lease_id)
        and not runner.failure_reason
        and not runner.stop_requested.is_set()
        and not runner.shutdown_pending
        and runner.current_runtime_result().outcome
        in {RuntimeOutcome.STOPPED, RuntimeOutcome.COMPLETED}
    )


def _stop_before_home(runner: EpisodeLifecycle) -> None:
    if runner.managed_runtime is None:
        runner.control.stop_episode("EPISODE_BEFORE_HOMING")
    runner.io.wait_stop_settled(
        runner.sent_command_ids, runner.configuration.recipe.control.stop_timeout_s
    )


def _run_post_home(runner: EpisodeLifecycle) -> None:
    from dual_arm_runtime.homing import run_homing

    try:
        run_homing(runner, runner.context, first_command_seq=2)
    except ContractError as error:
        if error.reason != "EPISODE_STOPPED" or not (
            runner.stop_requested.is_set() or runner.shutdown_pending
        ):
            runner.append_fault(f"HOMING_FINISH_FAILED: {error}")
    except Exception as error:
        runner.append_fault(f"HOMING_FINISH_FAILED: {error}")


def finish(runner: EpisodeLifecycle, episode_id: str) -> None:
    runner.begin_finishing()
    clock_epoch = runner.current_clock_epoch
    post_home = _can_home_after(runner)
    if post_home:
        try:
            _stop_before_home(runner)
        except Exception as error:
            runner.append_fault(f"HOMING_PRESTOP_FAILED: {error}")
            post_home = False
    if not post_home:
        _cleanup(runner, episode_id, clock_epoch)
    freeze_task_fact_after_failure(runner, episode_id, clock_epoch)
    recording_complete, recording_failure, recording_stats = _finish_recorder(
        runner, episode_id, clock_epoch
    )
    if post_home:
        try:
            if _can_home_after(runner):
                _run_post_home(runner)
        finally:
            _cleanup(runner, episode_id, clock_epoch)
    mode = runner.configuration.recipe.recording.mode
    if mode == "off" or runner.record_directory:
        try:
            path = (
                runner.prepare_sidecar_dir(episode_id)
                if mode == "off"
                else Path(runner.record_directory)
            )
            runtime = runner.current_runtime_result()
            summary = {
                "episode_id": episode_id,
                "wall_s": runner.elapsed_s,
                "runtime_outcome": runtime.outcome.value,
                "runtime_reason": runtime.reason,
                "recording_mode": mode,
                "recording_complete": recording_complete,
                "recording_failure_reason": recording_failure,
            }
            if mode == "off":
                _write_task_fact(
                    runner, path, {"test_only": runner.test_only}, episode_id, clock_epoch, summary
                )
                runtime = runner.current_runtime_result()
                summary.update(runtime_outcome=runtime.outcome.value, runtime_reason=runtime.reason)
            homing = runner.configuration.recipe.homing
            write_json_atomic(path / "summary.json", {
                **summary,
                "model_bundle_digest": None,
                "processor_digest": None,
                "required_camera_names": None,
                **runner.policy_identity,
                "homing": {"on_start": homing.on_start, "on_finish": homing.on_finish},
            })
        except Exception as error:
            runner.append_fault(f"EPISODE_SUMMARY_WRITE_FAILED: {error}")
    runner.clear_run_context()
    _emit_finished(
        runner,
        episode_id,
        clock_epoch,
        runner.failure_reason,
        recording_complete,
        recording_failure,
        recording_stats,
    )
    _print_summary(runner, episode_id, recording_complete, recording_failure)


def freeze_task_fact_after_failure(
    runner: EpisodeLifecycle, episode_id: str, clock_epoch: int | None
) -> None:
    """Best-effort, bounded task truth for a non-managed runtime failure."""
    recipe = runner.configuration.recipe
    stream = recipe.policy if recipe.action_source == "policy" else recipe.teacher
    if stream is None or stream.termination_mode != "task":
        return
    if runner.task_result.outcome is not TaskOutcome.NOT_EVALUATED:
        return
    context = runner.context
    client = runner.io.task_client()
    if context is None or client is None:
        return
    try:
        fact = client.state(context, 0)
    except Exception as error:  # noqa: BLE001 - preserve the primary runtime failure
        runner.emit(
            "task.state_unavailable",
            level="WARNING",
            reason="TASK_STATE_UNAVAILABLE",
            context=EventContext(episode_id=episode_id, clock_epoch=clock_epoch),
            exception=error,
        )
        fact = None
    if fact is not None:
        runner.frozen_task_fact = fact
        runner.io.record_task_state(fact)
        judged = task_result_from_fact(task_fact_from_message(fact))
        if judged.outcome is not TaskOutcome.NOT_EVALUATED:
            runner.task_result = judged


__all__ = ["finish", "freeze_task_fact_after_failure", "stat_fields"]
