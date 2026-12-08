"""Episode lifecycle checks with an isolated control port and temporary artifacts."""

import json
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from dual_arm_runtime.episode_runner import EpisodeRunner
from dual_arm_runtime.runtime_config import load_runtime_configuration
from robot_contracts.episodes import RuntimeOutcome, TaskOutcome, TaskResult
from robot_contracts.models import ContractError, RunContext

ROOT = Path(__file__).resolve().parents[3]
CONFIG = ROOT / "shared/scenarios/marvin/mujoco/stack/configs/runtime/policy_rollout.yaml"


def _runner(tmp_path, monkeypatch, *, home=False):
    config = load_runtime_configuration(CONFIG, ROOT, record_mode="off", auto_home=False)
    homing = config.recipe.homing.model_copy(update={"on_start": home, "on_finish": home})
    recipe = config.recipe.model_copy(update={
        "homing": homing, "reset": config.recipe.reset.model_copy(update={"enabled": False})
    })
    config = config.model_copy(update={"recipe": recipe})
    io, control = Mock(), Mock()
    io.task_client.return_value = None
    control.lease_id = "live-lease"
    context = RunContext(
        robot_id="robot",
        robot_profile_hash=config.profile.digest,
        backend_instance_id="instance",
        time_domain_id="test",
        clock_epoch=1,
        episode_id="test-episode",
        control_epoch=1,
    )
    recorder = Mock(side_effect=AssertionError("off must not create a recorder"))
    runner = EpisodeRunner(
        config, tmp_path, io, lambda *_: control, recorder_factory=recorder
    )
    monkeypatch.setattr(runner, "_prepare", lambda _: Mock(backend_kind="sim", test_only=True))
    monkeypatch.setattr(runner, "_build_context", lambda *_: context)
    return runner, io, control, recorder


def test_off_writes_only_atomic_sidecars(tmp_path, monkeypatch):
    runner, _, _, recorder = _runner(tmp_path, monkeypatch)
    monkeypatch.setattr(runner, "_dispatch_stream", lambda *_: None)
    runner._run_episode_body("test-episode", "task")
    target = tmp_path / "test-episode"
    assert {file.name for file in target.iterdir()} == {"summary.json", "task_result.json"}
    for file in target.iterdir():
        data = json.loads(file.read_text())
        assert data["runtime_outcome"] == "completed"
        assert data["recording_mode"] == "off"
        assert data["recording_complete"] is None
        assert data["recording_failure_reason"] == ""
    recorder.assert_not_called()


def test_homing_precedes_execution_and_follows_stop_and_frozen_fact(tmp_path, monkeypatch):
    from dual_arm_runtime import homing

    runner, io, control, _ = _runner(tmp_path, monkeypatch, home=True)
    events = []
    control.acquire.side_effect = lambda _: events.append("acquire")
    control.stop_episode.side_effect = lambda _: events.append("stop")
    control.cleanup.side_effect = lambda _: events.append("release")
    io.wait_stop_settled.side_effect = lambda *_: events.append("settled")

    frozen = SimpleNamespace(phase="SUCCEEDED", task_epoch=2, state_seq=7)
    live_monitor = Mock()

    def dispatch(*_):
        events.append("policy")
        runner.frozen_task_fact = frozen
        runner.task_result = TaskResult(TaskOutcome.SUCCEEDED)

    def home(owner, _context, *, first_command_seq=1):
        events.append(f"home:{first_command_seq}")
        if first_command_seq == 2:
            assert owner.frozen_task_fact is frozen
            io.task_client.return_value = live_monitor
            live_monitor.state.return_value = SimpleNamespace(phase="IDLE")

    monkeypatch.setattr(runner, "_dispatch_stream", dispatch)
    monkeypatch.setattr(homing, "run_homing", home)
    runner._run_episode_body("test-episode", "task")
    assert events == [
        "acquire", "home:1", "release", "acquire", "policy", "stop", "settled", "home:2", "release"
    ]
    artifact = json.loads((tmp_path / "test-episode/task_result.json").read_text())
    assert artifact["task"]["state"] == "SUCCEEDED"
    assert artifact["task"]["state_seq"] == 7
    live_monitor.state.assert_not_called()


@pytest.mark.parametrize("abort", ["fault", "signal", "lost_lease", "unsettled"])
def test_post_homing_requires_clean_stop_and_live_lease(tmp_path, monkeypatch, abort):
    from dual_arm_runtime import homing

    runner, io, control, _ = _runner(tmp_path, monkeypatch, home=True)
    home = Mock()
    monkeypatch.setattr(homing, "run_homing", home)

    def dispatch(*_):
        if abort == "fault":
            raise ContractError("FAULT", "unexpected state")
        if abort == "signal":
            runner.request_shutdown("SIGINT")
        if abort == "lost_lease":
            control.lease_id = ""
        if abort == "unsettled":
            io.wait_stop_settled.side_effect = ContractError("CALL_TIMEOUT", "not settled")

    monkeypatch.setattr(runner, "_dispatch_stream", dispatch)
    runner._run_episode_body("test-episode", "task")
    assert home.call_count == 1
    assert control.cleanup.call_count == 2
    if abort == "signal":
        assert runner.current_runtime_result().outcome is RuntimeOutcome.INTERRUPTED
    elif abort in {"fault", "unsettled"}:
        assert runner.current_runtime_result().outcome is RuntimeOutcome.FAILED


def test_cleanup_truncates_multiline_failure_reason_to_stop_limit(tmp_path, monkeypatch):
    runner, _io, control, _ = _runner(tmp_path, monkeypatch, home=False)
    detail = "detail\n\t" + "x" * 240
    monkeypatch.setattr(
        runner, "_dispatch_stream", Mock(side_effect=ContractError("POLICY_RPC_INVALID_ARGUMENT", detail))
    )
    runner._run_episode_body("test-episode", "task")
    cleanup_reason = control.cleanup.call_args.args[0]
    assert "\n" not in cleanup_reason and "\t" not in cleanup_reason
    assert 0 < len(cleanup_reason) <= 128
    assert cleanup_reason.startswith("POLICY_RPC_INVALID_ARGUMENT:")


def test_episode_report_persists_only_an_opened_policy_identity(tmp_path, monkeypatch):
    from dual_arm_runtime.chunk_stream import PolicyStreamRunner
    from dual_arm_runtime.policy_client import PolicyClient

    runner, _, _, recorder = _runner(tmp_path, monkeypatch)
    policy = runner.configuration.recipe.policy.model_copy(update={"termination_mode": "finite_chunks"})
    runner._configuration = runner.configuration.model_copy(update={
        "recipe": runner.configuration.recipe.model_copy(update={"policy": policy})
    })
    monkeypatch.setattr(PolicyClient, "connect", lambda _: None)
    monkeypatch.setattr(PolicyClient, "close", lambda _: None)
    monkeypatch.setattr(PolicyStreamRunner, "run", lambda _: None)

    def open_session(client, *_):
        client.model_bundle_digest = "a" * 64
        client.processor_digest = "b" * 64
        client.required_camera_names = ("right_wrist", "left_wrist")
        return "session"

    monkeypatch.setattr(PolicyClient, "open", open_session)
    opened_id = runner.start("task")
    assert runner.join_worker(3)
    opened = json.loads((tmp_path / opened_id / "summary.json").read_text())
    assert opened["model_bundle_digest"] == "a" * 64
    assert opened["processor_digest"] == "b" * 64
    assert opened["required_camera_names"] == ["right_wrist", "left_wrist"]

    def reject_open(*_):
        raise ContractError("POLICY_OPEN_FAILED")

    monkeypatch.setattr(PolicyClient, "open", reject_open)
    rejected_id = runner.start("task")
    assert runner.join_worker(3)
    rejected = json.loads((tmp_path / rejected_id / "summary.json").read_text())
    assert rejected["model_bundle_digest"] is None
    assert rejected["required_camera_names"] is None
    assert rejected["recording_complete"] is None
    recorder.assert_not_called()
