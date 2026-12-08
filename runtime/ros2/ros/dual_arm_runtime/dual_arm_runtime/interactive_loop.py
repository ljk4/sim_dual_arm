"""Keep the executor responsive while a local operator runs and labels episodes."""

from __future__ import annotations

import os
import queue
import threading
import time
from collections.abc import Callable
from pathlib import Path
from typing import TYPE_CHECKING, Any

from robot_contracts.io import write_json_atomic
from robot_contracts.models import ContractError

from dual_arm_runtime.offline.evaluation.report import (
    ClassificationConfig,
    classify_episode,
    read_artifact,
    summarize_episodes,
    summarize_policy_identity,
)
from dual_arm_runtime.shutdown import EXIT_RUNTIME_FAILURE

if TYPE_CHECKING:
    from dual_arm_runtime.runtime_node import RuntimeNode

_LABELS = {
    "succeeded": "succeeded",
    "failed": "failed",
    "discarded": "discarded",
    "skip": None,
}


class InteractiveLoop:
    """Track at most one episode or homing operation and one outstanding prompt."""

    def __init__(
        self,
        session_dir: Path,
        episode_root: Path,
        seed: int,
        classification: ClassificationConfig,
        *,
        allow_recovery: bool,
        experiment: dict[str, Any] | None = None,
    ) -> None:
        self.session_dir = session_dir
        self.episode_root = episode_root
        self.classification = classification
        self.seed = seed
        self.allow_recovery = allow_recovery
        self.experiment = experiment or {}
        self.episodes: list[dict[str, Any]] = []
        self.started = time.monotonic()
        self.episode_started = self.started
        self.active_episode: str | None = None
        self.homing_active = False
        self.hold = False
        self.awaiting_label = False
        self._input: queue.SimpleQueue[str] | None = None

    def write_report(self, *, stopped_early: bool = False) -> None:
        write_json_atomic(
            self.session_dir / "report.json",
            {
                "batch_id": self.session_dir.name,
                "session_id": self.session_dir.name,
                "requested": None,
                "workers": 1,
                "seed_start": self.seed,
                "elapsed_s": round(time.monotonic() - self.started, 3),
                "stopped_early": stopped_early,
                **self.experiment,
                **summarize_policy_identity(self.episodes),
                **summarize_episodes(self.episodes, self.classification),
            },
            ensure_ascii=False,
        )

    def collect_finished(self, node: RuntimeNode, *, exit_code: int = 0) -> None:
        """Persist a completed episode before waiting for optional human annotation."""
        if node.worker_alive() or not node.done.is_set():
            return
        if self.homing_active:
            self.homing_active = False
            self.hold = bool(node.failure_reason)
        if self.active_episode is None:
            return
        run_id = self.active_episode
        directory = (
            Path(node.record_directory) if node.record_directory else self.episode_root / run_id
        )
        summary = read_artifact(directory / "summary.json")
        exit_code = exit_code or (EXIT_RUNTIME_FAILURE if node.failure_reason else 0)
        self.hold = bool(exit_code)
        self.episodes.append(
            {
                "index": len(self.episodes),
                "worker": "interactive",
                "domain_id": int(os.environ.get("ROS_DOMAIN_ID", "0")),
                "seed": self.seed,
                "run_id": run_id,
                "exit_code": exit_code,
                "wall_s": summary.get("wall_s", round(time.monotonic() - self.episode_started, 3)),
                "console_log": "",
                "human_label": None,
                "human_note": "",
                **classify_episode(directory, exit_code, self.classification, summary=summary),
            }
        )
        self.active_episode = None
        self.awaiting_label = True
        self.write_report()

    def _prompt(self) -> str:
        if self.awaiting_label:
            return "标记 [succeeded / failed / discarded / skip]（可在命令后附备注）: "
        if self.hold:
            commands = "home / quit" if self.allow_recovery else "quit"
            return f"HOLD（自动运动禁止）；可用命令 [{commands}]: "
        return "就绪 [start / home / quit]: "

    def _read_command(self) -> str | None:
        if self._input is None:
            result: queue.SimpleQueue[str] = queue.SimpleQueue()
            prompt = self._prompt()

            def read() -> None:
                try:
                    result.put(input(prompt).strip())
                except (EOFError, OSError, KeyboardInterrupt):
                    result.put("quit")

            self._input = result
            threading.Thread(target=read, name="interactive-input", daemon=True).start()
        try:
            command = self._input.get_nowait()
        except queue.Empty:
            return None
        self._input = None
        return command

    def tick(self, node: RuntimeNode, stopping: Callable[[], bool]) -> bool:
        """Process one available command. False requests a normal session exit."""
        self.collect_finished(node)
        if self.active_episode is not None or self.homing_active or node.worker_alive():
            return True
        command = self._read_command()
        if command is None or stopping():
            return True
        verb, _, note = command.partition(" ")
        if verb == "quit":
            return False
        if self.awaiting_label:
            if verb in _LABELS:
                self.episodes[-1]["human_label"] = _LABELS[verb]
                self.episodes[-1]["human_note"] = note.strip()
                self.write_report()
                self.awaiting_label = False
            else:
                choices = " / ".join(_LABELS)
                print(f"标记命令无效，请输入 {choices} 或 quit。", flush=True)
            return True
        try:
            if verb == "start" and not self.hold:
                self.active_episode = node.start_episode()
                self.episode_started = time.monotonic()
            elif verb == "home" and (not self.hold or self.allow_recovery):
                self.hold = self.hold or bool(node.failure_reason)
                self.homing_active = bool(node.start_homing())
            elif verb:
                print(f"命令不可用：{verb}", flush=True)
        except ContractError as error:
            print(f"操作被拒绝：{error}", flush=True)
        return True
