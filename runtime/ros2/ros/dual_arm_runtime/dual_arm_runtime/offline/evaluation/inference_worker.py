"""Run isolated parallel policy episodes against prepared simulation backends."""

from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import threading
import time
import traceback
from collections import Counter
from pathlib import Path
from typing import Any

from robot_contracts.io import write_json_atomic

from dual_arm_runtime.offline.evaluation.inference_preflight import effective_runtime_metadata
from dual_arm_runtime.offline.evaluation.report import (
    GENERIC_CLASSIFICATION,
    ClassificationConfig,
    classify_episode,
    load_classification,
    read_artifact,
    summarize_episodes,
    summarize_policy_identity,
)
from dual_arm_runtime.offline.progress import (
    ascii_bar,
    finish_progress_line,
    format_duration,
    is_progress_tty,
    terminal_columns,
    write_progress_line,
)

ROOT = Path(os.environ.get("PROJECT_ROOT") or Path(__file__).resolve().parents[7])


def _episode_identity(run_dir: Path, episode_summary: dict[str, Any]) -> dict[str, Any]:
    if episode_summary.get("model_bundle_digest"):
        return summarize_policy_identity([episode_summary])

    verified = []
    for log in run_dir.glob("logs/runtime/*/events.*.jsonl"):
        try:
            stream = log.open(encoding="utf-8", errors="replace")
        except OSError:
            continue
        with stream:
            for line in stream:
                try:
                    event = json.loads(line)
                except json.JSONDecodeError:
                    continue
                if not isinstance(event, dict) or (
                    event.get("event"), event.get("reason")
                ) != ("policy.info", "POLICY_INFO_VERIFIED"):
                    continue
                fields = event.get("fields")
                if not isinstance(fields, dict):
                    continue
                names = fields.get("required_camera_names")
                verified.append({
                    **fields,
                    "required_camera_names": names.split(",") if isinstance(names, str) and names else None,
                })
    return summarize_policy_identity(verified)


def _format_duration(seconds: float | None) -> str:
    if seconds is None:
        return "--:--:--"
    total = max(0, round(seconds))
    minutes, secs = divmod(total, 60)
    hours, minutes = divmod(minutes, 60)
    return f"{hours:02d}:{minutes:02d}:{secs:02d}"


class InferencePool:
    def __init__(
        self,
        args: argparse.Namespace,
        workers: list[dict[str, Any]],
        classification: ClassificationConfig,
        *,
        selection: dict[str, Any] | None = None,
        runtime_metadata: dict[str, Any] | None = None,
    ) -> None:
        self.args = args
        self.workers = workers
        self.classification = classification
        self.selection = selection or {}
        self.runtime_metadata = runtime_metadata or {}
        self.recordings = args.recordings
        self.runs_root = args.runs_root
        self.lock = threading.Lock()
        self._io_lock = threading.Lock()
        self.worker_failures = {worker["id"]: 0 for worker in workers}
        self.episodes: list[dict[str, Any]] = []
        self.stopped = threading.Event()
        self.next_index = 0
        self.active = 0
        self.started = time.monotonic()

    @property
    def succeeded(self) -> int:
        return sum(1 for item in self.episodes if item["succeeded"])

    @property
    def failed(self) -> int:
        return len(self.episodes) - self.succeeded

    @property
    def max_failures(self) -> int:
        return max(self.worker_failures.values(), default=0)

    def _is_tty(self) -> bool:
        return is_progress_tty()

    def _render_progress(self, *, force: bool = False) -> None:
        is_tty = self._is_tty()
        if not is_tty and not force:
            return
        with self.lock:
            done = len(self.episodes)
            active = self.active
            succeeded = self.succeeded
            failures = self.max_failures
        bar_width = 8 if (is_tty and terminal_columns() < 86) else 10
        bar = ascii_bar(done, self.args.episodes, width=bar_width)
        elapsed_s = time.monotonic() - self.started
        if done >= self.args.episodes:
            eta_s: float | None = 0.0
        elif done > 0:
            eta_s = elapsed_s * (self.args.episodes - done) / done
        else:
            eta_s = None
        limit = self.args.max_failures or "-"
        line = (
            f"并行评估 [{bar}] {done}/{self.args.episodes} | 在途{active} "
            f"成功{succeeded} 连败{failures}/{limit} "
            f"| 用时 {format_duration(elapsed_s)} | 剩余 {format_duration(eta_s)}"
        )
        with self._io_lock:
            write_progress_line(line, tty=is_tty)

    def _take_index(self) -> int | None:
        with self.lock:
            if self.stopped.is_set() or self.next_index >= self.args.episodes:
                return None
            index = self.next_index
            self.next_index += 1
            return index

    def _episode_command(
        self, worker: dict[str, Any], run_id: str, seed: int
    ) -> list[str]:
        variant = self.args.runtime_variant
        recipe_args = (
            ["--config", str(worker["runtime_config"])]
            if variant is None
            else [
                "--robot", self.selection["robot"],
                "--backend", self.selection["backend"],
                "--task", self.selection["task"],
                "--shared-root", str(self.args.shared_root),
                "--variant", variant,
                "--robot-namespace", worker["namespace"],
            ]
        )
        return [
            sys.executable,
            "-m",
            "dual_arm_runtime.runtime_node",
            "--project-root",
            str(ROOT),
            *recipe_args,
            "--once",
            "--run-id",
            run_id,
            "--episode-id",
            run_id,
            "--seed",
            str(seed),
            *(
                ["--policy-endpoint", self.args.policy_endpoint]
                if self.args.policy_endpoint is not None
                else []
            ),
            *(["--record-mode", self.args.record_mode] if self.args.record_mode is not None else []),
            "--output-dir",
            str(self.recordings),
            "--runs-output",
            str(self.runs_root),
        ]

    def _run_episode(self, worker: dict[str, Any], index: int) -> None:
        seed = self.args.seed_start + index
        run_id = f"{self.args.batch_id}-{worker['id']}-ep{index:04d}"
        environment = dict(os.environ)
        environment.update(
            ROS_DOMAIN_ID=str(worker["domain_id"]),
            OMP_NUM_THREADS="1",
            OPENBLAS_NUM_THREADS="1",
            MKL_NUM_THREADS="1",
            DISPLAY="",
            WAYLAND_DISPLAY="",
        )
        console = self.args.console_root / f"{run_id}.log"
        console.parent.mkdir(parents=True, exist_ok=True)
        started = time.monotonic()
        with console.open("w", encoding="utf-8") as stream:
            result = subprocess.run(
                self._episode_command(worker, run_id, seed),
                cwd=ROOT,
                env=environment,
                stdout=stream,
                stderr=subprocess.STDOUT,
                check=False,
            )
        wall_s = time.monotonic() - started
        episode_dir = self.recordings / run_id
        episode_summary = read_artifact(episode_dir / "summary.json")
        classified = classify_episode(
            episode_dir, result.returncode, self.classification, summary=episode_summary
        )
        record = {
            "index": index,
            "worker": worker["id"],
            "domain_id": worker["domain_id"],
            "seed": seed,
            "run_id": run_id,
            "exit_code": result.returncode,
            "wall_s": round(wall_s, 3),
            "console_log": str(console),
            **classified,
            **_episode_identity(self.runs_root / run_id, episode_summary),
        }
        with self.lock:
            self.episodes.append(record)
            if record["succeeded"]:
                self.worker_failures[worker["id"]] = 0
            else:
                self.worker_failures[worker["id"]] += 1
            if (
                self.args.max_failures is not None
                and self.worker_failures[worker["id"]]
                >= self.args.max_failures
            ):
                self.stopped.set()
            completed = len(self.episodes)
        if self._is_tty():
            self._render_progress()
        else:
            verdict = (
                "成功"
                if record["succeeded"]
                else f"失败 · {record['failure_stage']} · {record['failure_reason']}"
            )
            line = (
                f"[{completed}/{self.args.episodes}] {worker['id']} seed {seed} "
                f"{verdict} | {_format_duration(wall_s)} | {run_id}"
            )
            with self._io_lock:
                print(line, flush=True)

    def _worker_loop(self, worker: dict[str, Any]) -> None:
        while True:
            index = self._take_index()
            if index is None:
                return
            with self.lock:
                self.active += 1
            try:
                self._run_episode(worker, index)
            except Exception as error:  # noqa: BLE001 - one worker must not kill the batch
                with self.lock:
                    self.worker_failures[worker["id"]] += 1
                    self.episodes.append(
                        {
                            "index": index,
                            "worker": worker["id"],
                            "seed": self.args.seed_start + index,
                            "succeeded": False,
                            "failure_stage": "执行异常",
                            "failure_reason": f"{type(error).__name__}: {error}",
                            "traceback": traceback.format_exc(),
                        }
                    )
                    if (
                        self.args.max_failures is not None
                        and self.worker_failures[worker["id"]]
                        >= self.args.max_failures
                    ):
                        self.stopped.set()
                if not self._is_tty():
                    with self._io_lock:
                        print(
                            f"{worker['id']} 执行异常：{type(error).__name__}: {error}",
                            file=sys.stderr,
                            flush=True,
                        )
            finally:
                with self.lock:
                    self.active -= 1
                self._render_progress()

    def run(self) -> int:
        threads = [
            threading.Thread(target=self._worker_loop, args=(worker,), daemon=True)
            for worker in self.workers
        ]
        for thread in threads:
            thread.start()
        try:
            last_render = 0.0
            for thread in threads:
                while thread.is_alive():
                    thread.join(timeout=0.2)
                    if self._is_tty() and time.monotonic() - last_render >= 0.5:
                        self._render_progress()
                        last_render = time.monotonic()
        except KeyboardInterrupt:
            self.stopped.set()
            for thread in threads:
                thread.join(timeout=5)
            raise
        finally:
            self._render_progress(force=True)
            with self._io_lock:
                finish_progress_line(tty=self._is_tty())
        return 0 if self.failed == 0 else 1

    def summary(self) -> dict[str, Any]:
        return {
            "batch_id": self.args.batch_id,
            "runtime_variant": self.args.runtime_variant,
            "backend_variant": self.args.backend_variant,
            **self.runtime_metadata,
            **summarize_policy_identity(self.episodes),
            "failure_reason_counts": dict(
                Counter(
                    item.get("failure_reason") or "无原因"
                    for item in self.episodes
                    if not item["succeeded"]
                )
            ),
            "requested": self.args.episodes,
            "workers": len(self.workers),
            "seed_start": self.args.seed_start,
            "elapsed_s": round(time.monotonic() - self.started, 3),
            "stopped_early": self.stopped.is_set(),
            **summarize_episodes(self.episodes, self.classification),
        }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path, required=True)
    parser.add_argument("--recordings", type=Path, required=True)
    parser.add_argument("--runs-root", type=Path, required=True)
    parser.add_argument("--console-root", type=Path, required=True)
    parser.add_argument("--report", type=Path, required=True)
    parser.add_argument("--batch-id", required=True)
    parser.add_argument("--episodes", type=int, required=True)
    parser.add_argument("--seed-start", type=int, required=True)
    parser.add_argument("--policy-endpoint", metavar="HOST:PORT")
    parser.add_argument("--runtime-variant")
    parser.add_argument("--backend-variant")
    parser.add_argument("--shared-root", type=Path)
    parser.add_argument("--runtime-metadata", type=json.loads, help=argparse.SUPPRESS)
    recording = parser.add_mutually_exclusive_group()
    recording.add_argument("--record-mode", choices=("full", "telemetry_only", "off"))
    recording.add_argument("--no-record", dest="record_mode", action="store_const", const="off")
    parser.add_argument("--max-failures", type=int, default=None)
    args = parser.parse_args(argv)
    document = json.loads(args.manifest.read_text(encoding="utf-8"))
    workers = document.get("workers")
    if not isinstance(workers, list) or not workers:
        print("inference: worker manifest has no workers", file=sys.stderr)
        return 2
    selection = document.get("selection") or {}
    if args.runtime_variant and (selection.get("mode") != "scenario" or args.shared_root is None):
        parser.error("--runtime-variant requires a scenario manifest and --shared-root")
    recipes = selection.get("recipes") or {}
    evaluation = recipes.get("evaluation")
    if isinstance(evaluation, dict) and evaluation.get("path"):
        classification = load_classification(Path(evaluation["path"]))
    else:
        classification = GENERIC_CLASSIFICATION
    try:
        runtime_metadata = args.runtime_metadata or effective_runtime_metadata(
            args, Path(workers[0]["runtime_config"]), selection, ROOT
        )
    except (OSError, ValueError) as error:
        parser.error(str(error))
    args.recordings.mkdir(parents=True, exist_ok=True)
    args.runs_root.mkdir(parents=True, exist_ok=True)
    args.console_root.mkdir(parents=True, exist_ok=True)
    pool = InferencePool(
        args, workers, classification, selection=selection, runtime_metadata=runtime_metadata,
    )
    if os.environ.get("INFERENCE_HOST_MANAGED") != "1":
        print(
            f"并行评估开始：{len(workers)} 个 worker | 共 {args.episodes} 局 | "
            f"起始 seed {args.seed_start}",
            flush=True,
        )
    code = pool.run()
    summary = pool.summary()
    write_json_atomic(args.report, summary, ensure_ascii=False)
    print("=== 并行推理结果 ===", flush=True)
    early_stop = "（已达连续失败上限提前停止）" if summary["stopped_early"] else ""
    print(
        f"完成 {summary['attempted']}/{summary['requested']} 局 | "
        f"成功 {summary['succeeded']} | 失败 {summary['failed']} | "
        f"成功率 {summary['success_rate_percent']:.2f}% | "
        f"用时 {_format_duration(summary['elapsed_s'])}{early_stop}",
        flush=True,
    )
    for name in classification.stage_names:
        stage = summary["stages"][name]
        rate = stage["reached"] / stage["total"] * 100.0 if stage["total"] else 0.0
        print(
            f"  {classification.label(name)} 达成 {stage['reached']}/{stage['total']} "
            f"({rate:.0f}%)",
            flush=True,
        )
    if summary["failure_groups"]:
        print("失败分布:", flush=True)
        for stage, group in summary["failure_groups"].items():
            reasons = "; ".join(
                f"{reason} ×{count}" for reason, count in group["reasons"].items()
            )
            print(f"  {stage}: {group['count']} 次（{reasons}）", flush=True)
        print(f"逐局日志: {args.console_root}", flush=True)
        print(f"录制目录: {args.recordings}", flush=True)
    if os.environ.get("INFERENCE_HOST_MANAGED") != "1":
        print(f"报告: {args.report}", flush=True)
    return code


if __name__ == "__main__":
    raise SystemExit(main())
