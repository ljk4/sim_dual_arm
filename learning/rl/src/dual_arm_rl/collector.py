"""Bounded parallel RL pilot collection and canonical lossless export."""

from __future__ import annotations

import argparse
import json
import math
import multiprocessing as mp
import os
from pathlib import Path
import sys
import time


def run_job(job) -> None:
    """Construct the policy, physical scene and EGL context inside its owner process."""
    from dual_arm_rl.collection import collect_episode

    collect_episode(job)


def collect_parallel(jobs: list, *, workers: int, time_budget_s: float) -> list[dict]:
    """Run independent processes and reclaim them on success, failure or timeout."""
    from tqdm import tqdm

    context = mp.get_context("spawn")
    pending, active, completed = list(jobs), [], []
    started = time.monotonic()
    progress = tqdm(total=len(jobs), desc="RL pilot", unit="episode", disable=not sys.stderr.isatty())
    try:
        while pending or active:
            if time.monotonic() - started > time_budget_s:
                raise TimeoutError("parallel collection exceeded its total budget")
            while pending and len(active) < workers:
                job = pending.pop(0)
                process = context.Process(target=run_job, args=(job,), name=f"rl-pilot-{job.seed}")
                process.start()
                active.append((process, job))
            for process, job in list(active):
                process.join(timeout=0.05)
                if process.is_alive():
                    continue
                active.remove((process, job))
                if process.exitcode != 0:
                    raise RuntimeError(f"episode {job.seed} failed; inspect {job.output / 'failure.json'}")
                completed.append(json.loads((job.output / "episode.json").read_text()))
                progress.update()
    finally:
        for process, _ in active:
            if process.is_alive():
                process.terminate()
            process.join(timeout=3)
            if process.is_alive():
                process.kill()
                process.join()
        progress.close()
    return sorted(completed, key=lambda item: item["episode_index"])


def resolve_dataset_recipe(references, policy_family: str | None) -> Path:
    """Resolve a declared dataset slot, never choosing arbitrarily between recipes."""
    slots = {
        field.split(".")[1]: item.path
        for field, item in references.items()
        if field.startswith("learning.") and field.endswith(".dataset")
    }
    if policy_family is not None:
        if policy_family in slots:
            return slots[policy_family]
        raise ValueError(f"binding declares no dataset for policy family {policy_family!r}")
    recipes = set(slots.values())
    if len(recipes) == 1:
        return next(iter(recipes))
    if not slots:
        raise ValueError("binding declares no dataset slot; supply --dataset-config")
    raise ValueError(f"select --policy-family from {', '.join(sorted(slots))} or supply --dataset-config")


def main() -> None:
    """Select explicit recipes and produce isolated pilot data under debug."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robot")
    parser.add_argument("--backend")
    parser.add_argument("--task")
    parser.add_argument("--config", type=Path, help="simulation backend recipe, exclusive with scenario IDs")
    dataset_options = parser.add_mutually_exclusive_group()
    dataset_options.add_argument("--dataset-config", type=Path)
    dataset_options.add_argument("--policy-family", help="select a declared learning dataset slot")
    parser.add_argument("--campaign-config", type=Path)
    parser.add_argument("--checkpoint", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--purpose", choices=["pilot"], required=True)
    parser.add_argument("--episodes", type=int, default=2)
    parser.add_argument("--num-envs", type=int, default=2)
    parser.add_argument("--max-steps", type=int, default=16)
    parser.add_argument("--seed-start", type=int, default=7200)
    parser.add_argument("--time-budget-s", type=float, default=120)
    parser.add_argument("--dr-profile", type=Path)
    parser.add_argument("--background-config", type=Path)
    args = parser.parse_args()
    selected = (args.robot, args.backend, args.task)
    if args.config and any(selected) or not args.config and not all(selected):
        parser.error("use all three scenario IDs or --config exclusively")
    if (
        min(args.episodes, args.num_envs, args.max_steps) <= 0
        or not math.isfinite(args.time_budget_s)
        or args.time_budget_s <= 0
    ):
        parser.error("episode, worker, step and time budgets must be finite and positive")
    args.output = args.output.resolve()
    if "debug" not in args.output.parent.parts:
        parser.error("pilot collector output must be isolated under debug")

    from robot_contracts.binding import load_binding, resolve_binding_path
    from dual_arm_learning.config import load_dataset_config
    from dual_arm_rl.collection import CollectionJob, write_json
    from dual_arm_rl.export import export_episodes

    shared = Path(os.environ.get("SHARED_ROOT", "/shared"))
    project = Path(os.environ.get("PROJECT_ROOT", "/app"))
    binding_path = None
    if args.config:
        if args.dataset_config is None or args.campaign_config is None:
            parser.error("direct config mode also requires dataset and campaign recipes")
        recipe, dataset_recipe, campaign = args.config, args.dataset_config, args.campaign_config
    else:
        binding_path = resolve_binding_path(shared, *selected)
        binding = load_binding(binding_path, shared_root=shared)
        recipe = binding.references["recipes.simulation_policy"].path
        try:
            dataset_recipe = args.dataset_config or resolve_dataset_recipe(
                binding.references, args.policy_family
            )
        except ValueError as exc:
            parser.error(str(exc))
        campaign = args.campaign_config or binding.references["recipes.campaign"].path
    config = load_dataset_config(dataset_recipe, project)
    print(
        "RL pilot collection\n"
        f"  Binding: {binding_path or 'direct config'}\n"
        f"  Backend recipe: {recipe.resolve()}\n"
        f"  Dataset recipe: {dataset_recipe.resolve()}\n"
        f"  Campaign recipe: {campaign.resolve()}\n"
        f"  Checkpoint: {args.checkpoint.resolve()}\n"
        f"  Output: {args.output}\n"
        f"  Episodes: {args.episodes}; workers: {min(args.num_envs, args.episodes)}; "
        f"step cap: {args.max_steps}/episode; first seed: {args.seed_start}; "
        f"time budget: {args.time_budget_s:g} s\n"
        f"  DR override: {args.dr_profile.resolve() if args.dr_profile else 'none'}; "
        f"background override: {args.background_config.resolve() if args.background_config else 'none'}",
        flush=True,
    )
    args.output.mkdir(parents=True, exist_ok=False)
    jobs = [CollectionJob(recipe, dataset_recipe, campaign, args.checkpoint,
                          args.output / "episodes" / f"seed-{args.seed_start + index}",
                          args.seed_start + index, index, args.max_steps, args.time_budget_s,
                          args.dr_profile, args.background_config) for index in range(args.episodes)]
    started = time.monotonic()
    documents = collect_parallel(jobs, workers=args.num_envs, time_budget_s=args.time_budget_s)
    raw_paths = []
    rejected_dir = args.output / "rejected"
    for job, document in zip(jobs, documents, strict=True):
        directory = job.output
        if not document["qualified"]:
            rejected_dir.mkdir(exist_ok=True)
            directory = directory.rename(rejected_dir / directory.name)
        raw_paths.append(directory)
    report = export_episodes(raw_paths, config, args.output / "parquet")
    report.update({"purpose": args.purpose, "episodes_recorded": len(documents),
                   "seeds": [document["seed"] for document in documents],
                   "episode_ids": [document["episode_id"] for document in documents],
                   "elapsed_s": time.monotonic() - started})
    if report["elapsed_s"] > args.time_budget_s:
        raise TimeoutError("collector and export exceeded the declared total budget")
    write_json(args.output / "collection.json", report)
    counts = ", ".join(
        f"{gate}: {count}" for gate, count in sorted(report["rejection_gate_counts"].items())
    )
    print(
        f"Pilot complete in {report['elapsed_s']:.2f} s: "
        f"{report['qualified_episodes']}/{len(documents)} qualified; "
        f"{report['rejected_episodes']} rejected{f' ({counts})' if counts else ''}.\n"
        f"  Exported frames: {report['frames']}; exact RGB images checked: {report['images_verified']}\n"
        f"  Report: {args.output / 'collection.json'}",
        flush=True,
    )


if __name__ == "__main__":
    main()
