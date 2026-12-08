"""Finite RL engineering smoke using an explicitly selected existing scenario."""

from __future__ import annotations

import argparse
from contextlib import closing
import json
import os
from pathlib import Path
import time

import numpy as np
from robot_contracts.binding import load_binding, resolve_binding_path

from robot_backend_sim.common.rl_env import make_vector_env
from robot_backend_sim.common.rl_env.ik import CartesianBounds
from dual_arm_rl.env_factory import EnvironmentFactory


def main() -> None:
    """Run only an explicitly requested bounded mechanism smoke."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robot")
    parser.add_argument("--backend")
    parser.add_argument("--task")
    parser.add_argument("--config", type=Path, help="existing simulation backend recipe")
    parser.add_argument("--mechanism-smoke", action="store_true", required=True)
    parser.add_argument("--num-envs", type=int, default=2)
    parser.add_argument("--rollout-steps", type=int, default=16)
    parser.add_argument("--episode-steps", type=int, default=8)
    parser.add_argument("--updates", type=int, default=2)
    parser.add_argument("--batch-size", type=int, default=32)
    parser.add_argument("--time-budget-s", type=float, default=120)
    parser.add_argument("--seed", type=int, default=7000)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--translation-step-m", type=float, default=0.0002)
    parser.add_argument("--rotation-step-rad", type=float, default=0.001)
    parser.add_argument("--gripper-step-m", type=float, default=0.0001)
    args = parser.parse_args()
    selected = (args.robot, args.backend, args.task)
    if args.config and any(selected) or not args.config and not all(selected):
        parser.error("use all of --robot/--backend/--task, or --config, exclusively")
    if args.num_envs <= 0 or args.batch_size > args.num_envs * args.rollout_steps:
        parser.error("positive environment count and batch_size <= num_envs * rollout_steps required")
    args.output = args.output.resolve()
    if "debug" not in args.output.parent.parts:
        parser.error("mechanism smoke output must be isolated under debug")

    import torch

    from dual_arm_rl.ppo import PPOBudget, PrivilegedPPO, collect_rollout
    from dual_arm_rl.teacher import TeacherDeployment, checkpoint_metadata

    shared = Path(os.environ.get("SHARED_ROOT", "/shared"))
    binding_path = None
    if args.config:
        recipe = args.config.resolve()
    else:
        binding_path = resolve_binding_path(shared, *selected)
        binding = load_binding(binding_path, shared_root=shared)
        recipe = binding.references["recipes.simulation_policy"].path
    budget = PPOBudget(args.rollout_steps, args.updates, args.batch_size, args.time_budget_s)
    # These are small engineering action bounds, unrelated to task/contact parameters.
    bounds = CartesianBounds(args.translation_step_m, args.rotation_step_rad, args.gripper_step_m)
    factory = EnvironmentFactory(recipe, max_episode_steps=args.episode_steps, bounds=bounds)
    print(
        "RL mechanism smoke (not task acceptance)\n"
        f"  Binding: {binding_path or 'direct config'}\n"
        f"  Backend recipe: {recipe}\n"
        f"  Output: {args.output}\n"
        f"  Seed: {args.seed}; environments: {args.num_envs}; "
        f"rollout: {args.rollout_steps} steps/lane; episode cap: {args.episode_steps} steps\n"
        f"  PPO: {args.updates} updates; batch size: {args.batch_size}; "
        f"time budget: {args.time_budget_s:g} s\n"
        f"  Action bounds per step: {args.translation_step_m:g} m translation, "
        f"{args.rotation_step_rad:g} rad rotation, {args.gripper_step_m:g} m opening",
        flush=True,
    )
    args.output.mkdir(parents=True, exist_ok=True)
    torch.set_num_threads(1)
    torch.manual_seed(args.seed)
    started = time.monotonic()
    with factory.physical() as physical:
        physical.reset(seed=args.seed)
        metadata = checkpoint_metadata(physical, bounds, source="torchrl_ppo_mechanism_smoke", seed=args.seed)
        observation_dim = physical.task_observation.privileged_vector().size
        action_dim = len(physical.scene.robot_geometry.chains) * 7
    policy = PrivilegedPPO(observation_dim, action_dim, learning_rate=budget.learning_rate)
    with closing(make_vector_env([factory] * args.num_envs)) as env:
        rollout = collect_rollout(env, policy, steps=budget.rollout_steps, seed=args.seed,
                                  deadline=started + budget.time_budget_s)
    if time.monotonic() - started >= budget.time_budget_s:
        raise TimeoutError("smoke time budget exceeded before optimization")
    report = policy.update(rollout, budget)
    checkpoint = args.output / "teacher.pt"
    policy.save(checkpoint, metadata=metadata)
    reloaded, loaded_metadata = PrivilegedPPO.load(checkpoint)
    inputs = rollout["observation"][:, 0].numpy()
    np.testing.assert_array_equal(policy.deterministic(inputs), reloaded.deterministic(inputs))
    assert loaded_metadata == metadata and reloaded.optimizer_steps == budget.updates
    with factory.physical() as physical:
        physical.reset(seed=args.seed)
        deployment = TeacherDeployment(checkpoint, physical)
        actions = []
        for _ in range(3):
            action = deployment.predict_absolute()
            physical.step(action)
            actions.append(action.tolist())
    report.update({"policy_source": metadata["policy_source"], "checkpoint": str(checkpoint),
                   "reloaded_optimizer_steps": reloaded.optimizer_steps,
                   "reload_exact": True, "deployment_absolute_si": actions,
                   "task_acceptance": False, "elapsed_s": time.monotonic() - started})
    if report["elapsed_s"] > budget.time_budget_s:
        raise TimeoutError("smoke exceeded its total time budget")
    (args.output / "smoke.json").write_text(json.dumps(report, indent=2) + "\n")
    print(
        f"Smoke complete in {report['elapsed_s']:.2f} s; "
        f"{reloaded.optimizer_steps} optimizer updates; checkpoint reload and deployment passed.\n"
        f"  Checkpoint: {checkpoint}\n  Report: {args.output / 'smoke.json'}",
        flush=True,
    )


if __name__ == "__main__":
    main()
