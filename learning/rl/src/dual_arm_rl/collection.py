"""Checkpoint-driven EGL episodes with unchanged physical and visibility gates."""

from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path
import time
import traceback

import numpy as np
from PIL import Image
from robot_contracts.profiles import load_profile
from robot_contracts.validation import read_unique_yaml
from robot_dataset_io.quality import quality_summary

from robot_backend_sim.common.config.backend_config import load_backend_config
from robot_backend_sim.common.physics.finger_pad_force import ordered_pad_forces
from robot_backend_sim.common.rl_env.environment import (
    RLEnv,
    configured_scene_for,
    start_without_repositioning,
)
from robot_backend_sim.common.rl_env.task_evaluation import TaskEvaluator


@dataclass(frozen=True, slots=True)
class CollectionJob:
    """One independent pilot episode and its explicit, finite budget."""

    backend_recipe: Path
    dataset_recipe: Path
    campaign_recipe: Path
    checkpoint: Path
    output: Path
    seed: int
    episode_index: int
    max_steps: int
    time_budget_s: float
    dr_profile: Path | None = None
    background_config: Path | None = None


def write_json(path: Path, document: dict) -> None:
    """Write finite JSON owned by this run."""
    path.write_text(json.dumps(document, indent=2, allow_nan=False) + "\n")


def collect_episode(job: CollectionJob) -> dict:
    """Collect a real checkpoint rollout; a missing gate fact remains a rejection."""
    import torch
    from dual_arm_rl.teacher import TeacherDeployment

    torch.set_num_threads(1)
    started = time.monotonic()
    job.output.mkdir(parents=True, exist_ok=False)
    backend = load_backend_config(job.backend_recipe)
    dataset = read_unique_yaml(job.dataset_recipe)
    rules = read_unique_yaml(job.campaign_recipe)["quality"]
    profile = load_profile(backend.profile_path, backend.schemas_path)
    scene_config = configured_scene_for(
        backend, dr_profile=job.dr_profile, background_config=job.background_config
    )
    episode_id = f"rl-pilot-{job.seed}-{job.episode_index}"
    env = RLEnv(scene_config, profile, control_hz=backend.run.capture_hz,
                max_episode_steps=job.max_steps, render_mode="rgb_array", task_text=dataset["task_text"])
    evaluator = TaskEvaluator(env, backend)
    env.configure_task(
        transition=evaluator.transition,
        physics_observer=evaluator.tick,
        visibility_targets=evaluator.targets,
    )
    rows, quality_events, observation_times, phases = [], [], {}, {}
    try:
        observation, capture_info = env.reset(seed=job.seed)
        start_without_repositioning(env, evaluator, seed=job.seed, episode_id=episode_id)
        teacher = TeacherDeployment(job.checkpoint, env)
        for index in range(job.max_steps):
            if time.monotonic() - started >= job.time_budget_s:
                raise TimeoutError("pilot episode exceeded its fixed time budget")
            facts = env.task_observation
            sim_ns = facts.measurement.sim_time_ns
            observation_times[index + 1] = sim_ns
            quality_events.append({"event": "backend.render.quality", "sim_time_ns": sim_ns,
                                   "fields": {f"{camera}_{obj}_pixels": pixels
                                              for camera, objects in capture_info["visibility"].items() for obj, pixels in objects.items()}})
            # A phase counts for visibility only when RGB was actually sampled in it.
            phase = evaluator.collection_phase
            if phase:
                phases.setdefault(str(phase), index + 1)
            rgb = {}
            for camera, pixels in observation["images"].items():
                relative = Path("rgb") / f"{index:06d}_{camera}.png"
                target = job.output / relative
                target.parent.mkdir(exist_ok=True)
                Image.fromarray(pixels).save(target, compress_level=1)
                with Image.open(target) as decoded:
                    np.testing.assert_array_equal(np.asarray(decoded), pixels)
                rgb[camera] = {"path": str(relative)}
            action = teacher.predict_absolute()
            following, reward, terminated, truncated, following_info = env.step(action)
            rows.append({
                "observation_backend_time_ns": sim_ns,
                "label_backend_time_ns": env.task_observation.measurement.sim_time_ns,
                "task_state_sample_backend_time_ns": evaluator.state.sample_time_ns,
                "measured_positions": observation["state"].tolist(),
                "measured_velocities": observation["velocity"].tolist(),
                "applied_positions": action.tolist(),
                "contact_force": [list(force) for force in ordered_pad_forces(facts.finger_pad_forces)],
                "contact_force_backend_time_ns": sim_ns,
                "privileged": facts.privileged_vector().tolist(),
                "reward": reward, "done": bool(terminated), "budget_truncated": bool(truncated),
                "phase": phase, "rgb": rgb,
            })
            observation, capture_info = following, following_info
            if terminated or truncated:
                break
        visibility = quality_summary(quality_events, phases, observation_times, rules, action_source="policy")
        state = evaluator.state.model_dump(mode="json")
        physical = bool(evaluator.state.succeeded and evaluator.state.terminal)
        document = {
            "episode_id": episode_id, "episode_index": job.episode_index, "seed": job.seed,
            "action_source": "policy", "policy_source": teacher.metadata["policy_source"],
            "checkpoint": str(job.checkpoint), "optimizer_steps": teacher.policy.optimizer_steps,
            "environment_steps": teacher.policy.environment_steps, "task_text": env.task_text,
            "qualified": physical and visibility["qualified"], "physical_qualified": physical,
            "visibility": visibility, "task_state": state, "recording_complete": True,
            "collection_phase_events": evaluator.collection_phase_events,
            "collection_phase_observations": phases,
            "frame_count": len(rows), "capture_hz": env.control_hz,
            "joint_names": list(env.io.joint_names), "camera_names": list(env.io.camera_names),
            "background_configured": scene_config.background is not None,
            "domain_randomization": scene_config.domain_randomization.model_dump(mode="json"),
            "elapsed_s": time.monotonic() - started,
        }
        if "trial" in teacher.metadata:
            document["training_provenance"] = teacher.metadata["trial"]
        write_json(job.output / "frames.json", {"frames": rows})
        write_json(job.output / "episode.json", document)
        return document
    except BaseException:
        write_json(job.output / "failure.json", {"qualified": False, "recording_complete": False,
                                                "error": traceback.format_exc()})
        raise
    finally:
        env.close()
