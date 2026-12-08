"""Physical mechanism smoke; these checks do not accept a contact task."""

from __future__ import annotations

import builtins
import os
import subprocess
import sys
from contextlib import closing
from pathlib import Path

import numpy as np
import pytest
import mujoco

pytest.importorskip("gymnasium")

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "simulation/mujoco/src"))

from robot_backend_sim.common.config.scene_loader import load_scene_config_for
from robot_backend_sim.common.rl_env import RLEnv, StepOutcome, make_vector_env
from robot_backend_sim.common.rl_env.observation import capture_task_observation
from robot_contracts.models import ContractError
from robot_contracts.profiles import load_profile


def make_env(task="stack", **kwargs):
    base = ROOT / "shared/scenarios/marvin/mujoco" / task
    config = load_scene_config_for(base / f"configs/simulation/scene/marvin_{task}.yaml")
    profile = load_profile(base / "profiles/robot/profile.json", ROOT / "shared/common/schemas")
    return RLEnv(config, profile, control_hz=30.0, max_episode_steps=8, **kwargs)


@pytest.mark.parametrize("task", ["stack", "handover"])
def test_reset_step_grid_and_deployment_isolation(task):
    with make_env(task) as env:
        initial, info = env.reset(seed=31)
        assert info["seed"] == 31
        assert env.observation_space.contains(initial)
        action = initial["state"].copy()
        trajectory = []
        for step in range(1, 9):
            observation, reward, terminated, truncated, info = env.step(action)
            trajectory.append(observation["privileged"].copy())
            assert np.isfinite(observation["privileged"]).all()
            assert reward == 0.0 and not terminated
            assert truncated == (step == 8)
            assert info["sim_time_ns"] % 2_000_000 == 0
            assert 0 <= info["sim_time_ns"] - info["sample_time_ns"] < 2_000_000
            assert info["sample_time_ns"] == round(step * 1e9 / 30)
        with pytest.raises(RuntimeError, match="reset"):
            env.step(action)
        reset, reset_info = env.reset(seed=31)
        np.testing.assert_array_equal(initial["privileged"], reset["privileged"])
        assert reset_info["episode_id"] != info["episode_id"]
        for expected in trajectory:
            np.testing.assert_array_equal(env.step(action)[0]["privileged"], expected)
        deployment = env.deployment_observation()
        assert set(deployment) == {"state", "images", "task_text"}
        assert deployment["state"].shape == (16,)
        assert deployment["images"] == {}


def test_callback_receives_the_same_task_facts_and_invalid_actions_are_atomic():
    seen = []

    def transition(previous, current, action):
        seen.append(current)
        return StepOutcome(reward=-float(np.square(action - previous.measurement.positions).sum()))

    with make_env(transition=transition) as env:
        observation, _ = env.reset(seed=2)
        before = env.scene.data.qpos.copy()
        invalid = observation["state"].copy()
        invalid[0] = np.nan
        with pytest.raises(ContractError):
            env.step(invalid)
        np.testing.assert_array_equal(before, env.scene.data.qpos)
        env.step(observation["state"])
        assert seen[-1] is env.task_observation
        measured = capture_task_observation(env.scene, env.io, 1)
        np.testing.assert_array_equal(measured.privileged_vector(), env.task_observation.privileged_vector())


def test_servo_and_physical_steps_match_existing_io_exactly():
    with make_env() as env, make_env() as reference:
        observation, _ = env.reset(seed=73)
        reference.reset(seed=73)
        action = observation["state"].copy()
        action[0] += 0.001
        for _ in range(8):
            _, _, _, _, info = env.step(action)
            while round(reference.scene.data.time * 1e9) < info["sim_time_ns"]:
                reference.io.apply_targets(action)
                next_time = round(reference.scene.data.time * 1e9) + 2_000_000
                mujoco.mj_step(reference.scene.model, reference.scene.data)
                reference.scene.data.time = next_time / 1e9
                mujoco.mj_forward(reference.scene.model, reference.scene.data)
            np.testing.assert_array_equal(env.scene.data.qpos, reference.scene.data.qpos)
            np.testing.assert_array_equal(env.scene.data.ctrl, reference.scene.data.ctrl)


def test_explicit_object_offset_and_wrench_clear_on_reset():
    with make_env() as env:
        env.reset(seed=90)
        original = env.task_observation.contacts.objects[0]
        env.reset(seed=90, options={"object_offsets": {original.name: (0.001, 0, 0, 0, 0, 0)}})
        shifted = env.task_observation.contacts.objects[0]
        assert shifted.center[0] == pytest.approx(original.center[0] + 0.001)
        env.set_external_wrenches({original.name: (0.1, 0, 0, 0, 0, 0)})
        assert np.any(env.scene.data.xfrc_applied)
        env.reset(seed=90)
        assert not np.any(env.scene.data.xfrc_applied)
        assert env.task_observation.contacts.objects[0] == original


def test_deployment_reuses_scene_observation_noise_without_polluting_privilege():
    with make_env() as source:
        dr = source.scene.config.domain_randomization
        dynamics = dr.dynamics.model_copy(update={"observation_joint_noise_std_rad": 0.005})
        config = source.scene.config.model_copy(update={
            "domain_randomization": dr.model_copy(update={"enabled": True, "dynamics": dynamics}),
        })
        profile = source.profile
    with RLEnv(config, profile, control_hz=30.0, max_episode_steps=8) as env:
        observation, _ = env.reset(seed=81)
        truth = np.asarray(env.task_observation.measurement.positions)
        assert np.any(observation["state"] != truth)
        np.testing.assert_array_equal(observation["privileged"][:16], truth)
        np.testing.assert_array_equal(env.deployment_observation()["state"], observation["state"])
        replay, _ = env.reset(seed=81)
        np.testing.assert_array_equal(replay["state"], observation["state"])


@pytest.mark.parametrize("parallel", [False, True])
def test_vector_independent_models_seeds_and_episode_reset(parallel):
    with closing(make_vector_env([make_env, make_env], parallel=parallel)) as env:
        observation, info = env.reset(seed=100)
        assert list(info["seed"]) == [100, 101]
        assert len(set(info["episode_id"])) == 2
        actions = observation["state"].copy()
        for _ in range(8):
            observation, reward, terminated, truncated, info = env.step(actions)
        assert truncated.all() and not terminated.any()
        observation, reward, terminated, truncated, info = env.step(actions)
        assert list(info["step"]) == [0, 0]
        assert info["seed"][0] != info["seed"][1]


def test_physics_observation_and_step_do_not_import_ros(monkeypatch):
    original = builtins.__import__

    def guarded(name, *args, **kwargs):
        if name == "rclpy" or name.startswith("rclpy."):
            raise AssertionError("ROS imported from RL core")
        return original(name, *args, **kwargs)

    monkeypatch.setattr(builtins, "__import__", guarded)
    with make_env() as env:
        observation, _ = env.reset(seed=9)
        env.step(observation["state"])


def test_initial_import_chain_is_ros_free():
    script = '''
import builtins
original = builtins.__import__
def guarded(name, *args, **kwargs):
    if name == "rclpy" or name.startswith("rclpy."):
        raise AssertionError("ROS imported from core")
    return original(name, *args, **kwargs)
builtins.__import__ = guarded
import robot_backend_sim.common.rl_env
import robot_backend_sim.common.rl_env.ik
import robot_backend_sim.common.render.rendering
import robot_backend_sim.marvin.stack.evaluator
import robot_backend_sim.marvin.handover.evaluator
import policy_serving.server
import dual_arm_rl.cli
'''
    environment = dict(os.environ, PYTHONPATH=os.pathsep.join(sys.path))
    subprocess.run([sys.executable, "-c", script], env=environment, check=True, timeout=20)


def test_configure_task_keeps_visibility_paired_with_reset_and_step(monkeypatch):
    from robot_backend_sim.common.render import rendering

    targets = {"task_object": (17, 5)}
    physics_steps = []
    transitions = []

    class FakeRenderer:
        def __init__(self, model, cameras, **kwargs):
            self.cameras = cameras
            self.per_camera = {
                camera: {"task_object": 0} for camera in cameras
            }
            self.frame = 0

        def render_capture(self, snapshot, effective_targets):
            assert effective_targets == targets
            self.frame += 1
            for objects in self.per_camera.values():
                objects["task_object"] = self.frame
            # The renderer deliberately reuses its stats mapping: callers must
            # still see the specific stats paired with each observation grid.
            frames = {camera: np.full((2, 3, 3), self.frame, np.uint8) for camera in self.cameras}
            return frames, self.per_camera

        def close(self):
            pass

    monkeypatch.setattr(rendering, "SceneRenderer", FakeRenderer)

    def on_transition(previous, current, action):
        transitions.append((previous, current))
        return StepOutcome(reward=0.25, terminated=True)

    with make_env(render_mode="rgb_array") as env:
        env.configure_task(
            transition=on_transition,
            physics_observer=lambda: physics_steps.append(env.scene.data.time),
            visibility_targets=targets,
        )
        observation, initial = env.reset(seed=31)
        assert not physics_steps and not transitions
        assert initial["sim_time_ns"] == 0
        with pytest.raises(RuntimeError, match="between episodes"):
            env.configure_task(transition=None, physics_observer=None)
        following, reward, terminated, truncated, captured = env.step(observation["state"])
        assert reward == 0.25 and terminated and not truncated
        assert len(physics_steps) == 17
        assert transitions[0][1] is env.task_observation
        for camera in env.io.camera_names:
            assert initial["visibility"][camera] == {"task_object": 1}
            assert captured["visibility"][camera] == {"task_object": 2}
            assert observation["images"][camera].flat[0] == 1
            assert following["images"][camera].flat[0] == 2


def test_handover_collection_phase_requires_bound_layout():
    from robot_backend_sim.common.config.backend_config import load_backend_config
    from robot_backend_sim.common.tasks.registry import create_task_plugin

    backend = load_backend_config(
        ROOT / "shared/scenarios/marvin/mujoco/handover/configs/simulation/backend/backend_marvin_policy.yaml"
    )
    config = load_scene_config_for(backend.scene_path)
    plugin = create_task_plugin(
        config.robot.assembly, backend.robot.task_type,
        task_path=backend.task_path, task_mode="inference", scene_config=config,
    )
    with pytest.raises(ContractError, match="TASK_NOT_READY"):
        plugin.collection_phase_tracker(None)
