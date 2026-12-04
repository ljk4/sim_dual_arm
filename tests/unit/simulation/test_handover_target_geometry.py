"""Airborne transfer and placement preserve one right-hand grasp transform."""

from __future__ import annotations

import math
import sys
from pathlib import Path

import pytest

pytest.importorskip("mujoco")
np = pytest.importorskip("numpy")
from robot_contracts.models import RunContext  # noqa: E402
from robot_contracts.profiles import load_profile  # noqa: E402

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "simulation/mujoco/src"))

from robot_backend_sim.marvin.handover.scene_config import load_marvin_scene_config  # noqa: E402
from robot_backend_sim.marvin.kinematics import relative_block_pose  # noqa: E402
from robot_backend_sim.marvin.handover.scene import build_marvin_scene  # noqa: E402
from robot_backend_sim.common.physics.robot_geometry import ArmChain  # noqa: E402
from robot_backend_sim.marvin.handover.config import load_handover_plan_config  # noqa: E402
from robot_backend_sim.marvin.handover.plugin import HandoverTaskPlugin  # noqa: E402
from robot_backend_sim.marvin.handover.plan import (  # noqa: E402
    HandoverLayout,
    build_handover_targets,
    layout_from_scene,
)
from robot_backend_sim.marvin.handover import teacher  # noqa: E402
from robot_backend_sim.marvin.scene_base import (  # noqa: E402
    DomainGeometryConfig,
    DomainRandomizationConfig,
)

SCENARIO = ROOT / "shared/scenarios/marvin/mujoco/handover"


def _pose(position, rotation):
    value = np.eye(4)
    value[:3, :3] = rotation
    value[:3, 3] = position
    return value


def _yaw(angle):
    cosine, sine = math.cos(angle), math.sin(angle)
    return np.array([[cosine, -sine, 0.0], [sine, cosine, 0.0], [0.0, 0.0, 1.0]])


def test_layout_block_yaw_includes_the_robot_base_yaw():
    config = load_marvin_scene_config(
        ROOT / "shared/scenarios/marvin/mujoco/handover/configs/simulation/scene/marvin_handover.yaml"
    )
    config = config.model_copy(update={
        "robot": config.robot.model_copy(update={"base_yaw_deg": 45.0}),
        "task": config.task.model_copy(update={
            "block": config.task.block.model_copy(update={"initial_yaw_deg": -15.0})
        }),
    })
    scene = build_marvin_scene(config)
    layout = layout_from_scene(scene)
    address = scene.object_free_joint_qpos[config.task.block.name]
    quaternion = scene.data.qpos[address + 3:address + 7]
    compiled_yaw = 2.0 * math.atan2(float(quaternion[3]), float(quaternion[0]))
    assert layout.block_initial_yaw_rad == pytest.approx(math.radians(30.0))
    assert layout.block_initial_yaw_rad == pytest.approx(compiled_yaw)


def test_randomized_table_height_is_refreshed_and_frozen_for_teacher(monkeypatch):
    scene_path = SCENARIO / "configs/simulation/scene/marvin_handover.yaml"
    config = load_marvin_scene_config(scene_path)
    config = config.model_copy(update={
        "domain_randomization": DomainRandomizationConfig(
            enabled=True, geometry=DomainGeometryConfig(table_top_z_jitter_m=0.005)
        )
    })
    scene = build_marvin_scene(config)
    plugin = HandoverTaskPlugin.from_path(
        SCENARIO / "configs/simulation/scene/marvin_handover_task.yaml",
        task_mode="teacher",
        scene_config=config,
    )

    def measured_surface():
        return float(scene.data.geom("table_top").xpos[2] + scene.model.geom("table_top").size[2])

    first_height = measured_surface()
    assert abs(first_height - config.task.table.top_z) > 0.002
    plugin.bind_scene(scene)
    assert plugin.binding.table_top_z_m == pytest.approx(first_height)
    epoch = plugin.state.task_epoch
    profile = load_profile(
        SCENARIO / "profiles/robot/profile.json", ROOT / "shared/common/interfaces/schemas"
    )
    snapshot = plugin._build_prepare_snapshot(
        context=RunContext(profile.robot_id, profile.digest, "backend", "sim", 1, "episode", 1),
        task_epoch=epoch + 1,
        sim_time_ns=0,
        capture_seq=0,
        qpos=tuple(float(value) for value in scene.data.qpos),
        seed=0,
        controller_command_id="",
    )

    scene.reset(5)
    assert plugin.reset("EPISODE_RESET").task_epoch == epoch + 1
    next_height = measured_surface()
    assert abs(next_height - first_height) > 0.002
    assert plugin.binding.table_top_z_m == pytest.approx(next_height)
    assert plugin.binding.box_inner_bottom_z_m == pytest.approx(
        next_height + config.task.box.bottom_thickness
    )
    assert plugin.capture_observation(scene).block_height_above_initial_m == pytest.approx(0.0)
    assert plugin._runtime.layout.table_top_z == pytest.approx(next_height)

    class LayoutChecked(Exception):
        pass

    def check_frozen_layout(frozen_scene, planning, *, layout, **kwargs):
        del frozen_scene, planning, kwargs
        assert layout.table_top_z == pytest.approx(first_height)
        assert layout.box_center[2] == pytest.approx(first_height)
        assert layout.box_rim_z == pytest.approx(first_height + config.task.box.height)
        raise LayoutChecked

    monkeypatch.setattr(teacher, "plan_handover", check_frozen_layout)
    with pytest.raises(LayoutChecked):
        teacher.build_handover_plan(
            scene.model,
            snapshot,
            profile,
            None,
            plugin.config,
            scene_config=config,
            robot=scene.indices.robot,
            robot_geometry=scene.robot_geometry,
            object_free_joint_qpos=dict(scene.object_free_joint_qpos),
            support_body_names=scene.support_body_names,
        )


def test_relative_block_pose_preserves_full_world_rotation():
    base_yaw, block_yaw, roll = math.radians(45.0), math.radians(-15.0), 0.2
    cosine, sine = math.cos(roll), math.sin(roll)
    block_rotation = _yaw(base_yaw + block_yaw) @ np.array(
        [[1.0, 0.0, 0.0], [0.0, cosine, -sine], [0.0, sine, cosine]]
    )
    tcp_position, block_center = (0.5, 0.2, 0.95), (0.55, 0.12, 0.91)
    tcp_rotation = _yaw(-0.4)
    relative = relative_block_pose(
        tcp_position, tuple(map(tuple, tcp_rotation)), block_center,
        tuple(map(tuple, block_rotation)),
    )
    np.testing.assert_allclose(
        _pose(tcp_position, tcp_rotation) @ relative,
        _pose(block_center, block_rotation), atol=1e-12,
    )
    default_relative = relative_block_pose(
        tcp_position, tuple(map(tuple, tcp_rotation)), block_center,
    )
    np.testing.assert_allclose(
        _pose(tcp_position, tcp_rotation) @ default_relative,
        _pose(block_center, np.eye(3)), atol=1e-12,
    )


def test_handover_and_place_keep_the_edge_grasp_and_distinct_lift_height():
    config = load_handover_plan_config(
        ROOT / "shared/scenarios/marvin/mujoco/handover/configs/simulation/scene/handover_paths.yaml"
    )
    config = config.model_copy(update={"grasp": config.grasp.model_copy(update={
        "right_cohold": config.grasp.right_cohold.model_copy(update={"approach_yaw_deg": 12.0})
    })})
    layout = HandoverLayout(
        base_position=(0.0, 0.0, 0.0), base_yaw_deg=0.0, table_top_z=0.78,
        block_name="block", block_half_extents=(0.03, 0.10, 0.03),
        block_initial_center=(0.55, 0.12, 0.81), block_initial_yaw_rad=0.25,
        box_name="box", box_center=(0.64, -0.27, 0.78), box_inner_xy=(0.296, 0.296),
        box_inner_bottom_z=0.792, box_rim_z=0.88, box_yaw_rad=0.0,
    )
    targets, context = build_handover_targets(
        layout, config, (ArmChain("left", (), "left_tcp"), ArmChain("right", (), "right_tcp"))
    )
    targets = {target.name: target for target in targets}
    assert targets["left_lift"].position[2] - targets["left_grasp"].position[2] == (
        pytest.approx(config.grasp.lift_height_m)
    )
    assert targets["left_handover"].position[2] - targets["left_grasp"].position[2] == (
        pytest.approx(config.handover.block_center_offset_m[2])
    )
    grasp = targets["right_handover_grasp"]
    held_yaw = layout.block_initial_yaw_rad + math.radians(config.handover.held_block_yaw_correction_deg)
    expected_offset = _yaw(held_yaw) @ np.array(
        [0.0, config.grasp.right_cohold.along_block_y_m, config.grasp.tcp_above_block_center_m]
    )
    np.testing.assert_allclose(
        np.asarray(grasp.position) - context["held_block_center"], expected_offset
    )
    block_in_tcp = np.linalg.inv(_pose(grasp.position, grasp.rotation)) @ _pose(
        context["held_block_center"], _yaw(held_yaw)
    )
    place_yaw = held_yaw + math.radians(config.transport.place_yaw_deg)
    for name, center in (
        ("right_preplace", "preplace_block_center"), ("right_place", "place_block_center")
    ):
        target = targets[name]
        np.testing.assert_allclose(
            _pose(target.position, target.rotation) @ block_in_tcp,
            _pose(context[center], _yaw(place_yaw)), atol=1e-12,
        )
