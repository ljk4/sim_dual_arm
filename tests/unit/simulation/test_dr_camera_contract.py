"""Keep nominal camera identity and exact seeded DR poses under the same strict gate."""

from __future__ import annotations

import math
from pathlib import Path
from types import SimpleNamespace

import pytest

mujoco = pytest.importorskip("mujoco")
np = pytest.importorskip("numpy")

from robot_backend_sim.common.config.scene_loader import load_scene_config_for  # noqa: E402
from robot_backend_sim.common.physics.robot_adapters import build_scene_for  # noqa: E402
from robot_backend_sim.common.physics.robot_io import validate_camera_contract  # noqa: E402
from robot_backend_sim.marvin.io import MarvinIO  # noqa: E402
from robot_backend_sim.marvin.scene_base import DomainRandomizationConfig  # noqa: E402
from robot_contracts.models import ContractError  # noqa: E402
from robot_contracts.profiles import load_profile  # noqa: E402
from robot_contracts.validation import read_unique_yaml  # noqa: E402

ROOT = Path(__file__).resolve().parents[3]
SCHEMAS = ROOT / "shared/common/interfaces/schemas"
DR_PROFILE = ROOT / "shared/robots/marvin/visual/dr_training.yaml"


@pytest.fixture(scope="module", params=("stack", "handover", "table"))
def scene_case(request):
    if request.param == "table":
        scene_path = ROOT / "shared/robots/marvin/configs/simulation_scene.yaml"
        profile_path = ROOT / "shared/robots/marvin/profiles/robot/profile.json"
    else:
        scenario = ROOT / "shared/scenarios/marvin/mujoco" / request.param
        scene_path = scenario / f"configs/simulation/scene/marvin_{request.param}.yaml"
        profile_path = scenario / "profiles/robot/profile.json"
    return SimpleNamespace(
        config=load_scene_config_for(scene_path),
        profile=load_profile(profile_path, SCHEMAS),
    )


def _build(scene_case, *, enabled=True):
    dr = (
        DomainRandomizationConfig.model_validate(read_unique_yaml(DR_PROFILE))
        if enabled
        else DomainRandomizationConfig(enabled=False)
    )
    return build_scene_for(scene_case.config.model_copy(update={"domain_randomization": dr}))


def _poses(scene, *, nominal=False):
    lookup = scene.nominal_camera_pose if nominal else scene.expected_camera_pose
    return {camera.name: lookup(camera.name) for camera in scene.config.cameras}


def test_real_scene_resets_accept_exact_dr_poses_without_changing_nominal_identity(scene_case):
    scene = _build(scene_case)
    nominal = _poses(scene, nominal=True)
    profile = scene_case.profile
    digests = tuple(camera.calibration_digest for camera in profile.cameras)
    by_seed = {}
    for seed in (0, 1000, 1001, 1000):
        scene.reset(seed)
        assert validate_camera_contract(profile, scene) == tuple(
            camera.frame_id for camera in profile.cameras
        )
        assert MarvinIO(scene, profile).joint_names == profile.joint_names
        expected = _poses(scene)
        if seed in by_seed:
            assert expected == by_seed[seed]
        by_seed[seed] = expected
        assert _poses(scene, nominal=True) == nominal
        for camera in scene.config.cameras:
            position, quaternion = expected[camera.name]
            np.testing.assert_allclose(
                scene.model.camera(camera.name).pos, position, rtol=0, atol=1e-12
            )
            np.testing.assert_allclose(
                scene.model.camera(camera.name).quat, quaternion, rtol=0, atol=1e-12
            )
            np.testing.assert_allclose(nominal[camera.name][0], camera.position, rtol=0, atol=1e-9)
    assert by_seed[0] != by_seed[1000]
    assert by_seed[1000] != by_seed[1001]
    assert tuple(camera.calibration_digest for camera in profile.cameras) == digests

    camera_name = scene.config.cameras[0].name
    for lookup in (scene.nominal_camera_pose, scene.expected_camera_pose):
        pose = lookup(camera_name)
        assert isinstance(pose, tuple)
        assert all(isinstance(part, tuple) for part in pose)
        assert tuple(map(len, pose)) == (3, 4)
        with pytest.raises(TypeError):
            pose[0][0] = pose[0][0] + 1.0
        external = np.asarray(pose[0])
        external[0] += 1.0
        assert lookup(camera_name) == pose
    validate_camera_contract(profile, scene)


@pytest.mark.parametrize("enabled", (True, False), ids=("dr", "nominal"))
def test_extra_camera_pose_changes_are_rejected_even_inside_dr_limits(scene_case, enabled):
    scene = _build(scene_case, enabled=enabled)
    scene.reset(1000)
    profile = scene_case.profile
    name = scene.config.cameras[0].name
    camera = scene.model.camera(name)
    nominal = scene.nominal_camera_pose(name)
    expected = scene.expected_camera_pose(name)
    original_position, original_quaternion = camera.pos.copy(), camera.quat.copy()
    validate_camera_contract(profile, scene)

    offset = original_position[0] - nominal[0][0]
    camera.pos[0] += -1e-5 if offset >= 0 else 1e-5
    if enabled:
        limit = scene.config.domain_randomization.geometry.camera_pos_jitter_m
        assert np.max(np.abs(camera.pos - nominal[0])) <= limit + 1e-12
    assert scene.expected_camera_pose(name) == expected
    assert scene.nominal_camera_pose(name) == nominal
    try:
        with pytest.raises(ContractError, match="CAMERA_MISMATCH.*compiled position"):
            validate_camera_contract(profile, scene)
    finally:
        camera.pos[:] = original_position
    validate_camera_contract(profile, scene)

    angle = math.radians(0.05)
    delta = np.asarray([math.cos(angle / 2), math.sin(angle / 2), 0.0, 0.0])
    rotated = np.empty(4, dtype=np.float64)
    mujoco.mju_mulQuat(rotated, np.asarray(nominal[1]), delta)
    camera.quat[:] = rotated
    assert not np.allclose(camera.quat, expected[1], rtol=0, atol=1e-9)
    np.testing.assert_allclose(np.linalg.norm(camera.quat), 1.0, atol=1e-12)
    if enabled:
        limit = scene.config.domain_randomization.geometry.camera_rot_jitter_deg
        assert math.degrees(angle) < limit
    assert scene.expected_camera_pose(name) == expected
    assert scene.nominal_camera_pose(name) == nominal
    try:
        with pytest.raises(ContractError, match="CAMERA_MISMATCH.*compiled orientation"):
            validate_camera_contract(profile, scene)
    finally:
        camera.quat[:] = original_quaternion
    validate_camera_contract(profile, scene)


def test_dr_keeps_parent_fov_and_resolution_checks_strict(scene_case):
    scene = _build(scene_case)
    scene.reset(1000)
    profile = scene_case.profile
    camera_id = int(scene.model.camera(scene.config.cameras[0].name).id)
    for values, changed, reason in (
        (
            scene.model.cam_bodyid,
            (int(scene.model.cam_bodyid[camera_id]) + 1) % scene.model.nbody,
            "parent or named index",
        ),
        (scene.model.cam_fovy, float(scene.model.cam_fovy[camera_id]) + 0.01, "compiled fovy"),
        (
            scene.model.cam_resolution,
            scene.model.cam_resolution[camera_id].copy() + [1, 0],
            "compiled resolution",
        ),
    ):
        original = np.asarray(values[camera_id]).copy()
        values[camera_id] = changed
        try:
            with pytest.raises(ContractError, match=f"CAMERA_MISMATCH.*{reason}"):
                validate_camera_contract(profile, scene)
        finally:
            values[camera_id] = original
        validate_camera_contract(profile, scene)
