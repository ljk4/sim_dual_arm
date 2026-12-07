"""Compression changes wire bytes while retaining one exact robot capture identity."""

from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from pydantic import ValidationError

pb2 = pytest.importorskip("dual_arm_policy.policy_pb2")

from dual_arm_runtime.policy_client import observation_from_exact  # noqa: E402
from dual_arm_runtime.runtime_config import PolicyConfig, load_runtime_configuration  # noqa: E402

ROOT = Path(__file__).resolve().parents[3]
CONFIG = ROOT / "tests/fixtures/simulation/policy_unit.yaml"


def _exact_capture(profile):
    frames = {}
    for index, camera in enumerate(profile.cameras):
        pixels = np.empty((camera.height, camera.width, 3), dtype=np.uint8)
        pixels[:] = [200 - 20 * index, 70 + 3 * index, 20 + 5 * index]
        image = SimpleNamespace(
            width=camera.width,
            height=camera.height,
            encoding="rgb8",
            step=camera.width * 3,
            data=pixels.tobytes(),
            header=SimpleNamespace(frame_id=camera.frame_id),
        )
        frames[camera.name] = SimpleNamespace(
            sequence=101 + index,
            payload=SimpleNamespace(image=image, calibration_digest=camera.calibration_digest),
        )
    state = SimpleNamespace(
        joints=SimpleNamespace(
            name=list(profile.joint_names),
            position=list(profile.initial_positions),
            velocity=[index * 0.001 for index in range(len(profile.joints))],
        )
    )
    return SimpleNamespace(
        observation_id=52,
        stamp_ns=1_233_333_333,
        state=SimpleNamespace(sequence=79, payload=state),
        frames=frames,
    )


@pytest.mark.parametrize("encoding", ["RAW_RGB8", "PNG_RGB8", "JPEG_RGB8"])
def test_exact_capture_encoding_preserves_all_ids_times_and_joint_values(profile, encoding):
    policy = load_runtime_configuration(CONFIG, ROOT).recipe.policy.model_copy(
        update={"image_encoding": encoding, "jpeg_quality": 90}
    )
    exact = _exact_capture(profile)
    observed = observation_from_exact(exact, profile, policy)
    assert observed.observation_id == exact.observation_id
    assert observed.reference_robot_time_ns == exact.stamp_ns
    assert observed.state_seq == exact.state.sequence
    assert observed.joint_names == profile.joint_names
    assert observed.positions == tuple(exact.state.payload.joints.position)
    assert observed.velocities == tuple(exact.state.payload.joints.velocity)
    assert observed.task_id == policy.task_id and observed.task_text == policy.task_text
    assert tuple(camera.camera_name for camera in observed.cameras) == profile.camera_names
    assert observed.prepare_duration_ns >= 0
    raw_bytes = sum(camera.width * camera.height * 3 for camera in profile.cameras)
    assert raw_bytes == 2_764_800
    wire_bytes = sum(len(camera.payload) for camera in observed.cameras)
    if encoding == "RAW_RGB8":
        assert wire_bytes == raw_bytes
    else:
        assert wire_bytes < raw_bytes // 10
    for camera, specification in zip(observed.cameras, profile.cameras, strict=True):
        source = exact.frames[camera.camera_name]
        assert camera.frame_seq == source.sequence
        assert camera.captured_at_robot_time_ns == exact.stamp_ns
        assert camera.frame_id == specification.frame_id
        assert camera.calibration_digest == specification.calibration_digest
        assert (camera.width, camera.height) == (specification.width, specification.height)
        assert camera.encoding == pb2.ImageEncoding.Value(encoding)
        if encoding == "RAW_RGB8":
            assert camera.payload == source.payload.image.data
        elif encoding == "PNG_RGB8":
            assert camera.payload.startswith(b"\x89PNG\r\n\x1a\n")
        else:
            assert camera.payload.startswith(b"\xff\xd8")


@pytest.mark.parametrize(
    ("field", "value"),
    [
        ("image_encoding", "WEBP_RGB8"),
        ("jpeg_quality", 0),
        ("jpeg_quality", 101),
        ("jpeg_quality", True),
    ],
)
def test_policy_image_config_rejects_unknown_encodings_and_invalid_quality(field, value):
    document = load_runtime_configuration(CONFIG, ROOT).recipe.policy.model_dump()
    document[field] = value
    with pytest.raises(ValidationError, match=field):
        PolicyConfig.model_validate(document)
