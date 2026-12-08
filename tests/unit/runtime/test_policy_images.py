"""Compression changes wire bytes while retaining one exact robot capture identity."""

import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from pydantic import ValidationError
from scenario_fixtures import MARVIN_SHARED_PROFILES

pb2 = pytest.importorskip("dual_arm_policy.policy_pb2")

from dual_arm_runtime.policy_client import PolicyClient, observation_from_exact  # noqa: E402
from dual_arm_runtime.runtime_config import PolicyConfig, load_runtime_configuration  # noqa: E402

ROOT = Path(__file__).resolve().parents[3]
CONFIG = ROOT / "tests/fixtures/simulation/policy_unit.yaml"


def _documents():
    return [
        json.loads(path.read_text(encoding="utf-8"))
        for path in (
            ROOT / "shared/scenarios/marvin/mujoco/stack/profiles/robot/profile.json",
            MARVIN_SHARED_PROFILES / "observations/marvin_rgb_joint.json",
            MARVIN_SHARED_PROFILES / "actions/marvin_joint_position.json",
        )
    ]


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



def test_camera_subset_round_trip_uses_only_policy_payload_and_keeps_full_capture(profile):
    from fake_provider import FakeProvider, load_fake_config
    from policy_serving.service import PolicyService
    from robot_contracts.models import RunContext

    runtime = load_runtime_configuration(CONFIG, ROOT).recipe.policy
    cfg, settings = load_fake_config(ROOT / "tests/fakes/policy/fake_policy.yaml")
    chosen = (profile.camera_names[-1], profile.camera_names[0])
    cfg = cfg.model_copy(update={"camera_names": chosen})
    provider = FakeProvider(cfg, settings)
    service = PolicyService(cfg, provider)
    client = PolicyClient(runtime, profile, *_documents())
    requests = {}

    def record_open(request, timeout):
        requests["open"] = request
        return service.open_session(request)

    def record_prediction(request, timeout):
        requests["predict"] = request
        return service.predict(request)

    client._stub = SimpleNamespace(
        OpenSession=record_open, Predict=record_prediction,
        CloseSession=lambda request, timeout: service.close_session(request),
    )
    client._validate_info(service.info_reply())
    context = RunContext(profile.robot_id, profile.digest, "backend", "clock", 1, "episode", 1)
    exact = _exact_capture(profile)
    # No mutation of the complete input capture that remains available to the recorder.
    frames = exact.frames.copy()
    try:
        client.open(context, "subset-open")
        encoded = observation_from_exact(exact, profile, runtime, client.required_camera_names)
        result = client.predict(context, client.session_id, "subset-infer", encoded)
        assert result.observation_id == encoded.observation_id
        assert tuple(exact.frames) == profile.camera_names
        assert exact.frames == frames
        assert tuple(camera.camera_name for camera in requests["predict"].observation.cameras) == chosen
        assert tuple(json.loads(requests["open"].observation_schema_json)["camera_names"]) == profile.camera_names
        assert sum(len(camera.payload) for camera in encoded.cameras) < sum(
            len(frame.payload.image.data) for frame in frames.values()
        )
    finally:
        client.close()


@pytest.mark.parametrize("mode", ["empty", "duplicate", "unknown", "changed_order"])
def test_get_info_and_open_pin_camera_order_and_reject_bad_subsets(profile, mode):
    from fake_provider import load_fake_config
    from dataclasses import asdict
    from policy_serving.types import ProviderInfo
    from robot_contracts.models import ContractError, RunContext

    runtime = load_runtime_configuration(CONFIG, ROOT).recipe.policy
    cfg, _ = load_fake_config(ROOT / "tests/fakes/policy/fake_policy.yaml")
    full = profile.camera_names
    chosen = (full[-1], full[0])
    cfg = cfg.model_copy(update={"camera_names": chosen})
    fields = asdict(ProviderInfo.from_config(cfg))
    client = PolicyClient(runtime, profile, *_documents())
    invalid = {"empty": (), "duplicate": (full[0], full[0]),
               "unknown": ("not_in_profile",), "changed_order": chosen[::-1]}[mode]
    if mode == "changed_order":
        client._validate_info(pb2.PolicyInfo(**fields))
        fields["required_camera_names"] = invalid
        client._stub = SimpleNamespace(OpenSession=lambda request, timeout: pb2.OpenSessionReply(
            context=request.context, policy=pb2.PolicyInfo(**fields), session_id="reordered",
        ))
        ctx = RunContext(profile.robot_id, profile.digest, "backend", "clock", 1, "episode", 1)
        with pytest.raises(ContractError, match="camera order"):
            client.open(ctx, "changed")
        assert client.required_camera_names == chosen and client.session_id == ""
    else:
        fields["required_camera_names"] = invalid
        with pytest.raises(ContractError, match="camera"):
            client._validate_info(pb2.PolicyInfo(**fields))
        assert client.required_camera_names is None
