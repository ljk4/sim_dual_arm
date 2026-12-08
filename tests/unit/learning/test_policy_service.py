import json
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[3]
PROFILES = ROOT / "shared/scenarios/marvin/mujoco/stack/profiles"
pytest.importorskip("grpc")
pb2 = pytest.importorskip("dual_arm_policy.policy_pb2")
from fake_provider import FakeProvider, load_fake_config  # noqa: E402
from policy_serving.images import encode_rgb  # noqa: E402
from policy_serving.service import PolicyService  # noqa: E402
from policy_serving.types import PolicyError  # noqa: E402
from scenario_fixtures import MARVIN_SHARED_PROFILES  # noqa: E402

CONFIG = ROOT / "tests/fakes/policy/fake_policy.yaml"


def documents():
    return (
        (PROFILES / "robot/profile.json").read_bytes(),
        (MARVIN_SHARED_PROFILES / "observations/marvin_rgb_joint.json").read_bytes(),
        (MARVIN_SHARED_PROFILES / "actions/marvin_joint_position.json").read_bytes(),
    )


def context(config, **changes):
    values = {
        "robot_id": "marvin",
        "robot_profile_hash": config.robot_profile_hash,
        "backend_instance_id": "backend-1",
        "time_domain_id": "mujoco",
        "clock_epoch": 1,
        "episode_id": "episode-1",
        "control_epoch": 1,
    }
    values.update(changes)
    return pb2.RunContext(**values)


def open_request(config, ctx, open_id="open-1"):
    profile, observation, action = documents()
    return pb2.OpenSessionRequest(
        context=ctx,
        model_bundle_digest=config.model_bundle_digest,
        observation_schema_hash=config.observation_schema_hash,
        action_schema_hash=config.action_schema_hash,
        robot_profile_json=profile,
        observation_schema_json=observation,
        action_schema_json=action,
        open_request_id=open_id,
    )


def observation(config, reference_ns=1_000_000_000):
    profile = json.loads((PROFILES / "robot/profile.json").read_text())
    message = pb2.Observation(
        observation_id=1,
        reference_robot_time_ns=reference_ns,
        joints=pb2.JointSample(
            state_seq=1,
            captured_at_robot_time_ns=reference_ns,
            joint_names=list(config.joint_names),
            positions=[joint["initial"] for joint in profile["joints"]],
            velocities=[0.0] * 16,
        ),
        task_id=config.task_id,
        task_text=config.task_text,
    )
    for camera in profile["cameras"]:
        message.cameras.append(
            pb2.CameraSample(
                camera_name=camera["name"],
                frame_seq=1,
                captured_at_robot_time_ns=reference_ns,
                frame_id=camera["frame_id"],
                calibration_digest=camera["calibration_digest"],
                width=camera["width"],
                height=camera["height"],
                encoding=pb2.RAW_RGB8,
                payload=b"\x01" * (camera["width"] * camera["height"] * 3),
            )
        )
    return message


def build(fault=None, settings=None):
    config, configured = load_fake_config(CONFIG)
    config = config.model_copy(update={"port": 0})
    provider = FakeProvider(config, settings or configured, fault=fault)
    return config, provider, PolicyService(config, provider)


def _compressed_observation(config, encoding):
    observed = observation(config)
    images = {}
    for index, camera in enumerate(observed.cameras):
        pixels = np.empty((camera.height, camera.width, 3), dtype=np.uint8)
        pixels[:] = [200 - 20 * index, 70 + 3 * index, 20 + 5 * index]
        images[camera.camera_name] = pixels
        camera.payload = encode_rgb(
            pixels.tobytes(), camera.width, camera.height, encoding, jpeg_quality=90
        )
        camera.encoding = pb2.ImageEncoding.Value(encoding)
    return observed, images


@pytest.mark.parametrize("encoding", ["PNG_RGB8", "JPEG_RGB8"])
def test_compressed_protobuf_observation_reaches_pipeline_with_unchanged_identity(
    monkeypatch, encoding
):
    config, provider, service = build()
    captured = {}
    predict = provider.predict_raw_chunk

    def record_images(images, state, *, task_text=""):
        captured["images"] = images
        captured["state"] = state
        return predict(images, state, task_text=task_text)

    monkeypatch.setattr(provider, "predict_raw_chunk", record_images)
    ctx = context(config)
    opened = service.open_session(open_request(config, ctx))
    observed, expected_images = _compressed_observation(config, encoding)
    try:
        reply = service.predict(
            pb2.PredictRequest(
                session_id=opened.session_id,
                request_id="compressed-1",
                context=ctx,
                observation=observed,
            )
        )
        assert reply.observation_id == observed.observation_id
        assert reply.context == ctx
        assert reply.action.targets[0].time_from_observation_ns == config.action_period_ns
        np.testing.assert_allclose(captured["state"], observed.joints.positions, atol=1e-7)
        typed = provider._current_observation
        assert typed.reference_robot_time_ns == observed.reference_robot_time_ns
        assert tuple(captured["images"]) == config.camera_names
        for camera in typed.cameras:
            assert camera.captured_at_robot_time_ns == observed.reference_robot_time_ns
            assert camera.frame_seq == 1
            source = next(
                item for item in observed.cameras if item.camera_name == camera.camera_name
            )
            assert camera.calibration_digest == source.calibration_digest
            assert camera.frame_id == source.frame_id
        for name, pixels in expected_images.items():
            actual = captured["images"][name]
            assert actual.dtype == np.float32
            assert actual.shape == (3, config.camera_height, config.camera_width)
            expected = pixels.transpose(2, 0, 1).astype(np.float32) / np.float32(255)
            if encoding == "PNG_RGB8":
                np.testing.assert_array_equal(actual, expected)
            else:
                np.testing.assert_allclose(actual, expected, rtol=0, atol=4 / 255)
    finally:
        service.close_session(pb2.CloseSessionRequest(session_id=opened.session_id))


@pytest.mark.parametrize("encoding", ["PNG_RGB8", "JPEG_RGB8"])
@pytest.mark.parametrize(
    ("fault", "reason"),
    [
        ("time", "capture time"),
        ("calibration", "calibration digest"),
        ("damaged", "cannot decode"),
        ("encoding", "unsupported image encoding"),
    ],
)
def test_compressed_observations_keep_time_calibration_and_decode_guards(encoding, fault, reason):
    config, provider, service = build()
    ctx = context(config)
    opened = service.open_session(open_request(config, ctx))
    observed, _images = _compressed_observation(config, encoding)
    camera = observed.cameras[0]
    if fault == "time":
        camera.captured_at_robot_time_ns += 1
    elif fault == "calibration":
        camera.calibration_digest = "incorrect-calibration"
    elif fault == "damaged":
        camera.payload = b"damaged image"
    else:
        camera.encoding = pb2.IMAGE_ENCODING_UNSPECIFIED
    try:
        with pytest.raises(PolicyError, match=reason):
            service.predict(
                pb2.PredictRequest(
                    session_id=opened.session_id,
                    request_id="compressed-invalid",
                    context=ctx,
                    observation=observed,
                )
            )
        assert provider.predictions == 0
    finally:
        service.close_session(pb2.CloseSessionRequest(session_id=opened.session_id))


def test_custom_policy_receives_task_text_and_returns_absolute_si_actions():
    config, _settings = load_fake_config(CONFIG)
    config = config.model_copy(
        update={
            "port": 0,
            "policy_family": "custom",
            "task_text": "将左侧方块移到右侧。 Keep both grippers open.",
            "action_period_ns": 33_333_333,
        }
    )
    expected = np.asarray([joint["initial"] for joint in json.loads(documents()[0])["joints"]])
    expected[[0, 7, 8, 15]] = [0.125, 0.037, -0.375, 0.052]

    class CustomAdapter:
        policy_family = "custom"
        chunk_size = config.chunk_size
        action_dim = len(config.action_joint_names)

        def reset(self):
            pass

        def predict_raw_chunk(self, images, state, *, task_text: str = ""):
            self.task_text = task_text
            self.state = state.copy()
            self.camera_names = tuple(images)
            return np.tile(expected, (self.chunk_size, 1))

    adapter = CustomAdapter()
    service = PolicyService(config, adapter)
    ctx = context(config)
    opened = service.open_session(open_request(config, ctx))
    observed = observation(config)
    try:
        reply = service.predict(
            pb2.PredictRequest(
                session_id=opened.session_id,
                request_id="custom-text-1",
                context=ctx,
                observation=observed,
            )
        )
        assert adapter.task_text == observed.task_text == config.task_text
        assert adapter.camera_names == config.camera_names
        np.testing.assert_allclose(adapter.state, observed.joints.positions, rtol=0, atol=1e-7)
        assert len(reply.action.targets) == config.chunk_size
        for target in reply.action.targets:
            np.testing.assert_allclose(target.positions, expected, rtol=0, atol=1e-7)
        assert reply.action.targets[0].time_from_observation_ns == 33_333_333
    finally:
        service.close_session(pb2.CloseSessionRequest(session_id=opened.session_id))


def test_policy_family_mismatch_is_rejected_before_opening_a_session():
    config, settings = load_fake_config(CONFIG)
    config = config.model_copy(update={"policy_family": "custom"})
    adapter = FakeProvider(config, settings)
    with pytest.raises(PolicyError, match="PROVIDER_MISMATCH.*family"):
        PolicyService(config, adapter)
    assert adapter.predictions == 0


def test_full_session_is_bounded_idempotent_and_resettable():
    config, provider, service = build()
    ctx = context(config)
    opened = service.open_session(open_request(config, ctx))
    assert opened.session_id
    assert opened.policy.chunk_size == 60
    # The same open request returns the same session without a second provider open.
    again = service.open_session(open_request(config, ctx))
    assert again.session_id == opened.session_id
    with pytest.raises(PolicyError, match="REQUEST_ID_CONFLICT"):
        service.open_session(open_request(config, context(config, clock_epoch=9), "open-1"))
    predict = pb2.PredictRequest(
        session_id=opened.session_id,
        request_id="predict-1",
        context=ctx,
        observation=observation(config),
    )
    first = service.predict(predict)
    second = service.predict(predict)
    assert first.SerializeToString() == second.SerializeToString()
    assert len(first.action.targets) == 60
    assert first.action.targets[0].time_from_observation_ns == 50_000_000
    assert first.action.targets[-1].time_from_observation_ns == 3_000_000_000
    assert all(len(target.positions) == 16 for target in first.action.targets)
    new_context = context(config, clock_epoch=2, episode_id="episode-2")
    reset = service.reset_session(
        pb2.ResetSessionRequest(
            session_id=opened.session_id, reset_id="reset-1", new_context=new_context
        )
    )
    assert reset.ready
    with pytest.raises(PolicyError, match="STALE_CONTEXT"):
        service.predict(predict)
    assert service.close_session(pb2.CloseSessionRequest(session_id=opened.session_id)).closed
    assert service.close_session(pb2.CloseSessionRequest(session_id=opened.session_id)).closed
    assert provider.closed == [opened.session_id]


def test_schema_and_provider_faults_are_rejected_before_execution():
    for fault in (
        "short_chunk",
        "non_uniform_time",
        "nan_position",
        "wrong_joint_order",
        "wrong_model_digest",
        "wrong_observation",
        "wrong_session",
        "wrong_context",
    ):
        config, _provider, service = build(fault=fault)
        ctx = context(config)
        opened = service.open_session(open_request(config, ctx))
        request = pb2.PredictRequest(
            session_id=opened.session_id,
            request_id=f"predict-{fault}",
            context=ctx,
            observation=observation(config),
        )
        with pytest.raises(PolicyError):
            service.predict(request)


def test_replay_samples_the_actual_30hz_capture_times(tmp_path):
    config, settings = load_fake_config(CONFIG)
    config = config.model_copy(update={"port": 0, "action_period_ns": 33_333_333})
    joints = json.loads(documents()[0])["joints"]
    positions = [joint["initial"] for joint in joints]
    labels = tmp_path / "labels.json"
    labels.write_text(
        json.dumps(
            {
                "labels": [
                    {
                        "observation_backend_time_ns": 600_000_000,
                        "label_backend_time_ns": 634_000_000,
                        "applied_positions": positions,
                    },
                    {
                        "observation_backend_time_ns": 634_000_000,
                        "label_backend_time_ns": 668_000_000,
                        "applied_positions": [positions[0] + 0.0034, *positions[1:]],
                    },
                ]
            }
        )
    )
    provider = FakeProvider(config, replace(settings, replay_labels=str(labels), latency_s=0))
    service = PolicyService(config, provider)
    ctx = context(config)
    opened = service.open_session(open_request(config, ctx))
    predicted = service.predict(
        pb2.PredictRequest(
            session_id=opened.session_id,
            request_id="replay-1",
            context=ctx,
            observation=observation(config),
        )
    )
    first, second = predicted.action.targets[:2]
    assert first.positions[0] == pytest.approx(positions[0])
    assert second.time_from_observation_ns == 66_666_666
    assert second.positions[0] == pytest.approx(positions[0] + 0.0032666667)


def test_bad_camera_payload_and_old_context_are_rejected():
    config, _provider, service = build()
    ctx = context(config)
    opened = service.open_session(open_request(config, ctx))
    bad = observation(config)
    bad.cameras[0].payload = b"\x00"
    with pytest.raises(PolicyError, match="RGB payload"):
        service.predict(
            pb2.PredictRequest(
                session_id=opened.session_id,
                request_id="bad-camera",
                context=ctx,
                observation=bad,
            )
        )
    stale = context(config, clock_epoch=0)
    with pytest.raises(PolicyError, match="STALE_CONTEXT"):
        service.predict(
            pb2.PredictRequest(
                session_id=opened.session_id,
                request_id="old-context",
                context=stale,
                observation=observation(config),
            )
        )



def test_rpc_hysteresis_state_is_per_session_and_retries_do_not_advance(monkeypatch):
    from policy_serving.config import GripperHysteresisStep

    config, settings = load_fake_config(CONFIG)
    axis_name = config.joint_names[-1]
    axis = config.joint_names.index(axis_name)
    step = GripperHysteresisStep(
        type="gripper_hysteresis", joint_names=(axis_name,), close_threshold=0.02,
        open_threshold=0.06, close_target=0.01, open_target=0.07,
    )
    config = config.model_copy(update={"postprocess": (step,), "max_request_cache": 1})
    adapter = FakeProvider(config, settings)
    command = 0.01
    calls = 0

    def predict_raw(images, state, *, task_text=""):
        nonlocal calls
        calls += 1
        bounded = np.clip(
            state.astype(np.float64), config.joint_lower_bounds, config.joint_upper_bounds,
        )
        targets = np.tile(bounded, (config.chunk_size, 1))
        targets[:, axis] = command
        return targets

    monkeypatch.setattr(adapter, "predict_raw_chunk", predict_raw)
    service = PolicyService(config, adapter)
    left_context, right_context = context(config), context(config, episode_id="episode-right")
    left = service.open_session(open_request(config, left_context)).session_id
    right = service.open_session(open_request(config, right_context, "open-right")).session_id

    def request(session, ctx, obs_id, key):
        observed = observation(config, reference_ns=1_000_000_000 + obs_id * config.action_period_ns)
        observed.observation_id = obs_id
        observed.joints.positions[axis] = 0.07
        return pb2.PredictRequest(
            session_id=session, request_id=key, context=ctx, observation=observed,
        )

    first = request(left, left_context, 1, "initial-left")
    assert service.predict(first).action.targets[0].positions[axis] == pytest.approx(0.01)
    command = 0.04
    assert service.predict(first).action.targets[0].positions[axis] == pytest.approx(0.01)
    assert calls == 1
    assert service.predict(request(right, right_context, 1, "initial-right")).action.targets[0].positions[
        axis
    ] == pytest.approx(0.07)
    assert service.predict(request(left, left_context, 2, "continue-left")).action.targets[0].positions[
        axis
    ] == pytest.approx(0.01)

    new = context(config, clock_epoch=2)
    reset = pb2.ResetSessionRequest(session_id=left, reset_id="reset-left", new_context=new)
    service.reset_session(reset)
    command = 0.01
    service.predict(request(left, new, 1, "close-after-reset"))
    service.reset_session(reset)  # Only the cached reply, even when max_request_cache == 1.
    command = 0.04
    assert service.predict(request(left, new, 2, "continue-after-reset")).action.targets[0].positions[
        axis
    ] == pytest.approx(0.01)

    retained = service._session(left)  # Simulate a request that got its pointer before CloseSession.
    service.close_session(pb2.CloseSessionRequest(session_id=left))
    assert not retained.request_cache and not retained.reset_cache
    service.close_session(pb2.CloseSessionRequest(session_id=right))
    monkeypatch.setattr(service, "_session", lambda _: retained)
    with pytest.raises(PolicyError, match="UNKNOWN_SESSION"):
        service.predict(request(left, new, 3, "queued-after-close"))


def test_non_test_service_does_not_offer_a_post_admission_reply_hook(monkeypatch):
    config, settings = load_fake_config(CONFIG)
    config = config.model_copy(update={"test_only": False})
    adapter = FakeProvider(config, settings)
    touched = []

    def forbidden(*args):
        touched.append(args)
        raise AssertionError("a production reply cannot be changed after admission")

    monkeypatch.setattr(adapter, "transform_prediction", forbidden)
    service = PolicyService(config, adapter)
    ctx = context(config)
    opened = service.open_session(open_request(config, ctx))
    reply = service.predict(pb2.PredictRequest(
        session_id=opened.session_id, request_id="production-shape",
        context=ctx, observation=observation(config),
    ))
    assert not touched
    assert len(reply.action.targets) == config.chunk_size
    service.close_session(pb2.CloseSessionRequest(session_id=opened.session_id))
