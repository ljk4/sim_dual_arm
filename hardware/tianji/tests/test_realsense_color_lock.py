"""Exercise RealSense color-lock startup with no camera or SDK I/O."""

import logging
import sys
from types import SimpleNamespace

import pytest
from pydantic import ValidationError

from robot_backend_hardware.common.camera.capture import CameraConfig, RealSenseStream


# Synthetic values for the fake sensor only. They are not deployment settings.
CONTROLS = (
    ("enable_auto_exposure", 0.0),
    ("exposure", 123.0),
    ("enable_auto_white_balance", 0.0),
    ("white_balance", 4560.0),
)


def fake_realsense(monkeypatch, stream, *, unsupported=None, stale=None, write_failure=None):
    events = []
    stored = {}

    def supports(option):
        events.append(("supports", option))
        return option != unsupported

    def set_option(option, value):
        events.append(("set", option, value))
        if option == write_failure:
            raise RuntimeError(f"fake write refused: {option}")
        stored[option] = value

    def get_option(option):
        events.append(("get", option))
        return stored[option] + int(option == stale)

    color_sensor = SimpleNamespace(
        get_stream_profiles=lambda: [SimpleNamespace(stream_type=lambda: "color")],
        supports=supports,
        set_option=set_option,
        get_option=get_option,
    )
    depth_sensor = SimpleNamespace(
        get_stream_profiles=lambda: [SimpleNamespace(stream_type=lambda: "depth")],
    )
    intrinsics = SimpleNamespace(
        width=640, height=480, fx=400, fy=400, ppx=320, ppy=240, model="fake", coeffs=[0] * 5
    )
    profile = SimpleNamespace(
        get_device=lambda: SimpleNamespace(query_sensors=lambda: [depth_sensor, color_sensor]),
        get_stream=lambda _kind: SimpleNamespace(
            as_video_stream_profile=lambda: SimpleNamespace(get_intrinsics=lambda: intrinsics)
        ),
    )

    def start_pipeline(_cfg):
        events.append(("start_pipeline",))
        return profile

    pipeline = SimpleNamespace(
        start=start_pipeline,
        stop=lambda: events.append(("stop_pipeline",)),
    )
    config = SimpleNamespace(enable_device=lambda _serial: None, enable_stream=lambda *_args: None)
    monkeypatch.setitem(
        sys.modules,
        "pyrealsense2",
        SimpleNamespace(
            pipeline=lambda: pipeline,
            config=lambda: config,
            stream=SimpleNamespace(color="color"),
            format=SimpleNamespace(rgb8="rgb8"),
            option=SimpleNamespace(**{name: name for name, _ in CONTROLS}),
        ),
    )
    monkeypatch.setattr(stream, "_capture_loop", lambda: events.append(("publish_loop",)))
    return events


@pytest.mark.parametrize("manual", (True, False))
def test_start_only_publishes_after_configured_color_lock_is_verified(monkeypatch, manual):
    values = {"exposure": 123, "white_balance": 4560} if manual else {}
    stream = RealSenseStream(CameraConfig(name="fake-rgb", **values))
    events = fake_realsense(monkeypatch, stream)

    assert stream.start()
    stream.stop()

    expected = [("start_pipeline",)]
    if manual:
        expected.extend(("supports", name) for name, _ in CONTROLS)
        expected.extend(("set", name, value) for name, value in CONTROLS)
        expected.extend(("get", name) for name, _ in CONTROLS)
    assert events == [*expected, ("publish_loop",), ("stop_pipeline",)]


@pytest.mark.parametrize(
    ("fault", "name", "message"),
    (
        ("unsupported", "white_balance", "unsupported RealSense color control white_balance"),
        ("stale", "exposure", "RealSense exposure readback"),
        ("stale", "white_balance", "RealSense white_balance readback"),
        ("stale", "enable_auto_exposure", "RealSense enable_auto_exposure readback"),
        ("stale", "enable_auto_white_balance", "RealSense enable_auto_white_balance readback"),
        ("write_failure", "white_balance", "fake write refused: white_balance"),
    ),
)
def test_color_lock_failure_closes_pipeline_without_publishing(monkeypatch, caplog, fault, name, message):
    stream = RealSenseStream(CameraConfig(name="fake-rgb", exposure=123, white_balance=4560))
    events = fake_realsense(monkeypatch, stream, **{fault: name})

    with caplog.at_level(logging.ERROR):
        assert not stream.start()

    assert message in caplog.text
    assert events.count(("stop_pipeline",)) == 1
    assert ("publish_loop",) not in events
    assert stream.frame_count == 0
    if fault == "unsupported":
        assert not any(event[0] in {"set", "get"} for event in events)


@pytest.mark.parametrize(
    ("options", "message"),
    (
        ({"auto_exposure": True, "exposure": 123}, "manual exposure"),
        ({"auto_white_balance": True, "white_balance": 4560}, "manual white balance"),
        ({"backend": "v4l2", "white_balance": 4560}, "require the RealSense backend"),
        ({"backend": "ffmpeg_v4l2", "exposure": 123}, "require the RealSense backend"),
    ),
)
def test_color_lock_rejects_conflicting_or_unsupported_configuration(options, message):
    with pytest.raises(ValidationError, match=message):
        CameraConfig(name="fake-rgb", **options)
