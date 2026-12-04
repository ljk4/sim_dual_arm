"""RealSense receipt metadata tests use in-memory source frames only."""

import threading
from types import SimpleNamespace

import numpy as np
import pytest
from robot_backend_hardware.common.camera import capture
from robot_backend_hardware.common.camera.capture import CameraConfig, RealSenseStream


class FakePipeline:
    def __init__(self, stream, frames):
        self.stream = stream
        self.frames = iter(frames)
        self.snapshots = []

    def wait_for_frames(self, timeout_ms):
        assert timeout_ms == 1000
        self.snapshots.append(self.stream.get_frame_with_meta())
        try:
            pixels = next(self.frames)
        except StopIteration:
            self.stream._running = False
            pixels = None

        class Frames:
            def get_color_frame(self):
                if pixels is None:
                    return None

                class ColorFrame:
                    def get_data(self):
                        return pixels

                return ColorFrame()

        return Frames()


def stream_with_frames(frames):
    stream = RealSenseStream(CameraConfig(name="fake-rgb", width=2, height=1))
    stream._pipeline = FakePipeline(stream, frames)
    stream._running = True
    return stream


def test_metadata_before_first_frame_and_after_missing_source_frames():
    stream = stream_with_frames([None, None])
    assert stream.get_frame_with_meta() == (None, 0, None)
    stream._capture_loop()
    assert stream.get_frame_with_meta() == (None, 0, None)
    assert stream.frame_count == 0


def test_manual_color_controls_disable_auto_modes_and_check_readback():
    names = ("enable_auto_exposure", "exposure", "enable_auto_white_balance", "white_balance")
    rs = SimpleNamespace(
        option=SimpleNamespace(**{name: name for name in names}),
        stream=SimpleNamespace(color="rgb"),
    )
    writes = {}
    sensor = SimpleNamespace(
        get_stream_profiles=lambda: [
            SimpleNamespace(stream_type=lambda: "depth"),
            SimpleNamespace(stream_type=lambda: "rgb"),
        ],
        supports=lambda option: option in names,
        set_option=writes.__setitem__,
        get_option=writes.__getitem__,
    )
    profile = SimpleNamespace(get_device=lambda: SimpleNamespace(query_sensors=lambda: [sensor]))
    stream = RealSenseStream(CameraConfig(name="fake-rgb", exposure=156, white_balance=4600))

    stream._apply_color_controls(rs, profile)
    assert tuple(writes.items()) == tuple(zip(names, (0.0, 156.0, 0.0, 4600.0), strict=True))

    sensor.get_option = lambda option: writes[option] - 1
    with pytest.raises(RuntimeError, match="readback"):
        stream._apply_color_controls(rs, profile)


def test_metadata_returns_an_isolated_frame_copy(monkeypatch):
    pixels = np.full((1, 2, 3), 7, dtype=np.uint8)
    stream = stream_with_frames([pixels])
    monkeypatch.setattr(capture.time, "monotonic", lambda: 42.5)
    stream._capture_loop()
    frame, sequence, received = stream.get_frame_with_meta()
    assert sequence == stream.frame_count == 1
    assert received == stream._frame_timestamp_s == 42.5
    np.testing.assert_array_equal(frame, pixels)
    assert not np.shares_memory(frame, stream._frame)
    frame[:] = 99
    unchanged, same_sequence, same_received = stream.get_frame_with_meta()
    np.testing.assert_array_equal(unchanged, pixels)
    assert (same_sequence, same_received) == (1, 42.5)


def test_missing_color_frame_preserves_the_last_frame_sequence_and_receipt(monkeypatch):
    first = np.full((1, 2, 3), 1, dtype=np.uint8)
    second = np.full((1, 2, 3), 2, dtype=np.uint8)
    stream = stream_with_frames([first, None, second])
    receipts = iter((11.0, 12.0))
    monkeypatch.setattr(capture.time, "monotonic", lambda: next(receipts))
    stream._capture_loop()
    snapshots = stream._pipeline.snapshots
    assert snapshots[0] == (None, 0, None)
    for frame, sequence, received in snapshots[1:3]:
        np.testing.assert_array_equal(frame, first)
        assert (sequence, received) == (1, 11.0)
    frame, sequence, received = stream.get_frame_with_meta()
    np.testing.assert_array_equal(frame, second)
    assert (sequence, received) == (2, 12.0)


def test_capture_publishes_frame_sequence_and_receipt_in_one_lock(monkeypatch):
    pixels = np.full((1, 2, 3), 5, dtype=np.uint8)
    stream = stream_with_frames([pixels])
    monkeypatch.setattr(capture.time, "monotonic", lambda: 17.5)
    published, read_done = threading.Event(), threading.Event()
    publisher = threading.current_thread()
    observed = []

    class PublicationLock:
        def __init__(self):
            self.lock = threading.Lock()

        def __enter__(self):
            self.lock.acquire()

        def __exit__(self, *_error):
            is_publication = threading.current_thread() is publisher and stream._frame is not None
            self.lock.release()
            if is_publication:
                published.set()
                assert read_done.wait(2), "reader could not observe a published camera snapshot"

    stream._lock = PublicationLock()

    def read_at_publication():
        try:
            if published.wait(2):
                observed.append(stream.get_frame_with_meta())
        finally:
            read_done.set()

    reader = threading.Thread(target=read_at_publication)
    reader.start()
    try:
        stream._capture_loop()
    finally:
        published.set()
        reader.join(timeout=3)
    assert not reader.is_alive()
    assert len(observed) == 1
    frame, sequence, received = observed[0]
    np.testing.assert_array_equal(frame, pixels)
    assert (sequence, received) == (1, 17.5)
