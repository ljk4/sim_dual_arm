import json
from types import SimpleNamespace

import pytest

pytest.importorskip("mujoco")
pytest.importorskip("rclpy")
robot_api_msgs = pytest.importorskip("robot_api_msgs.msg")

from robot_backend_sim.common.ros.node import BackendNode  # noqa: E402
from robot_contracts.models import RunContext  # noqa: E402
from robot_run_logging import EventLogger, LogSettings  # noqa: E402


@pytest.mark.parametrize(
    "contact_force",
    [
        pytest.param(None, id="no-force-fact"),
        pytest.param(
            (
                (1.0, -2.0, 3.0),
                (-4.0, 5.0, -6.0),
                (7.0, -8.0, 9.0),
                (-10.0, 11.0, -12.0),
            ),
            id="signed-four-finger-xyz",
        ),
    ],
)
def test_publish_state_writes_contact_force_through_real_event_logger(tmp_path, contact_force):
    context = RunContext(
        robot_id="test-robot",
        robot_profile_hash="profile-hash",
        backend_instance_id="backend-instance",
        time_domain_id="simulation-clock",
        clock_epoch=4,
        episode_id="test-episode",
        control_epoch=2,
    )
    capture = SimpleNamespace(
        context=context,
        capture_seq=37,
        sim_time_ns=1_234_000_000,
        joint_names=("joint-a", "joint-b"),
        positions=(0.1, -0.2),
        velocities=(0.0, 0.0),
        phase="RUNNING",
        contact_force=contact_force,
    )
    logger = EventLogger(
        tmp_path / "backend-log",
        run_id="contact-force-run",
        component="backend",
        settings=LogSettings(),
    )
    published = []
    node = SimpleNamespace(
        _state_pub=SimpleNamespace(publish=published.append),
        _worker=SimpleNamespace(fault=None),
        _emit=logger.emit,
    )
    try:
        BackendNode._publish_state(node, capture)
    finally:
        logger.close()

    assert len(published) == 1
    state = published[0]
    assert isinstance(state, robot_api_msgs.RobotState)
    assert state.state_seq == capture.capture_seq
    assert state.stamp.sec * 1_000_000_000 + state.stamp.nanosec == capture.sim_time_ns
    assert state.context.episode_id == context.episode_id
    assert state.context.clock_epoch == context.clock_epoch
    assert state.context.backend_instance_id == context.backend_instance_id
    assert state.context.time_domain_id == context.time_domain_id
    events = [
        json.loads(line)
        for path in sorted(logger.directory.glob("events.*.jsonl"))
        for line in path.read_text(encoding="utf-8").splitlines()
    ]
    if contact_force is None:
        assert events == []
        return

    assert len(events) == 1
    event = events[0]
    assert event["event"] == "backend.observation.contact_force"
    assert event["critical"] is True
    assert event["episode_id"] == context.episode_id
    assert event["clock_epoch"] == context.clock_epoch
    assert event["sim_time_ns"] == capture.sim_time_ns
    assert event["fields"]["capture_seq"] == capture.capture_seq
    encoded = event["fields"]["contact_force_json"]
    assert isinstance(encoded, str)
    assert json.loads(encoded) == [list(force) for force in contact_force]
