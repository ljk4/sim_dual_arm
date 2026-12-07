import json
from copy import deepcopy
from types import SimpleNamespace

import pytest
from dual_arm_runtime.offline.export import export_episode


def _row(sequence=7, observation_ns=1_000_000_000):
    return {
        "state_seq": sequence,
        "observation_backend_time_ns": observation_ns,
        "label_backend_time_ns": observation_ns + 500_000_000,
    }


def _matrix():
    return [
        [1.0, -2.0, 3.0],
        [-4.0, 5.0, -6.0],
        [7.0, -8.0, 9.0],
        [-10.0, 11.0, -12.0],
    ]


def _event(sequence=7, observation_ns=1_000_000_000, *, matrix=None):
    return {
        "event": "backend.observation.contact_force",
        "episode_id": "episode-a",
        "clock_epoch": 3,
        "sim_time_ns": observation_ns,
        "fields": {
            "capture_seq": sequence,
            "contact_force_json": json.dumps(_matrix() if matrix is None else matrix),
        },
    }


def test_contact_force_joins_observation_identity_and_preserves_signed_axes():
    row = _row()
    observed = _event()
    future = _event(observation_ns=row["label_backend_time_ns"], matrix=[[99.0] * 3] * 4)

    export_episode._attach_contact_forces([row], [future, observed])

    assert row["contact_force"] == _matrix()
    assert row["contact_force_backend_time_ns"] == row["observation_backend_time_ns"]
    assert row["contact_force_backend_time_ns"] != row["label_backend_time_ns"]


@pytest.mark.parametrize(
    ("sequence", "observation_ns"),
    [
        pytest.param(8, 1_000_000_000, id="same-time-wrong-sequence"),
        pytest.param(7, 1_000_000_001, id="same-sequence-wrong-time"),
        pytest.param(7, 1_500_000_000, id="future-label-time-is-not-observation"),
    ],
)
def test_contact_force_rejects_inexact_observation_identity(sequence, observation_ns):
    with pytest.raises(ValueError, match="missing for observed capture"):
        export_episode._attach_contact_forces([_row()], [_event(sequence, observation_ns)])


def test_absent_contact_force_facts_leave_columns_absent():
    rows = [_row(), _row(8, 1_034_000_000)]
    original = deepcopy(rows)

    export_episode._attach_contact_forces(rows, [{"event": "backend.render.quality"}])

    assert rows == original
    assert all("contact_force" not in row for row in rows)
    assert all("contact_force_backend_time_ns" not in row for row in rows)


def test_contact_force_rejects_a_partially_missing_capture_series():
    with pytest.raises(ValueError, match="missing for observed capture"):
        export_episode._attach_contact_forces([_row(), _row(8, 1_034_000_000)], [_event()])


def test_contact_force_rejects_duplicate_capture_identity():
    with pytest.raises(ValueError, match="duplicate contact-force capture identity"):
        export_episode._attach_contact_forces([_row()], [_event(), _event()])


@pytest.mark.parametrize("invalid", [float("nan"), float("inf"), -float("inf")])
def test_contact_force_rejects_nonfinite_components(invalid):
    matrix = _matrix()
    matrix[2][1] = invalid
    with pytest.raises(ValueError, match="finite four-finger XYZ matrix"):
        export_episode._attach_contact_forces([_row()], [_event(matrix=matrix)])


@pytest.mark.parametrize("matrix", [[[0.0] * 3] * 3, [[0.0] * 2] * 4])
def test_contact_force_rejects_wrong_finger_or_axis_shape(matrix):
    with pytest.raises(ValueError, match="finite four-finger XYZ matrix"):
        export_episode._attach_contact_forces([_row()], [_event(matrix=matrix)])


def test_measured_zero_contact_force_remains_present_and_zero():
    row = _row()
    zero = [[0.0, 0.0, 0.0] for _ in range(4)]

    export_episode._attach_contact_forces([row], [_event(matrix=zero)])

    assert row["contact_force"] == zero
    assert row["contact_force_backend_time_ns"] == 1_000_000_000


def test_backend_events_filter_episode_and_clock_epoch_before_force_join(tmp_path):
    valid = _event()
    wrong_episode = dict(_event(), episode_id="another-episode")
    wrong_epoch = dict(_event(), clock_epoch=2)
    log = tmp_path / "events.000001.jsonl"
    log.write_text(
        "\n".join(json.dumps(event) for event in [wrong_episode, wrong_epoch, valid]) + "\n",
        encoding="utf-8",
    )

    events = export_episode._backend_events(
        SimpleNamespace(backend_log=[log]),
        tmp_path,
        {"episode_id": "episode-a", "clock_epoch": 3},
    )

    assert events == [valid]
    row = _row()
    export_episode._attach_contact_forces([row], events)
    assert row["contact_force"] == _matrix()
