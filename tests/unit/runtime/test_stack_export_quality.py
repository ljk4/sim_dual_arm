import json
from argparse import Namespace

import pytest
from dual_arm_runtime.offline.export import export_episode


def _event(sim_time_ns, pixels):
    return {
        "event": "backend.render.quality",
        "sim_time_ns": sim_time_ns,
        "fields": {
            "cam_right_wrist_source_pixels": pixels,
            "cam_left_wrist_source_pixels": 0,
        },
    }


def _rules(required=64, ratio=0.85, blackout=0.2, required_phases=None):
    return {
        "max_blackout_s": blackout,
        "min_qualified_ratio": ratio,
        "phases": ["pregrasp", "grasp", "stable"],
        "required_phases": list(required_phases or []),
        "rules": [
            {
                "camera": "cam_right_wrist",
                "object": "source",
                "phases": ["pregrasp"],
                "mode": "required",
                "min_pixels": required,
            },
            {
                "camera": "cam_left_wrist",
                "object": "source",
                "phases": ["pregrasp"],
                "mode": "record_only",
                "min_pixels": 64,
            },
        ],
    }


def test_quality_reports_record_only_without_gating_and_covers_full_phase():
    summary = export_episode.quality_summary(
        [
            _event(1_000_000_000, 80),
            _event(1_050_000_000, 80),
            _event(1_200_000_000, 80),
        ],
        {"pregrasp": 1},
        {1: 1_000_000_000, 2: 1_050_000_000},
        _rules(),
    )
    assert summary["qualified"] is True
    assert summary["phase_based"] is True
    assert summary["phases"]["pregrasp"]["rules"][1]["mode"] == "record_only"
    assert summary["phases"]["pregrasp"]["rules"][0]["samples"] == 3


def test_required_ratio_and_blackout_fail_but_record_only_does_not():
    summary = export_episode.quality_summary(
        [
            _event(1_000_000_000, 80),
            _event(1_050_000_000, 0),
            _event(1_200_000_000, 0),
        ],
        {"pregrasp": 1},
        {1: 1_000_000_000, 2: 1_050_000_000},
        _rules(),
    )
    assert summary["qualified"] is False
    assert any("blackout" in reason or "ratio" in reason for reason in summary["failure_reasons"])
    assert summary["phases"]["pregrasp"]["rules"][1]["qualified_ratio"] == 0.0


def test_missing_required_samples_or_phase_cannot_be_qualified():
    no_samples = export_episode.quality_summary([], {"pregrasp": 1}, {1: 1_000_000_000}, _rules())
    assert no_samples["qualified"] is False
    assert any("no cam_right_wrist.source" in reason for reason in no_samples["failure_reasons"])

    no_phase = export_episode.quality_summary(
        [_event(1_000_000_000, 80)], {}, {1: 1_000_000_000}, _rules()
    )
    assert no_phase["phase_based"] is False
    assert no_phase["qualified"] is False
    assert any("no phase boundary" in reason for reason in no_phase["failure_reasons"])
    assert no_phase["rules"][0]["phase"] == "global"


def test_export_quality_uses_only_the_recorded_episode_and_epoch(tmp_path):
    time_ns = 1_000_000_000
    log = tmp_path / "events.000001.jsonl"
    args = Namespace(backend_log=[log])
    context = {"episode_id": "recorded", "clock_epoch": 1}
    foreign_events = [
        {**_event(time_ns, 80), "episode_id": "different", "clock_epoch": 1},
        {**_event(time_ns, 80), "episode_id": "recorded", "clock_epoch": 2},
    ]

    def quality(events):
        log.write_text("\n".join(json.dumps(event) for event in events), encoding="utf-8")
        backend_events = export_episode._backend_events(args, tmp_path, context)
        return export_episode._quality(
            args,
            tmp_path,
            context,
            {"phase_observations": {"pregrasp": 1}},
            {1: time_ns},
            {"action_source": "teacher"},
            {"quality": _rules()},
            backend_events,
        )

    assert quality(foreign_events)["qualified"] is False
    result = quality([*foreign_events, {**_event(time_ns, 80), **context}])
    assert result["qualified"] is True
    assert result["samples"]["cam_right_wrist.source"] == 1


def test_missing_required_phase_fails_even_when_rules_pass():
    summary = export_episode.quality_summary(
        [_event(1_000_000_000, 80)],
        {"pregrasp": 1},
        {1: 1_000_000_000},
        _rules(required_phases=["dual_hold"]),
    )
    assert summary["qualified"] is False
    assert "missing required phase evidence: dual_hold" in summary["failure_reasons"]


def test_scenario_phase_names_are_used_in_order():
    phases = ["left_approach", "dual_hold", "stable"]
    events = [
        {
            "event": "follower.chunk_accepted",
            "sim_time_ns": 1_000_000_000,
            "fields": {"phase": "left_approach", "phase_start_backend_time_ns": 1_000_000_000},
        },
        {
            "event": "follower.chunk_accepted",
            "sim_time_ns": 2_000_000_000,
            "fields": {"phase": "dual_hold", "phase_start_backend_time_ns": 2_000_000_000},
        },
        {
            "event": "follower.chunk_accepted",
            "sim_time_ns": 3_000_000_000,
            "fields": {"phase": "pregrasp", "phase_start_backend_time_ns": 3_000_000_000},
        },
    ]
    observed = export_episode.phase_observations(
        events, {1: 1_000_000_000, 2: 2_000_000_000, 3: 3_000_000_000}, phases
    )
    assert observed == {"left_approach": 1, "dual_hold": 2}


def test_prefetched_phase_uses_execution_start_instead_of_early_chunk_observation():
    observations = {
        11: 17_300_000_000,
        12: 17_800_000_000,
        13: 17_834_000_000,
        14: 18_000_000_000,
        15: 20_768_000_000,
        16: 21_300_000_000,
        17: 21_334_000_000,
        18: 21_400_000_000,
    }
    events = [
        {
            "event": "follower.chunk_accepted",
            "sim_time_ns": 17_300_000_000,
            "fields": {"phase": "open", "phase_start_backend_time_ns": 17_820_000_000},
        },
        {
            "event": "follower.chunk_accepted",
            "sim_time_ns": 20_768_000_000,
            "fields": {"phase": "retreat", "phase_start_backend_time_ns": 21_320_000_000},
        },
    ]
    observed = export_episode.phase_observations(events, observations, ["open", "retreat"])
    assert observed == {"open": 13, "retreat": 17}

    rules = _rules(required=128, required_phases=["open"])
    rules["phases"] = ["open", "retreat"]
    for rule in rules["rules"]:
        rule["phases"] = ["open"]
    quality_events = [
        _event(stamp, 0 if observation_id < 13 else 160)
        for observation_id, stamp in observations.items()
    ]
    summary = export_episode.quality_summary(quality_events, observed, observations, rules)

    assert summary["qualified"] is True
    phase = summary["phases"]["open"]
    assert phase["start_backend_time_ns"] == 17_834_000_000
    assert phase["end_backend_time_ns"] == 21_334_000_000
    assert phase["rules"][0]["qualified_ratio"] == 1.0
    assert phase["rules"][0]["samples"] == 5


@pytest.mark.parametrize(
    ("execution_start", "expected_observation"),
    [
        pytest.param(1_033_333_334, 9, id="between-captures-rounds-forward"),
        pytest.param(1_066_666_666, 9, id="exact-capture-is-included"),
    ],
)
def test_phase_execution_time_maps_to_first_capture_at_or_after_start(
    execution_start, expected_observation
):
    event = {
        "event": "follower.chunk_accepted",
        "sim_time_ns": 1_000_000_000,
        "fields": {"phase": "open", "phase_start_backend_time_ns": execution_start},
    }
    observations = {9: 1_066_666_666, 7: 1_000_000_000, 8: 1_033_333_333}

    assert export_episode.phase_observations([event], observations) == {
        "open": expected_observation
    }


@pytest.mark.parametrize("execution_start", [None, -1, True, "1000000000"])
def test_phase_without_valid_execution_start_cannot_use_chunk_receipt_time(execution_start):
    fields = {"phase": "open"}
    if execution_start is not None:
        fields["phase_start_backend_time_ns"] = execution_start
    event = {
        "event": "follower.chunk_accepted",
        "sim_time_ns": 1_000_000_000,
        "fields": fields,
    }

    with pytest.raises(ValueError, match="has no recorded execution start"):
        export_episode.phase_observations([event], {1: 1_000_000_000})
