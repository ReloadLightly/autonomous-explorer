"""Mission-level localization deadlines on the configured 20 Hz control grid."""

from pathlib import Path

import numpy as np
import pytest

from autonomous_explorer.exploration_evidence import (
    landmark_evidence,
    new_mission,
    observe_and_command,
    resolve_config,
)
from autonomous_explorer.mission import Belief, localization_deadline
from autonomous_explorer.sensors import Observation
from autonomous_explorer.simulation import time_grid
from autonomous_explorer.slam_evidence import correct_estimator, new_estimator


def guarded_mission():
    config = resolve_config(Path(__file__).resolve().parents[1] / "configs/exploration.json")
    return new_mission(config, "guarded")


def moving_belief():
    return Belief(
        np.array([1.5, 1.0, 0.20, 0.0]),
        np.diag([0.01, 0.01, 0.001, 0.001]),
        np.empty((0, 2)),
        np.empty((0, 2, 2)),
        last_correction_s=0.0,
    )


def braking_trace(mission, stop_time_s):
    """Inject a speed estimate on each tick through 18 s, including after any abort."""
    belief = moving_belief()
    rows = []
    for tick in range(60, 361):
        time = tick / 20
        if time >= stop_time_s:
            belief.rover[2] = 0.0
        requested = mission.command(belief, time, False)
        rows.append((time, belief.rover[2], mission.state, *requested))
    return rows


@pytest.mark.parametrize(
    ("stop_time_s", "state_before_timeout"),
    [(np.inf, "braking"), (17.0, "braking"), (4.0, "waiting")],
    ids=["held-moving", "low-at-deadline", "already-waiting"],
)
def test_intervention_deadline_in_braking_and_waiting(stop_time_s, state_before_timeout):
    mission = guarded_mission()
    trace = braking_trace(mission, stop_time_s)
    for time, speed, state, acceleration, yaw in trace:
        assert (acceleration, yaw) == (-mission.policy["speed_gain_per_s"] * speed, 0.0)
        if time >= 17.0:
            expected = "aborted"
        elif time >= stop_time_s:
            expected = "waiting"
        else:
            expected = "braking"
        assert state == expected, f"supervisor state at {time:.2f} s"
    assert mission.events[0] == {
        "time_s": 3.0,
        "from": "exploring",
        "to": "braking",
        "reason": "stale_landmarks",
    }
    aborts = [e for e in mission.events if e.get("to") == "aborted"]
    assert aborts == [
        {
            "time_s": 17.0,
            "from": state_before_timeout,
            "to": "aborted",
            "reason": "localization_timeout",
        }
    ]
    assert mission.abort_reason == "localization_timeout"


def test_braking_aborts_on_first_tick_past_deadline():
    mission, belief = guarded_mission(), moving_belief()
    for time in [3.0, 16.95, 17.05]:
        mission.command(belief, time, False)
    assert mission.state == "aborted"
    assert mission.events[-1]["time_s"] == 17.05


@pytest.mark.parametrize(
    ("third_packet_s", "state", "reason"),
    [(16.95, "returning", "localization_recovered"), (17.0, "aborted", "localization_timeout")],
)
def test_recovery_packet_on_last_tick_before_deadline_and_at_deadline(
    third_packet_s, state, reason
):
    mission, belief = guarded_mission(), moving_belief()
    mission.state = "returning"
    mission.command(belief, 3.0, False)
    belief.rover[2] = 0.0
    mission.command(belief, 4.0, False)
    assert mission.state == "waiting"
    for time in (16.55, 16.75):
        belief.last_correction_s = time
        mission.command(belief, time, True)
        assert mission.state == "waiting"
    belief.last_correction_s = third_packet_s
    mission.command(belief, third_packet_s, True)
    assert mission.state == state
    assert mission.events[-1] == {
        "time_s": third_packet_s,
        "from": "waiting",
        "to": state,
        "reason": reason,
    }


def test_invalid_speed_on_deadline_records_both_timeout_and_estimator_fault():
    mission, belief = guarded_mission(), moving_belief()
    mission.command(belief, 3.0, False)
    belief.rover[2] = np.nan
    request = mission.command(belief, 17.0, True)
    assert mission.events[-1] == {
        "time_s": 17.0,
        "from": "braking",
        "to": "aborted",
        "reason": "localization_timeout",
        "estimator_fault": "nonfinite_speed_estimate",
    }
    np.testing.assert_array_equal(request, [0, 0])


def off_origin_trace(speed, correction_ticks):
    """Probe the supervisor with held speed and real accepted SLAM reobservations."""
    config = resolve_config(Path(__file__).resolve().parents[1] / "configs/exploration.json")
    times = time_grid(config["duration_s"], config["navigation"]["dt_s"])
    mission = new_mission(config, "guarded")
    config["initial_estimate_offset"] = [0.0] * 4
    estimator = new_estimator(config, [1.5, 1.0, speed, 0.0], "slam")
    landmark = Observation(None, np.array([0]), np.array([[1.0, 0.0]]))
    empty = Observation(None, np.empty(0, dtype=int), np.empty((0, 2)))
    correct_estimator(estimator, landmark, times[326], "slam", 1)
    last_correction = 0.0
    trace = {}
    for tick in range(327, 650):
        # One accepted update at 16.35 s makes tick 368 the first stale sample.
        packet = landmark if tick == 327 or tick in correction_ticks else empty
        codes, _, last_correction, _, _ = observe_and_command(
            estimator, mission, packet, times[tick], 1, last_correction
        )
        trace[tick] = {
            "time_s": float(times[tick]),
            "estimated_speed_mps": float(estimator.state[2]),
            "localization_corrected": landmark_evidence(codes)[1],
            "state": mission.state,
            "reason": mission.abort_reason,
        }
    assert mission.state in {"aborted", "exploring"}
    assert [event["time_s"] for event in mission.events if event.get("to") == "braking"] == [
        times[368]
    ]
    return trace, mission.events


def test_held_moving_speed_aborts_on_tick_648_of_the_simulation_grid():
    trace, events = off_origin_trace(0.20, ())
    assert trace[647]["state"] == "braking"
    assert trace[648]["state"] == "aborted"
    assert events[-1] == {
        "time_s": trace[648]["time_s"],
        "from": "braking",
        "to": "aborted",
        "reason": "localization_timeout",
    }


@pytest.mark.parametrize(
    ("ticks", "expected_state", "expected_reason"),
    [
        ((640, 644, 648), "aborted", "localization_timeout"),
        ((636, 640, 644), "exploring", "localization_recovered"),
    ],
    ids=["third-on-deadline", "third-before-deadline"],
)
def test_third_accepted_correction_against_off_origin_deadline(
    ticks, expected_state, expected_reason
):
    trace, events = off_origin_trace(0.0, ticks)
    third = ticks[-1]
    assert [tick for tick in range(368, 650) if trace[tick]["localization_corrected"]] == list(
        ticks
    )
    assert trace[third - 1]["state"] == "waiting"
    assert trace[third]["state"] == expected_state
    assert {
        "time_s": trace[third]["time_s"],
        "from": "waiting",
        "to": expected_state,
        "reason": expected_reason,
    } in events


@pytest.mark.parametrize("duration", [160, 80.05])
@pytest.mark.parametrize("timeout_s, ticks", [(14.0, 280), (0.15, 3)])
def test_all_grid_aligned_deadlines_match_the_simulation_clock(duration, timeout_s, ticks):
    step = 0.05
    times = time_grid(duration, step)
    deadlines = [localization_deadline(time, timeout_s, step, times) for time in times[:-ticks]]
    np.testing.assert_array_equal(deadlines, times[ticks:])


@pytest.mark.parametrize("start_offset, timeout_s", [(0.0, 14.0), (0.003, 14.0), (0.0, 14.007)])
def test_irregular_ticks_do_not_expire_a_genuinely_early_sample(start_offset, timeout_s):
    times = time_grid(160, 0.05)
    start = times[368] + start_offset
    deadline = times[648] if start_offset == 0 and timeout_s == 14.0 else start + timeout_s
    mission, belief = guarded_mission(), moving_belief()
    mission.policy["localization_timeout_s"] = timeout_s
    mission.command(belief, start, False)
    mission.command(belief, np.nextafter(deadline, -np.inf), False)
    assert mission.state == "braking"
    # Skip the deadline itself. The first later call must expire immediately.
    mission.command(belief, deadline + 0.017, False)
    assert mission.abort_reason == "localization_timeout"
