"""Exercise recovery with controlled packets at the live sensor boundary."""

from pathlib import Path

import numpy as np

from autonomous_explorer import exploration_evidence as exploration
from autonomous_explorer.mission import STATES
from autonomous_explorer.sensors import Observation
from autonomous_explorer.slam_evidence import EVENT_CODES

ROOT = Path(__file__).parents[1]


def recovery_run(monkeypatch):
    config = exploration.resolve_config(ROOT / "configs/exploration.json")
    config["initial_estimate_offset"] = [0.0] * 4
    config["policy"]["viewpoints_xy_m"] = [[1.5, 5.0]]
    config["revisit_gap_s"] = 1.0
    # Enter the trace at the last instant of startup grace, turning in place.
    times = np.array([2.0, 2.05, 2.2, 2.4, 2.6, 2.8, 3.0, 3.2, 3.4, 3.6, 3.8, 3.85])
    # Bearing to a landmark directly east after the initial in-place turn.
    bearing = -config["navigation"]["actuator_limits"][1] * (times[1] - times[0])

    def packet(ids=(), speed=None, rejected=False):
        readings = [[-1.0 if rejected else 1.0 + i / 2, bearing] for i in ids]
        return Observation(speed, np.asarray(ids, dtype=int), np.array(readings).reshape(-1, 2))

    packets = [
        packet(),
        packet(),
        packet([0]),
        packet([1]),
        packet([2]),
        packet([0, 1, 3]),
        packet([2], rejected=True),
        packet(speed=0.0),
        packet(),
        packet([0]),
        packet([2]),
        packet(),
    ]
    monkeypatch.setattr(exploration, "sample_observation", lambda state, k, *args: packets[k])

    # Compare prior and posterior within each packet, excluding process noise from prediction.
    correct = exploration.correct_estimator

    def check_augmentation(estimator, *args):
        prior = estimator.state[:4].copy(), estimator.covariance[:4, :4].copy()
        codes, nis = correct(estimator, *args)
        if set(codes[codes != 0]) == {EVENT_CODES["new"]}:
            np.testing.assert_array_equal(estimator.state[:4], prior[0])
            np.testing.assert_array_equal(estimator.covariance[:4, :4], prior[1])
        return codes, nis

    monkeypatch.setattr(exploration, "correct_estimator", check_augmentation)
    inputs = {
        "disturbance": np.zeros((len(times) - 1, 2)),
        "speed_noise": np.zeros(len(times)),
        "landmark_noise": np.zeros((len(times), len(config["truth_landmarks_xy_m"]), 2)),
    }
    log, _, events, decisions = exploration.simulate_exploration(
        config, times, inputs, config["scenarios"][0], "guarded"
    )
    return config, log, events, decisions


def test_only_mapped_landmark_corrections_recover_localization(monkeypatch):
    config, log, events, decisions = recovery_run(monkeypatch)
    packet_log = {
        field: log[field]
        for field in (
            "times",
            "applied",
            "speed_observations",
            "landmark_visible",
            "landmark_observations",
        )
    }
    replay, replay_events, replay_decisions = exploration.replay_exploration(
        packet_log, config, "guarded"
    )
    for field, value in replay.items():
        np.testing.assert_array_equal(value, log[field], err_msg=field)
    assert (events, decisions) == (replay_events, replay_decisions)

    mapped = np.isfinite(log["landmark_estimates"][:, :, 0]).sum(axis=1)
    np.testing.assert_array_equal(mapped[:6], [0, 0, 1, 2, 3, 4])
    assert not log["coverage"][1].any() and log["coverage"][2].any()
    state_names = {code: name for name, code in STATES.items()}
    states = [state_names[code] for code in log["mission_states"]]
    assert states[:5] == ["exploring", "waiting", "waiting", "waiting", "waiting"]
    np.testing.assert_array_equal(log["landmark_age_s"][:5], log["times"][:5])

    codes = log["landmark_events"]
    np.testing.assert_array_equal(
        codes[5, [0, 1, 3]], [EVENT_CODES[k] for k in ("updated", "updated", "new")]
    )
    assert codes[6, 2] == EVENT_CODES["rejected"]
    assert codes[9, 0] == EVENT_CODES["updated"] and codes[10, 2] == EVENT_CODES["revisited"]
    np.testing.assert_allclose(log["landmark_age_s"][5:11], [0, 0.2, 0.4, 0.6, 0, 0])
    assert states[5:11] == ["waiting"] * 5 + ["exploring"]
    np.testing.assert_array_equal(log["pose_jump_m"][:11], 0.0)
    np.testing.assert_array_equal(log["estimates"][:11, 2], 0.0)
    measured_nis = log["landmark_nis"][np.isfinite(log["landmark_nis"])]
    np.testing.assert_array_equal(measured_nis, np.zeros(4))
    assert [
        event["time_s"] for event in events if event.get("reason") == "localization_recovered"
    ] == [3.8]
