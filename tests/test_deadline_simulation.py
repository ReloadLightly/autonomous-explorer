"""Follow deadline decisions and invalid speed estimates to the plant boundary and replay."""

import json
from pathlib import Path

import numpy as np
import pytest

from autonomous_explorer import exploration_evidence as ex
from autonomous_explorer.mission import STATES, Mission
from autonomous_explorer.simulation import time_grid


def moving_rover(times):
    config = ex.resolve_config(Path(__file__).resolve().parents[1] / "configs/exploration.json")
    config["initial_state"][2] = 0.2
    config["initial_estimate_offset"] = [0.0] * 4
    config["sensors"]["speed_every_steps"] = 1
    scenario = {"landmark_outage_s": [0, 20], "yaw_bias_radps": 0.0}
    count = len(config["truth_landmarks_xy_m"])
    inputs = {
        "speed_noise": np.zeros(len(times)),
        "landmark_noise": np.zeros((len(times), count, 2)),
        "disturbance": np.zeros((len(times) - 1, 2)),
    }
    return config, scenario, inputs


def check_replay(config, mode, log, events, decisions):
    packets = {
        key: log[key]
        for key in (
            "times",
            "speed_observations",
            "landmark_visible",
            "landmark_observations",
            "applied",
        )
    }
    if "speed_observed" in log:
        packets["speed_observed"] = log["speed_observed"]
    replay, replay_events, replay_decisions = ex.replay_exploration(packets, config, mode)
    for key, values in replay.items():
        np.testing.assert_array_equal(values, log[key], err_msg=key)
    assert (replay_events, replay_decisions) == (events, decisions)


def test_live_braking_deadline_ends_with_motion_and_replays():
    times = np.arange(60, 361) / 20
    config, scenario, inputs = moving_rover(times)
    # Limit braking authority so both the estimator and physical rover are still moving at 17 s.
    config["navigation"]["actuator_limits"][0] = 0.005
    log, status, events, decisions = ex.simulate_exploration(
        config, times, inputs, scenario, "guarded"
    )
    assert status["mission_status"] == "localization_timeout"
    assert status["observed_horizon_s"] == 17.0
    assert events[-1]["from"] == "braking"
    assert len(log["states"]) == 281 and len(log["applied"]) == 280
    assert log["estimates"][-1, 2] == pytest.approx(0.13)
    assert log["states"][-1, 2] == pytest.approx(0.13)
    assert (log["states"][-1, 0] - log["states"][-2, 0]) > 0
    check_replay(config, "guarded", log, events, decisions)


def test_off_origin_abort_replays_under_the_recorded_deadline_rule():
    times = time_grid(160, 0.05)[368:650]
    config, scenario, inputs = moving_rover(times)
    config["navigation"]["actuator_limits"][0] = 0.005
    scenario["landmark_outage_s"] = [0, 160]
    log, status, events, decisions = ex.simulate_exploration(
        config, times, inputs, scenario, "guarded"
    )
    assert status["mission_status"] == "localization_timeout"
    assert log["times"][-1] == times[648 - 368]
    check_replay(config, "guarded", log, events, decisions)
    # The same command/observation history ends one tick before schema 3's rounded deadline.
    archived, old_events, _ = ex.replay_exploration(log, config, "guarded", schema_version=3)
    assert archived["mission_states"][-1] == STATES["braking"]
    assert not any(event.get("to") == "aborted" for event in old_events)


@pytest.mark.parametrize("mode", ["guarded", "unguarded"])
@pytest.mark.parametrize("bad_speed", [np.nan, np.inf, -np.inf], ids=["nan", "posinf", "neginf"])
def test_invalid_speed_fault_at_command_and_plant_boundaries(monkeypatch, mode, bad_speed):
    times = np.array([0.0, 0.05, 0.10])
    config, scenario, inputs = moving_rover(times)
    inputs["speed_noise"][1] = bad_speed
    requests, plant_inputs = [], []
    command, step = Mission.command, ex.step

    def record_request(self, *args, **kwargs):
        result = command(self, *args, **kwargs)
        requests.append(result.copy())
        return result

    def record_step(state, applied, dt, disturbance):
        plant_inputs.append(applied.copy())
        return step(state, applied, dt, disturbance)

    monkeypatch.setattr(Mission, "command", record_request)
    monkeypatch.setattr(ex, "step", record_step)
    with np.errstate(invalid="ignore"):
        log, status, events, decisions = ex.simulate_exploration(
            config, times, inputs, scenario, mode
        )
    assert np.isfinite(requests).all(), (requests, plant_inputs, status)
    assert status["mission_status"] == "nonfinite_speed_estimate"
    assert status["observed_horizon_s"] == 0.05
    assert events[-1]["reason"] == "nonfinite_speed_estimate"
    assert all(event.get("to") != "waiting" for event in events)
    assert len(requests) == 2
    np.testing.assert_array_equal(requests[-1], [0, 0])
    np.testing.assert_array_equal(plant_inputs, log["applied"])
    assert len(plant_inputs) == 1
    assert np.isfinite(log["states"]).all()
    assert not np.isfinite(log["estimates"][-1, 2])
    assert log["states"][-1, 2] == pytest.approx(0.175)
    metrics = ex.exploration_metrics(log, {"status": status}, config)
    assert metrics["estimated_final_speed_mps"] is None
    json.dumps(metrics, allow_nan=False)
    with np.errstate(invalid="ignore"):
        check_replay(config, mode, log, events, decisions)


def test_recorded_fault_verifies_with_absent_and_invalid_speed_packets(monkeypatch, tmp_path):
    times = np.arange(5) / 20
    config, scenario, inputs = moving_rover(times)
    config["duration_s"] = float(times[-1])
    config["sensors"]["speed_every_steps"] = 2
    config["seeds"] = [7]
    config["scenarios"] = [dict(scenario, name="fault")]
    # No speed packet at tick 1, a delivered NaN at tick 2.
    inputs["speed_noise"][2] = np.nan
    monkeypatch.setattr(ex, "draw_inputs", lambda *args: inputs)
    config_path, results = tmp_path / "config.json", tmp_path / "results"
    ex.write_json(config_path, config)
    outcomes = ex.run_exploration(config_path, results)
    manifest = ex.verify_exploration(results)
    assert len(manifest["runs"]) == 2
    for entry in manifest["runs"]:
        log = ex.load_log(results / entry["log"])
        np.testing.assert_array_equal(log["speed_observed"], [True, False, True])
        assert outcomes[entry["name"]]["mission_status"] == "nonfinite_speed_estimate"
