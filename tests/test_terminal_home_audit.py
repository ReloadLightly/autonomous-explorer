"""Physical arrival checks on saved actual states and interval-aligned disturbances."""

import csv
import sys
from pathlib import Path

import numpy as np
import pytest

from autonomous_explorer.cli import main
from autonomous_explorer.evidence import load_log, read_json
from autonomous_explorer.exploration_evidence import (
    exploration_metrics,
    summary_table,
    terminal_home_audit,
)

CONFIG = {
    "initial_state": [0.0, 0.0, 0.0, 0.0],
    "evaluation_home_tolerance_m": 0.30,
    "evaluation_stopped_speed_mps": 0.05,
}


def audit(speeds, offsets, distance=0.30, status="complete"):
    states = np.zeros((len(speeds), 4))
    states[:, 2] = speeds
    states[-1, 0] = distance
    # A yaw-rate disturbance rotates the velocity vector without changing its magnitude.
    disturbance = np.column_stack([offsets, np.full(len(offsets), 2.0)])
    return terminal_home_audit(
        {"states": states, "disturbance": disturbance, "applied": np.zeros_like(disturbance)},
        {"status": {"mission_status": status}},
        CONFIG,
    )


@pytest.mark.parametrize(
    ("speeds", "offset", "terminal", "peak", "stored_ok", "terminal_ok", "peak_ok"),
    [
        ((0.04, 0.04), 0.03, 0.07, 0.07, True, False, False),
        ((-0.12, -0.08), 0.10, 0.02, 0.02, False, True, True),
        ((-0.08, -0.01), -0.02, 0.03, 0.10, True, True, False),
        ((-0.10, 0.0), 0.05, 0.05, 0.05, True, True, True),
        ((-0.02, -0.05), 0.0, 0.05, 0.05, True, True, True),
    ],
    ids=[
        "reinforcing",
        "canceling-reverse",
        "peak-at-start",
        "sign-change-at-limit",
        "stored-at-limit",
    ],
)
def test_final_interval_ground_speed_and_three_independent_verdicts(
    speeds, offset, terminal, peak, stored_ok, terminal_ok, peak_ok
):
    # A large previous-interval offset must affect neither endpoint of the final interval.
    result = audit([1.0, *speeds], [1.0, offset])
    assert result["actual_home_error_m"] == 0.30
    assert result["actual_final_speed_mps"] == speeds[1]
    assert result["terminal_ground_speed_mps"] == pytest.approx(terminal)
    assert result["final_interval_peak_ground_speed_mps"] == pytest.approx(peak)
    assert result["home_audit"] is stored_ok
    assert result["home_audit_terminal_ground_speed"] is terminal_ok
    assert result["home_audit_final_interval_peak"] is peak_ok


@pytest.mark.parametrize(
    ("distance", "status", "eligible"),
    [(0.30, "complete", True), (0.31, "complete", False), (0.0, "localization_timeout", False)],
)
def test_missing_interval_and_known_arrival_gates(distance, status, eligible):
    result = audit([0.0], [], distance, status)
    assert result["home_audit"] is eligible
    assert result["terminal_ground_speed_mps"] is None
    assert result["final_interval_peak_ground_speed_mps"] is None
    expected = None if eligible else False
    assert result["home_audit_terminal_ground_speed"] is expected
    assert result["home_audit_final_interval_peak"] is expected

    measured = audit([0.0, 0.0], [0.0], distance, status)
    assert measured["home_audit_terminal_ground_speed"] is eligible
    assert measured["home_audit_final_interval_peak"] is eligible


@pytest.mark.parametrize(
    ("states", "commands", "disturbances"), [(0, 0, 0), (2, 1, 0), (1, 0, 1), (2, 0, 1)]
)
def test_validate_speed_and_interval_alignment(states, commands, disturbances):
    log = {
        "states": np.zeros((states, 4)),
        "applied": np.zeros((commands, 2)),
        "disturbance": np.zeros((disturbances, 2)),
    }
    with pytest.raises(ValueError, match="N-1"):
        terminal_home_audit(log, {"status": {"mission_status": "complete"}}, CONFIG)


def test_schema_five_adds_measured_ground_speed_fields_to_saved_run_metrics():
    root = Path(__file__).resolve().parents[1] / "results/exploration"
    config = read_json(root / "config.json")
    name = "nominal__19__guarded"
    log = load_log(root / f"{name}.npz")
    metadata = read_json(root / f"{name}.json")
    current = exploration_metrics(log, metadata, config)
    archived = read_json(root / "metrics.json")[name]
    legacy = exploration_metrics(log, metadata, config, schema_version=1)
    assert legacy.keys() == archived.keys()
    assert legacy["home_audit"] == archived["home_audit"]
    assert {key: current[key] for key in legacy} == legacy
    assert current["home_audit"] is True
    assert current["home_audit_terminal_ground_speed"] is False
    assert current["home_audit_final_interval_peak"] is False
    assert current["terminal_ground_speed_mps"] == pytest.approx(
        abs(log["states"][-1, 2] + log["disturbance"][-1, 0])
    )


def test_summary_discloses_unavailable_ground_speed():
    metrics = {
        **audit([0.0], []),
        "mission_status": "complete",
        "last_state": "complete",
        "clear_audit": True,
        "estimated_coverage_fraction": 0.2,
    }
    table = summary_table(
        {"sample__1__guarded": metrics, "sample__1__unguarded": metrics},
        {"seeds": [1], "scenarios": [{"name": "sample"}]},
    )
    assert "Home (stored speed)" in table and "Home (terminal ground speed)" in table
    assert "Home (final-interval peak ground speed)" in table
    assert "| 1/1 | 0/0 (1 unavailable) | 0/0 (1 unavailable) |" in table


def test_export_home_verdicts_from_the_schema_four_archive(monkeypatch, capsys):
    archive = (
        Path(__file__).resolve().parents[1] / "results/exploration-deadline/grid-clock/campaign"
    )
    monkeypatch.setattr(sys, "argv", ["explorer", "explore-audit-home", "--results", str(archive)])
    main()
    rows = list(csv.DictReader(capsys.readouterr().out.splitlines()))
    assert len(rows) == 18
    assert sum(row["home_audit"] == "True" for row in rows) == 9
    endpoint = {
        (r["scenario"], r["mode"], int(r["seed"]))
        for r in rows
        if r["home_audit_terminal_ground_speed"] == "True"
    }
    assert endpoint == {
        ("nominal", "guarded", 7),
        ("nominal", "unguarded", 7),
        ("nominal", "guarded", 41),
        ("nominal", "unguarded", 41),
        ("temporary_outage", "guarded", 7),
        ("temporary_outage", "guarded", 19),
    }
    interval = [r for r in rows if r["home_audit_final_interval_peak"] == "True"]
    assert [(r["scenario"], r["mode"], r["seed"]) for r in interval] == [
        ("temporary_outage", "guarded", "19")
    ]
