# Localization deadline repair across the 18 standard missions

All 18 missions reproduced their PR #1 terminal reason and time. All 58 supervisor transitions matched in origin, destination, reason and time. The full coverage mask matched at every tick. Each of the 42 manifest-listed files had the same SHA-256 hash as its counterpart in the first repair. [PR #1 baseline](../exploration-recovery/campaign/manifest.json) · [Deadline repair manifest](campaign/manifest.json)

## Exposure to the deadline

The published seeds produced ten interventions across both supervisor modes. In every case the rover reached the estimated stopped-speed threshold and entered `waiting` within 1.05 s of the intervention. All three guarded persistent-outage runs timed out from `waiting` at 29.85 s, fourteen seconds after their 15.85 s intervention. Braking throughout the deadline and nonfinite speed estimates occur in the targeted tests. [Mission-level cases](../../tests/test_localization_deadline.py) · [Plant and replay cases](../../tests/test_deadline_simulation.py)

## Paired outcomes

Each triple gives the results for seeds **7, 19 and 41**, in that order, for both PR #1 and the deadline repair. Coverage counts cells out of 110 in the supplied-world visibility model. [Per-run metrics](campaign/metrics.json) · [Home and clearance audits](campaign/summary.md)

| Condition | Mode | Terminal reason | Terminal times (s) | Transition counts | Final covered cells |
| --- | --- | --- | --- | --- | --- |
| Nominal | Guarded | `complete` | 68.30, 68.30, 68.85 | 2, 2, 2 | 109, 109, 109 |
| Nominal | Unguarded | `complete` | 68.30, 68.30, 68.85 | 2, 2, 2 | 109, 109, 109 |
| Temporary outage | Guarded | `complete` | 75.15, 74.85, 75.05 | 5, 5, 5 | 109, 109, 109 |
| Temporary outage | Unguarded | `no_reachable_goal` | 22.65, 22.65, 48.25 | 4, 4, 8 | 68, 79, 108 |
| Persistent outage | Guarded | `localization_timeout` | 29.85, 29.85, 29.85 | 3, 3, 3 | 49, 49, 49 |
| Persistent outage | Unguarded | `complete` | 107.60, 107.75, 107.40 | 2, 2, 2 | 49, 49, 49 |

## Evidence and reproduction

An independent simulation regenerated the three sets of noise inputs and executed all six condition/mode combinations per seed with Python 3.13.5 and NumPy 2.5.4. The resolved configuration matched PR #1. Elementwise comparison found all 477 arrays identical across 18 run logs and three seed input files. All per-run metadata, reported metrics and the summary also matched. Only the manifest changed. It records schema 3, the deadline and invalid-speed policies, the creation time, and new source hashes for `mission.py` and `exploration_evidence.py`. [Resolved configuration](campaign/config.json)

Verification passed for all 54 mission/SLAM/control replays across the original archive (schema 1), PR #1 (schema 2) and this rerun (schema 3). Each verifier used the rules selected by the archive's manifest. The schema 3 source hashes also matched the implementation used for the rerun.

Use a new results directory to reproduce the mission executions.

```bash
OPENBLAS_NUM_THREADS=1 explorer explore-simulate --config configs/exploration.json --results build/deadline-rerun
OPENBLAS_NUM_THREADS=1 explorer explore-verify --results results/exploration
OPENBLAS_NUM_THREADS=1 explorer explore-verify --results results/exploration-recovery/campaign
OPENBLAS_NUM_THREADS=1 explorer explore-verify --results build/deadline-rerun
```
