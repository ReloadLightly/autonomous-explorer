# Control-grid deadline comparison with c024291

All 18 missions reproduced their terminal reason and time after the clock fix. All 58 supervisor transitions matched in time, origin, destination and reason. The cell-by-cell coverage history matched at every tick. [Schema 3 baseline](../campaign/manifest.json) · [Schema 4 rerun](campaign/manifest.json)

The three guarded persistent-outage missions were the only standard runs to reach a localization deadline. For every seed, stale localization triggered braking at tick 317 (15.85 s). The rover entered waiting before the deadline and timed out at tick 597 (29.85 s), exactly 280 control intervals after intervention. Both clock calculations give the same floating-point value at this tick. The off-origin regression places the intervention at tick 368, where the old calculation misses the scheduled sample at tick 648. [Supervisor regression](../../../tests/test_localization_deadline.py)

## Standard missions

Each row covers seeds 7, 19 and 41 in order. Coverage counts the final marked cells out of 110. The entries apply to both versions. [Per-mission metrics](campaign/metrics.json) · [Home and clearance audits](campaign/summary.md)

| Condition | Supervisor | Terminal reason | Terminal times (s) | Transition counts | Final covered cells |
| --- | --- | --- | --- | --- | --- |
| Nominal | Guarded | `complete` | 68.30, 68.30, 68.85 | 2, 2, 2 | 109, 109, 109 |
| Nominal | Unguarded | `complete` | 68.30, 68.30, 68.85 | 2, 2, 2 | 109, 109, 109 |
| Temporary outage | Guarded | `complete` | 75.15, 74.85, 75.05 | 5, 5, 5 | 109, 109, 109 |
| Temporary outage | Unguarded | `no_reachable_goal` | 22.65, 22.65, 48.25 | 4, 4, 8 | 68, 79, 108 |
| Persistent outage | Guarded | `localization_timeout` | 29.85, 29.85, 29.85 | 3, 3, 3 | 49, 49, 49 |
| Persistent outage | Unguarded | `complete` | 107.60, 107.75, 107.40 | 2, 2, 2 | 49, 49, 49 |

## Evidence and verification

The simulator regenerated the plant and sensor inputs and ran all 18 cases using the published configuration with Python 3.13.5 and NumPy 2.5.4. All 42 manifest-listed files matched the baseline byte for byte. A separate elementwise comparison confirmed all 477 arrays in the 18 mission logs and three input files matched. The manifest alone changed, recording schema 4, the grid-based deadline rule, a new creation time and the source hashes for `mission.py` and `exploration_evidence.py`. [Resolved configuration](campaign/config.json)

All 72 mission/SLAM/control replays passed. The verifier applied each manifest’s schema to the [original archive](../../exploration/manifest.json), the [landmark-recovery archive](../../exploration-recovery/campaign/manifest.json), the [first deadline archive](../campaign/manifest.json) and the [fresh run](campaign/manifest.json). The fresh manifest’s numerical source hashes matched the code used for this rerun.

To reproduce and verify in a fresh directory, run the following from the repository root.

```bash
OPENBLAS_NUM_THREADS=1 explorer explore-simulate --config configs/exploration.json --results build/grid-clock-rerun
OPENBLAS_NUM_THREADS=1 explorer explore-verify --results build/grid-clock-rerun
```
