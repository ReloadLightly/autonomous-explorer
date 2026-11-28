# Exploration rerun after the localization recovery repair

All 18 terminal outcomes matched the published baseline at `14c3be1`. All 58 supervisor transitions matched in time, origin, destination, and reason. Every coverage mask matched at every saved tick. The repair changed four samples of the recorded landmark age in one mission. [Published baseline](../exploration/manifest.json) · [Rerun manifest](campaign/manifest.json)

The simulator reran each published combination of seed (7, 19, 41), observation condition, and supervisor mode. The resolved configuration and the three sets of generated noise inputs matched the archived files byte for byte. Both campaigns used Python 3.13.5 and NumPy 2.5.4. [Configuration](campaign/config.json)

## Mission outcomes

Each triple lists the results for seeds **7, 19, 41** in that order. The values apply to both campaigns. Coverage counts the final covered cells out of 110. [Per-run metrics](campaign/metrics.json) · [Aggregate home and clearance audits](campaign/summary.md)

| Condition | Supervisor | Terminal reason for all three seeds | Terminal times (s) | Transitions per run | Final covered cells |
| --- | --- | --- | --- | --- | --- |
| Nominal | Guarded | `complete` | 68.30, 68.30, 68.85 | 2, 2, 2 | 109, 109, 109 |
| Nominal | Unguarded | `complete` | 68.30, 68.30, 68.85 | 2, 2, 2 | 109, 109, 109 |
| Temporary outage | Guarded | `complete` | 75.15, 74.85, 75.05 | 5, 5, 5 | 109, 109, 109 |
| Temporary outage | Unguarded | `no_reachable_goal` | 22.65, 22.65, 48.25 | 4, 4, 8 | 68, 79, 108 |
| Persistent outage | Guarded | `localization_timeout` | 29.85, 29.85, 29.85 | 3, 3, 3 | 49, 49, 49 |
| Persistent outage | Unguarded | `complete` | 107.60, 107.75, 107.40 | 2, 2, 2 | 49, 49, 49 |

## The four changed samples

At 30.80 s in the unguarded temporary-outage run for seed 41, SLAM initialized landmark ID 4. The last accepted reobservation had occurred at 25.40 s. The archived clock restarted at discovery and the repaired clock kept running. At 31.00 s the filter accepted a revisit and an ordinary update in the same packet, resetting the repaired clock. The unguarded mission was exploring throughout this interval. [Recorded observations and age](campaign/temporary_outage__41__unguarded.npz) · [Transition history](campaign/temporary_outage__41__unguarded.json)

| Mission time (s) | 30.80 | 30.85 | 30.90 | 30.95 | 31.00 |
| --- | ---: | ---: | ---: | ---: | ---: |
| Archived age (s) | 0.00 | 0.05 | 0.10 | 0.15 | 0.00 |
| Repaired age (s) | 5.40 | 5.45 | 5.50 | 5.55 | 0.00 |

Across all 18 runs, this was the only discovery-only packet after startup. All runs started their age clock at 0 s. None of the guarded waiting periods in this campaign contained three discovery-only packets. The stopped-rover regression exercises that case directly. [Regression](../../tests/test_localization_recovery.py)

## Verification and reproduction

An elementwise comparison of the 477 arrays in the 18 run logs and three input files found the four age differences above. All 18 metadata files, including plans and goal scores, matched byte for byte. So did the metrics and summary. Of 42 manifest-listed files, 41 had identical SHA-256 hashes. The changed run log has a new hash. The rerun manifest also records schema 2, its recovery rule, the generation time, and the two changed source hashes.

The repaired verifier replayed all 18 schema 2 missions and all 18 archived schema 1 missions under the rule recorded by each manifest. Both checks passed.

To reproduce into a fresh directory and replay both versions from recorded observations and applied commands, run from the repository root with the locked dependencies installed.

```bash
OPENBLAS_NUM_THREADS=1 explorer explore-simulate --config configs/exploration.json --results build/recovery-rerun
OPENBLAS_NUM_THREADS=1 explorer explore-verify --results build/recovery-rerun
OPENBLAS_NUM_THREADS=1 explorer explore-verify --results results/exploration
```
