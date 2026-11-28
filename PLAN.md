# Project continuation and delivery

This document records the published project state. Each localization repair below includes a fresh run of the 18 exploration cases. Read the linked evidence and current code before continuing.

## Published milestone status

Implementation snapshot: milestone 05 at 2b4fba64f88c180c2f4c44ac1a502250a9fcf0da on 2026-10-25. Subsequent documentation updates preserve these results and improve gallery access.

| Milestone | Published status | Evidence |
| --- | --- | --- |
| 01: Trajectory tracking | Reported complete | [MILESTONE_01.md](MILESTONE_01.md), [results](results/milestone/) |
| 02: Obstacle-aware navigation | Reported complete | [MILESTONE_02.md](MILESTONE_02.md), [results](results/navigation/) |
| 03: Sensing and localization | Reported complete | [MILESTONE_03.md](MILESTONE_03.md), [results](results/localization/) |
| 04: Landmark mapping and SLAM | Reported complete | [MILESTONE_04.md](MILESTONE_04.md), [results](results/slam/) |
| 05: Decision-making and viewpoint exploration | Reported complete | [Protocol](docs/exploration.md), [verification](docs/exploration-verification.md), [results](results/exploration/) |
| 06: Unknown-space occupancy mapping and frontier exploration | Next scientific step | Scope below |
| Later: Precise goal regulation | Planned in current README | Stationary parking and final-pose regulation |
| Later: Learning-based decision-making | Provisional | Select a specific Chapter 18 extension after the classical exploration system is established |

## Current implementation boundary

The current mission selects among supplied candidate observation viewpoints and uses a supplied static obstacle map. Landmark positions are learned by SLAM. The project does not yet demonstrate unknown-space occupancy reconstruction or frontier discovery. Its mission and safety claims must retain the qualifications in the current README.

## Cumulative visual gallery

The [complete visual gallery](GALLERY.md) now collects all 43 figures and seven animations, including SVG versions and 21 retained animation review frames. The README links to it prominently and displays all seven animations across the current milestone and visual history. Append future milestones while preserving earlier gallery sections and previews.

The gallery navigation update was checked on 2026-10-25: all links and section anchors resolve, all 89 referenced media assets are tracked and reachable, and all 52 media files from the earlier navigation-era commit remain unchanged. The five existing curated-gallery/provenance checks passed. This documentation check did not rerun simulation campaigns. At that audit, milestone 06 was the planned next step.

The [2026-10-26 progress audit](docs/progress-audit.md) adds a README record of every completed step and direct links to all 40 figures and seven animations. All 89 media assets and 210 manifest-listed evidence files passed checksum/tracking checks, all PNGs and GIF frames decoded, all five saved-evidence verifiers passed, and the complete 113-test suite passed. Retained independent reproduction outputs match release evidence; no new simulation campaign was run. `python scripts/audit_progress.py` now checks documentation/anchor integrity and complete visual coverage. The old local CI branch and ignored development directories contain no additional completed implementation awaiting publication.

## Localization recovery repair

The stopped-rover regression failed on `14c3be1` when the third new landmark restored exploration at 2.60 s. Discovery now contributes to coverage while the correction clock keeps aging. In the same packet sequence the rover resumes at 3.80 s, on its third accepted reobservation packet. The 18-case rerun reproduced all terminal outcomes, timed transitions and coverage histories. Four correction-age samples changed in the unguarded temporary outage for seed 41. Both evidence schemas verify under the health rule used to produce each archive. [Diagnostic and trace](docs/exploration.md#discovery-during-a-localization-stop) · [Rerun and comparison](results/exploration-recovery/comparison.md)

## Localization deadline repair

A single intervention deadline governs braking and waiting. The held-speed regression now aborts at 17.00 s. A third accepted correction at 16.95 s resumes the saved mission state, while the same correction at 17.00 s meets the deadline and aborts. Both supervisor modes explicitly abort on a nonfinite speed estimate and return a finite neutral request. A live limited-braking run ended at the timeout with +0.130 m/s estimated and actual stored speed. All 18 standard missions matched PR #1 on terminal outcomes, transitions and coverage. [Diagnostic and measured trace](docs/exploration.md#deadline-during-braking-and-waiting) · [Rerun and comparison](results/exploration-deadline/comparison.md)

The simulator-clock regression exposed a one-tick delay at the reviewed PR head `c024291`. Following intervention at tick 368, the rover now aborts at tick 648 while braking or while waiting for its third accepted correction. A third correction one sensor period earlier still restores exploration. All 18 standard missions match the reviewed head on terminal reasons, transitions and coverage. [Clock-boundary evidence](docs/exploration.md#deadline-on-the-simulator-clock) · [Comparison](results/exploration-deadline/grid-clock/comparison.md)

## Terminal ground-speed audit

The schema 4 archive supplied all 18 trajectories. Twelve reported completion and nine of those ended within the 0.30 m home radius. The home verdict passed nine missions using stored speed, six using terminal ground speed, and one using peak ground speed over the final interval. The endpoint passes were nominal seeds 7 and 41 in both modes and guarded temporary-outage seeds 7 and 19. Only guarded temporary-outage seed 19 passed the whole-interval criterion. Schema 5 includes the measurements and verdicts in the normal evaluation. [Diagnostic and per-run verdicts](docs/exploration.md#terminal-ground-speed-audit) · [Audit table](results/terminal-ground-speed/per-run.csv)

## Next scientific step · Milestone 06

Implement unknown-space occupancy mapping and frontier exploration. Begin by specifying the obstacle sensor model, the free/occupied/unknown map and the protocol for comparing frontier choices under pose uncertainty.

Before implementing, inspect the current sensing, landmark estimation, planning, mission, evidence, and rendering interfaces. Consult the book's relevant sensor, mapping, planning, and decision-making sections and primary sources for any added occupancy/frontier method. Write the concrete assumptions and comparison protocol before running experiments.

The milestone should connect range measurements to an evolving free/occupied/unknown representation, select exploration goals from that representation, and retain return-home behavior. Keep hidden ground-truth geometry outside the robot's decision interfaces and use it only for simulation and evaluation. Specify how pose uncertainty affects mapping and planning.

Completion requires a runnable integrated mission, saved sensor/decision evidence, replayable comparisons, appropriate checks of geometry and information access, actual-world versus robot-map visualizations, an updated walkthrough, and a verified GitHub push. Retain unsuccessful missions and state the limits of any collision or completion claims.

Later design choices remain provisional until this milestone's evidence exists; do not silently add unrelated training objectives.

## Delivery and operational status

- [x] Root AGENTS.md records the standing expectations for verified progress pushes, accurate GitHub About metadata, visual evidence, and continuity.
- [x] This continuation file reflects the already published milestones.
- [x] GitHub About description and all nine capability topics updated and verified on 2026-10-26 using authenticated GitHub CLI reads after the metadata update. The previous metadata blocker is resolved; see the [audit record](docs/progress-audit.md).
- [x] Every completed milestone has a README step/evidence record and complete cumulative-gallery coverage, with a reusable documentation/media audit.
- [ ] Optional GitHub Actions workflow activation. The complete template remains in `docs/checks-workflow.yml`; the original token lacked workflow scope. Local verification is complete and no remote CI success is claimed.

For every completed task, update the relevant milestone, evidence links, blockers, and next step, then follow AGENTS.md's publication and verification instructions.
