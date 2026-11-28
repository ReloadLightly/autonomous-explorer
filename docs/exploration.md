# Milestone 05 · Decision-making and viewpoint exploration

The rover now chooses observation goals online and coordinates SLAM, planning, motion, localization recovery, and return. The policy consumes a belief and accepted-observation timing. Actual state, true landmark coordinates, plant disturbances, and the outage schedule are excluded from its interface.

## Scope

The routing world and candidate observation viewpoints are supplied. Point-landmark positions are initially unknown to SLAM. The exploration measure is a **modelled visibility footprint over the supplied free-space grid**, not a learned occupancy map or a guarantee that an actual sensor observed every covered point. This milestone adds goal decisions and recovery behavior; unknown obstacle occupancy is the next representation to build.

[configs/exploration.json](../configs/exploration.json) inherits the SLAM experiment settings and embeds the resolved configuration in saved evidence. It starts at `(1.5 m,1.0 m)` with zero stored speed and uses a maximum 160 s horizon at 20 Hz. The planner uses a 0.5 m lattice. Candidate viewpoints are static positions, not a prescribed visit order.

Three seeds and three conditions are run with health supervision enabled or disabled, producing 18 physical executions. All modes share pre-generated independent plant, speed-sensor, and feature-sensor noise arrays for a seed. Their resulting trajectories and sensor values can diverge. Nominal behavior matches exactly between supervisor modes until any intervention becomes necessary.

Landmark readings disappear on `[14,22) s` for a temporary outage and `[14,160) s` for persistent loss. Both add a +0.12 rad/s yaw bias on `[14,18) s`. Speed readings continue. These schedules are used by sensor synthesis and plant integration only; neither the mission policy nor SLAM reads them.

## Belief and observation evidence

The existing EKF SLAM starts with its four-state rover prior and no map features. Its current rover mean/covariance, learned landmark means/marginals, and timestamp of the last accepted correction against a mapped landmark form the mission belief. The health clock starts at 0 s, giving the initial prior the configured 2 s grace period. A first sighting augments the joint state with a landmark and its cross-covariances. It preserves the rover mean and its covariance block. Only an accepted SLAM update or revisit refreshes the clock. A zero innovation still qualifies because the filter applied the measurement update.

Replay tests remove true landmark coordinates and outage schedules and replace actual states/disturbances with unrelated values. The reconstructed SLAM states, control requests, coverage history, goals, routes, and transition events remain identical. The supplied obstacle world remains available because routing and projected visibility explicitly depend on it.

## Coverage and goal utility

A 1 m grid samples free points in the supplied static world. When a packet initializes a landmark or corrects a mapped landmark, the mission projects a 3.5 m visibility footprint from its **estimated** position, rejecting sight lines blocked by supplied rectangles. Covered cells are accumulated monotonically. Frames without accepted landmark evidence add no coverage. This is a geometric observation opportunity proxy; it can be biased by pose error and cannot certify sensed occupancy or feature completeness.

For every unvisited reachable candidate, the policy computes:

```text
utility = uncovered visible cells
        + map_uncertainty_weight × visible estimated landmark covariance traces
        − distance_weight × checked route length
```

Estimated landmark visibility uses learned coordinates and the supplied obstacle map. True feature positions and unobserved feature counts do not enter the utility. Candidates are compared deterministically, with lower candidate ID breaking ties. The full utility components and selected ID are saved at each decision. This is greedy selection, not dynamic programming, a POMDP solution, or an optimal information-gain policy.

Exploration ends when model coverage reaches the configured target (92%) or five viewpoints have been completed. The policy then selects the known initial position as its return goal. Reaching a viewpoint requires low estimated speed, so goals are not consumed solely by crossing their position tolerance while moving.

## Checked routes and replanning

The rover position estimate is generally off the planner lattice. A straight connection to the goal is accepted if the entire segment is free in the conservative configuration space. Otherwise, nearby grid nodes are considered in deterministic distance order, with an explicitly checked continuous connector from the estimate. A* finds a route from a reachable connector, and validated shortcuts simplify it. The planner never silently replaces the estimate with a snapped start point.

The configuration-space inflation uses the enclosing rover disk plus a 0.40 m fixed planning margin. Every returned route starts at the logged position estimate, and every segment is continuously tested against inflated obstacles and inward world boundaries. A* is optimal on its selected graph; connector choice, greedy shortcuts, and viewpoint utility do not imply continuous or mission optimality.

Following a large position correction (>0.5 m) or health intervention, the old route is discarded. The rover brakes before obtaining a new checked route from its updated estimate. A goal already selected before the pause is retained unless it has been completed. If no selected/candidate route is reachable from the estimated state, the mission records `no_reachable_goal` at low estimated speed.

## Motion at zero speed

The original flatness controller remains unchanged for the earlier milestones. This mission uses a separate heading/speed waypoint law defined at zero:

```text
heading_error = wrap(bearing_to_waypoint − estimated_heading)
v_target = min(cruise_speed, distance_gain × waypoint_distance)
v_target = 0 if |heading_error| > turn_threshold
acceleration_request = speed_gain × (v_target − estimated_speed)
yaw_request = heading_gain × heading_error
```

At an intermediate or final waypoint within 0.16 m, the rover brakes until absolute estimated speed is at most 0.04 m/s. It then advances the path index, chooses the next goal, or reports completion. Commands are clipped to the original ±0.5 m/s² and ±1.2 rad/s limits and held for RK4 integration.

Braking requests `−speed_gain × estimated_speed` with zero yaw rate. This remains defined through zero and permits small reverse transients caused by estimation/noise; speed is not clamped or reset in the plant. The kinematic model's speed-offset disturbance still affects translation even at stored `v=0`. The motion law is a practical waypoint controller, not a certified trajectory tube, exact stop model, or final-heading parking controller.

## Mission state machine

The policy uses these states:

```mermaid
stateDiagram-v2
    [*] --> exploring
    exploring --> returning: coverage target or goal budget
    returning --> complete: estimated home tolerance and low speed
    exploring --> braking: stale landmarks, uncertainty, or pose correction
    returning --> braking: stale landmarks, uncertainty, or pose correction
    braking --> waiting: estimated speed low before deadline
    braking --> aborted: localization timeout
    waiting --> exploring: fresh recovery evidence, previous mode exploring
    waiting --> returning: fresh recovery evidence, previous mode returning
    waiting --> aborted: localization timeout
    exploring --> aborted: no reachable goal
    returning --> aborted: no reachable goal
```

Health supervision declares stale localization when time since the last mapped-landmark correction exceeds 2 s, or uncertain position when the largest position standard deviation exceeds 0.8 m. It also identifies a nonfinite belief. These are heuristic conditions, not detectors with proven coverage of arbitrary estimation failures. The normal and comparison policies both brake/replan after large pose corrections; the comparison disables the age/covariance supervision.

On intervention, the mission saves its previous exploration/return mode, discards the path, and brakes. Once estimated speed is low, it waits. While waiting, each packet with at least one accepted update or revisit counts once under good health. Discovery-only, empty, rejected-only, skipped-only and speed-only packets contribute zero. An unhealthy tick resets the count. The supervisor resumes the saved mission state when the count reaches three and estimated speed is low. The original intervention sets one deadline 14 s ahead. In both braking and waiting, the first controller tick at or after that deadline produces `localization_timeout` before the supervisor can enter waiting or resume the mission.

In the released runs, intervention occurs at 15.85 s, and persistent loss terminates at 29.85 s. Temporary loss allows recovery after the sensor resumes and sufficient packets arrive, followed by replanning and return. Every transition and reason remains in JSON metadata.

## Discovery during a localization stop

![Packet timeline and supervisor state before and after requiring accepted reobservations](figures/localization-recovery.png)

The regression supplies packets at the sensor boundary of a guarded simulation. At 2.05 s the stopped rover enters `waiting`. At 2.20, 2.40 and 2.60 s it initializes three distinct landmarks. The first adds 20 model coverage cells. At each initialization the four-state rover mean and its 4×4 covariance are identical before and after the packet. On the reviewed code (`14c3be1`), each packet reset the health clock and the third resumed exploration. With the repair, correction age reaches 2.60 s and the rover keeps waiting.

At 2.80 s a mixed packet initializes a fourth landmark and corrects two mapped landmarks, earning one recovery observation. The intervening rejected, speed-only and empty packets add none. The update at 3.60 s brings the count to two. The accepted revisit at 3.80 s brings it to three and restores `exploring`. All four accepted feature corrections have zero innovation. Replay reproduces the live estimates, commands, decisions and transitions using the recorded packets and applied controls. [Measured trace](data/localization-recovery-trace.csv) · [Regression test](../tests/test_localization_recovery.py) · [Figure renderer](../scripts/plot_localization_recovery.py)

The same 18 published missions were rerun with the original seeds and settings. All 58 timed transitions and their reasons, all terminal outcomes and all coverage histories match. The only changed array is `landmark_age_s` in the unguarded temporary outage for seed 41. At 30.80–30.95 s the clock reads 5.40–5.55 s after a first sighting. The archive reads 0.00–0.15 s. Both clocks reset at the next accepted correction at 31.00 s. [Per-run comparison](../results/exploration-recovery/comparison.md)

## Deadline during braking and waiting

![Before and after deadline traces at 17.00 s, and a closer view of braking and accepted corrections around tick 648 at 32.40 s](figures/localization-deadline.png)

The regression calls the actual supervisor at 20 Hz with a stale belief at 3.00 s. Its deadline is 17.00 s. The speed in the figure is an injected **estimate**. The CSV records each command request, including terminal-state probes. Those calls contain no plant motion. [Before/after trace](data/localization-deadline-trace.csv) · [Figure renderer](../scripts/plot_localization_deadline.py) · [Supervisor tests](../tests/test_localization_deadline.py)

| Input at the decision boundary | PR #1 | Deadline repair |
| --- | --- | --- |
| Estimated speed held at +0.20 m/s | Still braking at 18.00 s | Aborts from braking at 17.00 s |
| First low-speed estimate at 17.00 s | Enters waiting at 17.00 s, aborts at 17.05 s | Aborts directly from braking at 17.00 s |
| Low-speed estimate at 4.00 s, then continues waiting | Aborts at 17.00 s | Aborts at 17.00 s |
| Third accepted recovery packet at 16.95 s while stopped and healthy | Resumes returning at 16.95 s | Resumes returning at 16.95 s |
| Same third packet at 17.00 s | Aborts at 17.00 s | Aborts at 17.00 s |

If the controller samples at 16.95 and 17.05 s with no intervening tick, the repaired mission aborts at 17.05 s. Every timeout in these cases records `localization_timeout`.

### Deadline on the simulator clock

The right side of the figure uses the production 20 Hz clock with a 160 s horizon. Intervention begins at tick 368 (nominally 18.40 s). Fourteen seconds spans 280 ticks, so the deadline falls on tick 648. At `c024291`, adding binary floating-point seconds produced `32.400000000000006`, one representable value above the clock’s timestamp of `32.4`.

| Probe on the same clock | Reviewed PR head (`c024291`) | Repaired supervisor |
| --- | --- | --- |
| Estimated speed held at +0.20 m/s | Still braking at 648, aborted at 649 | Aborted at 648 |
| Stopped, mapped-landmark corrections at 640, 644, 648 | Resumed exploring at 648 | Aborted for `localization_timeout` at 648 |
| Stopped, corrections at 636, 640, 644 | Resumed exploring at 644 | Resumed exploring at 644 (32.20 s) |

The paired traces use the same speed estimates, packet times and accepted SLAM corrections. They record supervisor decisions. [Tick-by-tick evidence](data/localization-deadline-grid-trace.csv)

For a grid-aligned intervention and a timeout spanning a whole number of ticks, the supervisor adds the tick counts and reads the timestamp from the configured clock. For an off-grid intervention or fractional-tick timeout, it uses elapsed seconds. In both cases, each arriving tick is compared directly with the stored deadline. Even the representable instant immediately before it remains early. If a controller tick is skipped, the next call at or after the deadline aborts. The 14 s deadlines match the production clock for all 2,921 possible starts whose deadline lies within 160 s. [Clock and irregular-tick tests](../tests/test_localization_deadline.py)

**Motion at abort.** A separate live simulation starts at 3.00 s with zero noise, an initial speed of +0.20 m/s, no landmark packets and a deliberately limited acceleration of 0.005 m/s². It records 280 applied intervals and 281 states through 17.00 s. At the abort, both the estimate and the plant’s stored speed are +0.130 m/s. The rover advanced during the last interval. The simulator ends on the terminal decision, so this run supplies no later stop time, stopping distance or applied braking interval. The supervisor uses only the belief. Replay reconstructs the timed abort and requests from observations and applied commands. [Live simulation and replay tests](../tests/test_deadline_simulation.py)

**Invalid speed.** A second live probe supplies a nonfinite speed reading at 0.05 s. On PR #1, a NaN posterior speed sent a NaN acceleration into integration and produced `nonfinite_plant`. An infinite posterior speed produced an infinite request that clipping converted to a full negative or positive acceleration. With the repair, a NaN, +∞ or −∞ speed estimate aborts either mode with `nonfinite_speed_estimate`. Both return a finite neutral request (zero acceleration and zero yaw rate), since the speed sign is unavailable. The rover never qualifies as stopped. If the speed fault coincides with the deadline, the abort records both the timeout reason and the estimator fault.

The fault probe records one applied interval, ending with actual stored speed +0.175 m/s. The terminal neutral request never reaches the integrator. Its value says nothing about subsequent motion. Unguarded missions still omit age and covariance intervention when the estimate is usable. For replay, a speed-presence mask distinguishes a delivered NaN from an absent reading. Metrics whose estimates are unavailable are saved as JSON `null`.

All 18 standard runs matched PR #1 on all 58 timed transitions, terminal reasons and every coverage mask. All 10 braking episodes reached waiting within 1.05 s, well inside the 14 s limit. All 42 manifest-listed files matched byte for byte. [Per-case comparison and rerun evidence](../results/exploration-deadline/comparison.md)

## Mission decisions versus physical outcomes

The `complete` state is a decision based on estimated home position and speed. The historical home verdict independently checks true final distance ≤0.30 m and absolute terminal stored speed ≤0.05 m/s. An aborted mission does not claim arrival. Positive numerical clearance is another separate property and can hold for a mission that deliberately aborts away from home.

All six supervised nominal/temporary-outage runs meet the historical stored-speed home audit and retain positive interval clearance. They end 0.114–0.167 m from actual home. Their absolute terminal stored speeds are 0.024–0.042 m/s, which meet the evaluation tolerance but are not an exact stationary parking result.

All three supervised persistent-loss runs abort and retain positive clearance; final actual absolute stored speeds are below 0.004 m/s. All three unsupervised persistent-loss runs report `complete` but fail the home audit, ending 2.097–3.979 m away and violating the collision envelope. Their low stored speed does not validate their position estimate.

All three unsupervised temporary-loss runs abort with no reachable plan after pose corrections; seed 41 also has an envelope violation. The other two remain clear despite incomplete missions. None of these outcomes is relabelled as successful arrival.

The interval clearance audit uses actual saved states and the original enclosing-disk travel bound. It is conditioned on numerical integration endpoints and omits a formal global RK4 error enclosure. Three fixed seeds establish reproducibility of the stated experiments, not arbitrary-disturbance robustness. No true-state clearance is fed back into the mission.

## Terminal ground-speed audit

**Six of 18 missions reported completion, ended within 0.30 m of home and were travelling at or below 0.05 m/s immediately before the terminal decision.** They were nominal seeds 7 and 41 in both supervisor modes, and temporary-outage seeds 7 and 19 in guarded mode. Only guarded temporary-outage seed 19 met the speed limit throughout the final 0.05 s. Twelve missions reported completion. Three of those, all unguarded persistent-outage runs, ended outside the home radius. [Full-precision per-run table](../results/terminal-ground-speed/per-run.csv)

![Stored speed magnitude, endpoint ground speed and last-interval peak for 18 runs, with completion, distance and the three home verdicts](figures/terminal-ground-speed.png)

The plant translates at signed forward speed `v + d_forward` along its current heading. The simulator saves N actual states, N−1 applied commands and N−1 held disturbances. A terminal decision at the last state ends the run before another integration step. The final disturbance therefore applies from the penultimate state up to the terminal instant, approached from the left. All three home verdicts require a reported completion and a true terminal distance at or inside the configured radius. The speed limit is inclusive. [Plant equations](../src/autonomous_explorer/model.py) · [Simulation and evaluation](../src/autonomous_explorer/exploration_evidence.py)

| Home criterion | Speed compared with the limit | Passes |
| --- | --- | ---: |
| Historical stored speed | Absolute value of the final stored speed. The CSV retains its sign. | 9/18 |
| Terminal ground speed | `abs(v_end + d_forward)` under the final interval’s held disturbance | 6/18 |
| Whole final interval | Larger of `abs(v_start + d_forward)` and `abs(v_end + d_forward)` | 1/18 |

The CSV and schema 5 metrics call these verdicts `home_audit`, `home_audit_terminal_ground_speed` and `home_audit_final_interval_peak`, respectively.

Holding acceleration constant makes stored speed linear in time. Adding the held forward disturbance preserves linearity, so the maximum magnitude lies at an endpoint, even if motion reverses. Yaw changes the direction of translation while preserving its magnitude. A zero-interval log has no held disturbance from which to measure ground speed. Both measurements are unavailable. The corresponding verdict is unavailable when the other gates pass, and false if completion or distance already fails. The historical stored-speed verdict is still defined. The trace supports no claim about parking after termination.

Nominal seed 19 illustrates the change in both modes. Its terminal stored speed was +0.04228 m/s and the held offset was +0.01987 m/s, putting its terminal ground speed above the limit at 0.06215 m/s. In guarded temporary-outage seed 19 the offset was −0.02028 m/s, opposing the stored speed. Its endpoint and peak ground speeds were 0.00335 and 0.01220 m/s. These measurements use the archived actual states only in evaluation.

### Per-run verdicts

Speeds below are in m/s and distance is in metres. The stored column is signed. Verdicts use the unrounded values in the linked CSV. “None” means the run passed none of the three home criteria.

| Condition | Mode | Seed | Reported complete | Home distance | Stored | Endpoint | Peak | Home criteria passed |
| --- | --- | ---: | :---: | ---: | ---: | ---: | ---: | --- |
| Nominal | Guarded | 7 | Yes | 0.114 | +0.04073 | 0.04626 | 0.05499 | Stored, endpoint |
| Nominal | Guarded | 19 | Yes | 0.121 | +0.04228 | 0.06215 | 0.07111 | Stored |
| Nominal | Guarded | 41 | Yes | 0.133 | +0.03816 | 0.04971 | 0.05866 | Stored, endpoint |
| Nominal | Unguarded | 7 | Yes | 0.114 | +0.04073 | 0.04626 | 0.05499 | Stored, endpoint |
| Nominal | Unguarded | 19 | Yes | 0.121 | +0.04228 | 0.06215 | 0.07111 | Stored |
| Nominal | Unguarded | 41 | Yes | 0.133 | +0.03816 | 0.04971 | 0.05866 | Stored, endpoint |
| Temporary outage | Guarded | 7 | Yes | 0.150 | +0.03312 | 0.04387 | 0.05194 | Stored, endpoint |
| Temporary outage | Guarded | 19 | Yes | 0.156 | +0.02364 | 0.00335 | 0.01220 | Stored, endpoint, interval |
| Temporary outage | Guarded | 41 | Yes | 0.167 | +0.03404 | 0.05814 | 0.06672 | Stored |
| Temporary outage | Unguarded | 7 | No | 9.062 | +0.00575 | 0.08449 | 0.08513 | None |
| Temporary outage | Unguarded | 19 | No | 9.086 | -0.00042 | 0.04318 | 0.04358 | None |
| Temporary outage | Unguarded | 41 | No | 4.983 | -0.00208 | 0.01773 | 0.01816 | None |
| Persistent outage | Guarded | 7 | No | 7.192 | -0.00151 | 0.01937 | 0.01937 | None |
| Persistent outage | Guarded | 19 | No | 7.286 | -0.00313 | 0.00452 | 0.00452 | None |
| Persistent outage | Guarded | 41 | No | 7.344 | -0.00347 | 0.02027 | 0.02027 | None |
| Persistent outage | Unguarded | 7 | Yes | 2.097 | +0.02222 | 0.01766 | 0.02588 | None |
| Persistent outage | Unguarded | 19 | Yes | 3.979 | +0.03746 | 0.01454 | 0.02311 | None |
| Persistent outage | Unguarded | 41 | Yes | 3.112 | +0.03799 | 0.10659 | 0.11584 | None |


### Reproduce the speed audit

From the repository root with the locked environment installed, regenerate the CSV from the saved trajectories, then render the figure from that CSV.

```bash
.venv/bin/explorer explore-audit-home --results results/exploration-deadline/grid-clock/campaign > results/terminal-ground-speed/per-run.csv
.venv/bin/python scripts/plot_terminal_ground_speed.py
```

The export verifies the archive’s SHA-256 file hashes before calculating the verdicts. The [schema 4 manifest](../results/exploration-deadline/grid-clock/campaign/manifest.json) has SHA-256 `92011fa10c89de928a0af5a64ff5baba7c3b8ecdf804ee367657bb40e89ac663`. New schema 5 exploration runs include all three verdicts in `metrics.json` and `summary.md`. Schemas 1–4 retain their original verification rules. [Figure renderer](../scripts/plot_terminal_ground_speed.py) · [Verification record](exploration-verification.md)

## Evidence and replay

`explorer explore-reproduce` saves a fresh result set and gallery. `explore-simulate` omits rendering. `explore-render` verifies the saved evidence, replays the estimation/decision equations, and renders without a new plant or sensor run. `explore-verify` checks hashes, summary, metrics, actual clearance, SLAM posterior histories, goal scores, paths, transitions, requested controls, and controller-state provenance.

The original [schema 1 archive](../results/exploration/) replays with its original health rule, which counts a first sighting. The [repair campaign](../results/exploration-recovery/campaign/) uses schema 2, which refreshes health only on an accepted correction. Both archives replay their original waiting-only deadline check. The [schema 3 campaign](../results/exploration-deadline/campaign/) applies the deadline in both braking and waiting. The [schema 4 campaign](../results/exploration-deadline/grid-clock/campaign/) uses the configured grid for aligned deadlines. Schemas 1–3 retain their original floating-point deadline arithmetic in replay. [Comparison with the reviewed PR head](../results/exploration-deadline/grid-clock/comparison.md)

Each run contains N actual/estimated/controller states and N−1 commands and disturbances. Full joint snapshots follow the SLAM evidence convention. Additional arrays record supervisor state codes, selected goal IDs, monotone coverage masks, cell coordinates, landmark health age, and pose-correction size. Metadata stores the terminal reason, horizon, goal/plan counts, transition events, path coordinates, and every candidate utility. Logs end at actual terminal decisions; shorter animation panels hold their last recorded sample with an explicit annotation.

The previous four milestones' evidence is preserved. The next milestone requires an occupancy sensor/model and mapping representation so decisions can depend on newly learned obstacle/free-space evidence instead of the supplied world. Precise stationary final-pose regulation remains a separate task.
