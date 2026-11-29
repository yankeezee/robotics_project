# Multi-pedestrian development supplement

29 November 2026. This supplement describes a separate development stress suite, not an extension of the report's prospective 120-run sample. The frozen one-pedestrian results and report PDF are unchanged.

## Scope and exact outcomes

One development seed (30) was run for each of three families with two or five pedestrians, under both planners: six paired cases and 12 fresh Webots runs. All six two-person runs reached the goal; all six five-person runs ended in a recorded geometric collision. There were no timeouts. Four of the six successful two-person runs entered the 0.20 m clearance margin, so success must not be described as certified safe or as maintaining that margin.

| Family | People | Planner | Outcome | Terminal time (s) | Path until termination (m) | Minimum gap (m) | Waiting (s) | Gap <0.20 m |
|---|---:|---|---|---:|---:|---:|---:|---|
| crossing | 2 | reactive | success | 62.016 | 5.774 | 0.129 | 1.792 | yes |
| crossing | 2 | predictive | success | 62.272 | 5.775 | 0.167 | 2.496 | yes |
| crossing | 5 | reactive | collision | 12.416 | 0.793 | -0.011 | 0.640 | yes |
| crossing | 5 | predictive | collision | 12.416 | 0.775 | -0.020 | 1.088 | yes |
| oncoming | 2 | reactive | success | 40.192 | 6.031 | 0.260 | 1.856 | no |
| oncoming | 2 | predictive | success | 41.152 | 6.035 | 0.242 | 3.776 | no |
| oncoming | 5 | reactive | collision | 3.776 | 0.314 | -0.019 | 0.768 | yes |
| oncoming | 5 | predictive | collision | 3.840 | 0.225 | -0.013 | 2.112 | yes |
| stop/turn | 2 | reactive | success | 66.816 | 5.805 | 0.138 | 3.136 | yes |
| stop/turn | 2 | predictive | success | 67.392 | 5.805 | 0.176 | 3.840 | yes |
| stop/turn | 5 | reactive | collision | 12.416 | 0.793 | -0.011 | 0.640 | yes |
| stop/turn | 5 | predictive | collision | 12.416 | 0.775 | -0.020 | 1.088 | yes |

For failures, terminal time is time to collision, not time to reach the goal. The shorter path and time in failed five-person runs are not efficiency gains. Only two-person pairs have jointly successful travel times; predictive-minus-reactive differences for crossing, oncoming and stop/turn are +0.256 s, +0.960 s and +0.576 s, respectively. With only one seed per cell these are case observations, not population estimates or statistical evidence.

## What the failed trials actually cover

Both five-person stop/turn runs terminated at 12.416 s before any pedestrian stop, turn or clearing event was reached: every corresponding `events_reached` flag is false. They therefore do not test prediction after an abrupt stop or turn. In both five-person crossing runs, only pedestrian 0 had begun crossing; no crossing had finished and the other four pedestrians had not started. Five-person oncoming runs terminated before the pedestrian caravan finished. The observed failures expose a limitation in crowded approaches; the logs do not by themselves isolate its cause.

The script validator checks pedestrian-pedestrian spacing, full path containment, speed bounds and lack of initial robot overlap. It does not check whether a moving robot has a feasible passing route or can avoid a pedestrian who continues toward it. Passing these checks is not an avoidance guarantee. Also, increasing the population changes the initial positions and longitudinal stations, so the two-versus-five comparison is not a pure count-only ablation.

## Comparison fairness and provenance

The six pair audits report identical scenario definitions, parameters, source snapshots and execution environment, with an exact zero difference in initial physical state. Both modes retain the original TurtleBot3, observation interface, control limits, scoring, shared guidance and braking. Their rollout pedestrian model remains the sole planner difference. Paths are deterministic open-loop scripts that never react to the robot; neither planner receives the future script. All 12 raw trial metric audits passed.

A reporting-only failure occurred after the Webots tasks completed: progress serialization duplicated a `planner` keyword. The original raw artifacts and execution runner were retained. A corrected analyze-only path audited and summarized those completed artifacts without rerunning the simulations or changing their outcomes. See `reporting_recovery.json`, `runner_at_execution.py`, `runner_after_reporting_fix.py` and `frozen_source.zip`. The exception must not be confused with, or used to hide, the genuine six navigation collisions.

Artifacts are under `experiments/webots_multi_development_2026-11-29/`: `protocol.json`, `parameters.json`, `cases.json`, `script_validation.json`, `summary.csv`, `integrity_audit.json`, `raw_logs.zip`, `artifact_manifest.json` and `comparison.png`. The original frozen evaluation remains under `experiments/webots_paired_2026-11-24/`.

## Iteration and next version

These failures should remain in the version history. The current supplement reports the first multi-person execution snapshot, not a repaired or newly validated controller. Diagnosis should inspect the first unsafe encounter, available passing space, shared guidance targets, rejected candidates and braking commands for both modes. Any proposed controller or scenario change must receive a new version and separate output directory; a successful rerun must not overwrite this suite.

Debugging may reuse development seed30. If controller changes are needed, apply shared changes identically to both planner variants, retain the sole pedestrian-model difference, and rerun all six development pairs including the failing cases. Record failures and timeouts as outcomes. Keep seeds6000-6019 out of tuning. A performance claim for the expanded system requires a new code/configuration freeze and unused reserved seeds, with adequate repetitions across all scenario families. No repaired version, held-out result or causal ablation is claimed in this supplement.
