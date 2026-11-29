# Development: shared recovery controller

1 paired cases / 2 Webots runs. Seeds: [30]. This version is separate from the original single-person evaluation and the first failed multi-person suite.

| Family | People | Planner | Success | Collisions | Timeouts | Gap <margin | Median time, both succeed (s) | Median path, both succeed (m) | Worst gap, all (m) | Median waiting, all (s) |
|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|
| stop_turn | 5 | reactive | 1/1 | 0 | 0 | 0 | 52.480 | 6.316 | 0.417 | 12.160 |
| stop_turn | 5 | predictive | 1/1 | 0 | 0 | 0 | 52.480 | 6.316 | 0.417 | 12.160 |

All failures remain in outcome, gap and waiting statistics. Failed terminal time is time to failure, not successful travel time. A stopped robot can still be approached by a scripted pedestrian; collision-free results are not a safety guarantee.

Event coverage: 30/30 declared per-run events reached. Inspect `analysis/event_coverage.csv` before interpreting stop/turn performance. Early failures may prevent the intended event from occurring.

Comparison fairness: within each pair the same robot, complete parameters, script, seed, initial state, source and environment are audited. Only the planner pedestrian-motion model differs. Population changes also change positions/timing; count is not isolated as a causal factor.

![Six metrics](analysis/comparison.png)
