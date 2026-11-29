# Development: shared recovery controller

6 paired cases / 12 Webots runs. Seeds: [30]. This version is separate from the original single-person evaluation and the first failed multi-person suite.

| Family | People | Planner | Success | Collisions | Timeouts | Gap <margin | Median time, both succeed (s) | Median path, both succeed (m) | Worst gap, all (m) | Median waiting, all (s) |
|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|
| crossing | 2 | reactive | 1/1 | 0 | 0 | 1 | 40.320 | 6.424 | 0.031 | 1.792 |
| crossing | 2 | predictive | 1/1 | 0 | 0 | 1 | 40.320 | 6.402 | 0.167 | 2.496 |
| crossing | 5 | reactive | 0/1 | 1 | 0 | 1 | n/a | n/a | -0.014 | 0.128 |
| crossing | 5 | predictive | 0/1 | 1 | 0 | 1 | n/a | n/a | -0.008 | 1.088 |
| oncoming | 2 | reactive | 1/1 | 0 | 0 | 0 | 31.936 | 6.166 | 0.363 | 0.000 |
| oncoming | 2 | predictive | 1/1 | 0 | 0 | 0 | 31.936 | 6.166 | 0.363 | 0.000 |
| oncoming | 5 | reactive | 1/1 | 0 | 0 | 0 | n/a | n/a | 0.298 | 0.000 |
| oncoming | 5 | predictive | 0/1 | 1 | 0 | 1 | n/a | n/a | -0.001 | 2.240 |
| stop_turn | 2 | reactive | 1/1 | 0 | 0 | 1 | 41.408 | 6.101 | 0.046 | 3.136 |
| stop_turn | 2 | predictive | 1/1 | 0 | 0 | 1 | 41.536 | 6.085 | 0.176 | 3.840 |
| stop_turn | 5 | reactive | 0/1 | 1 | 0 | 1 | n/a | n/a | -0.006 | 0.256 |
| stop_turn | 5 | predictive | 0/1 | 1 | 0 | 1 | n/a | n/a | -0.012 | 2.112 |

All failures remain in outcome, gap and waiting statistics. Failed terminal time is time to failure, not successful travel time. A stopped robot can still be approached by a scripted pedestrian; collision-free results are not a safety guarantee.

Event coverage: 41/84 declared per-run events reached. Inspect `analysis/event_coverage.csv` before interpreting stop/turn performance. Early failures may prevent the intended event from occurring.

Comparison fairness: within each pair the same robot, complete parameters, script, seed, initial state, source and environment are audited. Only the planner pedestrian-motion model differs. Population changes also change positions/timing; count is not isolated as a causal factor.

![Six metrics](analysis/comparison.png)
