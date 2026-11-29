# Development: shared recovery controller

27 paired cases / 54 Webots runs. Seeds: [30, 31, 32]. This version is separate from the original single-person evaluation and the first failed multi-person suite.

| Family | People | Planner | Success | Collisions | Timeouts | Gap <margin | Median time, both succeed (s) | Median path, both succeed (m) | Worst gap, all (m) | Median waiting, all (s) |
|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|
| crossing | 1 | reactive | 3/3 | 0 | 0 | 0 | 40.320 | 6.946 | 0.400 | 3.712 |
| crossing | 1 | predictive | 3/3 | 0 | 0 | 0 | 40.320 | 6.946 | 0.400 | 3.712 |
| crossing | 2 | reactive | 3/3 | 0 | 0 | 0 | 69.952 | 8.682 | 0.201 | 8.448 |
| crossing | 2 | predictive | 3/3 | 0 | 0 | 0 | 69.952 | 8.682 | 0.201 | 8.448 |
| crossing | 5 | reactive | 3/3 | 0 | 0 | 0 | 61.184 | 7.954 | 0.398 | 12.288 |
| crossing | 5 | predictive | 3/3 | 0 | 0 | 0 | 62.976 | 7.957 | 0.398 | 12.096 |
| oncoming | 1 | reactive | 3/3 | 0 | 0 | 0 | 36.160 | 6.848 | 0.524 | 0.000 |
| oncoming | 1 | predictive | 3/3 | 0 | 0 | 0 | 36.160 | 6.848 | 0.524 | 0.000 |
| oncoming | 2 | reactive | 3/3 | 0 | 0 | 0 | 36.480 | 6.851 | 0.508 | 0.000 |
| oncoming | 2 | predictive | 3/3 | 0 | 0 | 0 | 36.480 | 6.851 | 0.508 | 0.000 |
| oncoming | 5 | reactive | 3/3 | 0 | 0 | 0 | 38.336 | 6.942 | 0.404 | 0.000 |
| oncoming | 5 | predictive | 3/3 | 0 | 0 | 0 | 38.336 | 6.942 | 0.404 | 0.000 |
| stop_turn | 1 | reactive | 3/3 | 0 | 0 | 0 | 45.824 | 7.249 | 0.407 | 4.032 |
| stop_turn | 1 | predictive | 3/3 | 0 | 0 | 0 | 45.824 | 7.249 | 0.407 | 4.032 |
| stop_turn | 2 | reactive | 3/3 | 0 | 0 | 0 | 69.120 | 8.467 | 0.208 | 8.960 |
| stop_turn | 2 | predictive | 3/3 | 0 | 0 | 0 | 69.120 | 8.467 | 0.208 | 8.960 |
| stop_turn | 5 | reactive | 0/3 | 0 | 3 | 0 | n/a | n/a | 0.204 | 16.704 |
| stop_turn | 5 | predictive | 0/3 | 0 | 3 | 0 | n/a | n/a | 0.211 | 42.432 |

All failures remain in outcome, gap and waiting statistics. Failed terminal time is time to failure, not successful travel time. A stopped robot can still be approached by a scripted pedestrian; collision-free results are not a safety guarantee.

Event coverage: 270/270 declared per-run events reached. Inspect `analysis/event_coverage.csv` before interpreting stop/turn performance. Early failures may prevent the intended event from occurring.

Comparison fairness: within each pair the same robot, complete parameters, script, seed, initial state, source and environment are audited. Only the planner pedestrian-motion model differs. Population changes also change positions/timing; count is not isolated as a causal factor.

![Six metrics](analysis/comparison.png)
