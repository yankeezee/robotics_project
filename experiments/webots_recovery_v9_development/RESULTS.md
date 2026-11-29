# Development: shared recovery controller

27 paired cases / 54 Webots runs. Seeds: [30, 31, 32]. This version is separate from the original single-person evaluation and the first failed multi-person suite.

| Family | People | Planner | Success | Collisions | Timeouts | Gap <margin | Median time, both succeed (s) | Median path, both succeed (m) | Worst gap, all (m) | Median waiting, all (s) |
|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|
| crossing | 1 | reactive | 3/3 | 0 | 0 | 0 | 33.216 | 5.754 | 0.400 | 3.712 |
| crossing | 1 | predictive | 3/3 | 0 | 0 | 0 | 33.216 | 5.754 | 0.400 | 3.712 |
| crossing | 2 | reactive | 3/3 | 0 | 0 | 0 | 37.376 | 5.761 | 0.403 | 7.872 |
| crossing | 2 | predictive | 3/3 | 0 | 0 | 0 | 37.376 | 5.761 | 0.403 | 7.872 |
| crossing | 5 | reactive | 3/3 | 0 | 0 | 0 | 47.168 | 6.286 | 0.398 | 11.840 |
| crossing | 5 | predictive | 3/3 | 0 | 0 | 0 | 47.168 | 6.286 | 0.398 | 11.840 |
| oncoming | 1 | reactive | 3/3 | 0 | 0 | 0 | 36.160 | 6.848 | 0.524 | 0.000 |
| oncoming | 1 | predictive | 3/3 | 0 | 0 | 0 | 36.160 | 6.848 | 0.524 | 0.000 |
| oncoming | 2 | reactive | 3/3 | 0 | 0 | 0 | 36.480 | 6.850 | 0.508 | 0.000 |
| oncoming | 2 | predictive | 3/3 | 0 | 0 | 0 | 36.480 | 6.850 | 0.508 | 0.000 |
| oncoming | 5 | reactive | 3/3 | 0 | 0 | 0 | 35.712 | 6.863 | 0.335 | 0.000 |
| oncoming | 5 | predictive | 3/3 | 0 | 0 | 0 | 35.712 | 6.863 | 0.335 | 0.000 |
| stop_turn | 1 | reactive | 3/3 | 0 | 0 | 0 | 41.024 | 6.976 | 0.336 | 4.032 |
| stop_turn | 1 | predictive | 3/3 | 0 | 0 | 0 | 41.024 | 6.976 | 0.336 | 4.032 |
| stop_turn | 2 | reactive | 3/3 | 0 | 0 | 0 | 41.664 | 5.862 | 0.409 | 8.512 |
| stop_turn | 2 | predictive | 3/3 | 0 | 0 | 0 | 41.664 | 5.862 | 0.409 | 8.512 |
| stop_turn | 5 | reactive | 3/3 | 0 | 0 | 0 | 52.992 | 6.355 | 0.410 | 12.416 |
| stop_turn | 5 | predictive | 3/3 | 0 | 0 | 0 | 52.992 | 6.355 | 0.410 | 12.416 |

All failures remain in outcome, gap and waiting statistics. Failed terminal time is time to failure, not successful travel time. A stopped robot can still be approached by a scripted pedestrian; collision-free results are not a safety guarantee.

Event coverage: 270/270 declared per-run events reached. Inspect `analysis/event_coverage.csv` before interpreting stop/turn performance. Early failures may prevent the intended event from occurring.

Comparison fairness: within each pair the same robot, complete parameters, script, seed, initial state, source and environment are audited. Only the planner pedestrian-motion model differs. Population changes also change positions/timing; count is not isolated as a causal factor.

![Six metrics](analysis/comparison.png)
