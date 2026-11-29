# Development: shared recovery controller

6 paired cases / 12 Webots runs. Seeds: [30]. This version is separate from the original single-person evaluation and the first failed multi-person suite.

| Family | People | Planner | Success | Collisions | Timeouts | Gap <margin | Median time, both succeed (s) | Median path, both succeed (m) | Worst gap, all (m) | Median waiting, all (s) |
|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|
| crossing | 2 | reactive | 1/1 | 0 | 0 | 0 | 37.632 | 5.812 | 0.404 | 7.040 |
| crossing | 2 | predictive | 1/1 | 0 | 0 | 0 | 37.632 | 5.812 | 0.404 | 7.040 |
| crossing | 5 | reactive | 1/1 | 0 | 0 | 0 | 46.848 | 6.168 | 0.394 | 11.264 |
| crossing | 5 | predictive | 1/1 | 0 | 0 | 0 | 46.912 | 6.181 | 0.394 | 11.264 |
| oncoming | 2 | reactive | 1/1 | 0 | 0 | 0 | 32.896 | 6.198 | 0.358 | 0.000 |
| oncoming | 2 | predictive | 1/1 | 0 | 0 | 0 | 32.896 | 6.198 | 0.358 | 0.000 |
| oncoming | 5 | reactive | 0/1 | 0 | 1 | 0 | n/a | n/a | 0.244 | 114.816 |
| oncoming | 5 | predictive | 0/1 | 1 | 0 | 1 | n/a | n/a | -0.004 | 4.224 |
| stop_turn | 2 | reactive | 1/1 | 0 | 0 | 0 | 41.216 | 5.832 | 0.410 | 7.744 |
| stop_turn | 2 | predictive | 1/1 | 0 | 0 | 0 | 41.216 | 5.832 | 0.410 | 7.744 |
| stop_turn | 5 | reactive | 1/1 | 0 | 0 | 0 | 52.224 | 6.163 | 0.400 | 11.968 |
| stop_turn | 5 | predictive | 1/1 | 0 | 0 | 0 | 52.224 | 6.163 | 0.400 | 11.968 |

All failures remain in outcome, gap and waiting statistics. Failed terminal time is time to failure, not successful travel time. A stopped robot can still be approached by a scripted pedestrian; collision-free results are not a safety guarantee.

Event coverage: 79/84 declared per-run events reached. Inspect `analysis/event_coverage.csv` before interpreting stop/turn performance. Early failures may prevent the intended event from occurring.

Comparison fairness: within each pair the same robot, complete parameters, script, seed, initial state, source and environment are audited. Only the planner pedestrian-motion model differs. Population changes also change positions/timing; count is not isolated as a causal factor.

![Six metrics](analysis/comparison.png)
