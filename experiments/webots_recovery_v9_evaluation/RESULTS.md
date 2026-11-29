# Prospective evaluation: shared recovery controller

15 paired cases / 30 Webots runs. Seeds: [8000, 8001, 8002, 8003, 8004]. This version is separate from the original single-person evaluation and the first failed multi-person suite.

| Family | People | Planner | Success | Collisions | Timeouts | Gap <margin | Median time, both succeed (s) | Median path, both succeed (m) | Worst gap, all (m) | Median waiting, all (s) |
|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|
| crossing | 5 | reactive | 5/5 | 0 | 0 | 0 | 47.232 | 6.205 | 0.391 | 12.352 |
| crossing | 5 | predictive | 5/5 | 0 | 0 | 0 | 47.232 | 6.205 | 0.391 | 12.352 |
| oncoming | 5 | reactive | 5/5 | 0 | 0 | 0 | 35.712 | 6.863 | 0.336 | 0.000 |
| oncoming | 5 | predictive | 5/5 | 0 | 0 | 0 | 35.712 | 6.863 | 0.336 | 0.000 |
| stop_turn | 5 | reactive | 5/5 | 0 | 0 | 0 | 53.056 | 6.294 | 0.406 | 13.056 |
| stop_turn | 5 | predictive | 5/5 | 0 | 0 | 0 | 53.056 | 6.293 | 0.406 | 13.056 |

All failures remain in outcome, gap and waiting statistics. Failed terminal time is time to failure, not successful travel time. A stopped robot can still be approached by a scripted pedestrian; collision-free results are not a safety guarantee.

Event coverage: 300/300 declared per-run events reached. Inspect `analysis/event_coverage.csv` before interpreting stop/turn performance. Early failures may prevent the intended event from occurring.

Comparison fairness: within each pair the same robot, complete parameters, script, seed, initial state, source and environment are audited. Only the planner pedestrian-motion model differs. Population changes also change positions/timing; count is not isolated as a causal factor.

![Six metrics](analysis/comparison.png)
