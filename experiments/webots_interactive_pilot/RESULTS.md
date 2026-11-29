# Responsive-pedestrian DEVELOPMENT comparison

8 runs /4 pairs, seeds [110]. New scenes and controller configuration; separate from every previous benchmark.

| Family | Planner | Success | Collisions | Timeouts | Margin violations | Time, joint successes(s) | Path, joint successes(m) | Worst gap, all(m) | Robot wait, all(s) | Ped. yield(s) | Ped. delay(s) |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| interactive_crossing | reactive | 1/1 | 0 | 0 | 1 | 51.264 | 6.789 | 0.149 | 17.536 | 57.920 | 29.025 |
| interactive_crossing | predictive | 1/1 | 0 | 0 | 1 | 51.584 | 6.828 | 0.098 | 17.216 | 51.200 | 23.044 |
| interactive_negotiation | reactive | 0/1 | 1 | 0 | 1 | n/a | n/a | -0.008 | 0.896 | 10.944 | 3.361 |
| interactive_negotiation | predictive | 0/1 | 0 | 1 | 0 | n/a | n/a | 0.224 | 24.384 | 90.432 | 35.140 |
| interactive_oncoming | reactive | 1/1 | 0 | 0 | 1 | n/a | n/a | 0.164 | 16.576 | 46.272 | 20.157 |
| interactive_oncoming | predictive | 0/1 | 0 | 1 | 1 | n/a | n/a | 0.171 | 61.888 | 75.072 | 68.494 |
| interactive_stop_turn | reactive | 0/1 | 0 | 1 | 1 | n/a | n/a | 0.167 | 25.664 | 81.216 | 41.370 |
| interactive_stop_turn | predictive | 1/1 | 0 | 0 | 0 | n/a | n/a | 0.268 | 7.040 | 57.792 | 20.305 |

Same initial scene, parameters, robot limits, behavior rules and source are checked within each pair. Pedestrians respond to the robot, so realised positions and paths can differ. The comparison evaluates resulting interactions, not two robots replaying an identical pedestrian script.

Failed runs remain in success/collision/timeout, gap and waiting metrics. Time/path are compared only where both planners succeed. Waiting/delay in a failed trial are truncated by termination; report them with outcomes. Pedestrian summary measures are controller-reported and are not independent human comfort measurements.

No held-out or statistical significance claim is made. The 0.20 m monitor is a project threshold, not a certified safe distance. Grey paired lines connect seeds/initial conditions, not necessarily identical realised encounters.

![Six metrics](analysis/comparison.png)

![Paired metrics](analysis/paired_metrics.png)
