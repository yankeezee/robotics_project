# Responsive-pedestrian DEVELOPMENT comparison

2 runs /1 pairs, seeds [110]. New scenes and controller configuration; separate from every previous benchmark.

| Family | Planner | Success | Collisions | Timeouts | Margin violations | Time, joint successes(s) | Path, joint successes(m) | Worst gap, all(m) | Robot wait, all(s) | Ped. yield(s) | Ped. delay(s) |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| interactive_oncoming | reactive | 1/1 | 0 | 0 | 1 | 44.992 | 7.990 | 0.185 | 7.488 | 41.600 | 17.380 |
| interactive_oncoming | predictive | 1/1 | 0 | 0 | 1 | 64.448 | 7.131 | 0.138 | 16.832 | 62.208 | 38.930 |

Same initial scene, parameters, robot limits, behavior rules and source are checked within each pair. Pedestrians respond to the robot, so realised positions and paths can differ. The comparison evaluates resulting interactions, not two robots replaying an identical pedestrian script.

Failed runs remain in success/collision/timeout, gap and waiting metrics. Time/path are compared only where both planners succeed. Waiting/delay in a failed trial are truncated by termination; report them with outcomes. Pedestrian summary measures are controller-reported and are not independent human comfort measurements.

No held-out or statistical significance claim is made. The 0.20 m monitor is a project threshold, not a certified safe distance. Grey paired lines connect seeds/initial conditions, not necessarily identical realised encounters.

![Six metrics](analysis/comparison.png)

![Paired metrics](analysis/paired_metrics.png)
