# Multi-pedestrian Webots development verification

This is a development smoke suite, not a held-out estimate of planner performance. It remains separate from the original 120-run evaluation.

| Scenario | Planner | Outcome | Time (s) | Path (m) | Min gap (m) | Waiting (s) | Gap <0.20m |
|---|---|---|---:|---:|---:|---:|---|
| multi_crossing_2 | reactive | success | 62.016 | 5.774 | 0.129 | 1.792 | True |
| multi_crossing_2 | predictive | success | 62.272 | 5.775 | 0.167 | 2.496 | True |
| multi_crossing_5 | reactive | collision | 12.416 | 0.793 | -0.011 | 0.640 | True |
| multi_crossing_5 | predictive | collision | 12.416 | 0.775 | -0.020 | 1.088 | True |
| multi_oncoming_2 | reactive | success | 40.192 | 6.031 | 0.260 | 1.856 | False |
| multi_oncoming_2 | predictive | success | 41.152 | 6.035 | 0.242 | 3.776 | False |
| multi_oncoming_5 | reactive | collision | 3.776 | 0.314 | -0.019 | 0.768 | True |
| multi_oncoming_5 | predictive | collision | 3.840 | 0.225 | -0.013 | 2.112 | True |
| multi_stop_turn_2 | reactive | success | 66.816 | 5.805 | 0.138 | 3.136 | True |
| multi_stop_turn_2 | predictive | success | 67.392 | 5.805 | 0.176 | 3.840 | True |
| multi_stop_turn_5 | reactive | collision | 12.416 | 0.793 | -0.011 | 0.640 | True |
| multi_stop_turn_5 | predictive | collision | 12.416 | 0.775 | -0.020 | 1.088 | True |

Elapsed time and path above include failed runs through their termination; shorter collision runs are not efficient journeys. See `event_coverage.json`: an early collision can prevent later scripted events, so it is not evidence about those later behaviors.

Scripts are deterministic open-loop motion: crossing at separate stations; oncoming caravan with preserved separation; stop/turn followed by clearing back to the starting side. People never react to the robot.

`script_validation.json` checks complete piecewise trajectories for pedestrian-pedestrian clearance, wall containment, speed and non-overlap with the initial robot. It does not certify robot avoidance.

Completed 12/12 trials, 6 audited pairs; infrastructure errors: 0.

Both planners retain identical parameters, robot, control limits and pedestrian scripts. Runtime snapshots and raw logs are in `raw_logs.zip`; parameters, seed, scene definitions and source hashes are adjacent.

![Development comparison](comparison.png)

Do not combine these observations with the report benchmark or tune on seeds6000РІР‚вЂњ6019. Future evaluation needs a new code freeze and unused reserved seeds.
