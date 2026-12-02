# Forecast-triggered and trajectory-ranked passing

The original broad rule looked for a side target when any track was within 4 m ahead and a mapped constriction lay within 3 m. It applied the pedestrian forecast only to the candidate endpoints. The earlier conflict arm could avoid the broad trigger but waited until both continuing and braking looked unsafe. That left too little time to move aside in the oncoming trials.

The new policy checks nearby lidar tracks out to 4 m. It compares continuing toward the current waypoint and braking over six seconds. It considers a side target when the predicted continuation loses its 0.30 m reserve, a person is already within the 0.20 m study gap, or longitudinal closing motion predicts a meeting at a mapped constriction within the maneuver horizon. If a non-oncoming conflict can be cleared by braking, the rover yields by braking. The constriction condition uses closing along the corridor and can activate before the nominal pair of paths overlaps. The six-second horizon is an experimental parameter.

For each of 18 candidates, the policy integrates a turn-and-drive trajectory with acceleration and wheel limits. It checks the swept footprint against walls and mapped obstacles, and tests whether the target is reachable within the horizon. It compares the robot and tracked pedestrians at matching times, including between consecutive samples. The score is the minimum predicted boundary gap, capped at 1 m, plus 0.25 times forward progress. A candidate that cannot preserve the required gap, or that worsens an already infringed margin, is rejected. The existing velocity planner executes the chosen target and continues to check new scans. The local departure rule remains in place.

## Results

Seven matched settings give fourteen eligible HuNavSim runs. The previous broad-trigger controller completes six. Trajectory-based passing completes five. In both walking-away controls, the new policy chooses no side target and finishes in 13.312 s. In the mirrored oncoming run, two approaches that meet the map and arrival checks are rejected by the forecast. The selected-side rover reaches the goal with 0.261 m minimum gap.

The tall screen exposes a loss of maneuvering room. The original controller chooses a target at 4.544 s, and the trajectory policy first searches at 6.976 s. It finds no acceptable lateral path before geometric overlap. In a separate exploratory rerun, a map-based 0.12 m/s approach cap preserves enough room for the trajectory policy to move aside and finish in 31.616 s with 0.234 m minimum gap. The cap applies before a side target is selected. With the same cap, the tall-screen walking-away control still avoids a side move, and finishes in 23.552 s. The hardest bollard shift continues to produce overlap. The additional speed run addresses the tall-screen example and does not establish a general parameter choice.

## Reproduce

From the publication directory, run `python passing/prepare_trajectory_study.py study PROJECT RUNS`. Use the same Webots/HuNavSim Docker image and mounts as the [passing ablation](../conflict_results/) and execute `bash /study/run.sh trajectory-study 4` with `STUDY_TREE=waypoints`. Prepare with `--visibility-guard` and run `bash /study/run.sh visibility-guard 2` for the two exploratory trials.

Run `python passing/analyze_trajectory_study.py RUNS/trajectory-study OUTPUT --guard-runs GUARD_RUNS/visibility-guard` to verify the scans, outcomes, winner and matched inputs. The archive includes the raw traces and case inputs. After extraction, use its root as the first positional argument and its `visibility-guard` directory as `--guard-runs`.
