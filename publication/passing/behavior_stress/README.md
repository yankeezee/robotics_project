# Adaptive passing across pedestrian behaviors

The study keeps the original 35 s deadline, Webots corridor, rover and LiDAR fixed. It varies pedestrian behavior with HuNavSim. There are three matched scene blocks and two screen heights per behavior, with a predictive baseline and adaptive passing in every pair. The adaptive controller is the same policy as in the earlier [passing study](../).

## What the rover selects

The policy activates when LiDAR tracks people within 4 m ahead and the static map shows a constraint nearby. It samples nine longitudinal offsets on each side, from 1.60 m ahead to 0.40 m behind. Each lateral offset follows from the corridor width and the robot's radius and buffers. Candidates are rejected if the approach segment is too close to a static obstacle or if the endpoint is too close to a track extrapolated at 0, 1, 2 or 3 s. The score is forward advance plus 0.4 times the worst predicted separation from a pedestrian surface, with separation capped at 2 m. The existing predictive planner drives to the selected target. The rover resumes after its return path has been clear of current and extrapolated tracks for one second.

In the recorded independent-walker case 03, the selected point was (−0.74, +0.885) m at 0.00 s with the low screen and (−0.93, +0.885) m at 4.80 s with the tall screen.

## Behavioral interventions

| Behavior | HuNavSim change |
|---|---|
| Independent walkers | Both agents use waypoint navigation with the group ID disabled. |
| Pause near rover | Agent 3 stops and looks toward the rover within 1.6 m of it for 1.6 accumulated simulation seconds, then returns to regular navigation. |
| Lane change | Agent 3 receives an additional waypoint on the opposite side after its first corridor waypoint. |
| Approach rover | Agent 3 temporarily approaches the rover within 1.6 m of it, with a 1 m target separation, for 1.6 accumulated simulation seconds, then returns to regular navigation. |

Pause and approach are native HuNavSim actions. The timer expired in every recorded pause and approach run. The two range-triggered profiles use simulator state inside the pedestrian policy. The rover receives LiDAR tracks, odometry and the map. The lane-change intervention defines a goal that the simulation may end before the agent reaches.

Three profiles were repeated with group attraction disabled after the first audit found pedestrian–pedestrian overlap in the grouped trials. The independent-walker series already had group attraction disabled and was reused. The robot controller parameters were frozen for both series.

## Results

| Series | Matched pairs | Baseline rover–pedestrian overlaps | Adaptive overlaps | Adaptive goals | Adaptive timeouts |
|---|---:|---:|---:|---:|---:|
| Initial four profiles | 24 | 24 | 0 | 4 | 20 |
| Independent repeats of pause, lane change and approach | 18 | 18 | 0 | 0 | 18 |

The 84 runs contributed 32,088 LiDAR frames, all valid. Across profile-level paired summaries, the median clearance improvement was 0.227–0.252 m. There were no pedestrian–static-obstacle or pedestrian–wall overlaps. The initial series had 18 runs with pedestrian–pedestrian overlap, including all four runs in which the rover reached the goal. The three independent repeats and the original independent-walker cases had no pedestrian–pedestrian overlap.

In the **24 pairs with independently moving pedestrians**, the adaptive rover avoided geometric overlap in every run. It timed out **in all 24**, while still checking the departure path. A check reconstructed from the logged positions found a current track intersecting the departure clearance buffer at the terminal frame of every one of these runs. The side choice provides separation. The full-path clearance rule can stop progress for the rest of the episode. The results describe one corridor under changes in behavior and visibility.

## Reproduce

The [initial series](results/summary.json), [independent repeats](ungrouped-results/summary.json), and [raw traces](traces.zip) include frozen case plans and the exact behavior trees. Two infrastructure attempts are archived separately. One manager hung during cleanup after the Webots replay and one Webots process failed to start. Both cases were run again with the same case metadata.

Use the [container instructions](../../study_reference/container/) and the existing oncoming source archive. Run the following from the publication folder with fresh project overlays.

```powershell
python passing/behavior_stress/prepare.py study PROJECT_DIR study/behavior-stress
python passing/behavior_stress/prepare.py study PROJECT_DIR_INDEPENDENT study/behavior-ungrouped --ungrouped --profiles hesitation lane-change approach
```

In the same Docker runtime, disable networking, mount the corresponding project directory at `/project` and `study` at `/study`, and set `STUDY_TREE=waypoints`. Run `bash /study/behavior-stress/run.sh behavior-stress/independent 4`, changing the last directory for the other three profiles. Use `/study/behavior-ungrouped/run.sh` and the `behavior-ungrouped/` case directories for the repeats.

Extract the raw archive and run `python passing/behavior_stress/analyze.py RAW_DIR/behavior-stress OUTPUT_DIR`. For the independent repeats, use `RAW_DIR/behavior-ungrouped` and append `--profiles hesitation lane-change approach`.
