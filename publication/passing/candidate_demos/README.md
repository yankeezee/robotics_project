# Where the rover chooses to yield

These are four diagnostic cases with the broad trigger and local release, separate from the 120-run ablation. The scene changes are mirrored geometry or the location of one existing upper bollard. The scoring implementation is the same. The instrumented rover logs all eighteen points when a side target is evaluated.

| Scene | Chosen (x, y), m | Forward offset | Result |
|---|---|---|---|
| Reference corridor | (−0.753, +0.885) | 1.60 m | Goal, 32.32 s |
| Mirrored corridor | (−0.753, −0.885) | 1.60 m | Goal, 32.00 s |
| Bollard moved 16 cm upstream | (−1.003, +0.885) | 1.35 m | Goal, 33.79 s |
| Bollard moved 71 cm upstream | (−1.503, −0.885) | 0.85 m | Geometric overlap, 16.32 s |

In the 16 cm shift, the former winning approach comes within 0.568 m of a mapped obstacle surface before reaching the target. The map filter requires 0.70 m from the rover centre, including the rover radius and both reserves. At the new target the approach clearance is 0.794 m, and the score is 2.15. In the 71 cm shift, equivalent scores are broken by the existing search order, which evaluates negative y first. The projected endpoint clearance gate cannot guarantee clearance over the eventual motion of another agent.

The [diagram](candidate-selection.pdf) shows the archived decisions. The [CSV](candidate-scores.csv) includes every point, reason code, map and track distances, and score. In these four decision frames the projected track gate did not exclude a map-feasible point. The renderer independently recomputes gaps and scores and confirms the winning point is the logged active waypoint.

## Reproduce

From the publication directory, run `python passing/prepare_candidate_demos.py study PROJECT RUNS`. Using the same HuNavSim container and mount conventions as the [passing ablation](../conflict_results/), execute `bash /study/run.sh candidate-demos 4` with `STUDY_TREE=waypoints`. Then run `python site/tools/render_candidate_demos.py RUNS/candidate-demos passing/candidate_demos site/assets/candidates`. The output archive includes the raw traces and the frozen case inputs.
