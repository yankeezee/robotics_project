# Adaptive passing with LiDAR tracks

The [pedestrian-behavior stress test](behavior_stress/) extends this study and documents the departure rule's failure to resume in 24 independent-actor cases.

The original predictive rover braked inside the constriction and remained in the path of a tracked pedestrian. An earlier fixed holding-point controller avoided that overlap with a manually annotated location, but all 14 validation runs exceeded the original 35 s deadline. The adaptive controller chooses its own side location from the observed scene.

The controller looks for tracked traffic ahead near a mapped constriction. It samples lateral approach targets on both sides, rejects segments that cannot fit the rover and its static clearance, and scores the feasible targets using forward progress and short extrapolations of the LiDAR tracks. After moving aside it turns back toward the passage and checks the projected track positions against the departure path. The original velocity sampler remains responsible for moving to the selected target and rejoining. With no tracked traffic in the same corridor, it follows the original route. This approach draws on proactive lateral positioning for frontal hallway encounters and map-dependent social costs around blind passages. [Shiba et al., HRI 2025](https://arxiv.org/abs/2605.26710) · [A General Social Cost Layer for Robotic Navigation Planning, 2026](https://doi.org/10.1007/s12369-026-01384-0)

## Results

Case 03 was used for development. The configuration was then frozen for the other seven cases, each with early and late visibility. The comparison uses the original predictive, speed-cap-off arm and the same 35 s Webots termination rule. The rover model, sensor, human behavior and underlying predictive planner are shared.

| Metric | Baseline | Adaptive passing |
|---|---:|---:|
| Pedestrian-envelope overlaps | 14/14 | 0/14 |
| Goals reached | 0/14 | 9/14 |
| Goals reached with at least 0.20 m clearance | 0/14 | 7/14 |
| Timeouts | 0/14 | 5/14 |
| Minimum pedestrian clearance across runs | — | 0.183–0.291 m |

Both exploratory mirrored case-03 runs selected the opposite side and reached the goal in 34.30–34.82 s. Both empty-corridor controls reached the goal in 18.75 s without entering the passing state. The mirrored and empty trials are reported separately from the fourteen validation runs. This establishes collision avoidance for these simulated encounters. The remaining timeouts and sub-threshold passes show that progress and minimum clearance still need work. The perception-based side selection has been checked in one corridor and its mirror.

[Trial table](results/trials.csv) · [Audit summary](results/summary.json)

## Reproduce

Build the [same Docker runtime](../study_reference/container/) and use the frozen oncoming source archive. From the publication directory, prepare a fresh project overlay.

```powershell
$root = (Get-Location).Path
$project = Join-Path $env:TEMP 'pednav-adaptive-passing-holdout'
python passing/prepare.py study $project study/passing-validation 0 1 2 4 5 6 7
python passing/prepare.py study $project study/passing-mirror 3 --mirror
docker run --rm --network none --shm-size=1g -e USER=root -e LP_NUM_THREADS=2 -e STUDY_TREE=waypoints --mount "type=bind,source=$project,target=/project" --mount "type=bind,source=$root/study,target=/study" pednav-hunavsim:v2-webots-runtime bash -c 'timeout 900 bash /study/run_study.sh passing-validation 5 && timeout 240 bash /study/run_study.sh passing-mirror 2'
```

Use the same preparation command with block `3` and output `study/passing-dev-v2` for the development replays. Use `--empty`, a separate project overlay, and output `study/passing-empty` for the two empty-corridor controls. The frozen launcher reports one outcome per case. Extract [the new traces](traces.zip) and the [original oncoming traces](../study/oncoming-raw.zip) into `study`, then run `python passing/analyze.py study passing/results`.
