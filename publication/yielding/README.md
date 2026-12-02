# Yielding outside the constriction

The original predictive controller came to a stop inside the passage. The second HuNavSim pedestrian remained tracked and walked into the rover's evaluated envelope. The follow-up tests a map-annotated refuge upstream of the constriction. The rover moves laterally into the refuge, waits, then follows a statically admissible departure route using the same LiDAR tracker and predictive planner. Recent examples of the underlying idea include proactive lateral positioning for frontal hallway encounters and spatial social-cost zones around blind passages. [Shiba et al., HRI 2025](https://arxiv.org/abs/2605.26710) · [A General Social Cost Layer for Robotic Navigation Planning, 2026](https://doi.org/10.1007/s12369-026-01384-0)

The controller receives the refuge as a map point. It checks approach and exit routes against the same static map and uses odometry to navigate to the point. In the refuge it stays stopped until it has observed nearby traffic and no current LiDAR track overlaps the planned departure path for 1.5 s. Invalid scans reset the clearance timer. HuNavSim still responds to the actual simulated rover. Pedestrian ground truth is confined to the evaluator and simulator coupling.

## Results

Case 03 was used for development and is excluded from the validation totals. The initial prototype avoided overlap in two development runs but timed out. The final controller, with a departure-path clearance check, reached the goal in both repeat development runs. It was then frozen for the other seven cases, each tested with early and late visibility.

| Endpoint | Matched validation result |
|---|---:|
| Geometric pedestrian-envelope overlap, original predictive controller | 14/14 |
| Geometric pedestrian-envelope overlap, refuge yielding | 0/14 |
| Yielding trials reaching the goal by the 48 s follow-up deadline | 14/14 |
| Minimum pedestrian clearance across yielding trials | 0.524–0.527 m |
| Yielding travel time | 38.27–39.55 s |
| Yielding trials reaching the goal by the original 35 s deadline | 0/14 |

The baseline is the archived forecast-on, slowing-off arm. The layouts, rover, pedestrian settings, and initial conditions are matched per case. The follow-up used a 48 s termination time to observe the full yielding maneuver. All baseline overlaps occurred before the original 35 s deadline. The repeated cases share one geometry with a mapped refuge. This study tests a specific stand-aside maneuver in simulation. The current policy holds when it has never observed nearby traffic, so it needs an additional admission rule to handle an empty blind passage.

[Trial pairs](results/pairs.csv) · [Audit summary](results/summary.json)

## Reproduce

Use the [original container instructions](../study_reference/container/) and the frozen oncoming source overlay. Run the following from the publication folder. Use a fresh project output directory for each controller version.

```powershell
$root = (Get-Location).Path
$project = Join-Path $env:TEMP 'pednav-refuge-validation'
python yielding/prepare.py study $project study/yield-validation 0 1 2 4 5 6 7
docker run --rm --network none --shm-size=1g -e USER=root -e LP_NUM_THREADS=2 -e STUDY_TREE=waypoints --mount "type=bind,source=$project,target=/project" --mount "type=bind,source=$root/study,target=/study" pednav-hunavsim:v2-webots-runtime timeout 900 bash /study/run_study.sh yield-validation 5
```

The archived traces include the development runs and held-out trials. Extract `yielding/traces.zip` and `study/oncoming-raw.zip` into `study`, then run `python yielding/analyze.py study yielding/results` to reproduce the paired tables.
