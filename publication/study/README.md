# Closed-loop HuNavSim and Webots experiment

This study connects actual HuNavSim v2.0 pedestrian dynamics to the project's differential-drive rover, native 2D lidar, scan-to-track estimator, and paired reactive and predictive planners in Webots R2025a. The connected experiment runs offline inside a Linux container. The HuNavSim process is the pedestrian behavior source. Its agent manager returns positions, yaw, and velocity at each synchronous simulation interval after actor activation. The supervisor updates the visible Webots bodies and gives the agent manager the measured rover pose and velocity at the next step. The robot planner receives only tracks from its simulated sensor, wheel and gyro odometry, and the static map. Ground-truth association is kept out of planning.

## Frozen design

- The side-opening family compares a low screen and a tall screen along the same horizontal footprint. Each screen disk has the same 0.30 m collision geometry, while its rendered height is 0.30 or 1.20 m. The 0.75 m lidar plane passes over the low screen. The geometry creates a wall end from which a moving pedestrian emerges. The route and ground-truth clearance definition share the fixed footprints across the visibility pair.
- The oncoming family places two same-group agents behind a south-side lengthwise screen and a fixed tall pillar on the north side. The group receives two goals through a regular-navigation behavior tree at the screen end and proceeds west toward the eastbound rover. The side wall points participate in HuNavSim obstacle avoidance. The first moving track for actor 2 and the first moving track for either actor are logged separately because the second actor can become decisive at the encounter. Each person has a 0.25 m social-model radius and a 0.20 m evaluated and rendered body radius. Actor-to-actor overlap, lateral-boundary overlap and screen overlap are independently counted.
- Each complete block crosses screen height with forecast off/on and map-triggered slowing off/on. Forecast off holds the current estimated track centers fixed over a rollout. Forecast on uses the project's causal track-velocity estimate over a 2.0 s rollout. Both use the same velocity sampler and braking policy. The slowing intervention caps candidate forward speed at 0.16 m/s inside the designated static map zone, subject to the common acceleration limit. The normal speed cap is 0.30 m/s.
- Within each block the rover's initial state, pedestrian activation time, behavior profile, and desired and initial moving speed of 0.70 m/s are identical. HuNavSim may change the realized path and speed in response to robot motion and nearby people or obstacles. The crossing blocks vary initial rover longitudinal position by up to 3.5 cm and the scheduled activation by a preregistered stratum with seeded jitter. The matched labels are randomized in launch order before starting the runs.
- The primary completion criterion is reaching the goal without geometric overlap by 35 simulated seconds and maintaining at least 0.20 m of pedestrian surface clearance. Report all endpoint counts, closest surface clearance from swept motion in every technically valid episode, and elapsed time among the contrasts where both variants reach the goal. Minimum clearance and time address different consequences of braking or waiting and require joint interpretation. A `pedestrian_collision` outcome means the conservative circular rover envelope (radius 0.40 m) intersects a pedestrian circle. This measures geometric overlap in the evaluation model.
- A moving-track timestamp here means a track qualified at or after the scheduled actor activation, with at least three associated current-frame lidar returns and center error at most 0.35 m. Actor attribution is an evaluation-only radial residual check that removes returns near known tall obstacle surfaces. A no-return ray is allowed. Wrong beam count and collapsed micrometre point clouds are invalid. The analysis verifies all 360-ray frames, synchronized 64 ms timestamps, first-state agreement and raw trace clearance.

Calibration runs tune scene geometry and technical procedures. They are kept separate from frozen main blocks. The crossing calibration changed the width of the physical screen after initial occlusion ended before the pedestrian moved. The final crossing geometry showed a delayed supported track after actor activation in the calibration. The oncoming calibrations additionally check static route feasibility and whether both people remain inside the walkway.

## Main results

The study completed 128 eligible episodes in 16 complete eight-condition blocks. Two initial crossing attempts failed to produce a complete outcome under the host watchdog. Both were rerun once using the frozen configuration, and the original logs and any partial files were retained. All 45,767 accepted frames passed lidar shape and collapse checks, including 6,017 valid frames with no returns. The greatest paired difference in the measured rover initial state was 2.13 × 10⁻¹⁵ in native units.

All 64 side-opening episodes reached the target with the 0.20 m minimum clearance. The tall screen delayed the first supported track at or after actor activation by a median 0.544 s across 32 matched comparisons (range 0.512–0.768 s). Averaging over forecast settings, slowing increased the paired mean minimum clearance by 0.166 m with the low screen and 0.170 m with the tall screen, with a positive block contrast in 8 of 8 blocks in both conditions. Slowing added a paired median 6.528 s and 5.856 s of travel time, respectively, among 16 successful pairs per screen height. The forecast contrasts averaged over slowing were +0.005 m and +0.002 m, respectively. Their difference was −0.003 m with a descriptive block-bootstrap interval of [−0.011, +0.005] m.

The time from the first supported post-activation track to closest approach ranged from 4.160–4.352 s with the low screen and 3.520–3.840 s with the tall screen. Both ranges exceed the 2.0 s planning horizon.

All 64 oncoming episodes ended at the first conservative overlap between a pedestrian circle and the rover's evaluated envelope. The tall screen delayed the first post-activation track of the initially front actor by 3.040 s, and the corresponding first track of either actor by 0.768 s (medians of 32 matched comparisons). The second actor, ID 3, caused all overlaps. The robot's estimated sensor tracker hypothesis was supported at the terminal frame in every episode, with 62–79 associated current-frame returns from this actor. The first supported post-activation track of the contact actor preceded overlap by a median 11.136 s (range 9.152–12.352 s). The rover remained at or below 0.01 m/s for 2.752–6.016 s leading up to overlap, using the observed speed interval from the last faster sample (median 3.712 s). The mode at the preceding sample was braking in every episode. The actors avoided the walkway boundaries, screen, and each other by the stated geometric checks. These runs support a stalled yielding failure in this local control policy and tested scenario. The measured overlap is defined by the conservative circle model and gives no hardware safety guarantee.

The experiments separate two observed regimes. In the side opening, a preemptive speed cap produced a repeatable clearance–time trade-off with little incremental effect from constant-velocity forecasts. In the group scenario, neither intervention resolved the stopped rover's conflict with an approaching tracked pedestrian. Across-family outcome differences include differences in geometry and pedestrian behavior. The dataset does not identify a universal minimum observation time or validate a recovery policy.

## Open data

- `runs/plan.json` declares each crossing episode, its parameters and launch order. `runs/freeze.json` records the plan and harness SHA-256 values.
- `oncoming-runs/plan.json` and `oncoming-runs/freeze.json` provide the independently frozen group experiment. The oncoming overlay uses the same planning algorithms and includes the case-specific HuNavSim wall samples and audit fields.
- Each raw case directory contains `meta.json`, `initial_state.json`, `trace.jsonl`, `summary.json`, native Webots and HuNavSim logs, and the launcher exit code. The optional block-03 captures show the actual Webots scene and robot camera. Captured frames use a prespecified block and are independent of outcomes.
- The JSONL trace contains time, robot pose, pedestrian ID and position, lidar tracker hypotheses, estimated track velocities, all native beam ranges, frame-validity verdicts, attribution counts, commanded body-frame forward and angular velocity, current guidance waypoint and geometric clearance. An empty beam is represented as JSON null.
- `analyze.py` reproduces the integrity audit and matched per-block contrasts. Its central block-resampling intervals describe variability among tested settings. Block timing is deliberately stratified and the intervals do not establish population-level configuration independence.
- `project_source_overlay.zip` preserves the Linux crossing source tree used for the runs, with SHA-256 values in `source_manifest.json`. Project planner, tracker and odometry files are reused directly. The Webots world and rover PROTO retain the project's physical model and use the Linux release-compatible header. The world points to the study-specific experiment controller. No remote scenery is used.
- `oncoming_source_overlay.zip` and `oncoming_source_manifest.json` provide the corresponding group source. `frozen_crossing/` preserves the exact crossing plan generator and launcher by hash. Native experiment logs and metadata are retained for infrastructure failures separately from the accepted outcome.

## Reproduction

Build the supporting ROS 2 Humble, HuNavSim v2.0 and Webots R2025a image using the [container instructions](../study_reference/container/). Our local runtime image was `pednav-hunavsim:v2-webots-runtime` with manifest digest `sha256:74288ca0f145c4e4e3dd7fdb849abf9108aa6f92d714492d1b481fea883e5d0e`. HuNavSim core revision `35c2d81fc0e8166a3d124558fd718dd03e8a914c` ran against ROS 2 Humble. The tested host used Docker Desktop Linux workers with software OpenGL and simulator time. Docker runtime networking is disabled and the ROS 2 processes communicate on loopback.

Extract the source overlay to the project mount and point the study mount to this directory. The runner reads the frozen schedule and starts a fresh Webots process and HuNavSim manager for every episode. Local worker DDS domains keep simultaneous trials isolated. To rerun, copy the frozen plan to a clean output tree containing the case metadata and schedule.

```powershell
$study = (Get-Location).Path
$project = Join-Path $env:TEMP 'pednav-study-replay'
Expand-Archive "$study/project_source_overlay.zip" -DestinationPath $project
python "$study/frozen_crossing/protocol.py" main "$study/replay" --family crossing
docker run --rm --network none --shm-size=1g -e USER=root -e LP_NUM_THREADS=2 --mount "type=bind,source=$project,target=/project" --mount "type=bind,source=$study,target=/study" pednav-hunavsim:v2-webots-runtime timeout 2400 bash /study/frozen_crossing/run_study.sh replay 5
python "$study/analyze.py" "$study/replay" "$study/replay-analysis"
```

For the oncoming experiment use `oncoming_source_overlay.zip`, `protocol.py --family oncoming`, and `run_study.sh` with the Docker environment variable `STUDY_TREE=waypoints`. Analyze both recorded families together with `python analyze.py runs analysis --additional-runs oncoming-runs`.

The release packages per-case traces separately from the browser-ready tables. Extract the main archives in this directory before running the analysis. `calibration-raw.zip` contains distinct calibration runs and startup logs. [Archive and source checksums](SHA256SUMS)

```sh
python -m zipfile -e crossing-raw.zip .
python -m zipfile -e oncoming-raw.zip .
python analyze.py runs analysis --additional-runs oncoming-runs
```
