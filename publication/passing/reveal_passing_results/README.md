# First-detection timing with trajectory-ranked passing

This follow-up reruns the original scripted Webots R2025b crossing with the published `TrajectoryPassing` policy. Each of the eight blocks uses the same scene, 0.70 m/s pedestrian, tall screen and shared predictive velocity sampler under native, moderately delayed and latest first detection. The controlled mask withholds only the pedestrian-attributed LiDAR returns before tracking. Simulator truth labels the returns for the intervention and evaluation. The policy receives ordinary estimated tracks.

| First detection | Median track lead to scripted crossing | Median minimum boundary gap | Targets selected / reached | Outcomes |
|---|---:|---:|---:|---|
| Native | 1.72 s | 16.3 cm | 8 / 1 | 8 timeouts |
| Moderate delay | 1.30 s | 5.0 cm | 8 / 0 | 8 timeouts |
| Latest | 0.27 s | −1.1 cm | 0 / 0 | 8 geometric overlaps |

Natural and moderate release lead to a waypoint commitment. Fifteen of those runs remain in `moving_aside` at the deadline. The remaining rover reaches the side point and waits while checking the departure path. In the example at seed 44100, the pedestrian ends the scripted flight on the selected side. The actual rover stops short of its candidate in both timeout runs. The latest release offers too little lead time for the implemented policy to select a side before contact. These are geometric, simulator-specific results for the side-opening crossing. They do not change the separate results from the matched oncoming experiment.

## Reproduce

Extract the original [fixed-speed archive](../../study_reference/fixed-speed/) to a temporary directory. Extract one main-cohort `source_snapshot.zip` into `SOURCE`, and use the original `main-runs` as `MAIN_RUNS`. Run `python passing/run_reveal_passing.py SOURCE MAIN_RUNS NEW_DIR --webots PATH_TO_WEBOTS` from the publication directory. Run `python passing/analyze_reveal_passing.py NEW_DIR/runs passing/reveal_passing_results` to audit the release, calculate the table and render the example. You can also extract `traces.zip` and pass its root to the analyzer to regenerate the result files without running Webots.
