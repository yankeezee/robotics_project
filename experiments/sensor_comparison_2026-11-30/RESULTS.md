# Oracle versus onboard sensing — 30 November 2026

Six fresh-process Webots runs, one oncoming development seed (110), identical initial scene/latent behavior rules and robot control parameters. Initial physical states agree within 1e-9. The gyro follow-up has a separate frozen source snapshot; it adds a massless native Gyro and an optional odometry update. Default wheel-only behavior and all earlier logs are preserved.

| Inputs/localization | Planner | Outcome | End time (s) | Min person gap (m) | Min wall/static gap (m) | Odom RMSE (m) | Visible coverage |
|---|---|---|---:|---:|---:|---:|---:|
| Oracle | reactive | success | 44.992 | 0.185 | 0.210 | n/a | n/a |
| Oracle | predictive | success | 64.448 | 0.138 | 0.489 | n/a | n/a |
| Lidar + wheels | reactive | collision | 43.328 | 0.105 | -0.002 | 0.254 | 0.471 |
| Lidar + wheels | predictive | collision | 63.040 | 0.133 | -0.001 | 0.353 | 0.395 |
| Lidar + wheels + gyro | reactive | timeout | 75.008 | 0.010 | 0.529 | 0.019 | 1.000 |
| Lidar + wheels + gyro | predictive | success | 62.272 | 0.143 | 0.621 | 0.014 | 0.999 |

![Comparison](comparison.png)

Oracle outcomes exactly reproduce the prior margin-recovery regression (44.992 s / 64.448 s). Wheel-only sensor runs terminate on conservative wall/static footprint overlap while encoder position errors grow to 0.650 m / 1.071 m. The gyro stage tests one practical source of drift without giving the controller true pose. Failure is defined by the predeclared circular footprint monitor; it is not a claim that every visual mesh made physical contact.

Lidar mode reads the native Webots point cloud with a 180-degree field of view, 5 m range and nominal 1 cm Gaussian range noise. Scan clustering and geometric circle/size-prior fitting produce UNMAPPED OBSTACLE hypotheses, not semantic person detections. IDs come from gated association of past observations; occluded tracks persist for at most 0.512 s with expanding uncertainty. Camera RGB frames are recorded for inspection and are not used by a person detector.

Pose comes from wheel encoders initialized at the calibrated start. In the gyro condition, trapezoidal integration of native body-z angular rate replaces the wheel-difference yaw increment. The Gyro has no injected noise/bias; its physical angular-rate measurement is still a sensor input, not a Supervisor pose lookup. The static map/goal remain known. This is not SLAM, camera-based navigation, semantic human recognition or a production-ready localization stack.

True robot/person states are logged separately for metric evaluation. Each sensor run replays raw point-cloud coordinates, encoder angles and optional gyro samples through the complete odometry/cluster/tracker pipeline and reproduces every planner observation and generated track ID. Both planners use the same perception pipeline and parameters; reactive holds its input obstacle positions stationary and predictive estimates their velocity from past inputs.

Visible-reference coverage is an evaluation proxy: a true cylinder is considered visible when at least three native scan hits lie within 5 cm of its surface; a detection must match within 0.5 m. Matching errors include odometry error. Unmatched clusters and identity ambiguity remain possible. This is not a general person-detector recall benchmark.

This comparison changes visibility, measurement noise, tracking, shape uncertainty and localization together. It does not isolate one perception effect, and one seed cannot establish either planner as superior. Travel/path/waiting metrics for unsuccessful trials are truncated at termination. All raw scans, camera frames, observations, truth logs, configuration, source and audits are retained in the source datasets.
