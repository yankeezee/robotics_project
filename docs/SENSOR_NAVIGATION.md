# Sensor-based navigation — 30 November 2026

The oracle mode is preserved. `--perception lidar` uses native Webots sensor data and estimated robot pose. [Six-run development comparison](../experiments/sensor_comparison_2026-11-30/RESULTS.md).

## Data flow

Native lidar point cloud -> known mounting transform -> static-map surface filtering -> contiguous scan clusters -> circle fit or declared size-prior/merged-cluster obstacle -> gated temporal association -> generated track IDs -> planner Observation. No simulator pedestrian position, radius, ID, state, script or future waypoint enters this pipeline. These are unmapped obstacle hypotheses, not semantic person recognition.

The sensor module accepts only raw points, an estimated pose and the known static map. Planner inputs are in `observations.jsonl`; true states are in a separate `ground_truth.jsonl` used by the evaluator. Every sensor trial exactly replays the raw point cloud, wheel encoders and optional gyro samples to reproduce all planner input positions/radii/track IDs. Measured path, waiting, swept clearance and commanded motion limits are audited independently from truth logs.

## Sensors and remaining priors

The separate `YandexSensorRover.proto` preserves the approximate rover physics and adds a fixed 180-degree, 360-return lidar with 5 m range, one scan plane at 0.75 m height, nominal 1 cm range noise, and a front-facing 320x192 RGB camera. Native R2025b ENU coordinates use +X forward; mounting calibration was verified in a short physical simulation. The camera records images every 1.024 s and does not perform recognition or feed the controller.

The original test-world walls are only 0.30 m high and lie below the lidar scan plane. Their location remains a known map prior; they are not magically detected by the horizontal scan. This makes localization error particularly important. This proxy hardware is an experiment assumption, not the specification of a Yandex production rover.

Own pose starts at the declared calibrated initial pose. Wheel-only localization integrates encoder increments. `--localization wheel_gyro` replaces wheel-difference yaw with trapezoidal integration of native body-z gyro measurements. The gyro has no injected bias/noise in this first ablation. No live Supervisor pose correction, SLAM, scan matching, GPS or camera localization is used.

Unmapped clusters use a geometric fit or an explicit nominal 0.25 m size prior plus a 0.03 m reserve. Association uses past tracks only; identities may switch. Lost tracks extrapolate for at most 0.512 s and their radius grows with age. They are memory estimates, not detections behind obstacles. Unknown space is not a complete conservative occupancy map.

## Results and scope

One oncoming seed, six fresh-process trials: oracle reactive/predictive both succeed and exactly reproduce prior results. Both wheel-only lidar runs terminate at the conservative wall-overlap monitor, with final pose errors 0.650/1.071 m. Gyro-assisted position RMSE falls to 0.019/0.014 m; predictive reaches the goal at 62.272 s while reactive times out. All conditions still contain pedestrian-margin violations: gyro reactive reaches about 0.010 m minimum gap and predictive 0.143 m. No safety or general superiority claim follows from this pilot.

Perception and localization change together, so the oracle/sensor contrast does not isolate one source of degradation. Visible-reference detection coverage is a geometry-based evaluation proxy; unmatched clusters remain substantial. All seeds, raw scans, sensor samples, camera frames, source snapshots, configs and audits are archived. The invalid first mounting probe is retained separately and excluded.

## Reproduce

After cloning, extract each dataset raw_logs.zip into its containing directory before running the comparison script; raw/ is intentionally excluded from Git.

```powershell
python -m pytest -q
python pedestrian_navigation/run.py --scenario interactive_oncoming --planner predictive --perception lidar --localization wheel_gyro --parameters pedestrian_navigation/config/yandex_interactive_v2.json --seed 110 --show
python experiment_tools/run_sensor_pilot.py --output experiments/new_sensor_pilot
python experiment_tools/run_sensor_pilot.py --output experiments/new_gyro_pair --perceptions lidar --localization wheel_gyro
python experiment_tools/analyze_sensor_pilot.py
```

`visualization/sensor_view.py` renders actual recorded RGB, raw scan/estimated tracks and the chosen local continuation. Its lower truth/odometry panel is labelled EVALUATION ONLY and is not controller input. Both axes use equal spatial scale. See `visualization/output/lidar_wheel_reactive_110`, `lidar_gyro_reactive_110` and `lidar_gyro_predictive_110`.

References: [Webots Lidar](https://cyberbotics.com/doc/reference/lidar), [Gyro](https://cyberbotics.com/doc/reference/gyro), [PositionSensor](https://cyberbotics.com/doc/reference/positionsensor).
