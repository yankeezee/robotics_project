> New onboard-sensor mode: [implementation and reproduction](docs/SENSOR_NAVIGATION.md), [oracle/lidar/gyro comparison](experiments/sensor_comparison_2026-11-30/RESULTS.md). Native lidar, RGB recordings, generated obstacle tracks and encoder/gyro localization are implemented. Oracle remains the default; all safety limitations and failed trials are retained.

> Current interactive-rover work: [status and methods](docs/INTERACTIVE_PILOT_STATUS.md), [planning videos/GIFs](visualization/README.md), and [30 November safety ablation](experiments/safety_ablation_2026-11-30/RESULTS.md). Experimental recovery/guard settings remain disabled by default: the targeted liveness fix succeeds, but predictive clearance and fallback behavior remain unresolved. Historical evaluation results are preserved separately.

# Pedestrian-Aware Navigation for a Delivery Robot

ME4670J Robotics Project

Team members:
- Anastasiia Ianke
- Sophia Olsson


## Final research materials

- [Research publication and experiment archive](publication/README.md)
- [Defense presentation](publication/presentation/final-defense.pptx) and [animations](publication/presentation/animations/)
- [Research website](https://yankeezee.github.io/robotics_project/) and [pedestrian simulator](https://yankeezee.github.io/robotics_project/play.html)

## Project Overview

This project investigates whether short-horizon
pedestrian motion prediction improves navigation
for a differential-drive delivery robot.

We compare two local navigation strategies:

1. Reactive planning: pedestrians are assumed
   stationary during each planning rollout.
2. Predictive planning: pedestrian velocities
   are estimated from recent observations and
   used to predict future positions.

Both methods should use identical robot
parameters, control constraints, collision
checks, and scoring functions.

## Project Structure

### Shared Python foundation

`pednav/`

Contains the shared kinematic navigation
framework and simulation utilities.

### Sophia - Prediction and Analysis

`pednav/sophia/`

Contains:
- Pedestrian velocity estimation
- Predictive planner interface
- Controller integration
- Paired experiment analysis

Additional tests and analysis scripts are
located in `tests/` and `scripts/`.

### Anastasiia - Webots and Reactive Navigation

`pedestrian_navigation/`

Contains:
- Webots simulation environment
- TurtleBot3 robot controller
- Scripted pedestrian scenarios
- Reactive navigation implementation
- Scenario runner and logging
- Development experiments

Development documentation is located in
`pedestrian_navigation/research/`.

## Installation

Python 3.10 or newer is required.

Install shared Python dependencies:

```bash
python3 -m pip install -r requirements.txt
```

## Run Python Tests

From the repository root:

```bash
python3 -m pytest -q
python3 scripts/sophia_smoke.py
```

## Run Webots

Webots R2025b is the intended version.

From the Webots project directory:

```bash
cd pedestrian_navigation
python3 -m unittest discover -s tests -v
python3 run.py --scenario crossing --show
```

Both modes are now verified in Webots using the same scenes and shared controller:

```bash
python3 run.py --planner predictive --scenario crossing --seed 3 --show
```

## Experiments

The primary evaluation uses three scenario families:

1. Crossing pedestrians
2. Oncoming pedestrians
3. Unexpected stops or turns

The completed Webots evaluation uses 20 paired trials per scenario family,
seeds 6000РІР‚вЂњ6019, for a total of 60 pairs / 120 runs. The current integrated
scenarios use one pedestrian per case.

See the [full results and plots](experiments/webots_paired_2026-11-24/RESULTS.md),
[experiment protocol](docs/WEBOTS_EXPERIMENT_PROTOCOL.md), and
[reproducibility artifacts](experiments/README.md).

Metrics include:
- Goal success rate
- Collision count
- Travel time
- Path length
- Minimum pedestrian clearance
- Waiting time

## Development Status

The integrated project passes **117 Python tests** (45 at the original frozen evaluation revision). Both planners have been
verified in Webots R2025b, with fresh processes and audited matching inputs.
Both reached the goal in all 60 evaluation cases, with no collisions/timeouts.
Oncoming clearance-margin violations occurred in 2/20 reactive and 3/20
predictive cases; prediction did not improve median paired travel time in
these tests. See the report for all six requested metrics and scope limits.

Code, parameters, seeds, raw observations, trajectories, diagnostics, source
archives, integrity checks and analysis outputs are saved. Raw logs are bundled
in each experiment's `raw_logs.zip`. Work remains on
`integration/webots-prediction`; no merge into `main` is included here.

Results from the earlier Python kinematic
simulator must remain separate from Webots
experimental results.

## Team Responsibilities

Anastasiia:
Webots environment, reactive planning,
pedestrian scenarios, and experiment logging.

Sophia:
Pedestrian motion prediction, shared
planner integration, and results analysis.

Shared:
Experiment design, integration testing,
report, demonstration, and presentation.

## Final demonstration and report

The [final project package](deliverables/README.md) includes the report, a 2 min 39 s paired Webots video,
rebuild instructions and fresh simulation verification. The [demo documentation](demo/README.md)
clearly separates live planning from recorded trajectory playback.

## Repaired multi-pedestrian controller

The opt-in [V9 recovery controller](docs/RECOVERY_CONTROLLER.md) passed [54 development runs](experiments/webots_recovery_v9_development/RESULTS.md) on seeds30-32 with one/two/five people, plus empty/static controls. Failed versions remain archived in the [iteration record](deliverables/recovery/ITERATIONS.md). The original120-run comparison is unchanged. A separate reserved-seed validation follows the [declared plan](docs/RECOVERY_EVALUATION_PLAN.md); consult its protocol/results for completion.

Completed V9 validation: [30/30 reserved-seed trials](experiments/webots_recovery_v9_evaluation/RESULTS.md), no collisions/timeouts/margin violations. [New report and five-person video](deliverables/recovery/README.md).

## HuNavSim occlusion study

The publication package contains the English paper, 128 matched Webots trials with HuNavSim pedestrians, an interactive replay, video, GIF, presentation material, and the reproducibility archives.

[Open the research package](publication/README.md)
