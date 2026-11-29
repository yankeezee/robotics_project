# Optional multi-pedestrian behaviors

The original `empty`, `static`, `crossing`, `oncoming` and `stop_turn` scenarios retain their original definitions. Their 60 archived held-out case definitions are regression checked. New families are separate development extensions, not replacements for the 120-run report benchmark.

## Run a case

From `pedestrian_navigation/`, with Webots R2025b installed:

```powershell
python run.py --scenario multi_crossing_2 --planner reactive --seed 30 --show
python run.py --scenario multi_crossing_2 --planner predictive --seed 30 --show
python run.py --scenario multi_oncoming_5 --planner reactive --seed 30 --show
```

Use `multi_crossing_N`, `multi_oncoming_N`, or `multi_stop_turn_N`, replacing `N` with an integer from1 to5. Every launch writes a new result directory with the actual scene, observations, planner diagnostics, full parameter configuration and source snapshot. Pedestrian IDs stay tied to their script index. Neither planner sees future waypoints.

## Behavior program

`navigation/pedestrian_behaviors.py` creates deterministic, seed-dependent piecewise paths for the Supervisor. `make_pedestrian_scenario(kind, seed, count)` is the Python API.

- Crossing: alternate starting sides at separated longitudinal stations, wait, then cross at a seeded speed/time.
- Oncoming: a caravan with a shared seeded speed, separated initial positions and equal travel distances. People preserve their order and stop at distinct endpoints.
- Stop/turn: wait beside the path, cross toward its centre, stop for2s, turn0.4m along the walkway, then clear back toward the starting side.

All scripts start at time0 and hold after their last waypoint. This is an **open-loop** model: people do not react to the robot. In particular, they can walk into a stopped robot. Do not describe the scripts as socially reactive or as a collision guarantee.

`validate_scripts` checks finite positions/times/radii, increasing waypoint times, pedestrian speed<=0.8m/s, rectangular walkway containment, initial robot non-overlap, and at least0.05m between pedestrian disk boundaries. Pair minima are checked analytically on each relative linear segment between the union of waypoint times, including final holds. The robot's future path is deliberately excluded from script generation and scene rejection.

## Reproduce the development suite

From repository root:

```powershell
python -m pytest -q
python pedestrian_navigation/tools/run_multi_development.py --output-root experiments/my_multi_development --seed 30
python pedestrian_navigation/tools/run_multi_development.py --output-root experiments/my_multi_development --analyze-only
```

The runner uses two fresh Webots processes concurrently, alternates neither parameters nor scripts, and audits both actual starting states and raw metrics for every completed pair. Its new output directory must not exist. `--analyze-only` rechecks existing trial artifacts against their archived source freeze and regenerates summaries without rerunning the simulation. Use an explicit new output directory for a new run.

## Actual verification and limits

`../experiments/webots_multi_development_2026-11-29/` contains12 real Webots runs: three behaviors,2/5 people, both planners, development seed30. All six two-person runs reached the goal. All six five-person runs collided, and none timed out. Crossing/stop-turn two-person runs also went below the0.20m monitoring threshold. The six pairs had exactly identical initial physical states and scripts; all raw metric and command-limit audits passed.

In the five-person crossing/stop-turn cases, the first person crossed into a stopped robot; the collision happened before the stop/turn event. In the five-person oncoming case, the robot did not move far enough sideways before stopping and the approaching person continued into it. These are capacity limits of the shared controller under this open-loop script, not evidence that five-person avoidance works. Short times for collision runs are elapsed time to failure, not successful travel times.

The development runner initially failed while serializing a progress checkpoint after all queued simulations had produced their raw files. Analysis was recovered without changing outcomes. Original/corrected runner versions, original pedestrian generator and a complete explanation are archived in `reporting_recovery.json` and `frozen_source.zip`. Later validator hardening rejects NaN radii and overlapping stationary one-waypoint people; all archived generated paths remain exactly unchanged.

New reserved seeds and a new code freeze are needed before making performance claims about multiple pedestrians. Robot-responsive people, ORCA/social-force interactions and controller changes are separate future experiments. Do not pool these development failures with the primary single-pedestrian benchmark.

## Next controller iteration

A fair next development iteration should change the shared navigation controller for both planners: consider pedestrians slightly behind the robot as well as ahead, select a passing side against all nearby people, and attempt an early lateral escape before braking becomes the only feasible action. Keep the robot, velocity/acceleration limits, scoring and margins shared. Do not reduce the monitoring margin to make the stress scenes pass. A stopped robot is not protected against a moving open-loop pedestrian.

First test recovery on declared development cases, retain the failed versions above, and freeze the modified controller before any new reserved-seed evaluation. This could address the demonstrated failure mechanism; it has not yet been implemented or validated.

A separate alternative is to make pedestrians respond to the robot with a sourced reciprocal policy. Such people can have different realized paths under the two robot planners, and must be evaluated as a separate closed-loop experiment. A simple stop-only yielding rule can deadlock, so it is not a substitute for a passing policy.
