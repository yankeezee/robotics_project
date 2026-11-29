# Interactive rover development pilot — 29 November 2026

## Implemented

The supplied rover mesh is installed in `pedestrian_navigation/worlds/yandex_walkway.wbt`. See `YANDEX_ROVER_MODEL.md` for the original asset, conversion, declared size and approximate physical proxy. The historical TurtleBot world and results are preserved.

Global guidance uses A* on the known static map with line-of-sight smoothing. Local control is a DWA-inspired velocity sampler with unicycle rollouts, acceleration and wheel constraints, braking checks and common stateful passing guidance. It is not an implementation of a formal collision-free DWA theorem. Reactive holds observed people stationary in each rollout. Predictive extrapolates causally estimated velocity; the estimator cap remains 0.8 m/s while the pedestrian policy permits up to 1.2 m/s, an explicit model mismatch. The old edge-implies-crossing gate is disabled in the new shared configuration.

Pedestrians now have goals, repeated routes, independent presampled intent events, pauses, turns, yielding and sidestepping. Each population step uses a common current-state snapshot, bounded acceleration and simultaneous assignment. These are heuristic simulation bots, not validated human behavior or ORCA. Some crowded intervals violate the bots' 1 cm policy buffer; these are logged rather than hidden. The bot policy cannot guarantee avoidance of an unresponsive robot.

## Measured pilot

Eight fresh-process Webots trials: four scenario families, one seed (110), both planners, common 75 s timeout. Both succeed in 2/4 cases. Reactive has one collision and one timeout; predictive has zero collisions and two timeouts. All four reactive runs and two predictive runs enter the 0.20 m monitoring margin. This is descriptive development evidence, not a reliable population success rate or held-out benchmark.

Crossing: both reach the goal, with minimum pedestrian gaps 0.149 m / 0.098 m (reactive / predictive). Oncoming: reactive succeeds and predictive times out. Negotiation: reactive collides and predictive times out while retaining more than 0.20 m minimum robot-person gap. Stop/turn: reactive times out and predictive succeeds, with minimum gaps 0.167 m / 0.268 m. End conditions truncate human delay metrics, so failed and successful trial durations must not be treated as equally exposed samples.

All trial source manifests match the protocol freeze. Paired configurations, latent scene definitions, environment and physical initial states were checked; actual responsive pedestrian paths are allowed to diverge. Audits independently recompute measured swept robot-person/static clearance, travelled distance and waiting time, align people states to observations, and verify commanded speed, acceleration and wheel limits. These checks do not establish a physical safety guarantee.

The first unbounded-floor integration pair was invalidated after retreat off the finite floor. It remains in `experiments/interactive_diagnostics/raw_logs.zip` and is excluded from the results. Common observable end boundaries fixed the scene integration issue before the eight-trial pilot.

## Reproduce and inspect

```powershell
python -m pytest -q
python experiment_tools/run_interactive.py --output experiments/new_interactive_pilot
python pedestrian_navigation/run.py --scenario interactive_oncoming --planner predictive --seed 110 --show
```

The launcher automatically selects the rover world and shared parameters for interactive families. Raw logs, exact source snapshots, settings, seeds, independent audits, tables and initial figures are in `experiments/webots_interactive_pilot/`; raw logs are also archived in `raw_logs.zip`.

`visualization/output/interactive_oncoming_110/` and `interactive_stop_turn_110/` contain route-planning MP4s, encounter GIFs and manifests. They visualize measured Webots logs with the actual logged chosen continuation; they are not camera recordings of the new mesh. Pedestrian states come from current logged bot states and predictive arrows from causal estimator output. The native rover appearance is shown in `docs/rover_webots.jpg`.

## Next experiment

Investigate sustained mutual waiting and guidance/lane commitments using the preserved failure logs. Compare any liveness change as a new shared controller version, retain the current pilot, and test against static/end-boundary and human intrusion regressions. Calibrate structural interaction difficulty before declaring a separate multi-seed held-out suite. Do not tune either population or controller to achieve a chosen failure percentage. Robot-human minimum clearance alone does not characterize social performance: keep pedestrian yielding/delay, robot progress and near-miss results alongside outcomes.
