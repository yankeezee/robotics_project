# Forecast-triggered passing and local release

The follow-up uses Webots R2025a and the ROS 2 Humble HuNavSim manager in the existing network-isolated `pednav-hunavsim:v2-webots-runtime` image. It keeps the rover, tracker, shared predictive velocity sampler and 35 s deadline from the oncoming experiments.

## What we changed

The broad trigger activates on any track within 4 m ahead near a mapped constriction. The conflict trigger additionally compares continuing and braking over 3 s. It requests a side target only if neither projected motion meets the gap reserve. Full release checks the remaining path through to the goal. Local release checks the time-aligned motion along the near-term part of that path. Both release rules retain the same one-second timer.

Four arms run in all 30 matched settings. The oncoming series has independent walking, hesitation, lane changes and approach behavior crossed with two screen heights and three matched scene blocks. Walking-away controls retain a mapped obstacle and open the parallel pedestrian lane. The original walking-away pilot used the lower cylinder screen and deflected the actors toward the rover. The pilot is supplied separately with its original outcomes.

| Trigger and release | Oncoming goals / 24 | Oncoming overlaps / 24 | Walking-away side maneuvers / 6 | Walking-away goals / 6 |
|---|---:|---:|---:|---:|
| Broad, full path | 0 | 0 | 6 | 6 |
| Conflict, full path | 0 | 24 | 0 | 6 |
| Broad, local | 24 | 0 | 6 | 6 |
| Conflict, local | 0 | 24 | 0 | 6 |

The 24 goals with broad triggering and local release meet the 0.20 m study gap. The time-aligned local action check removes the full-route waiting failure in these runs. The tested conflict trigger saves 7.68 s at the median in the walking-away controls and starts too late to complete a side maneuver in the oncoming series. These outcomes characterize the tested simulator, controller and layouts.

## Reproduce

Run these commands from the publication directory with new `PROJECT` and `RUNS` directories:

```powershell
python passing/prepare_conflict_study.py study PROJECT RUNS
```

In the existing [container runtime](../../study_reference/container/), mount `PROJECT` at `/project` and `RUNS` at `/study`, disable networking and set `STUDY_TREE=waypoints`. Run `bash /study/run.sh independent 4`, changing the profile to `hesitation`, `lane-change`, `approach` and `moving-away` for the other cohorts. Prepared order and metadata are frozen. Use `--restricted-away-pilot` when generating a separate overlay to reproduce the first walking-away pilot.

```powershell
python passing/analyze_conflict_study.py RUNS passing/conflict_results
python paper/plot_passing.py RUNS passing/conflict_results/trials.csv paper/figures
python site/tools/pack_passing_lab.py RUNS passing/conflict_results paper/figures --ffmpeg PATH_TO_FFMPEG
```

The archive `traces.zip` contains the exact schedules, case metadata, initial rover states, summaries, raw traces, HuNavSim logs and exit statuses. Its root can be used as `RUNS` for the audit and figures. The restricted control can be audited separately by passing its extracted directory and `--profiles moving-away`. The no-output pilot failed while rebuilding the static route repeatedly from odometry near the edge of a constriction. The final implementation uses the existing active waypoint.
