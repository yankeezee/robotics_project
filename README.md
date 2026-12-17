# When does pedestrian prediction help a mobile robot?

**Team 19 · Anastasiia Ianke and Sophia Olsson · ME4670J · 17 December 2026**

[Research site](https://yankeezee.github.io/robotics_project/) · [Read the 22-page report](https://yankeezee.github.io/robotics_project/downloads/Team19-Project-Report.pdf) · [Editable report](publication/site/downloads/Team19-Project-Report.docx) · [Related work](publication/LITERATURE.md) · [Verify the results](publication/replication/)

A pedestrian can reach a robot that has already stopped. We studied when a short forecast gives the robot enough time to slow down or move aside, and whether that advantage survives real camera processing delays.

**Try the experiment.** Watch [the original and adaptive policies meet the same walker](https://yankeezee.github.io/robotics_project/lab/#matched/oncoming513-p1-live03). Change to [the diagonal encounter where the adaptive policy loses](https://yankeezee.github.io/robotics_project/lab/#matched/diagonal713-p1-edge02). Then [raise the required clearance](https://yankeezee.github.io/robotics_project/#clearance) and count how many paths still succeed twice.

![Three recorded Webots camera frames. The rover chooses a side and turns until the person leaves the camera view.](publication/site/figures/camera.png)

## What changed the result?

| Question | Comparison | Result |
| --- | --- | --- |
| Does the forecast change progress? | [Webots, 60 starts](publication/site/data/paired.csv) with reliable positions and no missing-update extrapolation | Holding the current point gave 16 finishes. Forecasting gave 44. |
| What if the first observation arrives late? | [Same 60 motions](publication/site/data/timed.csv), first view 1.152 s before the scripted event | 12 vs 19 finishes. All starts reached the first observation. |
| Is the stricter camera check enough? | [Original and strict](publication/site/data/hardware-timing.csv) on eight starts | 6 vs 8 with synchronous execution, 6 vs 3 with real reply times. |
| What survives equal reply schedules? | [Ten additional HuNavSim paths, two schedules each](publication/site/data/groups.csv) | Original, strict and adaptive reached 10, 9 and 15 goals out of 20. Overlaps numbered 8, 7 and 2. |
| Does the gain include room to pass? | [Success under both schedules](publication/site/data/margins.csv) per path | Adaptive vs original was 6 vs 3 with positive clearance, 3 vs 3 at 5 cm and 1 vs 1 at 20 cm. |

All seven adaptive gains were head-on. Two former successes were lost. The estimated difference of **+25 percentage points** has a [95% path-bootstrap interval](publication/site/data/sensitivity.csv) of −10 to +60. All ten adaptive head-on passes left under 20 cm. This is a result about progress in these encounters. Physical pedestrian safety remains untested.

The final controller scores up to 30 short velocity and heading sequences. It can hold or extrapolate a pedestrian position, slow for a crossing, or maintain a temporary side preference for a closing walker. A separate prototype used nonlinear MPC. The [method note](publication/replication/pi-study/continuation/POLICY.md) explains the distinction.

## Explore the evidence

| Experience | What to look for |
| --- | --- |
| [Real Raspberry Pi camera](https://yankeezee.github.io/robotics_project/field/) | Hide the outcome, then reveal where the person walked. The viewer connects 299 forecasts to 151 face-free views from 16 December. |
| [Physical chassis](https://yankeezee.github.io/robotics_project/bench/) | Six pairs of turns at a stationary bottle. See the command, camera sequence, rotation estimate and stop acknowledgement. |
| [Webots and Pi replay lab](https://yankeezee.github.io/robotics_project/lab/) | 423 recorded runs. Pause the camera, inspect detection boxes, and compare the true path and signed gap. |
| [First visibility and passing](https://yankeezee.github.io/robotics_project/occlusion.html) · [Target selection](https://yankeezee.github.io/robotics_project/passing.html) | The early LiDAR results, responsive HuNavSim encounters, blocked returns, recorded clips and 18 candidate targets. |
| [Play the pedestrian](https://yankeezee.github.io/robotics_project/play.html) | A simplified browser model for exploring choices. Its output is excluded from the research tables. |
| [Six sensor studies](https://yankeezee.github.io/robotics_project/#experiments) | Stationary fusion, a departing pedestrian, Kalman tracking, speed control, hybrid steering and a single camera. |
| [Data guide](https://yankeezee.github.io/robotics_project/data.html) · [Experiment history](publication/site/earlier/EARLIER.md) | Find original denominators, overlaps, outcomes, limitations and input digests. |

### Which hardware was real?

The Raspberry Pi processed simulated Webots images and virtual encoder displacements. In the matched study Webots could wait for computation and release a response on a recorded schedule. An [uncached live check](publication/site/data/paced-summary.json) had five goals, one overlap and two timeouts in eight runs. The separate real-camera study evaluates image-plane forecasts. The physical rover only made short turns with a stationary object. No physical rover drove a route among pedestrians.

![Two real walks with one-second forecasts and observed positions. The second example overshoots.](publication/site/figures/walks.png)

## Run locally

Open `publication/site/index.html` in a browser with the asset directories intact, or run `python -m http.server 8000 --bind 127.0.0.1 --directory publication/site` from the repository root and visit [localhost](http://127.0.0.1:8000/). The galleries use recorded data. Opening them never launches a simulator, camera or motor.

In a clean Python 3.13 environment, reproduce the later studies with the following commands.

```sh
cd publication/replication
python -m pip install -r requirements.txt
python -B replicate.py --verify-only
python -B replicate.py
```

[Replication instructions](publication/replication/README.md) cover both ZIP files, the file manifest, data provenance and the offline transport changes. The full check validates 27 regenerated tables and replays 8,378 decisions from stored detections. Detector weights, private connection details and full walkway recordings are excluded. [The earlier Webots evaluation](experiments/webots_paired_2026-11-24/RESULTS.md) and [LiDAR archive](publication/ARCHIVE.md) use different protocols.

## Repository map

- [Current project report, PDF](publication/site/downloads/Team19-Project-Report.pdf) and [Word](publication/site/downloads/Team19-Project-Report.docx) follow the ME4670J template. Pages 12–13 cover physical and camera evidence. Pages 14–19 cover the controlled experiments.
- [Project publication](publication/) links the paper, slides, seven-minute script and earlier experiment code. The original paper and defense predate the final camera study.
- [Site sources](publication/site/) are published by the [Pages workflow](.github/workflows/research-pages.yml) from `main`.
- [Original engineering guide](ARCHIVE.md) documents the earlier simulation setup, parameters, development iterations and tests.
