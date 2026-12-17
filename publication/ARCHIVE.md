# Visibility-aware pedestrian navigation

This study asks when a short-horizon pedestrian forecast helps a delivery robot near a blind opening, and whether starting to slow before the opening provides a useful clearance buffer. The robot runs in Webots with simulated 2D LiDAR and wheel odometry. HuNavSim supplies the responsive pedestrian behavior for the main experiments.

The main series consists of 128 trials in 16 matched blocks, with two visibility conditions and four strategies per block. In the side-opening scene, approach slowing increased mean minimum clearance by 16.6 cm with early visibility and 17.0 cm with late visibility. Median travel time increased by 6.53 s and 5.86 s, respectively. Forecasting increased the corresponding mean clearances by 5.0 mm and 2.1 mm.

All 64 oncoming-group runs reached geometric pedestrian-envelope overlap. At overlap the rover had been traveling at no more than 0.01 m/s for at least 2.69 s, and the overlapping pedestrian still had a supported LiDAR track. The tested speed cap and brake response can provide a clearance buffer in a side opening. The group result motivates a separate policy for choosing where to yield when the passage is occupied.

The [refuge-yielding follow-up](yielding/) tests that policy on the same oncoming layout. Geometric overlaps fell from 14/14 to 0/14 in the held-out comparison. All 14 yielding runs reached the goal by the 48 s follow-up deadline and took longer than the original 35 s limit. The site includes matched baseline and refuge replays.

The [adaptive passing follow-up](passing/) selects the lateral position from the map and tracked pedestrians. Under the original deadline it avoided overlap in all 14 held-out runs, reached the goal in nine, and timed out in five. Paired replays show the adaptive maneuver and the original predictive controller.

The [pedestrian-behavior stress test](passing/behavior_stress/) adds 84 runs across four HuNavSim behaviors and independent-actor repeats. Adaptive passing avoided rover–pedestrian overlap in every pair. In all 24 independent-actor pairs, the departure check remained blocked through the time limit.

The [passing ablation](passing/conflict_results/) compares a broad and a forecast trigger against two departure rules in 120 additional runs. Checking the local departure window changed early-yield goal attainment from 0/24 to 24/24 at the 0.20 m clearance margin. The tested conflict trigger skipped all six unnecessary maneuvers in walking-away controls and made the side choice too late in all 24 oncoming settings. The [four-way replay](site/passing.html) shows those decisions with synchronized trajectories.

The [target-selection demos](passing/candidate_demos/) show all 18 candidate points in four recorded decisions. Mirroring the corridor changes the selected side. Moving one bollard can also change the forward offset or expose a failure. The [site gallery](site/passing.html#target-selection) includes a diagram and four recorded GIFs.

The [trajectory-ranking follow-up](passing/trajectory_results/) triggers on predicted conflict, proximity, or closing at a constriction and scores the full approach at time-matched pedestrian positions. A [further diagram](site/passing.html#trajectory-ranking) shows two paths rejected by the forecast despite clearing the map. The experiment also records the late-visibility failure and a separate approach-speed check.

## Read and present

- [Final defense deck](presentation/final-defense.pptx), [four animations](presentation/animations/), and [figure credits](presentation/FIGURE_CREDITS.md)

- [Research article (PDF)](paper/main.pdf) and [LaTeX source](paper/main.tex)
- [Interactive replay](site/occlusion.html), [GIF](site/assets/experiment-replay.gif) and [MP4](site/assets/experiment-replay.mp4)
- [Passing comparison and clip gallery](site/passing.html) with 30 matched recordings, 10 GIFs, 10 MP4s and native Webots frames
- [Presentation guide](paper/presentation-guide.md) and [photography captions](site/photos/captions.md)

## Verify and reproduce

- [Controlled detection delay in HuNavSim](passing/hunav_reveal_results/) and [controlled scripted crossing with passing](passing/reveal_passing_results/) with paired outcomes and audit traces.

- [Main HuNavSim experiment](study/) with frozen plans, code, auditable traces, and the executed sources.
- [Scripted control and earlier reference cohorts](study_reference/) with run-level tables, analysis and matched logs.
- [Container build](study_reference/container/) with the Dockerfiles and exact package revisions used for the experiments.

The [study website](https://yankeezee.github.io/robotics_project/) includes the [interactive pedestrian lab](https://yankeezee.github.io/robotics_project/play.html), the recorded replays, and paper downloads. The website source is in `publication/site/` on `main`. Open `site/occlusion.html` to use it offline.
