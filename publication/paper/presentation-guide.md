# Presentation guide

**When Does Pedestrian Prediction Help?**  
Anastasiia Ianke and Sophia Olsson · ME4670J Robotics

## Opening statement

“We wanted to know when a delivery robot benefits from predicting a pedestrian's motion. The initial paired comparison gave both planners clean simulator positions. Both reached every goal, and prediction did not materially reduce travel time. We next tested what happens when the robot has to detect a person with LiDAR before it can estimate their velocity.”

## Suggested seven-slide deck

| Slide | Show | Explain |
|---|---|---|
| 1. The question | Rover camera frame or side-opening scene | A person near the crossing can be close in time and still invisible to the robot. We compare the same local planner with and without a short-horizon velocity forecast. |
| 2. Why the project changed | Proposal-to-experiment timeline | The proposal's 60 paired scenes answered the clean-observation question. Native LiDAR introduces the delay between a person being present and their motion being usable. |
| 3. What the robot receives | Recorded LiDAR and bird's-eye replay side by side | Webots produces synthetic rays. The tracker sees LiDAR and the known map. Ground truth in the bird's-eye plot is for simulation and scoring. It is not the robot's observation. |
| 4. How we isolate causes | `figures/study-layout.png` and Webots captures | Start with two layouts. Within each of eight blocks per layout, cross the two screen heights with four controller settings. Forecast and approach slowing are independent switches. The robot's actions can change the pedestrian's subsequent path through HuNavSim. |
| 5. Main result | `figures/hunavsim-forecast-gain.png` and an oncoming replay | The side opening: slowing increases average clearance by 16.61–16.99 cm and costs a median 5.86–6.53 s. Forecasting adds 0.21–0.50 cm. All 64 crossings complete. The oncoming constriction: all 64 runs end in geometric overlap with a currently tracked pedestrian after the rover stops. |
| 6. Supporting mechanism | `figures/fixed-speed-release.png` | At 0.70 m/s, shifting first matched track by about 0.4 s moved the average gap gain from 4.11 cm to 0.73 mm. In the latest release, both planners used the same commands and 16 of 16 runs ended in geometric overlap. |
| 7. Conclusion and evidence | One sentence, source link, Docker Desktop capture | The cap bought clearance in the side opening. The occupied stop in the bottleneck shows why the system also needs a deliberate yielding location. The archived runs and frozen plans let another researcher check each finding. |

## Terms to explain once

- **Detection lead** is the interval between a usable actor track and a specified reference event. The scripted study uses the scheduled crossing of the corridor centreline. A lead to observed closest approach incorporates the paths taken and is a diagnostic.
- **Minimum boundary clearance** is the distance between the outside edges of the circle models at the closest point over the run. The scoring code checks distances between sampled times. Zero or negative clearance counts as geometric overlap.
- **Forecast gain** is the predictive run's minimum gap minus its matched reactive run's minimum gap. A positive gain can occur in a case where neither variant meets the 20 cm study margin.
- **Approach slowing** caps speed in a zone known from the map, so it can already be active before a pedestrian is tracked. Keep the forecast and slowing effects separate.
- **HuNavSim** generates pedestrian motion. Webots provides the rover, motors, scene, and LiDAR. Docker runs the pinned simulator and ROS 2 stack in one Linux environment.

## Preparing the video and figures

Use the provided MP4 for a full demo or the short GIF for a single slide. Start with one paired block and keep the playback clock common to both modes. Keep the family, visibility condition, and mode labels visible on every capture. The website replay includes ground-truth trajectories for explanation, and the presentation should label them accordingly. Use actual Webots or Docker captures for the implementation slide.

For the crossing figure, report the clearance cost together with goal time. For the oncoming video, pause at the last frame and point out that the rover was nearly stationary for a median 3.648 s before the circle envelopes overlapped. The initially trailing pedestrian registered in the current scan. That failure differs from the late scripted release, where the controller received its first track just before the encounter.

The 20 cm margin is a study outcome. None of the simulated cohorts establishes hardware safety or pedestrian comfort. If asked whether a specific lead is universally sufficient, answer that observation time, closing speed, acceleration, and available lateral space all interact. The experiment identifies a boundary in the tested setup.

## Related research to mention

- Trepella et al. evaluate social-force-based planning with HuNavSim over nine scenarios in two Gazebo maps, with 30 repetitions per algorithm and scenario. Their wider controller benchmark motivates reporting our narrower matched intervention precisely. [IROS 2026 accepted version](https://arxiv.org/abs/2607.10374)
- RESONATE studies 320 physical runs and includes participant ratings. It provides context for what physical validation would add. [RESONATE preprint](https://arxiv.org/abs/2611.02937)
- Zhu et al. study control with delayed observations already in the perception stream. Our controlled timing test examines the period before the first usable observation. [Actuators, 2026](https://doi.org/10.3390/act15110562)
