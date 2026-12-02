# Presentation photography

| File | Suggested caption | Provenance |
|---|---|---|
| `docker-desktop.jpg` | Docker Desktop shows the Linux images used for the HuNavSim feasibility and Webots experiments. The `v2-webots-runtime` image combines Webots R2025a and ROS 2 Humble. | Native window capture of Docker Desktop, filtered to images named `pednav-hunavsim`. |
| `crossing-early.png`, `crossing-late.png` | The single pedestrian emerges at the side opening. The screen changes height while retaining its footprint. | Native Webots re-render of logged poses, block 03, predictive without slowing, near 0.9 s after actor activation. |
| `crossing-early-closest.png`, `crossing-late-closest.png` | Minimum-clearance frame at the side opening for the early and late visibility assignments. | Native Webots re-render at the minimum-clearance frame in the same recorded runs. |
| `oncoming-early.png`, `oncoming-late.png` | Two HuNavSim pedestrians approach the occupied passage beside the map screen. | Native Webots re-render of logged poses, block 03, predictive without slowing, near 0.9 s after actor activation. |
| `oncoming-early-closest.png`, `oncoming-late-closest.png` | The rover has stopped when the second pedestrian overlaps its evaluated circular envelope. | Native Webots re-render of the terminal logged pose in the same recorded runs. The overlap refers to the measured safety envelopes. |
| `camera-scripted-natural.jpg` | Front camera in the archived scripted control at frame 128, natural release, predictive planner. | Original Webots camera output, seed 44100, from `reveal_main_raw.zip`. |
| `camera-scripted-late.jpg` | Front camera in the archived scripted control at frame 128, delayed release, predictive planner. The delay changes which laser returns reach the tracker. | Original Webots camera output, seed 44100, from `reveal_main_raw.zip`. |
| `crossing-early.png` | Side-opening scene with early visibility, 7.616 s into the run. | Webots pose replay from `crossing-03-early-f1s0`. |
| `crossing-late.png` | Side-opening scene with late visibility, 7.616 s into the run. | Webots pose replay from `crossing-03-late-f1s0`. |
| `crossing-early-closest.png` | Minimum rover–pedestrian clearance at 11.008 s, early-visibility side opening. | Webots pose replay from `crossing-03-early-f1s0`. |
| `crossing-late-closest.png` | Minimum rover–pedestrian clearance at 10.880 s, late-visibility side opening. | Webots pose replay from `crossing-03-late-f1s0`. |
| `oncoming-early.png` | Oncoming group with early visibility, 4.800 s into the run. | Webots pose replay from `oncoming-03-early-f1s0`. |
| `oncoming-late.png` | Oncoming group with late visibility, 4.800 s into the run. | Webots pose replay from `oncoming-03-late-f1s0`. |
| `oncoming-early-closest.png` | An oncoming pedestrian reaches the stationary rover at 14.912 s, early visibility. | Webots pose replay from `oncoming-03-early-f1s0`. |
| `oncoming-late-closest.png` | An oncoming pedestrian reaches the stationary rover at 14.976 s, late visibility. | Webots pose replay from `oncoming-03-late-f1s0`. |

The camera records scene appearance for interpretation. The controller uses 2D LiDAR detections for pedestrian perception.

The eight Webots pose replays use the recorded poses, the project’s rover mesh, and the original room and occluder geometry. The presentation-only viewport omits the camera overlay. Lossless PNG compression preserves the exported pixels.

## Passing ablation images

The `passing/` images are native Webots renders from six logged trials in block 00 under the low screen. Each trial has three images. The `decision` frame shows the start of rejoining where available, the start of the side maneuver where no rejoin occurred, or the driving state near 5 s if no maneuver was needed. `closest` marks the minimum measured gap, and `final` marks the terminal logged pose. Scene, policy and actual frame time are printed in the viewport. The Webots render uses circular simulator pedestrian bodies and the project rover mesh.
