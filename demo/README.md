# Webots comparison video

The final video is [`../deliverables/video/pedestrian_navigation_demo.mp4`](../deliverables/video/pedestrian_navigation_demo.mp4).
It is 1280 x 720, 25 fps, 159.2 seconds, with the same 1.25x playback speed for both planners.

This is a Webots rendering of **recorded measured trajectories**, not a new live planning experiment.
The separate original world and controller remain available for live planning.
The renderer teleports visual models through the archived poses with gravity disabled;
it cannot generate new performance measurements. All displayed outcomes come from original logs.
Positions and yaw are interpolated between 64 ms samples for smooth playback. Numeric speed and gap
labels use the preceding logged control sample; the gap includes that sample's swept interval.
After reaching the goal, a run holds its final pose until its paired run finishes.

## Chapters

| Video time | Content |
| --- | --- |
| 0:00 | World, method and replay disclosure |
| 0:07 | Crossing, seed 6000 |
| 0:55.92 | Oncoming, seed 6008 |
| 1:30.60 | Stop/turn, seed 6000 |
| 2:29.20 | Results and limitations |

Seeds 6000 for crossing and stop/turn are the first reserved evaluation seed.
Oncoming seed 6008 was selected **after** evaluation to illustrate an adverse close pass;
it does not represent the aggregate. Both mode panels use identical cameras and clocks.
The source ZIP checksum and per-case input hashes are in `demo_manifest.json` alongside the video.

## Rebuild

Install the root requirements and Pillow; install Webots R2025b and a working FFmpeg with libx264.
`imageio-ffmpeg` is one optional way to obtain a standalone FFmpeg executable:

```powershell
python -m pip install -r requirements.txt
python -m pip install imageio-ffmpeg
python -c "import imageio_ffmpeg; print(imageio_ffmpeg.get_ffmpeg_exe())"
python demo/build_demo.py --ffmpeg "FULL_PATH_PRINTED_ABOVE"
```

Run this from the repository root. `--preview` exports a short test clip instead.
The renderer reads `experiments/webots_paired_2026-11-24/raw_logs.zip` directly and verifies its hash;
no manual extraction is necessary. The Webots model URL is pinned to the R2025b source commit.
Fonts use Segoe UI on Windows and DejaVu Sans elsewhere.

## Live planning

```powershell
cd pedestrian_navigation
python run.py --planner reactive --scenario crossing --seed 3 --show
python run.py --planner predictive --scenario crossing --seed 3 --show
```

Each command runs an actual planner in the physics world and saves new logs. Keep both modes'
parameters and scenario seeds identical. Do not use replay outputs as evidence for a live run.

Verify complete decoding and regenerate encounter stills with:

```powershell
python demo/verify_demo.py --ffmpeg FULL_PATH_TO_FFMPEG
```

The camera view is overhead so the pedestrian cylinder does not hide the robot.
The two panels have identical projection, scale and lighting.
