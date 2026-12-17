# Team 19's pedestrian navigation study

The site runs as static HTML, CSS and JavaScript. Open `occlusion.html` to use it offline, or publish this directory on GitHub Pages with `.nojekyll` and the asset directories intact. Relative paths also support project sites hosted below a repository name.

Open `play.html` to steer a pedestrian with arrow keys, WASD, or the on-screen controls. The interactive lab is a simplified browser simulation. The recorded replay pages draw the trace files from Webots and HuNavSim.

## What the replay shows

- The homepage's Recorded runs section links to the four GIFs used in the defense. The website copies in `assets/defense/` match the source files in `../presentation/animations/`.

- The main replay covers all 128 eligible HuNavSim runs. Choose one of eight cases per scene, then select visibility and approach speed. Case 03 opens by default.
- The secondary replay covers all 48 archived fixed-speed runs across eight cases. Case 44103 opens by default.
- Adaptive passing pairs 16 new LiDAR-driven passing trials with the original predictive controller at standard speed. Case 03 is a development example. The other seven cases contribute to the validation summary.
- Fixed holding point retains the earlier follow-up with the longer deadline.
- Pedestrian behavior tests replay the 84 runs across four HuNavSim behaviors and their independent-actor repeats.
- `passing.html` compares all four controller policies in the 30 matched settings from the passing ablation. Its gallery offers 10 synchronized GIFs, videos and final-frame stills, plus native Webots pose renders.
- Each matched pair loads on demand from `assets/replays/`, including when opening the site directly from disk. The GIF and video still illustrate the preselected cases at standard approach speed.
- The robot path, route, pedestrian truth, tracker states and estimated velocity are drawn from logs. A dotted forecast is the recorded track estimate extrapolated over the run's configured horizon.

## Rebuild the website data and media

The Python data importer takes the archived replay and its fixed-speed summary. Pass the final HuNavSim run-directory path once per study family. Each accepted run directory contains `meta.json`, `summary.json`, `trace.jsonl`, and `exit_code.txt`. The importer requires a successful simulator process, zero invalid lidar frames, and at least one HuNavSim call. Valid collision and timeout outcomes are included.

```powershell
python tools/pack_replay.py --legacy-replay PATH_TO_ARCHIVED_REPLAY.html --legacy-effects PATH_TO_FIXED_SPEED_EFFECTS.json --study PATH_TO_MAIN_CROSSING_RUNS --study PATH_TO_MAIN_ONCOMING_RUNS --analysis PATH_TO_STUDY_SUMMARY.json --oncoming-audit PATH_TO_INDEPENDENT_ONCOMING_AUDIT.json
python tools/render_media.py --ffmpeg PATH_TO_FFMPEG
python tools/pack_replay.py --refresh-assets
```

For adaptive passing, add `--passing-trials` for both recorded run directories and `--passing-summary` for the audited summary. For the earlier comparison, use `--yield-trials` and `--yield-summary`.
For the behavior study, add `--behavior-stress` and `--behavior-summary`, plus `--behavior-ungrouped` and `--behavior-ungrouped-summary` for the independent-actor repeats.

To rebuild the four-way replay, use `python tools/pack_passing_lab.py RUNS RESULTS FIGURES --ffmpeg PATH_TO_FFMPEG`, where `RUNS` is the extracted passing archive, `RESULTS` is its independently verified result directory and `FIGURES` contains the PNG output from `paper/plot_passing.py`.

The media renderer requires Pillow, Matplotlib, and an FFmpeg build with the `libx264` encoder. It creates a browser-compatible silent H.264 MP4 and a looping GIF. Static figures are also available as PNGs in `assets`. The native stills are from pose replay or original Webots camera output. Docker Desktop is a direct software screenshot. Captions in `photos/captions.md` record their origins. The Webots pose exporter in `tools/webots_media` uses the project's world and rover mesh, with the camera overlay omitted in a temporary rendering copy.

The container export mounts the experiment `study` directory at `/study`, the project's `pedestrian_navigation` directory at `/project`, `tools/webots_media` at `/tools`, and the destination folder `photos` at `/photos`. Run `bash /tools/render_poses.sh runs crossing` and `bash /tools/render_poses.sh oncoming-runs oncoming` in the same Linux Webots runtime image used for the experiments.

Place the compiled manuscript in `downloads/paper.pdf` and refresh the asset metadata to expose the download link.
