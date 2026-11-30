# Clear planning videos from actual Webots logs

`animate_navigation.py` creates a side-by-side scientific visualization with a full-route overview and synchronized encounter zoom. This is a visualization of measured simulation output, not a new simulation or a camera recording of Webots. The logged planner is never rerun.

```powershell
python visualization/animate_navigation.py --reactive <reactive-run-folder> --predictive <predictive-run-folder> --output-dir visualization/output/new_case --ffmpeg <working-ffmpeg.exe>
```

Provide each mode's run folder containing `run_config.json` and a `00_*` trial directory, or the trial directory itself. The output directory must be new. Python requires Pillow; video export requires FFmpeg (the imageio-ffmpeg package can supply a standalone binary).

Outputs are a 75-second `route_planning.mp4`, a 12-second `encounter.gif`, its MP4 counterpart, `planning_preview.png` and a checksummed `visualization_manifest.json`. Video duration and frame rate can be adjusted using `--duration` and `--fps`. The complete measured trajectory is played at a stated, common rate; the final four seconds hold the measured terminal state. The GIF is a post hoc illustration around the observed minimum clearance, not a representative aggregate or selected evidence of superiority.

## What the viewer sees

- Large exact circular robot/pedestrian footprints; the robot's red heading arrow; person glyphs, stable IDs and measured walking/standing/turning labels.
- Grey dashed global route from the stored static route; white measured robot trail. With no map obstacle, the route is straight. No detour is invented to make A* appear busy.
- Teal chosen local continuation reconstructed by exact unicycle integration of the recorded command sequence. Lighter segments are the recorded braking tail. A missing plan stays missing; no rejected candidates are fabricated.
- Gold pedestrian model: current-position rings for reactive planning, dashed forecast arrows from the predictive log's causal velocity estimate. Forecasts are not future measured paths.
- A magenta cross for the logged local guidance target, the measured speed/gap, chosen velocity/turn command, and recorded guidance state.
- A full-route overview above the common encounter zoom. Both panels use the same simulation clock, camera centre and spatial scale. The latest measured state at or before each displayed time is used; data are not smoothed into a different trajectory.

Walking/standing/turning labels use current and past measured positions only. They describe observed motion, not internal pedestrian intent. A person waiting to cross may appear as standing. No future waypoint is used for the forecast or state label. The video checks whether realised pedestrian states are the same between modes. If responsive pedestrians take different paths, the caption says so; shared behavioral rules do not imply identical realised trajectories.

The dashed grey envelope around each person represents pedestrian radius + robot radius + the 0.20 m monitoring margin (a configuration-space display). It is not a certified safety boundary. The extra planning model buffer is not drawn. Footprints and map views use equal spatial scale. Objects outside the encounter zoom remain visible in the overview.

## Reproduction and checks

Source folders and SHA-256 hashes of all inputs and produced artifacts are recorded in the manifest. Stored continuation timestamps must be contiguous; raw trajectory/observation/diagnostic sample counts and timestamps must align. Successful and failed terminal states are both labelled honestly.

Run `python -m unittest discover -s visualization -v` for numerical geometry checks, including quarter-circle integration, retention of a recorded braking tail, and refusal to invent a missing or malformed plan. No original code, log, report or old video is rewritten.

Initial demonstration: `output/v9_oncoming56/` uses the difficult five-person oncoming development case at seed 56. It is a worked visualization example, not new independent evaluation.

## New responsive rover examples

`output/interactive_oncoming_110/` shows a reactive success and predictive timeout. `output/interactive_stop_turn_110/` shows a reactive timeout and predictive success. Both use the same seed and policies; realised pedestrian paths differ. These are one-seed DEVELOPMENT examples, not aggregate evidence of superiority. Current state labels use `pedestrian_states.jsonl` when present; otherwise motion labels are inferred from past observations.

## Actual onboard sensor recordings

`sensor_view.py --run <lidar-run> --output <new-directory> --ffmpeg <executable>` creates a 30 s MP4 and 12 s GIF. Left: native recorded RGB, held between 1.024 s samples. Right: raw lidar points, estimated obstacle tracks and the logged selected continuation. Lower panel: measured truth versus estimated pose for evaluation only, with equal x/y scale. The overview is not controller input. `lidar_wheel_reactive_110` illustrates drift failure; `lidar_gyro_reactive_110` a timeout; `lidar_gyro_predictive_110` a completed run with a margin violation. All are one-seed DEVELOPMENT examples; RGB recording is not camera-based perception.
