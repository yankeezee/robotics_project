# Team 19 · Offline replication

Recompute the Webots position experiments and the Raspberry Pi camera comparisons from recorded simulation evidence. The checks run locally on a computer. No Webots installation, remote login, physical camera, motors or detector weights are required.

The [method note](pi-study/continuation/POLICY.md) describes the candidate motions, camera geometry, prediction switches and passing rule. Start with the [matched-delay protocol](pi-study/continuation/paired/DESIGN.md), [outcomes](pi-study/continuation/paired/tables/groups.csv), [paired differences](pi-study/continuation/paired/tables/effects.csv) and [sensitivity analysis](pi-study/continuation/paired/tables/sensitivity.csv).

## Run the checks

Use the complete replication directory including both ZIP files. Keep the two archives side by side. Avoid editors or copy tools that normalize line endings in the frozen sources. The supplied Git attributes preserve file bytes. The commands below run from the directory containing this README.

The tested environment is 64-bit Python 3.13.11 on Windows, NumPy 2.4.2, OpenCV 4.13.0 and ONNX Runtime 1.24.2. The detector wrapper imports ONNX Runtime when Python loads the module. Offline replay feeds it stored detections and never constructs a detector session. In a new Python environment install the dependencies once, or use an environment that already provides them.

```sh
python -m pip install -r requirements.txt
python -B replicate.py --verify-only
python -B replicate.py
```

The first verification reads [SHA256SUMS.txt](SHA256SUMS.txt) with the Python standard library. The full command verifies the same digests, expands both archives into a temporary workspace, executes 13 offline checks and compares 27 regenerated CSVs. It removes its temporary workspace at exit. Keep Python assertions enabled. Numeric table comparisons allow absolute and relative tolerances of 1e-8. Expect several minutes of file I/O for approximately ten thousand small members.

To keep the extracted files and generated tables, specify a **new** directory. On Windows choose a short path, for example `--out C:\temp\t19-check`, if the default temporary path is long. The wrapper refuses to overwrite an existing destination.

```sh
python -B replicate.py --out t19-check
```

For manual inspection, `--unpack-only` skips the analysis after verifying and extracting the files. Choose a separate fresh destination. The commands after `cd` run from the expanded copy, leaving the publication intact.

```sh
python -B replicate.py --out t19-manual --unpack-only
cd t19-manual/pi-study/continuation
python -B test_policy.py
python -B analysis.py --out primary-rebuilt
python -B verify.py
python -B contrast.py
python -B paired/paths/check_sources.py
python -B paired/schedules/build.py --check --sources --audit
python -B paired/diagnosis/diagnose.py
python -B paired/crossover/check.py
python -B paired/crossover/differences.py
python -B paired/audit.py
python -B paired/live_check.py
python -B paired/replay_choices.py
python -B paired/analyse.py
```

## Contents and units of analysis

Paths in the table are relative to the expanded `pi-study/continuation` directory. Each row describes a different question. Many rows reuse the same paths, seeds, initial conditions or delay traces.

| Location | Runs | What can be checked |
| --- | ---: | --- |
| `runs/main` | 240 | 60 scripted starts × two rollout settings × two missing-point settings, ideal positions |
| `runs/visibility` | 720 | 60 starts × six first-acquisition schedules × two rollout settings |
| `runs/timed` | 360 | Early-yield rule with forecasting on the six acquisition schedules |
| `runs/yielding` | 320 | 80 starts including side controls × forecast × early yielding |
| `runs/rgb-*` | 50 | Early image-based checks, with and without simulated waiting for delivery, including stationary controls |
| `paired/crossover` | 48 | Eight earlier moving cases × two controllers × three timing rules, recomputed on a desktop |
| `paired/results` | 125 | 37 matched blocks with three or four controller variants |
| `paired/paced` | 8 | Uncached, wall-clock-paced adaptive runs with delays measured independently |

[positions.zip](positions.zip) contains the four position series, 17 HuNavSim source traces and the shared virtual avatar. [camera.zip](camera.zip) contains the camera series, simulation JPEGs, response records, physics logs and compressed crossover logs. The crossover design, progress and CSV files are readable directly beside its checker. The project includes the [Webots worlds](pi-study/continuation/worlds/), [matched worlds](pi-study/continuation/paired/worlds/), [controller source](pi-study/continuation/policy.py), [adaptive logic](pi-study/continuation/paired/adaptive.py), [detector wrapper](output/mono/pi/yolo.py), [path inventory](pi-study/continuation/paired/paths/README.md) and [delay builder](pi-study/continuation/paired/schedules/README.md). See the [avatar attribution](ATTRIBUTION.md).

The recorded HuNavSim walkers reacted to the upstream navigation system during their original simulation. During replay the walker follows those recorded points regardless of the new robot commands. Once a recording ends, the final point is held. The 10 additional paths contain only five distinct initial positions. The two timing realizations per path are related. Preserve each pair when resampling.

## Expected results

- The primary position table contains 240 rows of outcomes grouped into 60 starts. With the missing point frozen, forecast finished 44 of 60 and fixed rollout finished 16. With the missing point advanced, the counts were 40 and 16.
- The [matched audit](pi-study/continuation/paired/audit.json) covers 57,698 physics steps, 7,843 requests, 5,648 distinct JPEG files and 5,535 distinct decoded RGB arrays. All 125 endpoints are accounted for across the main comparison and secondary checks.
- On the ten additional HuNavSim paths under two response schedules, adaptive reached the goal in 15 of 20 conditions, original in 10, and strict in 9. Adaptive gained seven finishes relative to original and lost two. The descriptive 95% path-bootstrap interval for the difference spans −10 to +60 percentage points. Requiring at least 20 cm leaves only 5, 4 and 3 finishes, respectively.
- The 8 independently paced follow-ups produced 5 finishes, 1 overlap and 2 timeouts. They contributed 535 further requests. [Decision replay](pi-study/continuation/paired/replay_choices.py) recomputes 8,378 controller responses across both camera batches from archived encoder deltas, JPEGs and detection boxes. It excludes execution-time measurements from numeric agreement.
- The [desktop crossover](pi-study/continuation/paired/crossover/replication.csv) reproduces the outcomes of all 16 historical same-schedule trials. Small floating-point path differences and different JPEG bytes can still occur.

## What the archive establishes

A finish requires positive sampled clearances and reaching within 0.18 m of the goal by 20.16 s. Overlap is evaluated geometrically every 32 ms. A positive measured gap does not demonstrate physical safety, pedestrian comfort or robustness outside these scenes. The uniform-floor assumption in the camera rule is specific to the virtual corridor.

The main camera experiment used a real Raspberry Pi for perception and control. Webots waited for computation and released replies according to fixed schedules. The detector could reuse exactly matching decoded images. Those timings cannot measure live inference throughput. The eight uncached follow-ups use a separate delivery process and should be reported separately.

The public package preserves the historical designs and logs. A digest match checks consistency with the distributed records, without independently authenticating the original collection process. The detector weights are excluded. [source_map.json](pi-study/continuation/source_map.json) stores the recorded detector SHA-256. The checks compare reported model identities to that digest. If supplied independently at `output/mono/pi/native.onnx` in the expanded workspace, the file must also match before the checks will accept it.

Five transport constructors in the published source raise an offline-only error. [public_archive.py](pi-study/continuation/public_archive.py) verifies the archived original digest and the published digest separately for those exact paths. Every other frozen source reference requires its original digest. The mapping also documents edits to four offline checkers and the path and schedule instructions. System-specific launcher files, private connection details, detector weights and real camera imagery are excluded. Running these checks reproduces the analysis and controller decisions from evidence. It does not rerun detector inference, recreate the live communications stack or operate a robot.
