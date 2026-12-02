# Manuscript and presentation guide

`main.tex` is the article source. It opens with the HuNavSim experiment and follows with the controlled, fixed-speed Webots study. The shorter physical-screen and trajectory checks are supporting evidence. The three scripted cohorts have separate outcome tables and should never be combined into one sample.

## Build the paper

Run either command set from this directory. The figure PDFs and run tables are bundled.

```sh
pdflatex -interaction=nonstopmode -halt-on-error main.tex
pdflatex -interaction=nonstopmode -halt-on-error main.tex
```

```sh
tectonic -X compile main.tex
```

Rebuild the supporting figures with `python plot_scripted_cohorts.py` using Python 3 and Matplotlib. The script checks the number of matched blocks and the direction of the timing interaction before plotting.

Use the audited main summary and frozen plans to rebuild the HuNavSim figures. Run the independent trace check against the per-case files after extracting their archives.

```sh
python plot_hunav.py ../study/analysis/study_summary.json
python plot_protocol.py ../study/runs/plan.json ../study/oncoming-runs/plan.json
python check_interactive.py ../study/runs
python check_interactive.py ../study/oncoming-runs
```

## Supporting-data provenance

| Study | Scenario blocks | Runs | Archived log bundle | SHA-256 |
|---|---:|---:|---|---|
| Fixed-speed timing | 8 | 48 | `reveal_main_raw.zip` | `385b93df16c6f36585428746d425af1f55d73faf922639b0726b112699cdd504` |
| Physical screen | 12 | 48 | `main_visibility_raw.zip` | `64372857bacfff7c2bf3e81ec1117806c8674fdab8f1c64b7f78b5610cac9556` |
| Crossing behavior | 6 | 36 | `behavior_raw.zip` | `50f7ec735e9d211605926782bf58d046e451463e79f611589a9554d48a3acabf` |

The `data/` folder holds the original run-level tables, frozen plans, and the audit records used for the scripted results. The archives listed above are the original source and log bundles. Calibration, exploratory development, and the initial oracle experiment are separate from these three samples.
