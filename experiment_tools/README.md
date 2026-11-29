# Separate recovery-version experiments

These tools keep every controller revision in a new experiment directory. They do not rewrite the original120-run benchmark or the failed initial multi-person suite.

## Run a development version

From the repository root, after all source edits have stopped:

```powershell
python experiment_tools/run_recovery.py --development --seed-start 30 --trials 1 --counts 1 2 5 --families crossing oncoming stop_turn --parameters recovery_parameters.json --output-root experiments/webots_recovery_v1_seed30 --workers 2
```

The parameter file may contain shared overrides such as `{"recovery_enabled": true}` once that parameter exists in the controller. `Parameters` expands overrides into complete values, and every run receives the same saved `parameters.json`. Recovery is not silently enabled by the runner: inspect the saved configuration. Count1 maps to the legacy original scenario, while count2/5 maps to its `multi_*` family. This distinguishes regression checks from new stress cases.

For seeds30-32 use `--trials 3`. A prospective evaluation requires committed source, no uncommitted repository changes, unused reserved seeds at least8000, and omission of `--development`. This minimum seed threshold is a guard, not proof that a seed has never been used; choose and record fresh seeds before tuning. Empty/static controls can be run separately with the existing `pedestrian_navigation/run.py` launcher.

The runner freezes runtime source plus every Python file in this directory. The combined archive includes the runner and analysis code even though the Supervisor's existing `source_snapshot.zip` lists runtime source only. Protocols contain both manifests. A fresh Webots process is launched for each seed/scenario/mode, with fixed simulation clock and alternating mode launch order. Unique ephemeral ports allow two independent workers. Source hashes are checked before launch and after completion. A changed source or configuration requires a new version, not continuation of the old one.

## Resume or analyze

Repeat the original command with `--resume` to reuse complete audited trials and launch cases that have no output folder yet. Existing incomplete folders are refused rather than overwritten. Preserve them for diagnosis and create a new output root when necessary.

Repeat the original options with `--analyze-only` to audit all completed trials and regenerate analysis without launching Webots. Pass the saved `--parameters <output-root>/parameters.json`, original seed range, counts, families and phase. Both resume and analyze-only require identical source/tool manifests. They do not mix runs from different controller versions.

For analysis of already audited results only, without runtime imports or launching simulation:

```powershell
python experiment_tools/analyze_recovery.py --experiment experiments/webots_recovery_v1_seed30
```

This last command is a reporting tool, not a replacement for the strict per-trial/pair audit in `run_recovery.py`. It verifies expected case identities and complete pairs, but does not independently redo the simulation geometry audit.

## Outputs and interpretation

- `protocol.json`, `cases.json`, `parameters.json`, `frozen_source.zip`: prospective declaration, complete scripts/config and both source manifests.
- `progress.json`, `integrity_audit.json`: completed jobs, errors, raw metric checks and identical starting states/configuration within every pair.
- `raw/` and `raw_logs.zip`: complete successful and failed trial artifacts, including observations, trajectories, diagnostics and runtime snapshots.
- `summary.csv`: every terminal outcome and its raw metrics.
- `analysis/metrics_by_family_count.csv`: success, collisions, timeouts, clearance violations and all six requested metrics for each family/count/planner.
- `analysis/paired_differences.csv`: success outcomes and per-pair differences. Time and path differences are blank unless both planners succeed.
- `analysis/event_coverage.csv` and JSON: whether each scripted event happened before the trial ended; failures before a turn cannot test that turn's effect.
- `analysis/comparison.png` and SVG, `RESULTS.md`, `artifact_manifest.json`: descriptive plots, readable tables, checksums.

Gaps and waiting include all outcomes. Waiting in failed runs is censored by earlier termination and should be interpreted with outcome counts. Travel time/path use jointly successful pairs only. Failure terminal times and distances are not efficiency gains. Larger positive clearance differences favour the predictive planner; negative time/path/wait differences favour it when the comparison populations are appropriate. Population changes also change initial spacing/stations, so these are not pure count-only causal comparisons. No significance or physical safety guarantee is claimed.

Run helper verification with `python -m unittest discover -s experiment_tools -v`. The tests ensure failed cases do not contaminate successful efficiency statistics, reject missing/duplicate pairs, preserve original scenario naming and refuse source changes on resume.
