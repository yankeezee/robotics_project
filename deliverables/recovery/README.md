# Shared controller recovery: V9

Start with [controller/run instructions](../../docs/RECOVERY_CONTROLLER.md), [retained iterations](ITERATIONS.md) and the [prospective evaluation declaration](../../docs/RECOVERY_EVALUATION_PLAN.md).

The final development suite passed54/54 runs (three scenario families, counts1/2/5, seeds30-32), with no collisions, timeouts or pedestrian-margin violations. Its worst pedestrian gap was0.335m; worst static/wall gap0.291m. Four empty/static controls also passed. These are development checks; the reserved validation is a separate cohort.

The original single-person report and video remain in `../report/` and `../video/`. This supplement does not replace their original120-run sample. New files will include `recovery_report.tex`/PDF, a five-person recorded Webots replay and complete validation results. Always distinguish a recorded replay from a live planner run.

The hard modelled gap is0.20m. The extra0.10m pedestrian reserve is preferred and can be used explicitly in contingency; its use is logged. Immediate static stopping, full dynamic manoeuvre checking and terminal stopping are shared by both modes. This is a changed common controller, not a prediction-only ablation.

From a Git checkout, rebuild the report after both cohorts finish:

```powershell
python deliverables/recovery/build_report.py --development experiments/webots_recovery_v9_development --evaluation experiments/webots_recovery_v9_evaluation --version V9 --tests 117 --compile
```

The compilation requires pdfLaTeX; source figures are taken directly from the audited analysis folders. The builder verifies equal runtime/tool/configuration freezes before comparing the development and reserved cohorts. Failed versions are retained in their own directories and are never overwritten.

## Completed reserved validation

All30 runs on reserved seeds8000-8004 reached the goal: no collision, timeout or pedestrian-margin violation. Worst pedestrian gap0.335775m; worst wall/static gap0.293961m; all300 declared per-run events were reached. Both modes use the exact source/configuration/tool freeze47d27a340608. The median paired time/path/wait/gap differences are0.000 at three-decimal precision in each family; no predictive superiority is claimed.

[PDF supplement](recovery_report.pdf) · [LaTeX](recovery_report.tex) · [video, 2:21](video/pedestrian_navigation_demo.mp4) · [figure](figures/paired_validation.png) · [all data](../../experiments/webots_recovery_v9_evaluation/RESULTS.md)

The video is a synchronized Webots rendering of measured trajectories from the first declared reserved seed8000, played at1.25x for both modes. It is a replay, not an additional live experiment. Its source archive, input hashes and full3530-frame decode check are saved beside it.
