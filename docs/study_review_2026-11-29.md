# Evidence review, 29 November 2026

The supplied report uses the correct six-metric outcome totals from the prospective Webots evaluation: 60 successes per mode, no collisions/timeouts, and 2 reactive versus 3 predictive oncoming runs below the 0.20 m monitoring threshold. No result suggests a general safety guarantee. All original logs and frozen experiment artifacts were retained.

A self-contained corrected report is in `deliverables/report/main.tex` and `main.pdf`. The original partner source and PDF are preserved alongside it. Reproducible retrospective diagnostics are in `deliverables/report/analysis/`; see that directory's parent README for definitions and exact results.

The principal scientific correction is to qualify causality. The common proximity rule is active in most crossing and stop/turn control steps, but activation alone cannot establish that it caused the similarity, nor that physics was unimportant. A future matched 2x2 ablation should vary pedestrian model (reactive/predictive) and proximity-rule state, while keeping geometry, horizon, rollout, objective, passing guidance, braking, seeds, constraints and metrics fixed. Passing guidance should be ablated separately. Use new development seeds for debugging and new reserved seeds for any prospective evaluation, with failure cases retained.

The report now distinguishes sampled states from swept geometric collision checks, records the shared 0.10 m planning buffer, distinguishes command braking onset from physical stopping, excludes the terminal outcome row from control-step shares, and labels estimator-response analysis as post hoc. It also avoids claiming the nine Webots unit tests are additional to the original 45.

The primary single-pedestrian sample is kept separate from November29 verification and multi-pedestrian development. No new held-out evaluation or ablation is implied by adding new scenarios. The completed demo should identify recorded-trajectory replay and use the same playback speed and clock for both modes.

One nontechnical item remains for the authors: the contribution paragraph conflicts with the baseline ownership described elsewhere in the supplied report and README. No authorship was inferred or reassigned by the review.
