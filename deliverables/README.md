# Latest completed controller: V9

[Recovery report PDF](recovery/recovery_report.pdf) · [LaTeX source](recovery/recovery_report.tex) · [five-person video, 2:21](recovery/video/pedestrian_navigation_demo.mp4) · [paired comparison plot](recovery/figures/paired_validation.png)

V9 passed54/54 development trials,30/30 reserved-seed trials with five pedestrians, four empty/static controls, and the two-run fast-oncoming regression. The reserved cohort had no collisions, timeouts or pedestrian-margin violations; minimum observed pedestrian gap0.336m. These finite simulation results do not establish general safety. See [run instructions](../docs/RECOVERY_CONTROLLER.md) and [retained failed iterations](recovery/ITERATIONS.md).

The original120-run study and its report/video remain separate below.

---

# Final project package

## Review and present

- [Comparison video, 2 min 39 s](video/pedestrian_navigation_demo.mp4): synchronized Webots replay of measured trajectories, 1.25x speed for both planners.
- [Video source and reproducibility manifest](video/demo_manifest.json).
- [Corrected report source](report/main.tex) and [compiled report](report/main.pdf).
- [Report evidence review](../docs/study_review_2026-11-29.md), including diagnostic calculations and interpretation limits.
- [Primary experiment results](../experiments/webots_paired_2026-11-24/RESULTS.md), [comparison plots](../experiments/webots_paired_2026-11-24/analysis/comparison_dashboard.png) and [raw logs](../experiments/webots_paired_2026-11-24/raw_logs.zip).
- [Fresh live Webots verification](../experiments/webots_final_verification_2026-11-29/RESULTS.md): six runs, seed 3, both modes across all three original scenarios.

The original 120-run comparison remains the primary evaluation. The new multi-person scenarios
are a separate development extension. Do not pool their outcomes with the frozen one-person study.
The video is a replay for presentation; the six fresh verification runs execute the planners.

## Multi-pedestrian development extension

[Detailed supplement](report/MULTI_PEDESTRIAN_SUPPLEMENT.md) and [all 12 new runs](../experiments/webots_multi_development_2026-11-29/RESULTS.md).
Six two-person runs succeeded; all six five-person runs collided with a pedestrian walking into the stopped robot.
Two-person crossing and stop/turn also breached the 0.20 m clearance threshold.
This controller has a demonstrated crowding limit; the extension does not establish reliable navigation around five people.
The five-person stop/turn trials ended before any stop/turn event, so they do not test robustness to that event.

The [behavior-program documentation](../docs/MULTI_PEDESTRIAN_BEHAVIORS.md) describes the optional scenarios.
The [research notes](../docs/research/2026-11-29_pedestrian_behaviour.md) cite primary sources and explain future comparison designs.

## Demonstrate live

Use the commands in [demo/README.md](../demo/README.md). For a presentation, play the video at slide 6;
keep it downloaded locally so network access is unnecessary.
The original presentation is a PDF supplied by Sophia; the editable slide source was not provided.
The video can be played directly from this package without relying on a PDF viewer's media support.

## Interpretation to use in the presentation

Both planners reached the goal in 60/60 original cases without recorded collisions or timeouts.
There was no median travel-time improvement with prediction in these tested conditions.
Oncoming encounters entered the 0.20 m margin in 2/20 reactive and 3/20 predictive runs.
Therefore describe the result as collision-free in the tested cases, rather than claiming all
comfort margins were satisfied. The shared caution layer is a plausible explanation for similar
behavior; the present experiments do not isolate it causally.

The table of planner-mode shares is descriptive. The report analysis excludes the terminal
measurement row because it does not represent an executed command. This slightly changes the
rounded percentages in the partner's original report and slides.

## Submission and handoff

Keep the report PDF, video, code, requirements, run instructions, frozen configuration, seeds,
raw logs and analysis together. Review the author-contribution wording with both authors.
The integration branch remains separate from `main`.

## Package verification

The final integrated test suite passes **69 tests**. All primary and new experiment artifact hashes and report manifest hashes were checked. The video decodes all 3,980 frames without errors. See [verification_summary.json](verification_summary.json).
