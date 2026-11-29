# Recovery iterations and separate validation cohorts

All numbers below come from actual Webots trial summaries. Each row is a separate cohort; rates from different case mixes are not pooled or interpreted as a count-only ablation. All failed versions and raw archives remain available.

| Revision / batch | Scope | Runs | Success | Collision | Timeout | Pedestrian gap <0.20m | Worst pedestrian gap (m) |
|---|---|---:|---:|---:|---:|---:|---:|
| [Initial multi-person](../../experiments/webots_multi_development_2026-11-29/RESULTS.md) | seed30; counts2/5 | 12 | 6 | 6 | 0 | 10 | -0.020 |
| [V1](../../experiments/webots_recovery_v1_dev30/RESULTS.md) | seed30; counts2/5 | 12 | 7 | 5 | 0 | 9 | -0.014 |
| [V2](../../experiments/webots_recovery_v2_dev30/RESULTS.md) | seed30; counts2/5 | 12 | 10 | 1 | 1 | 1 | -0.004 |
| [V3 slow oncoming](../../experiments/webots_recovery_v3_oncoming30/RESULTS.md) | seed30; oncoming5 | 2 | 2 | 0 | 0 | 0 | 0.310 |
| [V3 hard oncoming](../../experiments/webots_recovery_v3_oncoming56/RESULTS.md) | seed56; oncoming5 | 2 | 0 | 1 | 1 | 2 | -0.028 |
| [V7 hard oncoming](../../experiments/webots_recovery_v7_oncoming56/RESULTS.md) | seed56; oncoming5 | 2 | 2 | 0 | 0 | 0 | 0.234 |
| [V8 hard oncoming](../../experiments/webots_recovery_v8_oncoming56/RESULTS.md) | seed56; oncoming5 | 2 | 2 | 0 | 0 | 0 | 0.234 |
| [V8 matrix](../../experiments/webots_recovery_v8_development/RESULTS.md) | seeds30-32; counts1/2/5 | 54 | 48 | 0 | 6 | 0 | 0.201 |
| [V9 pilot](../../experiments/webots_recovery_v9_stopturn30/RESULTS.md) | seed30; stop/turn5 | 2 | 2 | 0 | 0 | 0 | 0.417 |
| [V9 development](../../experiments/webots_recovery_v9_development/RESULTS.md) | seeds30-32; counts1/2/5 | 54 | 54 | 0 | 0 | 0 | 0.335 |
| [V9 reserved validation](../../experiments/webots_recovery_v9_evaluation/RESULTS.md) | seeds8000-8004; count5 | 30 | 30 | 0 | 0 | 0 | 0.336 |

## What the iterations established

Initial failures were not caused by overlapping pedestrian scripts. People followed nonreactive paths into a stopped robot. V1 improved only part of that suite, worsened some close passes and moved crossing failures to the next person. V2 fixed crossing/stop-turn on seed30 but retained a predictive oncoming collision and reactive deadlock. V3 passed seed30 oncoming but failed the deliberately faster seed56. These are development observations, not held-out performance estimates.

V4-V6 were kinematic design probes rather than new Webots outcome cohorts. A six-second truncated kinematic timeout is not a failed120-second navigation trial. The probes isolated the immediate-stop constraint against moving people, insufficient candidate coverage and receding-horizon postponement. A small offline primitive search found routes satisfying the hard20cm gap but not the stronger30cm nominal reserve within the searched family; this does not prove global infeasibility.

V7 used the same curved primitive for its first command and continuation, allowed full dynamic escape before terminal braking, retained immediate stopping for static geometry and logged use of the extra model reserve. Both modes cleared the fast seed56 but took96.384s. V8 prioritised a fully checked cruise primitive and reduced this case to38.720s with the same approximately0.234m minimum gap.

The full V8 matrix exposed a different problem: six stop/turn5 timeouts. The robot reached the goal x-coordinate on a side lane, flipped its inferred forward direction and orbited. One such physical wall gap fell slightly below the model threshold. These failures remain recorded.

V9 releases the passing commitment when a direct current-position corridor to the actual goal is clear, then uses bounded turn-first goal tracking. The stop/turn5 pilot finishes in52.480s with a0.417m minimum pedestrian gap. The full V9 matrix passed54/54 runs with no collisions, timeouts or pedestrian-margin violations; four additional empty/static controls passed. Consult the frozen protocols for exact source/configuration and the final reserved row once complete.

## Method changes that must be disclosed

The hard modelled gap remains0.20m. The extra0.10m pedestrian-model buffer becomes a preferred, explicitly logged reserve in the selected manoeuvre rather than an unconditional hard constraint. Static stopping remains required; moving people are checked over the manoeuvre and terminal stop rather than requiring an unsafe stop mid-escape. The horizon, guidance, objective continuation and candidate policy changed together; this is a new shared stack, not a prediction-only causal ablation.

Only the pedestrian motion model differs between reactive/predictive modes within each cohort. All limits, parameters, scene scripts, seeds and initial physical states are paired. Travel-time/path differences are meaningful only for jointly successful pairs. Short failure duration is not efficiency.

## Scope limits

Ground-truth sensing, nonreactive people, a walkway-specific edge prior, one crossing per ID and free retreat space restrict generalisation. A static edge person may cause waiting until timeout. No real-world safety guarantee or statistical superiority is inferred. The original120-run study is unchanged and remains separate from this extension.

The exact final V9 configuration also passed the fast oncoming seed56 under both planners in Webots:35.776s, minimum gap0.234m. This is a separate development regression, not extra held-out evidence.
