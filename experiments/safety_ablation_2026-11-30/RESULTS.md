# Safety/progress ablation — 30 November 2026

One oncoming development seed (110), 75 s timeout, same rover, control limits, pedestrian policy and latent events. Initial physical states match within 1e-9. This is a targeted controller ablation, not a population success rate or held-out evaluation.

| Shared controller | Planner | Outcome | End time (s) | Waiting (s) | Min gap (m) |
|---|---|---|---:|---:|---:|
| Original | reactive | success | 64.832 | 16.576 | 0.164 |
| Original | predictive | timeout | 75.008 | 61.888 | 0.171 |
| Margin recovery | reactive | success | 44.992 | 7.488 | 0.185 |
| Margin recovery | predictive | success | 64.448 | 16.832 | 0.138 |
| Protected reserve | reactive | success | 65.920 | 13.248 | 0.149 |
| Protected reserve | predictive | timeout | 75.008 | 46.080 | 0.135 |
| Near-field guard | reactive | success | 74.880 | 21.568 | 0.226 |
| Near-field guard | predictive | timeout | 75.008 | 59.520 | 0.144 |

![Comparison](comparison.png)

All runs remain in the table. End time and waiting in a timeout are censored at termination; they must not be interpreted as completed travel efficiency. There are no collisions in these eight runs, but all except the near-field reactive run enter the 0.20 m monitoring margin.

Margin recovery solves the original liveness trap in this seed but still violates clearance. Protecting the extra model reserve does not improve predictive clearance and restores a timeout. The common near-field guard improves reactive minimum gap to 0.226 m while predictive still times out at 0.144 m. None of the experimental options establishes a generally safe or superior controller.

The near-field variant gives BOTH planners a causal two-position velocity estimate and a 0.4 s acceleration uncertainty envelope. Its baseline is therefore reactive navigation WITH a common short-horizon guard, not pure stationary-person reactive navigation. Beyond that guard, stationary versus constant-velocity rollouts remain the navigation-model difference. The two original controller variants remain available unchanged by default.

At the predictive near-field minimum (65.152 s), the preceding decision had zero feasible candidates and 104 guard rejections, followed by bounded braking. A checked planner action must be distinguished from this unchecked fallback: braking can still leave the robot exposed to a moving person. This is the next controller limitation to investigate, rather than claiming the guard guarantees safety.

Raw observations, bot states, commands, diagnostics, complete source snapshots, configurations, seeds and independent audits are archived in each source dataset. `inputs.json` hashes the inputs used here. Actor violations of their own 1 cm policy buffer remain logged separately; the actor policy is heuristic and not a validated human model.
