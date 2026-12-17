# Team 19 · Controlled prediction experiment

This protocol and the case generator are fixed before evaluating the 60 test starts. No outcomes informed the seed list. This is an internal protocol, not an external preregistration. The target is a single scripted walker in a 4.2 m wide corridor with ideal position observations. It tests control logic in a limited setting. It does not evaluate detection, identify a best camera configuration or establish real-world safety.

## Question and decision rule

Does using estimated pedestrian velocity throughout planning change the probability of reaching the goal without geometric overlap when a single scheduled measurement is missing?

**Primary outcome.** A run succeeds when the robot reaches strictly less than 0.18 m from (3.2, 0) by 20.16 s and both minimum signed contour gaps, to the pedestrian and the walls, stay strictly positive. An overlap, wall strike or timeout counts as failure. The denominator includes all assigned starts. No run is dropped for poor tracking, missed action, solver failure or an unexpectedly early finish.

**Primary contrast.** Each seed is one block of four runs. With P denoting predictive rollout and M denoting propagation during the missing measurement, take the difference between P on and P off at each fixed M, then average the two differences within the block. The estimand is the mean of these 60 differences, in percentage points. Positive values favour predictive rollout. Use a two-sided 95% percentile bootstrap over complete blocks, drawing 20 blocks with replacement inside each family, 10,000 resamples, fixed RNG seed 261216. If all differences coincide, the empirical interval is degenerate and provides no bound on rare failures. Do not equate an interval containing zero with equivalence.

**Secondary comparisons.** Report all four cells and the two fixed-M paired comparisons, the analogous main effect of M, and the difference between the two P effects (M on minus M off). Report the three families separately as descriptive subgroups. For each fixed-factor contrast, give concordant and discordant success counts. Summarise signed minimum pedestrian and wall gaps, person overlap, wall contact, timeouts, entry into the 0.20 m pedestrian margin, and elapsed time below 0.01 m/s measured over 192 ms windows. Paired travel time, length and waiting differences are descriptive medians only where both runs succeed. All-run waiting can be artificially low after early failure. Show missing-observation delivery and application rates. Report no efficiency advantage without examining failures and gaps together. No formal non-inferiority or safety claim is planned.

## Four policies and shared inputs

Each start is run once for each Boolean pair (P,M). P changes only the velocity used in the planning rollout. M changes only the position used at the masked update, either holding the last filtered point or extrapolating it to the update time. Retain the same observation history and estimated velocity for all policies. Keep geometry, actuator limits, control period, solver configuration, timeout, initialization and recovery rules fixed. Simulator truth supplies only current observations at the scheduled updates, with the same single omission. Future script parameters and future samples are unavailable to the planner. Compare repeated starts, not identical rendered frames.

## Locked case generator

Use `scenarios.cases()` and `scenarios.person(case,t)` directly. Each seed has its own pseudorandom stream. Sides are independent fair draws, with no mirrored copies. The 60 starts provide 240 runs. Simulation steps are 32 ms, with a control update every six steps. The missing sample is rounded to the closest update around the nominal interaction, independent of policy. One lost 192 ms sample leaves 384 ms between successive valid observations. There is no no-loss arm, so this study cannot establish the causal cost of losing a sample or the optimal duration of extrapolation.

| Family | Seeds | Schedule |
|---|---|---|
| cross | 26121700–26121719 | Cross at x in [1.48, 2.26] m. Centre crossing ranges from 1.45 s before to 1.45 s after a reference arrival x/0.34 + 0.55 s. Omit a sample 0.38–0.84 s before the crossing, before rounding. |
| oncoming | 26121800–26121819 | Walk toward decreasing x from [3.12, 3.78] m at 0.57–1.04 m/s, lateral offset 0.19–0.67 m with gradual drift up to 0.09 m. Omit a sample 0.52–1.13 s before nominal meeting. Finish behind the start. |
| stop_turn | 26121900–26121919 | Approach a crossing and come to rest near the centre 0.46–1.52 s before reference arrival. Pause 0.38–1.32 s and either go back (11 cases) or continue (9 cases). Omit a sample 0.08–0.42 s before coming to rest. |

Motion is continuous with finite acceleration and a rest-to-rest trapezoidal speed profile. The walker radius is 0.30 m and the robot starts at (0,0) facing +x with maximum forward speed 0.34 m/s. The walker stops away from the nominal route. The oncoming case deliberately uses the same width as the other families. The change from the original proposal to one walker, common width, shorter deadline, revised goal radius and factorial control comparison restricts interpretation.

## Integrity and scope

Check all assigned seeds, family labels, mask schedules, four unique policy combinations, unique run keys, finite metrics and consistency of reported outcomes before analysis. Report initial-pose spread and omitted-action counts. Keep and explain discrepancies. An incomplete batch cannot support the primary result. If infrastructure fails, document the affected cases and repeat the same assigned conditions without changing the protocol. Retain any later redesign as a separate experiment. Intervals describe sensitivity to the sampled scenario parameters, not uncertainty across hardware, people or settings.
