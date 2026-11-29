# Shared recovery planner: design review

29 November 2026. This document proposes a new controller revision for development. It does not change runtime code or claim that the revision has passed Webots validation. The existing frozen single-person study and failed multi-person development batch remain separate evidence.

## What needs to change

The inspected seed-30 failures expose two different limitations. In five-person crossing and stop/turn, a person starts moving slightly behind the robot and is not acquired by the forward-only passing heuristic. Both modes then brake and are struck by the nonreactive person at 12.416 s. In five-person oncoming, the person is correctly selected, but the robot stops before creating adequate lateral clearance. The predictive mode detects an inadmissible rollout earlier and stops earlier. These observations are recorded in the diagnosis appendix of `2026-11-29_pedestrian_behaviour.md` and the raw development logs.

The smallest useful revision should address the common navigation policy, rather than alter the people to fit the controller. Keep the pedestrian scripts, robot geometry, hardware limits, prediction horizon and geometric margins unchanged. Give both modes the same new candidate generator, guidance, objective and recovery rules; their only algorithmic difference remains the pedestrian-position function inside trajectory checks.

This proposal is a velocity-sampling controller with short control-sequence candidates. It should not be presented as an exact implementation of DWA, MPC, ORCA or a new safety theorem. The original DWA derives a reachable velocity window and tests admissibility with respect to stopping. That is useful design background, but does not establish that a stationary robot is safe from independently moving people. [Fox, Burgard and Thrun, author-institution publication page](https://publications.ri.cmu.edu/the-dynamic-window-approach-to-collision-avoidance), [earlier full conference paper](https://publications.ri.cmu.edu/storage/publications/pub_files/pub1/fox_dieter_1996_1/fox_dieter_1996_1.pdf).

## Minimal architecture

Use an explicit controller-revision selector so the old study remains executable from its snapshot. The new revision needs three shared components:

1. A small set of route targets or lanes computed from current geometry, including relevant people behind the robot.
2. A generator of first-step commands followed by acceleration-aware tracking sequences.
3. One common trajectory validator for all people, static obstacles and walls, plus a narrowly scoped rule for overriding the radial slowdown heuristic.

Keep the estimator update exactly once per observation. Cache only pure position-model queries at the requested future time. Guidance must not receive scripted paths, scenario labels, seed-specific rules or the planner mode. Stable pedestrian IDs should be used for any latched person association; a stored list index is unsafe if observation ordering changes.

## Shared lane selection from current geometry

Generate a small deterministic set: the nominal route, the robot's current lateral position, feasible left/right passing lanes around each relevant person, and conservative interior wall lanes. Include people slightly behind as well as ahead. Use the same longitudinal neighbourhood in both modes; this filter only reduces guidance proposals, never removes people from collision checking.

For each proposal, account for all nearby current pedestrians, not only the person that created the target. A target safely above one person can put the robot into a second person. Use the existing robot/person radii and margins when screening targets, and validate the complete curved route afterward: a clear endpoint is insufficient. With the current values, the pedestrian centre exclusion distance used by the rollout is 0.14 + 0.25 + 0.20 + 0.10 = 0.69 m, including the planning reserve. Preserve the distinction between this internal reserve and the 0.20 m reporting threshold.

Use a preference or short-lived latch to avoid alternating between left and right on successive updates. Release or replace a latched lane immediately when it fails validation; hysteresis must never preserve an unsafe option. Do not infer that a crossing person is harmless merely because their x-coordinate is behind the robot. A straight-ahead escape can be useful when the conflict is behind: making lateral movement mandatory would omit that valid response.

Current geometry cannot reveal a future intention before a person moves. A person waiting at y = -1 m does not provide evidence that they will later cross. The revised reactive mode may therefore still react too late in some valid scenes. Preserve that possibility as an outcome rather than giving the shared guidance hidden intention information.

## Acceleration-aware sequence candidates

Continue to sample the immediately executable command inside the dynamic window around the previous executed command. For each sampled first command and route proposal, simulate that first control interval, then track the proposal over the remainder of the existing horizon with reachable successive commands. A compact deterministic tracking policy is sufficient; a new nonlinear optimiser is unnecessary.

The tracking policy can compute a heading error toward the route target or passing lane, request a bounded yaw rate, and reduce requested forward speed when the heading error is large. The next requested velocity pair must be projected jointly into the reachable and wheel-feasible set. Execute only the first command, observe again, and replan. A straight candidate, an in-place turn, a bounded braking sequence and left/right tracking sequences should all remain available where physically feasible.

The constraints at every sequence interval are:

```
0 <= v <= max_speed
abs(omega) <= max_turn_rate
abs(v - previous_v) <= max_acceleration * interval
abs(omega - previous_omega) <= max_angular_acceleration * interval
abs(v - wheel_separation * omega / 2) <= wheel_radius * max_wheel_speed
abs(v + wheel_separation * omega / 2) <= wheel_radius * max_wheel_speed
```

The first interval is the actual 0.064 s control step. Future rollout intervals may retain 0.10 s, with the last interval shortened to end at the declared horizon. Integrate each held-command segment using the existing exact unicycle model. Do not clip body velocities, then scale wheel speeds, and assume acceleration is still respected: the final velocity pair must satisfy every bound after all transformations.

Retain swept relative-motion checks and the arc-to-chord error allowance for every segment. Evaluate every pedestrian using either the stationary or constant-velocity model through the same hook. Append a bounded braking tail from the last rollout command and validate it as well. The first-step stopping check should remain consistent with the declared stopping semantics. If a check is described as protecting a stationary robot throughout a time window, include the stationary portion after braking rather than ending the check at zero speed.

There are two distinct changes here: representing feasible accelerating turns, and changing the heuristic speed policy for selected routes. Keep their effects distinguishable in diagnostics. A frozen follow-up ablation can later separate them if time permits.

## Scope the slowdown override to a validated route

The radial cap is a shared heuristic, not a hardware limit. Globally removing it changes behaviour even where no recovery is needed. Instead, generate ordinary capped candidates and a small number of uncapped passing/escape candidates. Both sets obey the same physical speed, yaw, wheel and acceleration limits.

An uncapped candidate becomes eligible only when its entire route, speed-up transient and braking tail pass the unchanged model clearance test for every person, wall and static obstacle. Use the common validator and report whether the cap was overridden. A lateral target must be an actual passing proposal; a straight escape must demonstrably route away from a nearby conflict behind the robot under the model. Do not use a mode-specific or scenario-specific exception.

Do not require clearance to every person to increase monotonically. A valid oncoming sidestep can initially decrease range while preserving the required minimum gap. Also do not require the route's minimum gap to exceed the gap of a stationary reactive braking trajectory: with static predicted people that rule would systematically favour freezing. Candidate admissibility should retain the margin, while the objective balances safe progress and clearance.

Validation is model-dependent, so the two modes can accept different uncapped candidates even though the override rule is identical. This is an intended consequence of their different pedestrian forecasts. It is not a licence to supply one mode a different margin or control bound.

If no candidate is admissible, retain bounded braking and explicitly label the observation as infeasible. Do not silently relax the clearance threshold, permit reverse motion outside the declared control set, teleport, discard the trial or freeze the pedestrians. The fallback reduces commanded motion but is not a guarantee against an approaching nonreactive person.

## Objective and continuity

Score each candidate's simulated sequence with the same weights and terms in both modes. Use progress toward the selected route and actual goal, clearance, smoothness and forward motion consistently. Do not score a sequence as though its first velocity were held for the whole horizon. Avoid over-rewarding a far lateral endpoint at the expense of eventual goal progress; route commitment should be limited and revisited when the scene changes.

Two candidates can share the same first command but have different continuations. Store which continuation was chosen in diagnostics, and revalidate it at the next observation instead of assuming the old continuation will remain safe. A useful regression is that identical pedestrian-position hooks produce identical commands and candidate evaluations regardless of the class label.

## Adversarial validation before calling the revision complete

Start with targeted synthetic observations and the unchanged seed-30 failures. Check a person moving from behind, an oncoming caravan, two people occupying opposite sides, an attractive lane blocked by a second person, a stop/turn after commitment, a corridor with no feasible lane, a near-wall pose and a robot already turning at a wheel bound. Reorder pedestrian observations while keeping their IDs and confirm that ID association is preserved.

Check all executed and simulated velocity pairs against every control bound, not only the command returned by the first step. Include a case where independently clipping v and omega would exceed a wheel limit. Confirm swept collisions between sample endpoints, braking-tail conflicts and a lane endpoint that is clear while the intermediate arc is not. No-obstacle and stationary-obstacle cases should remain functional.

Then run both modes on development seeds 30-32 across the three original families and multi-person cases, including counts 1, 2 and 5. Keep failures, timeouts, clearance violations and event coverage. Replaying a logged observation is useful for diagnosis, but a full closed-loop Webots run is required because a changed command changes all later robot states. Compare fixed scripts and initial states within each pair. Keep the old failed development directory intact and use a new directory for every revision.

Log at least: revision, route/lane identifier, cap active/overridden, ordinary and sequence candidate counts, selected first command, requested continuation, minimum model gap, stopping-check result and reason for infeasibility. Save source/configuration hashes. Avoid describing a successful seed-30 repair as a held-out gain: it was developed on those failures. Reserve previously unused seeds 8000 and above for evaluation only after the source and settings are frozen, and record the actual reserved range before execution.

## Limits of the proposed repair

This is a practical improvement to a restricted shared-space simulation. Finite-horizon validation under a constant-velocity or stationary model cannot guarantee safety when people change their motion, when a state is already unavoidable, or when the controller's execution differs from its rollout. More accurate individual prediction alone also does not solve every crowd-navigation freezing problem; the interaction assumption matters. Trautman and Krause study that limitation and propose an interaction-aware model, rather than a universal guarantee from a better predictor. [*Unfreezing the Robot: Navigation in Dense, Interacting Crowds*, paper](https://www.eng.auburn.edu/~troppel/courses/00sum13/7970%202013A%20ADvMobRob%20sp13/literature/nav%20in%20crowds%20trautman.pdf), [author-hosted later study on cooperation](https://www.cds.caltech.edu/~murray/papers/tmmk13-icra.html).

A cooperative pedestrian suite remains a useful separate experiment, but it should not substitute for repairing or documenting failures against the unchanged nonreactive scripts. Final claims should distinguish the old frozen 120-run result, the failed multi-person development batch, the revised-controller development checks and any later reserved-seed evaluation.

## Initial implementation review

Read-only review of the first installed `navigation/recovery_planning.py` and `navigation/recovery_guidance.py`, 29 November 2026. Findings were sent to the implementation agent before freezing or running a new evaluation. These findings describe that initial patch; later fixes need separate verification.

**Confirmed timing defect.** `sequence_rollout` holds the first command for 0.064 s, then computes the next command with an acceleration allowance based on the next 0.10 s integration interval and applies it at t = 0.064 s. In an empty scene with first command `(0.0224, 0)`, target `(3, 0)` and cap 0.20 m/s, the returned first entries were `(end=0.064, v=0.0224)`, `(end=0.164, v=0.0574)`, `(end=0.264, v=0.0924)`. The second velocity therefore changes by 0.035 m/s across 0.064 s, equivalent to 0.546875 m/s², above the declared 0.35 m/s² bound. Projection must use the elapsed time since the previous command timestamp, or the continuation should use the actual control period throughout. A test based only on successive interval *end* timestamps would miss this defect. Record command start times or interval durations explicitly.

**Confirmed candidate-coverage limitation.** When guidance permits an escape, the initial implementation uses the maximum speed cap for every candidate continuation. It does not also evaluate ordinary radial-capped continuations or a continuation that stays in bounded braking. A direct sequence check at pose `(0,0,0)`, target `(0.18,0.8)`, first command `(0,0)`, with static circle `(0.1,0.5,r=0.04)` produced admissible sequences with caps 0.03 and 0.05 m/s (minimum adjusted gaps 0.28909 and 0.26081 m), while cap 0.20 m/s was rejected. This is a coverage example, not a complete guidance/closed-loop reproduction. It demonstrates that retaining several cap profiles can avoid a needless fallback; the validator correctly rejected the fast sequence.

**Checks that looked sound in the reviewed patch.** A small sweep of valid previous commands, desired commands and steering directions found no coupled wheel/acceleration violations in `reachable_command` itself. The declared margin is retained, all observed people are checked by the common rollout helper, the terminal braking tail starts from the actual simulated terminal pose and command, and the estimator hook remains the only reactive/predictive motion-model difference. Guidance uses current geometry and stable IDs. These observations are code review and targeted checks, not a substitute for complete tests or Webots runs.

The cap-override flag currently indicates selection under a relaxed *policy cap*; it need not mean that the immediately executed velocity exceeded the radial cap, especially while accelerating from rest. Interpret that diagnostic accordingly. Also retain the explicit limitation that no sequence can satisfy the unchanged margin if its starting state already violates it: the fallback can report infeasibility but cannot guarantee escape from every incoming nonreactive person.

### Resolution check after the implementation update

Both initial findings were corrected before the new Webots development batch was frozen. A read-only recheck reproduced the same empty-scene case: the continuation now commands 0.0224 m/s at t = 0, 0.0448 m/s at t = 0.064 s, and 0.0672 m/s at t = 0.128 s. An independent check of all 38 continuation and braking-tail entries in that example found each velocity increment within the declared acceleration and wheel bounds when measured from command start timestamps. The implementation now records `start_s` and `duration_s` explicitly and uses the elapsed previous holding interval for reachability.

The candidate generator now retains both radial-capped and permitted full-speed continuations, plus an actual braking-only continuation. The earlier constructed slow-valid/fast-invalid example remains useful: the slow profiles remain valid and are now represented rather than omitted. Source inspection confirms that the selected cap and continuation policy are saved in diagnostics. The shared collision-model hook and unchanged margin checks remain in place. No further blocking runtime defect was identified in this recheck; actual Webots execution and the wider tests remain necessary.

One interpretation detail remains: `planner_mode = braking` denotes the no-checked-continuation fallback. A feasible continuation selected with `continuation_policy = braking` can still be labelled `passing` or `tracking` in `planner_mode`. Any new analysis of braking activity should use the explicit continuation-policy field and distinguish selected braking from infeasibility, rather than blindly reusing the legacy mode-count definition. This does not require changing the frozen runtime during the active batch.

## V2 edge-yield review and scientific caveats

Read-only review while `experiments/webots_recovery_v2_dev30/` was running, 29 November 2026. Runtime source was left unchanged. The preceding V1 development batch retained all 12 outcomes: seven goal arrivals and five collisions. Reactive two-person crossing reached the goal but had a minimum gap of approximately 0.031 m. Thus goal arrival alone is not evidence that the recovery problem has been solved.

V2 adds optional position-history edge gates, turn-before-drive behaviour, a shared 4.0 s horizon and a smaller 3-by-7 first-command sample grid. It remains a fair *within-version* reactive/predictive comparison: both variants share these settings, state rules, geometry and control limits, and the pedestrian-position rollout hook still supplies the model difference. It is a different controller/configuration from the original 2 s-horizon report and from V1. Because several factors changed together, improvement would not isolate the effect of the gate, horizon, sample grid or prediction separately.

The edge rule classifies each stable pedestrian ID only at first appearance. Absolute lateral position at least 0.75 m establishes an edge-person state; the initial position is then remembered. A pending person creates a longitudinal wait line approximately 0.79 m before the current pedestrian x-coordinate with the current radii and margins. The robot approaches, holds, or turns and travels forward toward a retreat target. This is an explicit walkway-specific behavioural prior: people first seen near the side may later intrude into the walkway. It uses observed positions and memory rather than hidden scripts, but it is not a general inference of human intention. The shared layer itself anticipates a possible event, even though the reactive planner's rollout still assumes stationary people.

A stationary edge person never completes this state. The robot may therefore wait until the common 120 s timeout even when a human observer would judge a route around that person possible. This conservatism is intentional and must remain visible in outcome counts. Do not insert a timer release merely to avoid reporting timeouts. Conversely, a person initially seen in the centre is never later reclassified as an edge person; this avoids quietly turning the oncoming caravan into a crossing-specific gate but makes behaviour sensitive to first visibility and initial position.

Completion is triggered by either observing the person at the opposite edge, or more than 0.30 m longitudinal displacement from the initial x-coordinate. The latter is an observed-motion heuristic, not proof that the person has finished a turn or cannot return. Completion is irreversible for that ID. A direct check with one ID observed at y = -1, then +1, then -1 produced `edge_yield_approach`, then `nominal`, then `nominal`: the gate does not rearm for repeated crossings. The base planner still checks that person geometrically, but no repeated-crossing guarantee follows from the gate.

Retreat assumes usable space behind the robot and sufficient time to turn under the unchanged yaw and wheel limits. The trajectory checks retain pedestrians, static obstacles and lateral walkway walls, but the observation model does not encode longitudinal floor ends. A constructed valid initial observation with robot at (-3,0) and an edge person at (-3.7,1) requests a retreat target (-4.49,0), beyond the world's x = -4 ground boundary. The current multi-person generator places its earliest crossing station near -2.4, so its requested retreat lies around -3.2 and does not exercise that example. This is a concrete scope limitation, not evidence that the current seeded batch fell off the floor. General use needs explicit longitudinal map bounds or another checked retreat-space representation.

The turn-before-drive threshold changes all sampled first commands as well as future tracking commands: when the target heading error exceeds 0.35 rad, forward speed requests become bounded braking while the robot turns. This keeps the physical velocity/acceleration limits, but can exchange forward progress for turning time and may expose threshold switching. Its behaviour needs closed-loop checks near the threshold, with nearby people and blocked retreat space. A four-second constant-velocity forecast can also become inaccurate after a stop or turn; a longer planning horizon is not automatically a more accurate prediction.

The new edge hold narrows candidates to a braking-only continuation, which still passes the common margin validator before being accepted. A fallback remains possible when that continuation is invalid. This preserves truthful infeasibility rather than implying the gate protects against every nonreactive trajectory. Continue to distinguish feasible selected braking (`continuation_policy`) from no-checked-continuation fallback (`planner_mode`).

Before making a generalisation claim, validate static edge people, repeated crossings, edge-following rather than crossing motion, noisy or delayed first visibility, blocked/insufficient retreat space, opposite travel direction and centre-starting people who later cross. Development seeds 30-32 remain development evidence. Any future reserved-seed study must freeze V2 and use untouched seeds 8000 or above; its conclusions should name the edge-gate assumption and the changed horizon explicitly.
