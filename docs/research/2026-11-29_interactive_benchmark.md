# Interactive pedestrian benchmark: research and implementation plan

29 November 2026. Research/design note for the next project revision. This document proposes experiments and behaviour rules; it does not claim that those experiments have already been implemented or run. Existing single-person, failed development and V9 evaluation results remain separate cohorts.

## What the next benchmark should establish

The objective is to make encounters informative about navigation decisions, not to manufacture a chosen failure rate. A 100% goal-arrival rate can be a valid result when the robot causes little disruption, moves efficiently and maintains clearance. It can also conceal a benchmark in which conservative shared rules remove nearly every decision that pedestrian prediction might change. We need to measure which of these situations we have.

The current V9 report covers 15 pairs on seeds 8000-8004, with five people per case. All runs reached the goal without recorded collisions or clearance violations, and reactive/predictive measurements are almost identical. This is useful reproducibility evidence for the declared bounded generator. It does not demonstrate general human-aware navigation, and those seeds are now inspected evaluation data rather than an untouched test set for another revised controller.

## Primary-source findings

The original social-force model combines desired motion with responses to nearby people and boundaries. This provides a useful conceptual separation between a person's destination and their locally adapted movement. A custom force-inspired implementation should be named and documented as such; using a repulsion term does not mean that its parameters have been calibrated against human trajectories. [Helbing and Molnár, *Social Force Model for Pedestrian Dynamics*, 1995](https://arxiv.org/abs/cond-mat/9805244).

ORCA supplies a different local-motion model: agents share pairwise avoidance responsibility, with formal conditions stated for that model. RVO2 exposes preferred velocity, radius, neighbourhood and time-horizon parameters. Adopting its name requires implementing or using its actual velocity-constraint method. Its guarantees do not automatically cover our differential-drive robot, bounded acceleration or a mixture in which some actors do not follow the reciprocal policy. [ORCA author project and publications](https://gamma-web.iacs.umd.edu/ORCA/), [RVO2 parameter documentation](https://gamma-web.iacs.umd.edu/RVO2/documentation/2.0/params.html).

HuNavSim separates navigation from individual reactions to a robot and, in its second version, composes actions and conditions through behaviour trees. This supports a small explicit state/goal program for our people instead of giving every actor the same immutable line. The project documents several reaction types and goal sequences. We can borrow the architectural idea while retaining our existing Python/Webots project; a full ROS 2 integration is unnecessary for the immediate deliverable. [HuNavSim official repository](https://github.com/robotics-upo/hunav_sim), [Escudero-Jiménez et al., *HuNavSim 2.0*, 2025](https://arxiv.org/abs/2507.17317v2).

SocNavBench illustrates why a result needs several complementary metrics: robot speed and route directness can trade off against pedestrian disruption. It also discusses the limits of replaying people who cannot respond to a newly inserted robot. Our new responsive simulation would answer a different question from the existing immutable-script test. Neither synthetic reactivity nor prerecorded paths alone establish human comfort. [Biswas et al., *SocNavBench*, Sections 3.4 and 5.3](https://arxiv.org/html/2103.00047v2).

Francis et al. recommend declaring intended human behaviour and robot tasks, choosing relevant metrics, covering a range of scenarios and using scenario cards. Their fitness-for-purpose principle supports encounters that actually exercise prediction, negotiation or changed intent. It does not prescribe tuning the environment until a preferred algorithm wins or until failures reach a desired percentage. [*Principles and Guidelines for Evaluating Social Robot Navigation Algorithms*, scenario and metric guidelines](https://arxiv.org/html/2306.16740v4).

## Why V9 can mask the prediction comparison

Source inspection does not show literal access to hidden future scripts in `RecoveryGuidanceV2`. The concern is a benchmark-specific prior, not proof that a planner reads future waypoints. A person first observed at absolute y at least 0.75 m is remembered as a possible crosser. The robot waits before that person's station until the person reaches the opposite edge or moves longitudinally by more than 0.30 m. The current crossing generator places people near y = +/-1 and has all of them cross or stop/turn. The prior therefore matches the generator's convention unusually well.

This shared rule can decide the encounter before the reactive and predictive rollout models differ meaningfully. In oncoming cases, people instead begin near the centreline and move as a same-direction caravan; a shared committed passing primitive can be accepted by both models. Prediction may be active in the collision checks while remaining irrelevant to the chosen command. These are plausible explanations for the almost identical V9 outcomes, not a completed causal ablation.

The interactive suite should include counterexamples to that convention: an edge person who stays beside the walkway or walks along its edge, a centre-starting person who later crosses, a person who changes intent twice, and different directions of travel. Keep the original V9 configuration available as a baseline. If the edge rule is disabled or revised, give that controller a new version; compare gate-on/gate-off as an explicit factor rather than silently calling both the same algorithm.

Add a mechanism diagnostic as well as terminal metrics: how often the predictive estimate is nonzero, how often future positions alter candidate admissibility, and how often the two models recommend different commands on an identical recorded observation history. A matched-observation shadow replay can compute the last diagnostic using the same recorded previous command for both modes. It is diagnostic evidence, not a substitute for closed-loop performance: the recommended alternative was not executed in that replay.

## A practical pedestrian architecture

Implement a small agent program with stable ID, goal sequence, desired speed, body radius, current velocity, heading, behaviour state and latent intent/event data. Keep high-level intention separate from local avoidance. The person can still want to reach a destination while slowing or moving sideways around the robot and other people.

Suggested states are `WALK`, `LOOK`, `PAUSE`, `YIELD`, `RESUME`, `RETARGET` and `FINISHED`. Each transition should have a named cause and a logged event. `LOOK` can change facing direction without moving; `PAUSE` has a pre-sampled duration; `YIELD` responds to current conflict and uses a release threshold with hysteresis; `RETARGET` changes the intended goal according to a frozen latent event. Do not make all people instantly yield at the same distance, permanently stop whenever the robot is near, or switch sides every frame.

A compact local controller can combine preferred goal motion, wall/pedestrian/robot repulsion and bounded speed/acceleration, or sample a small feasible pedestrian velocity set. Treat this as an engineering heuristic unless it implements a named published model exactly. All actors should read one synchronous snapshot, compute proposals, and then update together. Sequentially updating one person and letting the next see the new state creates order dependence.

Bound velocity changes and turning or steering behaviour, and validate swept body motion. Keep collision detection independent of the local avoidance policy. Do not teleport an actor out of a collision, move people aside because a particular planner is failing, or clip every conflict away and then describe the resulting zero-collision rate as robot capability. A collision or deadlock can still occur when either side's policy is inadequate.

Keep initial geometry valid and model all relevant map boundaries, including floor ends and retreat space. Give finished people a declared exit/holding policy so that they do not accumulate as an accidental wall. Visual walking animation and mesh appearance are separate from this behavioural state and collision model.

## Four concrete scenario cards

| Family | Intended behaviour and variation | Scientific purpose |
|---|---|---|
| Arrival-matched crossing | One person crosses, another walks along the edge, and optional bystanders remain stationary. Crossing direction, approach side and arrival offset vary independently. Some people yield; some proceed under the declared policy. | Does forecasting a moving person help when the encounter cannot be solved by the initial-edge convention alone? |
| Bidirectional mixed flow | Two people approach the robot, one walks with it, and optional people enter from a side route. Give actors different goals, speeds and start offsets, with person-person avoidance. | Tests lane choice and keeping a committed route without treating the whole crowd as one caravan. |
| Yield/proceed negotiation | A crossing actor approaches, looks, yields or proceeds based on the same declared policy and pre-sampled preference. Another actor can occupy the initially preferred passing side. | Measures whether the robot progresses by adapting or by making people absorb its delay. |
| Stop and changed intent | An actor walks, pauses, resumes toward the same goal or selects a new goal/U-turn at a frozen latent event. Include repeat crossings and centre-starting actors. | Exposes forecast mismatch, estimator recovery and inappropriate permanent lane/gate commitments. |

Use one to five people within the existing project scope. Start with a minimal implementation of these four families rather than adding many superficially different scenes. Document intended events and check their coverage: reaching a robot goal before a planned turn is not evidence about turn handling.

For arrival-matched crossing, obtain an exogenous nominal arrival time from an empty-world robot run with the shared parameters. Freeze crossing timing relative to that reference before comparing planners. Example development offsets are -3, 0 and +3 s; these are proposed engineering strata, not validated human-behaviour constants. Do not shift each person's script to match each planner's observed arrival after seeing the result. If the person instead reacts to the actual approaching robot, define that as a responsive trigger and log it as such.

## Difficulty calibration without chasing a failure rate

Define strata from encounter conditions before running the compared planners. Useful axes are nominal arrival-time mismatch, initial conflict distance, available passing width, number of simultaneously relevant actors, opposing-flow fraction and intent-change frequency. A count of five can be easier than a count of two if the five stay far away; record the actual interaction geometry.

One small initial matrix is four families by three declared strata, with one development seed per cell and both planner modes: 12 pairs or 24 runs. Use the pilot to find invalid layouts, absent interactions, numerical problems and missing event coverage. Do not select cells because one mode loses or because the aggregate success rate looks exciting. Keep empty and nonconflicting controls to detect regressions and to establish expected travel time.

A light stratum can have large arrival offsets and separated flows. An encounter stratum can place nominal arrivals close together with a free passing lane. A constrained stratum can add simultaneous actors, a blocked preferred side or a goal change while preserving valid initial geometry and plausible free space. These strata describe different conditions; they are not a causal estimate of crowd count unless the other factors are held fixed.

If every run succeeds but waiting, human delay or close-approach exposure differs, the benchmark can still answer the research question. If both commands and all metrics remain identical, report that the tested shared stack dominates this model choice and use the mechanism diagnostic to explain it. If a layout is structurally impossible, label it as a separate liveness/stress test rather than treating inevitable failure as evidence of a weak planner.

Calibrate a custom pedestrian policy on separate development checks: free walking reaches a goal, two people pass without numerical overlap, a person can negotiate a wall, a nonconflicting robot does not stop everyone, and declared pauses and goal changes occur. This establishes implementation sanity, not empirical human realism. Any speed outside the estimator's 0.8 m/s cap must be an explicitly declared model-mismatch stratum or accompanied by a separately frozen common configuration change.

## Pairing and randomness in responsive scenes

The old scripted suite requires identical realised pedestrian paths within a pair. The new interactive suite instead requires identical initial physical states, goals, pedestrian policy, policy parameters, latent intent program and random-event keys. Actual pedestrian paths may differ because the robot's motion differs. This is part of the interaction, not an integrity failure. Both definitions should remain explicit in the corresponding protocols and audit code.

Pre-sample goal choices, intent-change times, pause durations, yielding preference and reaction latency using stable keys such as `(scene_seed, actor_id, event_name, event_index)`. Use a deterministic cryptographic key derivation or serialised event table, not Python's process-randomised built-in hash. Never draw a new random value on every branch-dependent control update: one mode waiting for more frames must not consume a different stream and thereby receive a different latent person.

Separate exogenous intention from endogenous response. An intention event can occur at a frozen simulation time in both modes; a yielding transition can occur at a different time because it reads current measured relative motion. Log whether each potential event was triggered. Any encounter-indexed randomness needs a predeclared semantic event key, so that extra state transitions do not silently shift the random schedule. Neither the pedestrian policy nor its random generator may read the robot planner label or future command sequence.

Before evaluation, freeze source, full configurations, scenario cards, latent event tables, seed policy and run ordering. Start fresh robot/agent state per trial. New held-out seeds must be genuinely unused; the already inspected 6000-series and 8000-8004 results cannot serve as fresh tests for changes motivated by them. Store every collision, timeout and incomplete encounter, and keep infrastructure failures distinct.

## Metrics that expose interaction quality

Keep goal arrival, collision and timeout counts, actual travel time, path length, minimum swept boundary clearance, threshold violations and total waiting time. Report time/path differences on jointly successful pairs and retain all outcome counts. Add progress at termination for failed/time-limited cases so that a frozen robot is distinguishable from a robot nearly at its goal.

Measure pedestrian effects: goal-completion counts, total and per-person waiting/yielding time, number and duration of robot-triggered yields, speed reduction, route deviation and additional path length. An optional matched no-robot run with the same latent intents provides a baseline for pedestrian delay/disruption. When a person does not finish, their completion-time delay is censored or undefined; do not replace it with zero or compare only the convenient finishers without saying so. Include the pedestrian's intended pause/retarget schedule when interpreting detours.

Use near-miss proxies with a declared definition, for example duration below the 0.20 m boundary-gap threshold and the minimum constant-relative-velocity time to an inflated-disk encounter. State the chosen time window and treatment of non-approaching pairs. These are geometric diagnostics, not a validated measure of human discomfort or proof that a collision would have occurred.

Record goal progress and waiting episodes over time, plus a declared stagnation indicator when little robot progress persists for a window such as 10 s. Distinguish deliberate yielding from mutual deadlock by checking actor states and pedestrian progress. The numerical window is a protocol choice to freeze before evaluation, not a value to adjust after inspecting a favourite outcome.

Finally, retain mechanism diagnostics: predicted trajectories, selected route/primitive, candidate counts, reserve relaxation, cap override, infeasibility and state transitions. These explain why two successful modes can still differ, and why a fast robot can perform poorly if people must repeatedly stop for it.

## Informative video and GIF

Use identical scales and clocks for the two views, with the goal, executed route trail and current robot target visible. Give people stable IDs and state labels or colours; show intended destinations separately from their realised trails. A small predictive inset can display the forecast ghosts while the reactive view shows stationary rollout positions. Avoid cluttering every frame with every sampled candidate.

Overlay simulation time, remaining goal distance, actual speed, minimum/current gap, accumulated robot waiting and pedestrian yields. Include a labelled example where an intent change is visible, not just an empty corridor followed by a goal arrival. Keep the same playback factor in both panels. The caption for the interactive comparison should say: “Same initial state, behaviour policy and latent event seeds; pedestrians adapt independently to each robot.”

A log-based Webots replay is useful for synchronised presentation, but label it as a replay of measured runs. A short GIF can show one encounter with trails and state transitions; the longer MP4 can include the world, three or four encounter types and a result card. An illustrative case selected after seeing results should be labelled as such, and should not replace the aggregate tables.

## Rover visual model versus a physical robot model

Replacing the robot's visible mesh with the downloaded rover asset does not establish the rover's physical footprint, mass, wheel geometry, steering kinematics or control performance. If the TurtleBot3 dynamics and 0.14 m planning disk remain underneath, label the result “rover visualisation on a differential-drive simulation proxy.” Preserve the same proxy in both planner modes and keep the physics/configuration hash explicit.

Fit the visible asset to the declared proxy or display its actual collision footprint so that the video does not show a large body apparently overlapping people while the invisible planning disk reports a generous clearance. Record the asset source, licence/attribution, file checksum, scale and orientation. Visual wheel animation is not evidence of physical wheel dynamics.

If a true rover physical model is implemented, measure or justify its geometry, joints, wheel control, collision bounds and inertial properties, validate it separately, and rerun the relevant evaluation. Do not relabel old TurtleBot3 results as rover tests. Visual quality and scientifically interpretable dynamics should improve together without confusing one for the other.

## Immediate integration priorities

First implement a deterministic responsive-person manager with explicit states, bounded local motion, complete logging and policy-seed pairing. Add the four scenario cards and verify their actual encounter/event coverage. Keep a fixed-script mode as a useful controlled comparison. Then run the small development matrix, freeze a fresh evaluation only after its mechanics are sound, and produce the route/state video from the saved runs. Keep the original results and every failed development revision available; the new benchmark should explain their scope rather than erase them.
