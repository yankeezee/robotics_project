# Prospective recovery validation declaration

Declared before inspecting or running reserved seeds, 29 November 2026.

The selected controller is V9, using the full `pedestrian_navigation/config/recovery_v9.json`. Both modes share all code, parameters, observations, goal/route guidance, wheel/body limits, hard 0.20 m modelled gap, reserve policy and emergency fallback. Only the pedestrian motion model inside rollouts differs.

Development uses seeds30-32 across original single-person and multi-person counts2/5. Seed56 is an additional deliberately difficult development oncoming case, selected from seeds30-99 using high speed and near-centre offset. These seeds are not evaluation evidence. Earlier failed versions are retained.

After the full development matrix and required checks pass, commit the source/tools/configuration and freeze a new experiment. Reserve **seeds8000-8004**, three families, **five pedestrians**, both planners: **15 pairs / 30 Webots runs**. These seeds have not been inspected for tuning. Use a fresh Webots process per trial, fixed world physics seed0 and identical paired scripts/initial states. Launch order alternates by seed parity. The runner records source and tooling manifests before launch and rechecks them during collection.

Report every terminal outcome. Primary outcomes are goal arrival, geometric collision and120s timeout. Report minimum pedestrian boundary gap, number of runs below0.20m, and actual waiting time. Travel-time/path differences are evaluated only on jointly successful pairs. Measure wall/static minimum gaps separately and disclose any observed violation. Check the declared stop/turn/crossing events before interpreting intended encounters. There is no statistical superiority claim with five seeds per family.

A watchdog or missing/inconsistent output is an infrastructure failure, not a navigation outcome. Preserve incomplete folders; resume only complete audited trials under an identical source freeze. Never overwrite failed runs.

No controller or parameter changes may be made in response to reserved outcomes and then evaluated on the same seeds as a new held-out result. A later repaired version needs a new freeze and newly reserved seeds. The original120-run evaluation, failed initial multi-person suite, intermediate revisions, development checks and this validation remain separate cohorts.

A successful result supports reproducibility and observed performance in this bounded simulation. It does not prove general crowd safety. Positions are exact, people are nonreactive, the edge-yield prior is scenario-specific, recrossing of completed IDs is not modelled, and retreat requires available floor space.
