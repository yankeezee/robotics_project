# Safety experiments — 30 November 2026

See `experiments/safety_ablation_2026-11-30/RESULTS.md` and `comparison.png` for the measured comparison. All new options are experimental and disabled by default. The original actor policy, robot model, speed/acceleration limits and scenario seed remain fixed. Source and configurations are archived separately for each pair.

## Protected preferred reserve

`yandex_interactive_v3.json` selects `recovery_keep_model_reserve`. Ordinary motion cannot discard the existing preferred 0.10 m model reserve. If observed separation is already inside the combined 0.30 m target, the recovery guard permits predicted nondecreasing separation and requires restoration of that target by the rollout endpoint. Static geometry retains its existing 0.20 m limit. This does not guarantee actual human behavior follows the prediction.

In the targeted pair, reactive succeeds in 65.920 s with minimum physical person gap 0.149 m; predictive times out at 75.008 s with 0.135 m. This is an unsuccessful candidate fix and remains available only for reproducibility/ablation.

## Common near-field guard

`yandex_near_field_guard.json` retains margin recovery and adds a common 0.4 s guard; it does not enable protected reserve. Both planners estimate current person velocity from two consecutive observed positions with stable IDs. At initialization, missing IDs, invalid speed or stale history, a speed-bounded reachable disk is used instead. No scripted future paths, intent events, bot states or future simulator samples enter the controller.

The known simulation actor bounds are 1.2 m/s speed and 1.2 m/s^2 acceleration. The Supervisor rejects settings that underestimate the declared actor limits. The simulator updates velocity before position each 64 ms, so the uncertainty radius is a*t*(t+dt)/2 rather than continuous-time a*t^2/2. Each complete constant-twist robot interval is checked against linearly extrapolated current actor motion plus that uncertainty envelope and a conservative arc/chord error. Existing intrusions use their positive initial physical gap as a lower floor; ordinary states keep the 0.20 m margin.

This variant changes the baseline: BOTH reactive and predictive navigation now receive a common short-horizon velocity guard. Only the longer-horizon stationary versus constant-velocity navigation rollout remains the between-mode difference. It must not be described as an untouched pure-reactive baseline. The historical comparison remains separately available.

The guard filters planned continuations. When none is accepted, the existing bounded-braking fallback remains; that fallback has not acquired a safety guarantee. At the predictive closest approach, the preceding decision had zero feasible candidates and 104 rejected near-field checks, then braked. An approaching person can still enter the monitoring margin. No physical safety claim is made for model bounds, actuator tracking, unresponsive actors or the fallback.

Measured results: reactive reaches the goal at 74.880 s with 0.226 m minimum gap; predictive times out with 0.144 m and 59.520 s waiting. Reactive improvement in this single scene does not establish general superiority or resolve predictive liveness. These results are DEVELOPMENT evidence with one seed, not a new overall success rate. Actor policy violations remain logged independently.

## Validation and reproduction

152 Python tests pass, including reserve restoration, rejection of ordinary reserve spending, approaching-person rejection, acceleration uncertainty, causal ID-based histories and equality of common estimates between both navigation models. Each Webots pair has independent measured-motion/metric/command audits, matching physical starts, frozen sources and exact latent scene definitions.

```powershell
python -m pytest -q
python experiment_tools/run_interactive.py --output experiments/new_guard_pair --families interactive_oncoming --seeds 110 --parameters pedestrian_navigation/config/yandex_near_field_guard.json
python experiment_tools/compare_safety_variants.py
```

The comparison script verifies identical initial scenes and states, records input hashes and preserves successful and failed outcomes. Timeout waiting/duration are censored by termination and should not be treated as completed-travel efficiency. The next controller problem is fallback action selection when the checked set is empty; merely adding stronger vetoes has not solved it.
