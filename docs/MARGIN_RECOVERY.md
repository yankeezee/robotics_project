# Existing-margin intrusion recovery

This is an opt-in shared controller revision. Historical `yandex_interactive.json` and the eight-run pilot remain unchanged. Run with `--parameters pedestrian_navigation/config/yandex_interactive_v2.json` to select `recovery_restore_margin=true`; the normal launcher retains the historical configuration by default.

## Defect reproduced

In the seed-110 oncoming pilot, a stationary person remained about 0.171 m from the robot boundary. All continuations were rejected because the ordinary checker required 0.20 m starting at the already-violated initial state. The robot therefore could not leave the intrusion even when moving away would increase separation. This is a controller liveness defect, separate from the earlier finite-floor integration defect.

## Explicit exceptional behavior

Normal planning still requires the full 0.20 m monitored pedestrian gap (plus the preferred extra model reserve). Only a person whose **observed current** gap is positive but below 0.20 m can enter margin recovery. It is tried in the existing zero-extra-buffer tier. Static obstacles, walls and initially clear people keep the full margin. No overlap is accepted.

For each intruded person, every complete predicted interval must stay at least as clear as its previous endpoint, up to 1 micrometre numerical tolerance. The floor rises monotonically until 0.20 m is restored. Rotation/holding can be an intermediate action, but the complete rollout must restore all margins before its terminal braking tail. Holding indefinitely inside a margin is rejected. No newly violating person can be excused by another person's deficit. Both planners use exactly this guard; only stationary versus causal constant-velocity pedestrian positions differ.

The checker retains the true minimum physical gap for scoring and diagnostics. `margin_recovery_active` explicitly flags accepted commands that start within the margin; such trials still count as margin violations in experiment results. This does not retroactively turn a violation into a safe run or establish a safety guarantee against unexpected human motion.

## Curved-motion check

Subtracting an arc/chord error from the exact starting gap spuriously rejected outward curved paths at the initial recovery floor. Where that lower bound is insufficient, a conservative derivative bound can certify nondecreasing separation over the constant-twist robot / linear pedestrian interval. With relative position r, relative velocity w, duration h, robot speed v and yaw rate omega, the derivative of r dot w is bounded below by -|r| |v omega|. Use R = |r(0)| + (|v| + |v_person|) h, and certify r(0) dot w(0) - R |v omega| h >= 0. Then the exact starting distance is a valid minimum bound. Otherwise the ordinary conservative swept bound must satisfy the existing floor.

## Validation and preserved iterations

`tests/test_margin_recovery.py` covers the old deadlock, successful escape, truthful submargin minimum, rejection of an indefinite hold, static/wall intrusion, overlap, further approach, moving-person intrusion during a zero-translation command, outward curved motion, and equality of both planners for a stationary history.

`experiments/webots_margin_recovery_v2/` preserves the first version: both modes timed out in the oncoming development pair. Inspection exposed the overly conservative arc check. `experiments/webots_margin_recovery_v3/` contains the corrected regression pair. Both use the same shared opt-in configuration; exact source snapshots distinguish the implementation revisions. These are development regression cases, not independent held-out evaluation or a new overall success rate.

## Corrected Webots outcome

The corrected oncoming regression succeeds in both modes: reactive 44.992 s and predictive 64.448 s, versus original 64.832 s / timeout at 75.008 s. Minimum physical gaps are 0.185 m / 0.138 m. Predictive liveness improves but clearance worsens, so this feature stays experimental and disabled by default. See `experiments/webots_margin_recovery_v3/BEFORE_AFTER.md` for the complete comparison and limits.

The minimum predictive gap occurs at 24.896 s while the preceding robot command is braking. The nearest actor is entering PAUSE with nonzero decelerating velocity. The next safety investigation must examine causal velocity-estimation lag, braking dynamics and pedestrian intent changes; restoring progress alone does not resolve these interactions.
