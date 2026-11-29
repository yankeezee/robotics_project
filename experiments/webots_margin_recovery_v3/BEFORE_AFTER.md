# Targeted deadlock regression — development only

Same oncoming scene, seed 110 and 75 s timeout. The original and revised shared-controller versions differ; each version separately uses the same settings for reactive and predictive. This is a controller regression, not independent benchmark evidence.

| Version | Mode | Outcome | End time (s) | Robot wait (s) | Minimum person gap (m) | Recovery commands |
|---|---|---|---:|---:|---:|---:|
| original | reactive | success | 64.832 | 16.576 | 0.164 | 0 |
| original | predictive | timeout | 75.008 | 61.888 | 0.171 | 0 |
| margin_recovery | reactive | success | 44.992 | 7.488 | 0.185 | 12 |
| margin_recovery | predictive | success | 64.448 | 16.832 | 0.138 | 35 |

Both revised runs succeed without collisions. Predictive still waits longer and its observed minimum clearance is worse than in the original timeout. All four runs violate the project monitoring margin; recovery fixes one liveness trap, not overall social safety. Original timeout exposure differs from a completed run, so compare time/wait values alongside outcomes.

The first guard implementation (`../webots_margin_recovery_v2/`) timed out in both modes and remains archived. A regression test now covers the curved-motion false rejection. All revised trial metrics, paired initial states and command limits pass the independent runner audits.

The optional configuration remains disabled by default. Its model-space recovery guarantee must not be interpreted as a guarantee against real closed-loop pedestrian accelerations.
