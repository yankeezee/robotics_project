# How the recorded controllers work

The rover has a 48 × 42 cm rectangular footprint. Its virtual camera renders 320 × 240 RGB images. The goal is at (3.2, 0) m in a 4.2 m wide corridor. The simulator advances every 32 ms. A nominal control period spans six steps, or 192 ms.

## Local motion selection

[policy.py](policy.py) evaluates candidate motions in the current world frame. This is a sampled local controller inspired by the dynamic window approach. It uses no global map search or learned trajectory predictor.

1. Estimate pedestrian velocity by a least-squares line through up to four timestamped positions. Bound the speed by 1.8 m/s. Restart the fit if two measurements are more than 600 ms apart.
2. With a target available, try three reference speeds and ten headings. The speeds are cruise, half cruise and stop. Cruise is at most 0.34 m/s and decreases near the goal. The headings are a return course plus zero and both signs of 0.30, 0.56, 0.82 and 1.10 rad. Without a target only the return course is sampled.
3. Simulate 15 steps of 192 ms per candidate. Constrain linear acceleration to 0.72 m/s², angular acceleration to 2.6 rad/s² and yaw rate to 1.12 rad/s. Reject excessive heading or insufficient wall clearance. Rank remaining choices by forward progress, lateral displacement, steering effort, overshoot and predicted pedestrian clearance.
4. Execute the first control step of the selected motion and re-evaluate after the next update. If every candidate violates the pedestrian margin, the planner can choose a motion that still violates it. The controller offers no collision guarantee.

For a forecast rollout, a predicted pedestrian position at time offset τ is the current estimate plus velocity times τ. A fixed rollout sets this velocity to zero. The separate memory switch determines whether to advance or freeze the most recent estimate *during a missing sample*. A clear-route observation releases the old track. Without a valid track or a new clearance observation the controller stops. The executor checks observation age again at application, with a 400 ms limit.

## Camera estimate and steering variants

[board.py](board.py) integrates virtual wheel displacements and projects the bottom centre of an accepted detection onto the floor plane. A strong detection has confidence at least 0.45. Side clipping, a truncated bottom or a small box can prevent a metric projection. The central strip check uses a world-specific floor colour. Sparse or absent detections alone cannot establish free space.

- **Original** can accept the open central strip with a single peripheral box.
- **Strict** adds a crossing guard and rejects the strip when any strong box remains. See [edge/board.py](edge/board.py). The earlier [guard](transfer/board.py) branch isolates the crossing rule.
- **Age only** uses strict steering. A reply received after 192 ms can still be used while its supporting observation remains fresh. The controller never gets a new 400 ms window starting at delivery.
- **Adaptive** combines the revised expiry rule, cautious motion past a side-clipped detection and a temporary passing-side choice. See [paired/adaptive.py](paired/adaptive.py) and [paired/series.py](paired/series.py).

The passing rule requires at least three recent measurements. Relative to the rover, the measured person must be 0.78–2.80 m ahead. The absolute lateral position must be within 0.85 m of the route and the longitudinal velocity below −0.24 m/s. The rule estimates an encounter time from forward distance divided by 0.32 minus pedestrian longitudinal speed, clamped to 1–2.55 s. It projects the lateral position using a lateral speed limited to ±0.65 m/s, then picks the opposite side. The selected lateral offset is 0.36–0.64 m from the centre line.

The preference persists for 2.4–5.25 s. It controls steering separately from the sampled rollout. It can therefore use approach velocity even in a fixed-rollout experiment. Motion still requires a current measurement, a valid short coast or a fresh strip observation. When the rule expires the nominal controller steers toward the route and goal. The independent camera-edge rule allows a target speed of 0.075 m/s only after repeated observations and further conditions in the code.

## Measurement

A pedestrian is represented by a 0.30 m radius disk. Transform the centre into the rover frame and call its coordinates u and v. The signed clearance in metres is

    hypot(max(0, abs(u) - 0.24), max(0, abs(v) - 0.21)) - 0.30

[plant.py](plant.py) measures this at every 32 ms step. Nonpositive gap means geometric overlap at a sampled instant. A finish requires reaching within 0.18 m of the goal by 20.16 s with positive evaluated gaps. The additional 20 cm margin is a sensitivity check. No human comfort or physical safety threshold was validated.

The [position design](DESIGN.md), [follow-up design](FOLLOWUP.md) and [matched-delay protocol](paired/DESIGN.md) describe distinct experiments. The historical design files are preserved. This English method note accompanies the public archive.
