# Optional interactive pedestrian bots

`navigation/interactive_pedestrians.py` adds a new current-state pedestrian policy. The original scripted scenes, planner implementations and their archived evaluations remain separate. This is a custom heuristic model, not an implementation of ORCA and not a validated model of human behavior.

## API and integration order

```python
from navigation.interactive_pedestrians import (
    PedestrianSpec, PedestrianPopulation, RobotSnapshot,
)

specs = [
    PedestrianSpec(
        id="crossing_0", initial_position=(0.0, -1.0),
        waypoints=((0.0, 1.0), (0.0, -1.0)),
        preferred_speed=0.8, seed=123, repeat=True,
        initial_wait_s=2.0,
    ),
]
people = PedestrianPopulation(specs, bounds=(-3.75, 3.75, -1.3, 1.3), seed=50)
scene_definition = people.scene_definition()

# At the beginning of each control interval:
observed_circles, stable_ids = people.circles, people.ids
# Give these CURRENT observations to the robot planner, and obtain its command.
# Then advance people using CURRENT measured robot pose and velocity:
states = people.step(t, dt, RobotSnapshot(robot_x, robot_y, robot_vx, robot_vy))
# Apply every returned x/y simultaneously to its matching Webots node.
pedestrian_log_row = people.snapshot()
```

The population owns pedestrian positions and velocities. The Supervisor owns the scene and provides the robot's actual current state. `step` receives no planner mode, planned robot command sequence, predicted pedestrian positions, or future robot trajectory. Use a fresh population for every trial. The first call starts at `t=0`; subsequent calls must use the previous interval's end time. Control steps must be in `(0, 0.25]` seconds; the project uses `0.064 s`.

`bounds=(xmin,xmax,ymin,ymax)` denotes physical boundaries. Initial centres and every route point must leave the pedestrian radius plus `0.01 m` inside them. For a wider scenario, pass that scenario's actual bounds. Initial pedestrian disks may not overlap. Each ID is a unique nonempty string; `__robot__` is reserved internally. Output IDs and states are sorted by ID, so always match scene nodes by ID.

`PedestrianSpec` fields are `id`, `initial_position`, `waypoints`, `radius=0.25`, `preferred_speed=0.8`, `max_acceleration=1.2`, `seed=0`, `profile="cooperative"`, `initial_velocity=(0,0)`, `initial_wait_s=0`, `repeat=True`, `waypoint_wait_s=0.15`, `pause_interval_s=(8,14)`, `pause_duration_s=(0.4,1.2)`, `turn_interval_s=(10,18)`, and `turn_probability=0.25`. Speeds are in m/s, accelerations in m/s^2, and times in seconds. Preferred speed must be in `[0.6,1.2] m/s`; actual speed is capped at `1.2 m/s`. The acceleration bound applies to the complete two-dimensional velocity change. Use an interval `(0,0)` to disable pauses or random retargeting. Route changes also occur naturally when a waypoint is reached.

## Intent, interaction and state

People follow their own route, pause, cross again, turn toward another route point, and respond to nearby robot/people motion. The explicit states are:

- `WALK`: travel predominantly along the walkway.
- `CROSS`: travel predominantly across it.
- `WAIT`: the declared initial wait, a short arrival wait, or a completed nonrepeating route.
- `PAUSE`: a presampled temporary stop, approached with bounded deceleration.
- `YIELD`: the selected velocity differs materially from unobstructed, acceleration-feasible goal following because of a nearby interaction. Yielding can be a sidestep or slower progress; proximity alone does not trigger a stop.
- `RESUME`: a brief transition back to goal following after a pause or yield.

Repeated routes are the default. Set `repeat=False` only when an actor really should finish and wait at its final goal. An edge actor can walk along the edge without crossing, and a crossing actor can start near the centre; the policy does not classify people from their initial lateral position.

For each person, candidate velocities are projected into the acceleration bound and speed limit. Their costs combine goal following, current-state linear anticipation of robot/other-person motion, wall clearance, and a persistent right-passing preference relative to their own travel direction. Conflict IDs are retained until passed to reduce symmetric head-on stopping and repeated changes of side. Candidate choices use the same snapshot; a deterministic joint selection checks pedestrian-pedestrian swept gaps before any position is updated. Input container order does not alter results.

The `noncooperative` profile reduces the robot-comfort term from `0.35 m` to `0.10 m` and its weight from 24 to 3. It still obeys the same speed, acceleration and immediate collision-selection policy. It models less anticipatory yielding, not a promise to collide or a special rule that identifies one robot planner.

## Paired experiment fairness

`scene_definition()` exports all specs, policy metadata and presampled intent streams. Events use stable hashes of population seed, person seed, person ID, event type and event index. Absolute pause/turn times, pause durations and raw target indices are sampled before simulation, independently for each person. There are no per-frame or branch-dependent random draws. Save this definition before both runs and require exact equality within the pair.

Both robot modes must share initial pedestrian states, latent intent streams and policy. Their realized pedestrian paths may differ because the people respond to the actual robot. Do not require identical realized paths or pool this closed-loop study with the earlier open-loop scripted benchmark. Arrival-triggered route progression may also happen at different times; the event stream is the common external input, not a hidden replay of one mode's trajectories.

Log raw `snapshot()` states each interval, `transitions`, `intent_log`, and `diagnostics`. States contain actual position/velocity, radius, current goal/index, path length, yield time, pause time, progress-deficit delay and any constraint violation. `delay_s` is the integral during yielding of `max(0,1 - actual_goal_direction_speed / preferred_speed)`; it is a progress-deficit measure and may exceed elapsed yield time when walking backward. It is not a measured causal delay against a separately simulated free-flow person.

## Limits and failure reporting

Immediate candidate checks use a `0.01 m` policy buffer and swept disk geometry against current-velocity robot motion and jointly selected person motion. They do not enforce the robot study's `0.20 m` monitoring threshold. That threshold must still be measured and reported independently.

The robot may accelerate or turn after the observation; its actual next motion can differ from the pedestrian policy's constant-velocity anticipation. Dense starts, insufficient braking distance, large control steps or unresponsive robots can make all bounded actions unsafe. Joint search is bounded and is not a completeness proof. If no feasible joint assignment is found, people retain bounded physically reachable actions and log violations; they are never teleported, clipped away from contact, or made invisible. Keep the Supervisor's actual collision and clearance measurements independent of this behavior policy. Record failures and near passes even when the people were trying to yield.

The included tests verify deterministic/order-independent updates, independent latent streams, bounded acceleration/speed, wall containment in feasible cases, head-on progress without pedestrian overlap, repeated crossings, explicit stops/resumption, avoidance of a stationary robot, and honest reporting of an initially unavoidable robot overlap. These are kinematic policy tests. Webots validation belongs to the integrated scene and controller and must be reported separately.
