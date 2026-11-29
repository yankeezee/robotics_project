# Shared recovery controller: V9

This is an explicit extension of the navigation stack. The original controller remains the default when `recovery_enabled` is false. Original evaluation outputs and failed development versions remain archived.

## Run the repaired controller

From `pedestrian_navigation/`, with Webots R2025b and the project Python dependencies installed:

```powershell
python run.py --parameters config/recovery_v9.json --planner reactive --scenario multi_oncoming_5 --seed 56 --show
python run.py --parameters config/recovery_v9.json --planner predictive --scenario multi_oncoming_5 --seed 56 --show
```

Use `multi_crossing_N`, `multi_oncoming_N` or `multi_stop_turn_N` for N=1..5. The original `crossing`, `oncoming` and `stop_turn` names retain their original single-person definitions. Each launch creates a new output directory. Use identical configuration and seeds for both planner modes.

## What the controller does

Current positions and stable IDs determine common guidance. A person first seen near the walkway edge is remembered as a possible crosser; the robot yields before that station until it observes the person crossing or turning longitudinally. This is a restricted walkway prior. A static person can block progress; no hidden timer releases the gate.

A central obstruction activates a curved lane-change primitive whose first executed command follows the same law as its predicted continuation. It initially goes away from the closest observed person, checks every person, holds its lane and then returns toward the goal. A checked direct corridor to the actual goal releases the passing commitment. This prevents direction changes at the goal x-coordinate from producing an orbit beside the goal.

General recovery samples reachable first commands and follows them with bounded target-tracking commands. Future control intervals use the real 64 ms control period, with exact unicycle integration and swept geometric checks. Every command respects coupled wheel speeds and body acceleration limits. The shared horizon is four seconds. The reactive/predictive difference remains solely the pedestrian positions used inside collision rollouts.

## Hard clearance and the extra reserve

The hard modelled boundary gap remains **0.20 m** for pedestrians, static obstacles and walls. The extra **0.10 m** pedestrian-model buffer is a preferred reserve in this version. A continuation may use that reserve only when no preferred continuation exists for the selected manoeuvre; it must still satisfy the hard 0.20 m modelled gap. `reserve_relaxed`, `selected_model_buffer_m` and `nominal_model_buffer_m` record this distinction. This changes the original unconditional-buffer policy and must be disclosed when comparing versions.

An immediate bounded stop is required against static geometry. For people, the full manoeuvre and its terminal stop are checked. Requiring an immediate stop during every dynamic escape had caused the approaching person to walk into a frozen robot. This replacement does not constitute a formal safety guarantee against arbitrary human motion.

## Parameters shared between planners

| Setting | Value |
| --- | --- |
| Forward body speed | 0 to 0.20 m/s |
| Yaw rate | at most 1.5 rad/s |
| Linear/angular acceleration | 0.35 m/s2; 2.5 rad/s2 |
| Wheel radius/separation | 0.033 m; 0.160 m |
| Wheel angular speed | at most 6.67 rad/s, jointly enforced |
| Hard modelled gap | 0.20 m |
| Preferred extra pedestrian reserve | 0.10 m |
| Horizon | 4.0 s |
| Controller/continuation period | 0.064 s |
| General-recovery sample grid | 3 forward speeds by 7 yaw rates, with straight/tracking/braking alternatives |
| Goal tolerance / timeout | 0.25 m / 120 s |

World-coordinate retreat uses a turn followed by positive body speed; negative body commands are not enabled. Both modes use the same full JSON configuration.

## Validation and interpretation

The original 120-run study, first failed multi-person suite, recovery development iterations and any reserved evaluation are distinct cohorts. A passing seed-30 repair is development evidence. Development also includes seed56, deliberately selected for a fast oncoming person near the centreline. Seeds8000+ remain reserved until the final freeze. Consult each protocol for the actual phase and seed range.

```powershell
python -m pytest -q
python experiment_tools/run_recovery.py --development --seed-start 30 --trials 3 --counts 1 2 5 --families crossing oncoming stop_turn --parameters pedestrian_navigation/config/recovery_v9.json --output-root experiments/my_recovery_development --workers 2
```

The automated paired runner expects a Git checkout for provenance. In an extracted delivery archive, individual `run.py` launches work directly; clone the linked repository to use the prospective freeze/paired-run workflow. Frozen source archives provide exact runtime bytes for historical versions, independent of Git line-ending conversion.

Outcomes and clearances retain failures. Travel time and path comparisons use jointly successful pairs. Event coverage distinguishes reaching a goal from actually exercising every scripted stop/turn event. A stopped robot is not protected from a person who continues into it.

## Known limits

Positions are exact simulator measurements. People do not react to the robot. A completed crossing ID is not rearmed for repeated crossings. Retreat assumes free space behind; the current bounded generators keep it on the floor, but the observation interface does not model arbitrary longitudinal map edges. Prediction assumes constant velocity and can fail at motion changes. These are simulation checks, not a physical robot safety certificate.
