"""Recompute the HuNavSim cohort's minimum clearances and paired effects."""

import argparse
from collections import Counter, defaultdict
from itertools import product
import json
import math
from pathlib import Path
import random
from statistics import mean, median, quantiles


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


def swept_distance(previous, current):
    dx, dy = current[0] - previous[0], current[1] - previous[1]
    denominator = dx * dx + dy * dy
    along = 0.0 if denominator == 0 else -(previous[0] * dx + previous[1] * dy) / denominator
    clipped = max(0.0, min(1.0, along))
    return math.hypot(previous[0] + clipped * dx, previous[1] + clipped * dy)


def verify_trial(case, run_dir):
    path = run_dir / case["case_id"]
    summary = read_json(path / "summary.json")
    if read_json(path / "meta.json") != case:
        raise ValueError(f"{path.name}: run metadata differs from the frozen plan")
    minimum = math.inf
    first_hit = first_track = first_moving_track = closest_time = None
    closest_actor = None
    moving_track_times, most_recent_tracks = {}, {}
    stable_lidar_width = None
    steps = invalid = empty_valid = cap = active_updates = 0
    stationary_start = previous = penultimate = None
    with (path / "trace.jsonl").open(encoding="utf-8") as trace:
        for line in trace:
            sample = json.loads(line)
            time = sample["t"]
            if previous is not None and time <= previous["t"]:
                raise ValueError(f"{path.name}: time did not advance at frame {steps}")
            robot = sample["robot"]
            for index, actor in enumerate(sample["pedestrians"]):
                actor_id = actor[0]
                if (time >= case["starts_at"] and sample["returns_by_actor"][index] >= 3
                        and sample["matched_by_actor"][index]):
                    moving_track_times.setdefault(actor_id, time)
                    most_recent_tracks[actor_id] = time
                position = (robot[0] - actor[1], robot[1] - actor[2])
                distance = math.hypot(*position)
                if previous is not None:
                    old_robot, old_actor = previous["robot"], previous["pedestrians"][index]
                    old_position = (old_robot[0] - old_actor[1], old_robot[1] - old_actor[2])
                    distance = swept_distance(old_position, position)
                gap = distance - float(case["robot_radius"]) - actor[3]
                if gap < minimum:
                    minimum, closest_time = gap, time
                    closest_actor = actor_id
            finite_returns = sum(value is not None and math.isfinite(value) for value in sample["ranges"])
            width = len(sample["ranges"])
            if sample["scan_valid"]:
                if stable_lidar_width is None:
                    stable_lidar_width = width
                if width != stable_lidar_width or width <= 0:
                    raise ValueError(f"{path.name}: inconsistent valid scan at frame {steps}")
                empty_valid += finite_returns == 0
            if sample["pedestrian_returns"] > finite_returns:
                raise ValueError(f"{path.name}: more tagged returns than finite scan ranges")
            if sample["pedestrian_returns"] >= 3:
                if first_hit is None:
                    first_hit = time
                if sample["matched_by_actor"][0]:
                    if first_track is None:
                        first_track = time
                    if time >= case["starts_at"] and first_moving_track is None:
                        first_moving_track = time
            active_updates += time >= case["starts_at"]
            invalid += not sample["scan_valid"]
            cap += sample["cap_active"]
            steps += 1
            if sample["speed"] > 0.01:
                stationary_start = None
            elif stationary_start is None:
                stationary_start = time
            penultimate, previous = previous, sample

    if previous is None:
        raise ValueError(f"{path.name}: no frames")
    if invalid == steps:
        raise ValueError(f"{path.name}: no valid lidar observations")
    expected = {
        "frames": steps,
        "invalid_lidar_frames": invalid,
        "cap_steps": cap,
        "elapsed_s": previous["t"],
        "first_return_s": first_hit,
        "first_track_s": first_track,
        "first_moving_track_s": first_moving_track,
        "hunav_calls": active_updates - (previous["t"] >= case["starts_at"]),
    }
    for key, value in expected.items():
        if summary[key] != value:
            raise ValueError(f"{path.name}: {key} disagrees with trace ({summary[key]!r} vs {value!r})")
    if not math.isclose(minimum, summary["min_pedestrian_clearance_m"], abs_tol=1e-10):
        raise ValueError(f"{path.name}: minimum clearance disagrees with trace")
    if not math.isclose(closest_time, summary["closest_time_s"], abs_tol=0.1):
        raise ValueError(f"{path.name}: minimum clearance occurs at an inconsistent frame")
    threat_track = moving_track_times.get(closest_actor)
    threat_lead = closest_time - threat_track if threat_track is not None else None
    contact = None
    if summary["outcome"] == "pedestrian_collision" and penultimate is not None:
        actor_index = next(i for i, actor in enumerate(previous["pedestrians"]) if actor[0] == closest_actor)
        actor_position = previous["pedestrians"][actor_index][1:3]
        old_actor_position = penultimate["pedestrians"][actor_index][1:3]
        last_track = most_recent_tracks.get(closest_actor)
        contact = {
            "case_id": case["case_id"],
            "actor_id": closest_actor,
            "robot_speed_mps": previous["speed"],
            "pedestrian_speed_mps": math.dist(actor_position, old_actor_position) / (previous["t"] - penultimate["t"]),
            "preceding_v_mps": penultimate["command"][0],
            "preceding_planner_mode": penultimate["planner_mode"],
            "stationary_duration_s": previous["t"] - stationary_start if stationary_start is not None else 0.0,
            "last_matched_track_age_s": previous["t"] - last_track if last_track is not None else None,
        }
    return {
        **summary,
        "valid_frames_with_no_finite_return": empty_valid,
        "closest_actor_id": closest_actor,
        "closest_actor_track_lead_s": threat_lead,
        "contact": contact,
    }


def bootstrap_mean(values):
    rng = random.Random(16011)
    sample_means = [mean(rng.choices(values, k=len(values))) for _ in range(10_000)]
    percentiles = quantiles(sample_means, n=40, method="inclusive")
    return {"mean_m": mean(values), "bootstrap_95_m": [percentiles[0], percentiles[-1]]}


def paired_results(items):
    blocks = defaultdict(dict)
    for run in items:
        blocks[(run["family"], run["block"])][(run["visibility"], run["forecast"], run["slowing"])] = run
    contrasts = defaultdict(list)
    interactions = defaultdict(list)
    cells = defaultdict(list)
    for (family, block), table in blocks.items():
        conditions = sorted(set(key[0] for key in table))
        full = set(product(conditions, (False, True), (False, True)))
        if set(table) != full:
            raise ValueError(f"Unpaired arm in {family} block {block}")
        for condition, forecast, slowing in sorted(table):
            run = table[(condition, forecast, slowing)]
            cells[(family, condition, forecast, slowing)].append(run)
            if forecast:
                reactive = table[(condition, False, slowing)]
                contrasts[(family, condition, "forecast", slowing)].append(
                    run["min_pedestrian_clearance_m"] - reactive["min_pedestrian_clearance_m"]
                )
            if slowing:
                uncapped = table[(condition, forecast, False)]
                contrasts[(family, condition, "slowing", forecast)].append(
                    run["min_pedestrian_clearance_m"] - uncapped["min_pedestrian_clearance_m"]
                )
        if {"early", "late"}.issubset(conditions):
            for slowing in (False, True):
                by_visibility = {}
                for condition in ("early", "late"):
                    baseline = table[(condition, False, slowing)]["min_pedestrian_clearance_m"]
                    treated = table[(condition, True, slowing)]["min_pedestrian_clearance_m"]
                    by_visibility[condition] = treated - baseline
                interactions[(family, slowing)].append(by_visibility["early"] - by_visibility["late"])
    return {
        "cells": [
            {"family": family, "visibility": condition, "forecast": forecast, "slowing": slowing,
             "runs": len(runs), "outcomes": dict(Counter(run["outcome"] for run in runs)),
             "successful_with_margin": sum(run["meets_margin"] for run in runs),
             "median_clearance_m": median(run["min_pedestrian_clearance_m"] for run in runs),
             "median_moving_track_lead_s": median(leads) if (leads := [
                 run["observed_lead_s"] for run in runs if run["observed_lead_s"] is not None
             ]) else None,
             "closest_actor_tracked_runs": len(threat_leads) if (threat_leads := [
                 run["closest_actor_track_lead_s"] for run in runs
                 if run["closest_actor_track_lead_s"] is not None
             ]) else 0,
             "closest_actor_median_track_lead_s": median(threat_leads) if threat_leads else None}
            for (family, condition, forecast, slowing), runs in sorted(cells.items())
        ],
        "contrasts": [
            {"family": family, "visibility": condition, "effect": effect, "held_factor_on": held,
             "blocks": len(values), "positive_blocks": sum(value > 0 for value in values),
             **bootstrap_mean(values)}
            for (family, condition, effect, held), values in sorted(contrasts.items())
        ],
        "early_minus_late_forecast_effect": [
            {"family": family, "slowing": slowing, "blocks": len(values),
             "positive_blocks": sum(value > 0 for value in values), **bootstrap_mean(values)}
            for (family, slowing), values in sorted(interactions.items())
        ],
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run_directory", type=Path)
    parser.add_argument("audit", type=Path)
    args = parser.parse_args()
    cases = read_json(args.run_directory / "plan.json")
    runs = [verify_trial(case, args.run_directory) for case in cases]
    counts = {
        "runs": len(runs),
        "frames": sum(run["frames"] for run in runs),
        "valid_frames": sum(run["frames"] - run["invalid_lidar_frames"] for run in runs),
        "valid_frames_with_no_finite_return": sum(
            run["valid_frames_with_no_finite_return"] for run in runs
        ),
        "hunav_calls": sum(run["hunav_calls"] for run in runs),
    }
    report = {
        **counts,
        **paired_results(runs),
        "pedestrian_contacts": [run["contact"] for run in runs if run["contact"] is not None],
    }
    args.audit.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(json.dumps(counts))


if __name__ == "__main__":
    main()
