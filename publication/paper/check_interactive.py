"""Verify HuNavSim/Webots run tables independently against the raw trajectories."""

import argparse
from collections import Counter, defaultdict
from itertools import product
import json
import math
from pathlib import Path
from statistics import mean, median


TIMESTEP = 0.064
TOLERANCE = 1e-8


def load_json(path):
    with path.open(encoding="utf-8-sig") as file:
        return json.load(file)


def closest_along_segment(start, end):
    dx, dy = end[0] - start[0], end[1] - start[1]
    denominator = dx * dx + dy * dy
    along = 0.0 if denominator == 0 else (
        -(start[0] * dx + start[1] * dy) / denominator
    )
    clipped = max(0.0, min(1.0, along))
    return math.hypot(start[0] + clipped * dx, start[1] + clipped * dy)


def pedestrian_clearance(row, previous, radius):
    x, y = row["robot"][:2]
    old_robot = previous["robot"] if previous else (x, y)
    old_people = {person[0]: person for person in previous["pedestrians"]} if previous else {}
    distances = []
    for actor, px, py, actor_radius in row["pedestrians"]:
        old = old_people.get(actor, (actor, px, py, actor_radius))
        closest = closest_along_segment(
            (old_robot[0] - old[1], old_robot[1] - old[2]),
            (x - px, y - py),
        )
        distances.append(closest - radius - actor_radius)
    return min(distances)


def obstacle_clearance(row, previous, meta):
    pose = row["robot"]
    old = previous["robot"] if previous else pose
    radius = meta["robot_radius"]
    gaps = [meta["half_width"] - abs(pose[1]) - radius]
    for x, y, obstacle_radius, _ in meta["obstacles"]:
        distance = closest_along_segment(
            (old[0] - x, old[1] - y), (pose[0] - x, pose[1] - y)
        )
        gaps.append(distance - radius - obstacle_radius)
    return min(gaps)


def verify_trial(folder, assigned):
    meta = load_json(folder / "meta.json")
    if meta != assigned:
        raise ValueError(f"{folder.name}: trial parameters differ from the frozen plan")
    result = load_json(folder / "summary.json")
    if (folder / "exit_code.txt").read_text().strip() != "0":
        raise ValueError(f"{folder.name}: failed simulator exit")
    previous = None
    times = []
    gaps = []
    first_motion_track = None
    first_motion_track_any = None
    obstacle_gaps = []
    invalid = 0
    with (folder / "trace.jsonl").open(encoding="utf-8") as file:
        for index, line in enumerate(file):
            row = json.loads(line)
            t = row["t"]
            if not math.isclose(t, index * TIMESTEP, abs_tol=TOLERANCE):
                raise ValueError(f"{folder.name}: control timestamp mismatch at frame {index}")
            gap = pedestrian_clearance(row, previous, meta["robot_radius"])
            if not math.isclose(gap, row["gap"], abs_tol=TOLERANCE):
                raise ValueError(f"{folder.name}: clearance mismatch at frame {index}")
            static_gap = obstacle_clearance(row, previous, meta)
            if not math.isclose(static_gap, row["obstacle_gap"], abs_tol=TOLERANCE):
                raise ValueError(f"{folder.name}: obstacle clearance mismatch at frame {index}")
            times.append(t)
            gaps.append(gap)
            obstacle_gaps.append(static_gap)
            invalid += not row["scan_valid"]
            if (first_motion_track is None and t >= meta["starts_at"]
                    and row["pedestrian_returns"] >= 3 and row["matched_by_actor"][0]):
                first_motion_track = t
            if (first_motion_track_any is None and t >= meta["starts_at"]
                    and any(count >= 3 and match
                            for count, match in zip(row["returns_by_actor"],
                                                    row["matched_by_actor"]))):
                first_motion_track_any = t
            previous = row
    if previous is None:
        raise ValueError(f"{folder.name}: no frames")
    if invalid != result["invalid_lidar_frames"]:
        raise ValueError(f"{folder.name}: invalid-scan count mismatch")
    if invalid:
        raise ValueError(f"{folder.name}: {invalid} invalid scans")
    if first_motion_track != result["first_moving_track_s"]:
        raise ValueError(f"{folder.name}: supported post-onset track time mismatch")
    if "first_moving_track_any_s" in result and (
        first_motion_track_any != result["first_moving_track_any_s"]
    ):
        raise ValueError(f"{folder.name}: supported post-onset group track time mismatch")
    if len(times) != result["frames"]:
        raise ValueError(f"{folder.name}: frame-count mismatch")
    min_gap = min(gaps)
    if not math.isclose(min_gap, result["min_pedestrian_clearance_m"], abs_tol=TOLERANCE):
        raise ValueError(f"{folder.name}: minimum clearance mismatch")
    if min_gap <= 0.0:
        terminal_outcome = "pedestrian_collision"
    elif min(obstacle_gaps) <= 0.0:
        terminal_outcome = "obstacle_collision"
    elif math.dist(previous["robot"][:2], meta["goal"]) <= 0.25:
        terminal_outcome = "success"
    elif times[-1] >= meta["timeout"]:
        terminal_outcome = "timeout"
    else:
        raise ValueError(f"{folder.name}: termination is unexplained")
    if result["outcome"] != terminal_outcome or times[-1] != result["elapsed_s"]:
        raise ValueError(f"{folder.name}: outcome or elapsed-time mismatch")
    if result["hunav_calls"] < 2:
        raise ValueError(f"{folder.name}: insufficient HuNavSim updates")
    result["last_measured_speed_m_s"] = previous["speed"]
    return result


def effects(values):
    if not values:
        return None
    return {
        "n": len(values),
        "mean": mean(values),
        "median": median(values),
        "range": [min(values), max(values)],
        "positive": sum(value > TOLERANCE for value in values),
        "tied": sum(abs(value) <= TOLERANCE for value in values),
        "negative": sum(value < -TOLERANCE for value in values),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path)
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()
    plan = load_json(args.runs / "plan.json")
    rows = {}
    cells = defaultdict(list)
    errors = {}
    for assigned in plan:
        slug = assigned["case_id"]
        try:
            row = verify_trial(args.runs / slug, assigned)
        except (ValueError, KeyError, OSError) as exc:
            errors[slug] = str(exc)
            continue
        key = (row["family"], row["block"], row["visibility"],
               bool(row["forecast"]), bool(row["slowing"]))
        if key in rows:
            raise ValueError(f"Duplicate factorial cell {key}")
        rows[key] = row
        cells[key[0], key[2], key[3], key[4]].append(row)

    def contrast(family, assignments, metric="min_pedestrian_clearance_m"):
        blocks = sorted({key[1] for key in rows if key[0] == family})
        samples = []
        for block in blocks:
            trial_keys = [(family, block, *condition) for condition, _ in assignments]
            if all(key in rows for key in trial_keys):
                selected = [rows[key] for key in trial_keys]
                if metric == "elapsed_s" and any(row["outcome"] != "success" for row in selected):
                    continue
                samples.append(sum(row[metric] * sign
                                   for row, (_, sign) in zip(selected, assignments)))
        return effects(samples)

    contrasts = {}
    time_contrasts = {}
    for family in sorted({key[0] for key in rows}):
        for visibility, slowing in product(("early", "late"), (False, True)):
            key = f"{family}/{visibility}/forecast/slowing-{int(slowing)}"
            arms = [((visibility, True, slowing), 1), ((visibility, False, slowing), -1)]
            contrasts[key] = contrast(family, arms)
            time_contrasts[key] = contrast(family, arms, "elapsed_s")
        for visibility, forecast in product(("early", "late"), (False, True)):
            key = f"{family}/{visibility}/slowing/forecast-{int(forecast)}"
            arms = [((visibility, forecast, True), 1), ((visibility, forecast, False), -1)]
            contrasts[key] = contrast(family, arms)
            time_contrasts[key] = contrast(family, arms, "elapsed_s")
        for slowing in (False, True):
            contrasts[f"{family}/early-minus-late-forecast-gain/slowing-{int(slowing)}"] = contrast(
                family, [(("early", True, slowing), 1), (("early", False, slowing), -1),
                         (("late", True, slowing), -1), (("late", False, slowing), 1)]
            )

    report = {
        "scheduled": len(plan), "verified": len(rows),
        "errors": errors,
        "total_frames": sum(row["frames"] for row in rows.values()),
        "total_hunav_calls": sum(row["hunav_calls"] for row in rows.values()),
        "cells": {
            f"{family}/{visibility}/f{int(forecast)}s{int(slowing)}": {
                "runs": len(trials),
                "outcomes": dict(Counter(row["outcome"] for row in trials)),
                "margin_successes": sum(row["meets_margin"] for row in trials),
                "min_pedestrian_clearance_m": effects(
                    [row["min_pedestrian_clearance_m"] for row in trials]
                ),
                "first_moving_track_s": effects(
                    [row["first_moving_track_s"] for row in trials
                     if row["first_moving_track_s"] is not None]
                ),
                "observed_lead_s": effects(
                    [row["observed_lead_s"] for row in trials
                     if row["observed_lead_s"] is not None]
                ),
                "terminal_speed_m_s_on_pedestrian_collision": effects(
                    [row["last_measured_speed_m_s"] for row in trials
                     if row["outcome"] == "pedestrian_collision"]
                ),
            }
            for (family, visibility, forecast, slowing), trials in sorted(cells.items())
        },
        "clearance_contrasts_m": contrasts,
        "both_goals_elapsed_contrasts_s": time_contrasts,
    }
    data = json.dumps(report, indent=2, allow_nan=False)
    if args.out:
        args.out.write_text(data + "\n", encoding="utf-8")
    else:
        print(data)
    if errors:
        raise SystemExit(2)


if __name__ == "__main__":
    main()
