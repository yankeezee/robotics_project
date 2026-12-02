"""Compute paired gap, goal and attendance-time contrasts for each reveal schedule."""

import argparse
import csv
import json
from pathlib import Path
from statistics import mean, median

CONDITIONS = ("natural", "mid", "late")
PLANNERS = ("reactive", "predictive")
NUMERIC = ("elapsed_s", "minimum_gap_m", "lead_to_center_s", "lead_to_closest_gap_s",
           "forecast_lead_to_closest_gap_s", "first_supported_track_s", "first_native_evidence_s")


def describe(values):
    observed = [value for value in values if value is not None]
    return {"count": len(observed), "mean": mean(observed), "median": median(observed),
            "min": min(observed), "max": max(observed)} if observed else None


def summarize(planned, rows):
    lookup = {(int(row["seed"]), row["reveal_condition"], row["planner"]): row for row in rows}
    if len(lookup) != len(rows) or not set(lookup) <= planned:
        raise ValueError("Unexpected or duplicate completed cell")
    seeds = sorted({seed for seed, _, _ in planned})
    report, gap_by_schedule = {}, {}
    for condition in CONDITIONS:
        views = {planner: [lookup[(seed, condition, planner)] for seed in seeds
                           if (seed, condition, planner) in lookup] for planner in PLANNERS}
        pairs = {}
        for seed in seeds:
            left, right = (lookup.get((seed, condition, planner)) for planner in PLANNERS)
            if left is None or right is None:
                continue
            both_goals = left["outcome"] == right["outcome"] == "success"
            pairs[seed] = {
                "gap_gain_m": right["minimum_gap_m"] - left["minimum_gap_m"],
                "goal_gain": int(right["outcome"] == "success") - int(left["outcome"] == "success"),
                "margin_gain": right["margin_success"] - left["margin_success"],
                "travel_time_change_s": right["elapsed_s"] - left["elapsed_s"] if both_goals else None,
            }
        gap_by_schedule[condition] = {seed: pair["gap_gain_m"] for seed, pair in pairs.items()}
        gaps = list(gap_by_schedule[condition].values())
        leave_one = [mean(gaps[:i] + gaps[i + 1:]) for i in range(len(gaps))] if len(gaps) > 1 else []
        report[condition] = {
            "complete_pairs": len(pairs),
            "paired_results_by_seed": pairs,
            "clearance_gain_m": describe(gaps),
            "clearance_gain_sign_counts": [sum(gain > 1e-8 for gain in gaps),
                                           sum(abs(gain) <= 1e-8 for gain in gaps),
                                           sum(gain < -1e-8 for gain in gaps)],
            "clearance_gain_leave_one_pair_out_m": [min(leave_one), max(leave_one)] if leave_one else None,
            "goal_gain": describe([pair["goal_gain"] for pair in pairs.values()]),
            "margin_gain": describe([pair["margin_gain"] for pair in pairs.values()]),
            "travel_time_change_s_both_reach_goal": describe([pair["travel_time_change_s"] for pair in pairs.values()]),
            "by_planner": {
                planner: {
                    "valid": len(records),
                    "goals": sum(row["outcome"] == "success" for row in records),
                    "collisions": sum(row["outcome"] == "collision" for row in records),
                    "timeouts": sum(row["outcome"] == "timeout" for row in records),
                    "margin_pass": sum(row["margin_success"] for row in records),
                    "lead_to_center_s": describe([row["lead_to_center_s"] for row in records]),
                    "lead_to_closest_gap_s": describe([row["lead_to_closest_gap_s"] for row in records]),
                    "forecast_lead_to_closest_gap_s": describe([row["forecast_lead_to_closest_gap_s"] for row in records]),
                    "minimum_gap_m": describe([row["minimum_gap_m"] for row in records]),
                } for planner, records in views.items()
            },
        }
    natural = gap_by_schedule["natural"]
    for condition in ("mid", "late"):
        delayed = gap_by_schedule[condition]
        changes = {seed: delayed[seed] - natural[seed] for seed in sorted(delayed.keys() & natural.keys())}
        report[condition]["change_in_forecast_gain_vs_natural_m"] = describe(list(changes.values()))
        report[condition]["change_in_forecast_gain_by_seed_m"] = changes
    return {"scheduled_trials": len(planned), "valid_trials": len(rows),
            "complete_six_cell_blocks": sum(all((seed, condition, planner) in lookup
                                               for condition in CONDITIONS for planner in PLANNERS)
                                           for seed in seeds),
            "aligned_frames": sum(int(row["frames"]) for row in rows),
            "suppressed_returns": sum(int(row["suppressed_returns"]) for row in rows),
            "pre_release_near_actor_track_frames": sum(int(row["pre_release_near_actor_track_frames"]) for row in rows),
            "by_condition": report}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("plan", type=Path)
    parser.add_argument("audit_csv", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    declared = json.loads(args.plan.read_text(encoding="utf-8"))["cases"]
    planned = {(row["seed"], row["reveal_condition"], row["planner"]) for row in declared}
    if planned != {(seed, condition, planner) for seed, _, _ in planned
                   for condition in CONDITIONS for planner in PLANNERS} or len(planned) != len(declared):
        parser.error("Plan must include six unique scheduled cells for every seed")
    with args.audit_csv.open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    for row in rows:
        for key in NUMERIC:
            row[key] = float(row[key]) if row[key] else None
        row["margin_success"] = row["margin_success"] == "True"
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(summarize(planned, rows), stream, indent=2, allow_nan=False)
        stream.write("\n")


if __name__ == "__main__":
    main()
