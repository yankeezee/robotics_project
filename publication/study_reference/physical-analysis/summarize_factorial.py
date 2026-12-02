"""Summarize the fixed matched Webots design, preserving technically missing cells."""

import argparse
from itertools import product
import json
from pathlib import Path
from statistics import mean, median

VISIBILITIES = ("open", "occluded")
PLANNERS = ("reactive", "predictive")
CELLS = tuple(product(VISIBILITIES, PLANNERS))
WEIGHTS = {
    "open_prediction_effect": (-1, 1, 0, 0),
    "occluded_prediction_effect": (0, 0, -1, 1),
    "visibility_by_prediction_interaction": (1, -1, -1, 1),
}


def describe(values):
    if not values:
        return None
    return {"n": len(values), "mean": mean(values), "median": median(values),
            "min": min(values), "max": max(values)}


def contrast_data(blocks, weights):
    endpoint = []
    clearance = []
    missing_low, missing_high = 0, 0
    for seed, cells in blocks.items():
        present = [cells.get(cell) for cell in CELLS]
        if all(row is not None for row in present):
            endpoint.append((seed, sum(w * row["study_margin_success"] for w, row in zip(weights, present))))
            clearance.append((seed, sum(w * row["min_pedestrian_clearance_m"] for w, row in zip(weights, present))))
        for weight, row in zip(weights, present):
            if row is None:
                missing_low += min(0, weight)
                missing_high += max(0, weight)
            else:
                missing_low += weight * row["study_margin_success"]
                missing_high += weight * row["study_margin_success"]
    values = [value for _, value in endpoint]
    leave_one = [mean(values[:i] + values[i + 1:]) for i in range(len(values))] if len(values) > 1 else []
    return {
        "endpoint_complete_blocks": describe(values),
        "endpoint_block_values": dict(endpoint),
        "endpoint_positive_ties_negative_blocks": [sum(v > 0 for v in values), values.count(0),
                                                    sum(v < 0 for v in values)],
        "endpoint_leave_one_block_out": [min(leave_one), max(leave_one)] if leave_one else None,
        "endpoint_sharp_bounds_over_scheduled_blocks": [missing_low / len(blocks), missing_high / len(blocks)],
        "clearance_complete_blocks_m": describe([value for _, value in clearance]),
        "clearance_block_values_m": dict(clearance),
    }


def summarize(blocks):
    cells = {}
    for key in CELLS:
        rows = [block[key] for block in blocks.values() if key in block]
        cells["/".join(key)] = {
            "scheduled": len(blocks),
            "eligible": len(rows),
            "goals": sum(row["outcome"] == "success" for row in rows),
            "collisions": sum(row["outcome"] == "collision" for row in rows),
            "timeouts": sum(row["outcome"] == "timeout" for row in rows),
            "assistance_required": sum(row["outcome"] == "assistance_required" for row in rows),
            "margin_success": sum(row["study_margin_success"] for row in rows),
            "minimum_pedestrian_clearance_m": describe([row["min_pedestrian_clearance_m"] for row in rows]),
        }
    complete = [block for block in blocks.values() if len(block) == len(CELLS)]
    sensitivity = []
    for margin in (0.15, 0.20, 0.25):
        assessments = [[block[cell]["outcome"] == "success"
                        and block[cell]["min_pedestrian_clearance_m"] >= margin for cell in CELLS]
                       for block in complete]
        sensitivity.append({
            "margin_m": margin,
            "complete_blocks": len(complete),
            "prediction_effects": {
                name: mean(sum(w * outcome for w, outcome in zip(weights, row)) for row in assessments)
                if assessments else None for name, weights in WEIGHTS.items()
            },
        })
    return dict(blocks=len(blocks), complete=len(complete), cells=cells,
                contrasts={key: contrast_data(blocks, weight) for key, weight in WEIGHTS.items()},
                descriptive_margin_sensitivity=sensitivity)


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("plan", type=Path)
    parser.add_argument("analyzed_trials", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    declared = read_json(args.plan)["cases"]
    seeds = sorted({case["seed"] for case in declared})
    if not seeds:
        parser.error("Plan has no scheduled blocks")
    if len(declared) != len(seeds) * len(CELLS) or {
        (case["seed"], (case["visibility"], case["planner"])) for case in declared
    } != set(product(seeds, CELLS)):
        parser.error("Plan must schedule every factorial condition exactly once per block")
    blocks = {seed: {} for seed in seeds}
    for trial in read_json(args.analyzed_trials)["runs"]:
        seed, key = trial["seed"], (trial["visibility"], trial["planner"])
        if seed not in blocks or key not in CELLS or key in blocks[seed]:
            parser.error(f"Unexpected or duplicate cell: {seed}, {key}")
        blocks[seed][key] = trial
    bands = {}
    for case in declared:
        group = case.get("exposure_tier")
        if group is not None:
            bands.setdefault(group, {})[case["seed"]] = blocks[case["seed"]]
    output = {"overall": summarize(blocks), "assigned_subgroups": {
        band: summarize(stratum) for band, stratum in bands.items()
    }}
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(output, stream, indent=2, allow_nan=False)
        stream.write("\n")


if __name__ == "__main__":
    main()
