"""Recompute the yielding comparison from paired, audited Webots traces."""

import argparse
import csv
import json
from pathlib import Path
from statistics import median
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "study_reference"))
from verify_hunav_runs import read_json, verify_trial


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("study", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    old_dir = args.study / "oncoming-runs"
    old_plan = {case["case_id"]: case for case in read_json(old_dir / "plan.json")}
    pairs = []
    for folder, phase in (("yield-pilot-v2", "development"), ("yield-validation", "validation")):
        trials = args.study / folder
        for case in read_json(trials / "plan.json"):
            case_id = case["case_id"]
            original = old_plan[case_id]
            changes = {"refuge", "timeout", "capture"}
            if {k: v for k, v in case.items() if k not in changes} != {
                k: v for k, v in original.items() if k not in changes
            }:
                raise ValueError(f"{case_id}: mismatched inputs")
            for path in (old_dir / case_id, trials / case_id):
                if (path / "exit_code.txt").read_text().strip() != "0":
                    raise ValueError(f"{path}: invalid simulator exit")
            before, after = verify_trial(original, old_dir), verify_trial(case, trials)
            pairs.append({
                "case_id": case_id, "phase": phase, "visibility": case["visibility"],
                "baseline_outcome": before["outcome"], "yielding_outcome": after["outcome"],
                "baseline_clearance_m": before["min_pedestrian_clearance_m"],
                "yielding_clearance_m": after["min_pedestrian_clearance_m"],
                "yielding_obstacle_clearance_m": after["min_obstacle_clearance_m"],
                "yielding_elapsed_s": after["elapsed_s"], "yielding_scan_frames": after["frames"],
                "yielding_invalid_scans": after["invalid_lidar_frames"],
            })
    heldout = [row for row in pairs if row["phase"] == "validation"]
    assert len(heldout) == 14 and len({row["case_id"] for row in pairs}) == 16
    args.output.mkdir(parents=True, exist_ok=True)
    with (args.output / "pairs.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=pairs[0], lineterminator="\n")
        writer.writeheader()
        writer.writerows(pairs)
    clearance = [row["yielding_clearance_m"] for row in heldout]
    elapsed = [row["yielding_elapsed_s"] for row in heldout]
    result = {
        "validation_pairs": len(heldout),
        "validation_case_blocks": 7,
        "development_pairs": len(pairs) - len(heldout),
        "baseline_pedestrian_overlaps": sum(row["baseline_outcome"] == "pedestrian_collision" for row in heldout),
        "yielding_pedestrian_overlaps": sum(row["yielding_outcome"] == "pedestrian_collision" for row in heldout),
        "yielding_goals": sum(row["yielding_outcome"] == "success" for row in heldout),
        "yielding_clearance_range_m": [min(clearance), max(clearance)],
        "yielding_elapsed_range_s": [min(elapsed), max(elapsed)],
        "yielding_median_elapsed_s": median(elapsed),
        "yielding_within_original_deadline": sum(row["yielding_elapsed_s"] <= 35 for row in heldout),
        "yielding_invalid_scans": sum(row["yielding_invalid_scans"] for row in heldout),
    }
    (args.output / "summary.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8", newline="\n")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
