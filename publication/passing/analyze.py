"""Audit adaptive passing against the frozen predictive baseline."""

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
    baseline = args.study / "oncoming-runs"
    original = {case["case_id"]: case for case in read_json(baseline / "plan.json")}
    trials = []
    for folder in ("passing-dev-v2", "passing-validation", "passing-mirror", "passing-empty"):
        directory = args.study / folder
        for case in read_json(directory / "plan.json"):
            path = directory / case["case_id"]
            if (path / "exit_code.txt").read_text().strip() != "0":
                raise ValueError(f"{path}: incomplete simulator run")
            empty = folder == "passing-empty"
            new = read_json(path / "summary.json") if empty else verify_trial(case, directory)
            side = None
            with (path / "trace.jsonl").open(encoding="utf-8") as trace:
                for line in trace:
                    frame = json.loads(line)
                    if frame["yield_state"] == "moving_aside":
                        side = frame["waypoint"][1]
                        break
            old = None
            if folder in ("passing-dev-v2", "passing-validation"):
                old_case = original[case["case_id"]]
                if dict(case, capture=old_case["capture"]) != old_case:
                    raise ValueError(f"{path}: matched inputs differ")
                old = verify_trial(old_case, baseline)
            trials.append({
                "case_id": case["case_id"], "phase": folder, "visibility": case["visibility"],
                "baseline_outcome": old["outcome"] if old else None, "outcome": new["outcome"],
                "clearance_m": new["min_pedestrian_clearance_m"], "elapsed_s": new["elapsed_s"],
                "meets_margin": new["meets_margin"], "selected_side_y_m": side,
                "scan_frames": new["frames"], "invalid_scan_frames": new["invalid_lidar_frames"],
            })
    heldout = [row for row in trials if row["phase"] == "passing-validation"]
    if len(heldout) != 14:
        raise ValueError("Missing validation cases")
    clearance = [row["clearance_m"] for row in heldout]
    elapsed = [row["elapsed_s"] for row in heldout]
    result = {
        "validation_trials": len(heldout),
        "validation_case_blocks": 7,
        "baseline_overlaps": sum(row["baseline_outcome"] == "pedestrian_collision" for row in heldout),
        "adaptive_overlaps": sum(row["outcome"] == "pedestrian_collision" for row in heldout),
        "adaptive_goals": sum(row["outcome"] == "success" for row in heldout),
        "adaptive_goals_with_margin": sum(row["meets_margin"] for row in heldout),
        "adaptive_timeouts": sum(row["outcome"] == "timeout" for row in heldout),
        "adaptive_clearance_range_m": [min(clearance), max(clearance)],
        "adaptive_elapsed_range_s": [min(elapsed), max(elapsed)],
        "adaptive_median_elapsed_s": median(elapsed),
        "invalid_scan_frames": sum(row["invalid_scan_frames"] for row in trials),
        "mirror": [row for row in trials if row["phase"] == "passing-mirror"],
        "empty": [row for row in trials if row["phase"] == "passing-empty"],
    }
    args.output.mkdir(parents=True, exist_ok=True)
    with (args.output / "trials.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=trials[0], lineterminator="\n")
        writer.writeheader()
        writer.writerows(trials)
    text = json.dumps(result, indent=2) + "\n"
    (args.output / "summary.json").write_text(text, encoding="utf-8", newline="\n")
    print(text)


if __name__ == "__main__":
    main()
