"""Audit side selection and outcomes within each matched behavior case."""

import argparse
from collections import Counter
import csv
import hashlib
import json
import math
from pathlib import Path
from statistics import median
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "study_reference"))
from verify_hunav_runs import read_json, verify_trial
from prepare import PROFILES


def audit_case(case, directory):
    folder = directory / case["case_id"]
    if (folder / "exit_code.txt").read_text().strip() != "0":
        raise ValueError(f"{folder}: incomplete simulation")
    summary = verify_trial(case, directory)
    selected = None
    rejoin = None
    with (folder / "trace.jsonl").open(encoding="utf-8") as trace:
        for line in trace:
            frame = json.loads(line)
            if selected is None and frame["yield_state"] == "moving_aside":
                selected = frame
            if rejoin is None and frame["yield_state"] == "rejoining":
                rejoin = frame["t"]
    log = (folder / "hunav.log").read_text(encoding="utf-8", errors="replace")
    contacts = summary["pedestrian_obstacle_overlap_frames"] + summary["pedestrian_boundary_overlap_frames"]
    return {
        "id": case["case_id"], "profile": case["behavior_profile"], "block": case["block"],
        "visibility": case["visibility"], "adaptive": case["adaptive"],
        "outcome": summary["outcome"], "elapsed_s": summary["elapsed_s"],
        "minimum_clearance_m": summary["min_pedestrian_clearance_m"],
        "meets_margin": summary["meets_margin"], "frames": summary["frames"],
        "invalid_scan_frames": summary["invalid_lidar_frames"],
        "pedestrian_static_overlap_frames": contacts,
        "pedestrian_pair_overlap_frames": summary["pedestrian_pair_overlap_frames"],
        "response_timer_expired": "Only-once Timer of" in log and "seconds has expired!!" in log,
        "first_choice_s": selected["t"] if selected else None,
        "first_choice_x_m": selected["waypoint"][0] if selected else None,
        "first_choice_y_m": selected["waypoint"][1] if selected else None,
        "first_rejoin_s": rejoin,
        "final_motion_state": frame["yield_state"],
        "remaining_goal_distance_m": math.dist(frame["robot"][:2], case["goal"]),
    }


def matched_profile(profile, root, freeze):
    directory = root / profile
    for name in ("plan.json", "schedule.txt", "2.xml", "3.xml"):
        expected = freeze[f"{profile}/{name}"]
        if hashlib.sha256((directory / name).read_bytes()).hexdigest() != expected:
            raise ValueError(f"{directory / name}: modified after freezing")
    cases = read_json(directory / "plan.json")
    pairs = {}
    for case in cases:
        pair = pairs.setdefault((case["block"], case["visibility"]), {})
        if case["adaptive"] in pair:
            raise ValueError(f"{case['case_id']}: duplicate treatment cell")
        pair[case["adaptive"]] = case
    if len(pairs) != 6:
        raise ValueError(f"{profile}: expected six matched settings")
    rows = []
    gaps = []
    for _, pair in sorted(pairs.items()):
        baseline, treatment = pair[False], pair[True]
        if dict(treatment, adaptive=False, case_id=baseline["case_id"]) != baseline:
            raise ValueError(f"{treatment['case_id']}: matched inputs differ")
        original_start = read_json(directory / baseline["case_id"] / "initial_state.json")
        treated_start = read_json(directory / treatment["case_id"] / "initial_state.json")
        start_error = max(abs(a - b) for key in original_start for a, b in
                          zip(original_start[key], treated_start[key]))
        if start_error > 1e-8:
            raise ValueError(f"{treatment['case_id']}: mismatched rover initial state")
        base, active = (audit_case(case, directory) for case in (baseline, treatment))
        rows.extend((base, active))
        gaps.append(active["minimum_clearance_m"] - base["minimum_clearance_m"])
    result = {
        "profile": profile, "pairs": len(pairs), "median_clearance_delta_m": median(gaps),
        "baseline_outcomes": dict(Counter(row["outcome"] for row in rows if not row["adaptive"])),
        "adaptive_outcomes": dict(Counter(row["outcome"] for row in rows if row["adaptive"])),
        "adaptive_goals_with_margin": sum(row["adaptive"] and row["meets_margin"] for row in rows),
        "adaptive_passes_started": sum(row["adaptive"] and row["first_choice_s"] is not None for row in rows),
        "adaptive_timeout_states": dict(Counter(
            row["final_motion_state"] for row in rows if row["adaptive"] and row["outcome"] == "timeout"
        )),
        "completed_response_timers": sum(row["response_timer_expired"] for row in rows),
        "runs_with_pedestrian_static_overlap": sum(bool(row["pedestrian_static_overlap_frames"]) for row in rows),
        "runs_with_pedestrian_pair_overlap": sum(bool(row["pedestrian_pair_overlap_frames"]) for row in rows),
    }
    return rows, result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--profiles", nargs="+", choices=PROFILES, default=PROFILES)
    args = parser.parse_args()
    freeze = read_json(args.runs / "freeze.json")
    rows, results = [], []
    for profile in args.profiles:
        trials, result = matched_profile(profile, args.runs, freeze)
        rows.extend(trials)
        results.append(result)
    args.output.mkdir(parents=True, exist_ok=True)
    with (args.output / "trials.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0], lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    summary = {
        "trials": len(rows), "pairs": len(rows) // 2, "profiles": results,
        "frames": sum(row["frames"] for row in rows),
        "invalid_scan_frames": sum(row["invalid_scan_frames"] for row in rows),
    }
    text = json.dumps(summary, indent=2) + "\n"
    (args.output / "summary.json").write_text(text, encoding="utf-8", newline="\n")
    print(text)


if __name__ == "__main__":
    main()
