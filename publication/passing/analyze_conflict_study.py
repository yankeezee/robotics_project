"""Verify traces and estimate matched contrasts for the passing ablation."""

import argparse
from collections import Counter, defaultdict
import csv
from hashlib import sha256
import json
import math
from pathlib import Path
from statistics import median
import sys

from prepare_conflict_study import MODES, PROFILES, write_json

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "study_reference"))
from verify_hunav_runs import read_json, verify_trial


def audit(case, cohort):
    directory = cohort / case["case_id"]
    if (directory / "exit_code.txt").read_text().strip() != "0":
        raise ValueError(f"{directory}: unsuccessful simulator process")
    summary = verify_trial(case, cohort)
    if not summary["hunav_calls"] or summary["invalid_lidar_frames"]:
        raise ValueError(f"{directory}: invalid sensor or HuNavSim integration")
    first_choice = first_rejoin = None
    hold_frames = brake_frames = 0
    with (directory / "trace.jsonl").open(encoding="utf-8") as stream:
        for line in stream:
            frame = json.loads(line)
            state = frame["yield_state"]
            if first_choice is None and state == "moving_aside":
                first_choice = frame["t"]
            if first_rejoin is None and state == "rejoining":
                first_rejoin = frame["t"]
            hold_frames += state == "checking_passage"
            brake_frames += frame.get("passing", {}).get("decision") == "brake_for_crossing"
    return {
        "id": case["case_id"], "profile": case["behavior_profile"], "block": case["block"],
        "visibility": case["visibility"], "mode": case["mode"], "outcome": summary["outcome"],
        "seconds": summary["elapsed_s"], "frames": summary["frames"],
        "clearance_m": summary["min_pedestrian_clearance_m"], "margin_goal": summary["meets_margin"],
        "first_track_s": summary["first_track_s"], "closest_track_lead_s": summary["closest_actor_track_lead_s"],
        "first_moving_aside_s": first_choice, "first_rejoin_s": first_rejoin,
        "holding_frames": hold_frames, "predicted_crossing_brake_frames": brake_frames,
        "last_state": frame["yield_state"], "remaining_m": math.dist(frame["robot"][:2], case["goal"]),
        "pedestrian_pair_overlap_frames": summary["pedestrian_pair_overlap_frames"],
        "pedestrian_static_overlap_frames": (summary["pedestrian_obstacle_overlap_frames"]
                                             + summary["pedestrian_boundary_overlap_frames"]),
    }


def cell(rows):
    return {
        "runs": len(rows),
        "outcomes": dict(Counter(row["outcome"] for row in rows)),
        "maneuvers": sum(row["first_moving_aside_s"] is not None for row in rows),
        "releases": sum(row["first_rejoin_s"] is not None for row in rows),
        "goals_with_margin": sum(row["margin_goal"] for row in rows),
        "median_clearance_m": median(row["clearance_m"] for row in rows),
        "median_time_s": median(row["seconds"] for row in rows),
        "timeouts_by_state": dict(Counter(row["last_state"] for row in rows if row["outcome"] == "timeout")),
    }


def matched_effect(blocks, base, test):
    pairs = [(value[base], value[test]) for value in blocks.values()]
    clearance = [b["clearance_m"] - a["clearance_m"] for a, b in pairs]
    return {
        "pairs": len(pairs),
        "new_goals": sum(a["outcome"] != "success" and b["outcome"] == "success" for a, b in pairs),
        "lost_goals": sum(a["outcome"] == "success" and b["outcome"] != "success" for a, b in pairs),
        "avoided_maneuvers": sum(a["first_moving_aside_s"] is not None and b["first_moving_aside_s"] is None
                                for a, b in pairs),
        "median_paired_clearance_change_m": median(clearance),
    }


def collect(root, profiles):
    freeze = read_json(root / "freeze.json")
    rows = []
    report = {}
    for profile in profiles:
        cohort = root / profile
        for name in ("plan.json", "schedule.txt", "2.xml", "3.xml"):
            path = cohort / name
            if sha256(path.read_bytes()).hexdigest() != freeze[f"{profile}/{name}"]:
                raise ValueError(f"{path}: frozen inputs changed")
        blocks = defaultdict(dict)
        settings = defaultdict(list)
        for case in read_json(cohort / "plan.json"):
            match = case["block"], case["visibility"]
            row = audit(case, cohort)
            if case["mode"] in blocks[match]:
                raise ValueError(f"{row['id']}: repeated mode")
            blocks[match][case["mode"]] = row
            settings[match].append(case)
        if len(blocks) != 6 or any(set(block) != set(MODES) for block in blocks.values()):
            raise ValueError(f"{profile}: incomplete matched design")
        for cases in settings.values():
            comparison = {key: value for key, value in cases[0].items()
                          if key not in {"case_id", "mode", "conflict_trigger", "local_release"}}
            initial = read_json(cohort / cases[0]["case_id"] / "initial_state.json")
            for case in cases[1:]:
                if any(case[key] != value for key, value in comparison.items()):
                    raise ValueError(f"{case['case_id']}: unmatched case inputs")
                start = read_json(cohort / case["case_id"] / "initial_state.json")
                if any(abs(a - b) > 1e-8 for key in start for a, b in zip(initial[key], start[key])):
                    raise ValueError(f"{case['case_id']}: unmatched initial rover state")
        profile_rows = [block[mode] for _, block in sorted(blocks.items()) for mode in MODES]
        rows.extend(profile_rows)
        report[profile] = {
            "cells": {mode: cell([row for row in profile_rows if row["mode"] == mode]) for mode in MODES},
            "local_at_broad": matched_effect(blocks, "broad-full", "broad-local"),
            "local_at_conflict": matched_effect(blocks, "conflict-full", "conflict-local"),
            "trigger_at_full": matched_effect(blocks, "broad-full", "conflict-full"),
            "trigger_at_local": matched_effect(blocks, "broad-local", "conflict-local"),
        }
    return rows, {
        "trials": len(rows), "matched_settings": len(rows) // len(MODES),
        "valid_scan_frames": sum(row["frames"] for row in rows),
        "pedestrian_pair_overlap_trials": sum(row["pedestrian_pair_overlap_frames"] > 0 for row in rows),
        "pedestrian_static_overlap_trials": sum(row["pedestrian_static_overlap_frames"] > 0 for row in rows),
        "profiles": report,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--profiles", nargs="+", choices=PROFILES, default=PROFILES)
    args = parser.parse_args()
    rows, result = collect(args.root, args.profiles)
    args.output.mkdir(parents=True, exist_ok=True)
    with (args.output / "trials.csv").open("w", encoding="utf-8", newline="") as file:
        writer = csv.DictWriter(file, rows[0], lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    write_json(args.output / "summary.json", result)


if __name__ == "__main__":
    main()
