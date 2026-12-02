"""Verify the frozen HuNavSim detection-delay comparison and export outcome cells."""

import argparse
from collections import Counter, defaultdict
import csv
import json
from pathlib import Path
from statistics import median
import sys
from zipfile import ZIP_DEFLATED, ZipFile

from prepare_conflict_study import write_json

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "study_reference"))
from verify_hunav_runs import read_json, verify_trial


def audit(root, case):
    folder = root / case["case_id"]
    if (folder / "exit_code.txt").read_text().strip() != "0":
        raise ValueError(f"{folder.name}: Webots process failed")
    metrics = verify_trial(case, root)
    if metrics["invalid_lidar_frames"] or not metrics["hunav_calls"]:
        raise ValueError(f"{folder.name}: sensor or HuNavSim integration failed")
    first_native = first_track = selected = None
    withheld = leaks = 0
    with (folder / "trace.jsonl").open(encoding="utf-8") as file:
        for index, line in enumerate(file):
            frame = json.loads(line)
            reveal = frame["reveal"]
            if first_native is None and len(reveal["native"]) >= 3:
                first_native = index
            release = None if first_native is None else first_native + case["hold_frames"]
            active = bool(case["hold_frames"] and (release is None or index < release))
            if (reveal["first_native_frame"], reveal["release_frame"], reveal["active"]) != (
                    first_native, release, active):
                raise ValueError(f"{folder.name}: unexpected reveal frame at {index}")
            if reveal["suppressed"] != (reveal["native"] if active else []):
                raise ValueError(f"{folder.name}: unexpected masked beam indices")
            if any(frame["ranges"][beam] is None for beam in reveal["suppressed"]):
                raise ValueError(f"{folder.name}: attempt to mask a nonfinite beam")
            withheld += len(reveal["suppressed"])
            supported = any(match and returns >= 3 for match, returns in
                            zip(frame["matched_by_actor"], frame["returns_by_actor"], strict=True))
            leaks += active and supported and len(reveal["native"]) >= 3
            if first_track is None and supported:
                first_track = frame["t"]
            if selected is None and frame["yield_state"] == "moving_aside":
                selected = frame["t"]
    return {
        "id": case["case_id"], "block": case["block"], "arm": case["passing_mode"],
        "hold_s": case["hold_frames"] * .064, "first_native_s": first_native * .064 if first_native is not None else None,
        "first_supported_track_s": first_track, "first_side_target_s": selected, "withheld_returns": withheld,
        "possible_pre_release_track_matches": leaks, "invalid_frames": metrics["invalid_lidar_frames"],
        "outcome": metrics["outcome"], "minimum_gap_m": metrics["min_pedestrian_clearance_m"],
        "elapsed_s": metrics["elapsed_s"], "frames": metrics["frames"],
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    cases = read_json(args.runs / "plan.json")
    inputs = defaultdict(list)
    rows = []
    for case in cases:
        key = case["block"]
        common = {k: v for k, v in case.items() if k not in
                  {"case_id", "hold_frames", "passing_mode", "trajectory_passing"}}
        start = read_json(args.runs / case["case_id"] / "initial_state.json")
        inputs[key].append((case["passing_mode"], case["hold_frames"], common, start))
        rows.append(audit(args.runs, case))
    for block, settings in inputs.items():
        if len(settings) != 6 or len({(a, d) for a, d, _, _ in settings}) != 6:
            raise ValueError(f"Incomplete block {block}")
        if any(common != settings[0][2] or start != settings[0][3] for _, _, common, start in settings):
            raise ValueError(f"Unmatched inputs in block {block}")
    cells = {}
    for arm in ("predictive", "early-local", "trajectory"):
        cells[arm] = {}
        for hold, label in ((0, "native"), (.448, "held")):
            group = [r for r in rows if r["arm"] == arm and r["hold_s"] == hold]
            leads = [r["first_supported_track_s"] for r in group if r["first_supported_track_s"] is not None]
            cells[arm][label] = {
                "runs": len(group), "outcomes": dict(Counter(r["outcome"] for r in group)),
                "median_first_track_s": median(leads) if leads else None,
                "median_minimum_gap_m": median(r["minimum_gap_m"] for r in group),
                "side_targets": sum(r["first_side_target_s"] is not None for r in group),
            }
    matches = {(r["block"], r["arm"], r["hold_s"]): r for r in rows}
    deltas = []
    for block in inputs:
        for arm in cells:
            early, late = (matches[block, arm, hold] for hold in (0, .448))
            if early["first_native_s"] != late["first_native_s"]:
                raise ValueError(f"Release changed native scan timing in block {block}, {arm}")
            a, b = early["first_supported_track_s"], late["first_supported_track_s"]
            if a is not None and b is not None:
                deltas.append({"block": block, "arm": arm, "delay_s": b - a})
    result = {"blocks": len(inputs), "trials": len(rows), "scan_frames": sum(r["frames"] for r in rows),
              "withheld_returns": sum(r["withheld_returns"] for r in rows),
              "possible_pre_release_track_matches": sum(r["possible_pre_release_track_matches"] for r in rows),
              "track_delays": deltas, "cells": cells}
    args.output.mkdir(parents=True, exist_ok=True)
    write_json(args.output / "summary.json", result)
    with (args.output / "trials.csv").open("w", encoding="utf-8", newline="") as file:
        writer = csv.DictWriter(file, rows[0], lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    with ZipFile(args.output / "traces.zip", "w", compression=ZIP_DEFLATED, compresslevel=5) as archive:
        for name in ("plan.json", "schedule.txt", "freeze.json", "2.xml", "3.xml"):
            archive.write(args.runs / name, name)
        for case in cases:
            for name in ("meta.json", "initial_state.json", "summary.json", "trace.jsonl", "exit_code.txt", "hunav.log"):
                path = args.runs / case["case_id"] / name
                archive.write(path, path.relative_to(args.runs))
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
