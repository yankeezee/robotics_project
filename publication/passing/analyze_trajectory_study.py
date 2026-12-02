"""Verify matched runs and plot the actual trajectories used to rank yield targets."""

import argparse
from collections import Counter
import csv
import json
import math
from pathlib import Path
import sys
from zipfile import ZIP_DEFLATED, ZipFile

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle
from matplotlib.lines import Line2D

from prepare_conflict_study import write_json

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "study_reference"))
from verify_hunav_runs import read_json, verify_trial


def audit(case, runs):
    folder = runs / case["case_id"]
    if (folder / "exit_code.txt").read_text().strip() != "0":
        raise ValueError(f"{folder.name}: Webots process failed")
    result = verify_trial(case, runs)
    if result["invalid_lidar_frames"] or not result["hunav_calls"]:
        raise ValueError(f"{folder.name}: invalid LiDAR or missing HuNavSim integration")
    attempts, braking = 0, 0
    chosen = None
    first_trigger = None
    with (folder / "trace.jsonl").open(encoding="utf-8") as file:
        for line in file:
            frame = json.loads(line)
            diagnostics = frame.get("passing", {})
            snapshot = diagnostics.get("trajectory_selection") or diagnostics.get("candidate_selection")
            braking += diagnostics.get("decision") == "brake_for_crossing"
            if not snapshot:
                continue
            attempts += 1
            if first_trigger is None:
                first_trigger = frame["t"]
            if chosen is None and snapshot["selected"] is not None:
                feasible = [row for row in snapshot["candidates"] if row["score"] is not None]
                best = max(feasible, key=lambda row: row["score"])
                if best["target"] != frame["waypoint"] or best["target"] != snapshot["selected"]:
                    raise ValueError(f"{folder.name}: active waypoint does not match highest candidate score")
                chosen = frame
    snapshot = None if chosen is None else (
        chosen["passing"].get("trajectory_selection") or chosen["passing"]["candidate_selection"])
    row = {
        "scene": case["demo"],
        "mode": ("visibility-guard" if case.get("visibility_guard")
                 else "trajectory" if case["trajectory_passing"] else "baseline"),
        "outcome": result["outcome"], "elapsed_s": result["elapsed_s"],
        "minimum_clearance_m": result["min_pedestrian_clearance_m"], "margin_goal": result["meets_margin"],
        "first_search_s": first_trigger, "first_selection_s": chosen["t"] if chosen else None,
        "target_x_m": snapshot["selected"][0] if chosen else None,
        "target_y_m": snapshot["selected"][1] if chosen else None,
        "search_frames": attempts, "braking_frames": braking, "frames": result["frames"],
        "final_state": result["yield_state"],
        "pedestrian_pair_overlap_frames": result["pedestrian_pair_overlap_frames"],
        "pedestrian_static_overlap_frames": result["pedestrian_obstacle_overlap_frames"]
        + result["pedestrian_boundary_overlap_frames"],
    }
    return row, chosen


def plot_snapshot(case, frame, path):
    diagnostics = frame["passing"]
    selection = diagnostics["trajectory_selection"]
    fig, axis = plt.subplots(figsize=(11, 5.3), layout="constrained")
    fig.suptitle("How the rover compares trajectories", fontsize=19, weight="bold")
    axis.set_title(f"Recorded planning frame at {frame['t']:.2f} s · predicted motion through the next 6 s", fontsize=11)
    for x, y, radius, _ in case["obstacles"]:
        axis.add_patch(Circle((x, y), radius, facecolor="#e8aa73", edgecolor="#813721"))
    for y in (-case["half_width"], case["half_width"]):
        axis.axhline(y, color="#8f969b", linewidth=1)
    for candidate in selection["candidates"]:
        if candidate["target"] != selection["selected"]:
            rejected = candidate["status"] in ("blocked_by_map", "not_reached", "near_track")
            color = "#c46a31" if candidate["status"] == "near_track" else "#a5b0b7"
            if not rejected or candidate["status"] == "near_track":
                axis.plot(*zip(*candidate["path"]), color=color, alpha=.34, linewidth=.9)
            axis.scatter(*candidate["target"], color=color, marker="x" if rejected else ".", alpha=.7, s=22)
    selected = next(row for row in selection["candidates"] if row["target"] == selection["selected"])
    axis.plot(*zip(*selected["path"]), color="#008477", linewidth=2.7, label="Selected rover forecast")
    axis.scatter(*selected["target"], color="#008477", s=150, marker="*", zorder=6)
    for i, (x, y, radius, vx, vy) in enumerate(selection["tracks"]):
        axis.add_patch(Circle((x, y), radius, facecolor="#f9dbe5", edgecolor="#b14b6e"))
        axis.plot((x, x + 6 * vx), (y, y + 6 * vy), color="#b14b6e",
                  linewidth=1.5, linestyle="--", label="Pedestrian forecasts" if i == 0 else None)
        if math.hypot(vx, vy) > 0.02:
            axis.scatter([x + t * vx for t in (0, 2, 4, 6)], [y + t * vy for t in (0, 2, 4, 6)],
                         s=16, color="#b14b6e")
    for t in (0, 2, 4, 6):
        point = selected["path"][2 * t]
        axis.scatter(*point, s=22, color="#008477", zorder=7)
        if not t or math.dist(point, selected["path"][2 * (t - 2)]) > .10:
            axis.annotate(f"+{t}s", point, xytext=(3, 10), textcoords="offset points", color="#00675d", fontsize=9)
    axis.set(aspect="equal", xlabel="x (m)", ylabel="y (m)", ylim=(-1.8, 1.8))
    handles, labels = axis.get_legend_handles_labels()
    handles.append(Line2D([], [], color="#c46a31", alpha=.65))
    labels.append("Rejected by predicted pedestrian gap")
    axis.legend(handles, labels, loc="lower right", frameon=False, fontsize=9)
    axis.spines[["top", "right"]].set_visible(False)
    fig.savefig(path, dpi=165)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--guard-runs", type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    cases = read_json(args.runs / "plan.json")
    paired = {}
    rows = []
    examples = []
    for case in cases:
        fields = {key: value for key, value in case.items() if key not in {"case_id", "trajectory_passing"}}
        start = read_json(args.runs / case["case_id"] / "initial_state.json")
        previous = paired.setdefault(case["demo"], (fields, start))
        if fields != previous[0] or any(abs(a - b) > 1e-8 for key in start for a, b in zip(start[key], previous[1][key])):
            raise ValueError(f"{case['case_id']}: paired inputs or starts differ")
        row, frame = audit(case, args.runs)
        rows.append(row)
        if case["trajectory_passing"] and frame:
            snapshot = frame["passing"]["trajectory_selection"]
            reasons = Counter(candidate["status"] for candidate in snapshot["candidates"])
            examples.append((reasons["near_track"], case, frame))
    if len(cases) != 2 * len(paired):
        raise ValueError("Incomplete pairing")
    guard_cases = []
    if args.guard_runs:
        guard_cases = read_json(args.guard_runs / "plan.json")
        for case in guard_cases:
            row, _ = audit(case, args.guard_runs)
            rows.append(row)
    if examples:
        _, case, frame = max(examples, key=lambda item: item[0])
        plot_snapshot(case, frame, args.output / "trajectory-ranking.png")
        write_json(args.output / "example.json", {"case": case["demo"], "time_s": frame["t"], "decision": frame["passing"]})
    for mode in ("baseline", "trajectory", "visibility-guard"):
        print(mode, dict(Counter(row["outcome"] for row in rows if row["mode"] == mode)))
    with (args.output / "trials.csv").open("w", encoding="utf-8", newline="") as file:
        writer = csv.DictWriter(file, rows[0], lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    with ZipFile(args.output / "traces.zip", "w", compression=ZIP_DEFLATED, compresslevel=5) as archive:
        groups = [(args.runs, cases, Path("."))]
        if args.guard_runs:
            groups.append((args.guard_runs, guard_cases, Path("visibility-guard")))
        for root, group, prefix in groups:
            for name in ("plan.json", "schedule.txt", "freeze.json", "2.xml", "3.xml"):
                archive.write(root / name, prefix / name)
            for case in group:
                for name in ("meta.json", "initial_state.json", "summary.json", "trace.jsonl", "exit_code.txt", "hunav.log"):
                    path = root / case["case_id"] / name
                    archive.write(path, prefix / path.relative_to(root))


if __name__ == "__main__":
    main()
