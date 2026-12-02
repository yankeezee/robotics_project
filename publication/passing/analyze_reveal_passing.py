"""Audit a controlled-release rerun and distinguish target selection from completion."""

import argparse
from collections import Counter
import csv
import json
import math
from pathlib import Path
from statistics import median
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle


sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "study_reference/timing-analysis"))
from audit_reveal import frames, inspect


LEVELS = ("natural", "mid", "late")


def audit(root, attempt):
    row = inspect(root, attempt)
    directory, = (root / attempt["path"]).glob("00_*")
    initial_search = initiated = arrived = None
    with (directory / "trajectory.csv").open(newline="", encoding="utf-8") as file:
        for item, status in zip(csv.DictReader(file), frames(directory / "planner_diagnostics.jsonl"), strict=True):
            passing = status["trajectory_passing"]
            if initial_search is None and passing.get("target_search"):
                initial_search = status["time_s"]
            if initiated is None and passing["target"]:
                initiated = status["time_s"]
            if arrived is None and passing["state"] in {"checking_passage", "rejoining"}:
                arrived = status["time_s"]
    point = passing["target"]
    remaining = math.dist(point, (float(item["x_m"]), float(item["y_m"]))) if point else None
    return {**row, "first_side_search_s": initial_search, "side_selected_s": initiated,
            "side_reached_s": arrived, "terminal_state": passing["state"], "terminal_target_distance_m": remaining}


def plot(root, attempts, output):
    seed = min(case["seed"] for case in attempts)
    rows = {case["reveal_condition"]: case for case in attempts if case["seed"] == seed}
    figure, axes = plt.subplots(1, 3, figsize=(12, 4), layout="constrained", sharex=True, sharey=True)
    for axis, level, title in zip(axes, LEVELS, ("Native returns", "Moderate delay", "Latest release")):
        folder, = (root / rows[level]["path"]).glob("00_*")
        notes = list(frames(folder / "planner_diagnostics.jsonl"))
        with (folder / "trajectory.csv").open(newline="", encoding="utf-8") as file:
            path = list(csv.DictReader(file))
        truth = list(frames(folder / "ground_truth.jsonl"))
        actor = [frame["pedestrians"][0] for frame in truth]
        x = [float(frame["x_m"]) for frame in path]
        y = [float(frame["y_m"]) for frame in path]
        axis.plot([point["x"] for point in actor], [point["y"] for point in actor], "--",
                  color="#b14b6e", linewidth=1.6, label="Pedestrian")
        axis.plot(x, y, color="#008477", linewidth=2.4, label="Rover")
        axis.scatter(x[-1], y[-1], color="#008477", s=32, marker="s", label="Rover at termination", zorder=5)
        target = notes[-1]["trajectory_passing"]["target"]
        if target:
            axis.scatter(*target, color="#ce8b35", s=135, marker="*", label="Committed target", zorder=7)
        for obstacle in truth[0]["obstacles"]:
            axis.add_patch(Circle((obstacle["x"], obstacle["y"]), obstacle["radius"],
                                  facecolor="#e8aa73", edgecolor="#976139"))
        axis.axhline(1.6, color="#bac6cc")
        axis.axhline(-1.6, color="#bac6cc")
        axis.set(title=title + "\n" + rows[level]["summary"]["outcome"].capitalize(),
                 xlabel="x (m)", xlim=(-3.23, 1.24), ylim=(-1.8, 1.8), aspect="equal")
        axis.spines[["top", "right"]].set_visible(False)
    axes[0].set_ylabel("y (m)")
    axes[0].legend(loc="upper left", fontsize=7.5, frameon=False)
    figure.savefig(output, dpi=175)
    plt.close(figure)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    attempts = json.loads((args.runs / "attempts.json").read_text(encoding="utf-8"))
    if len(attempts) != 24 or len({(t["seed"], t["reveal_condition"]) for t in attempts}) != 24:
        raise ValueError("Expected 8 matched blocks under each of three release conditions")
    rows = [audit(args.runs, attempt) for attempt in attempts]
    if any(row["pre_release_near_actor_track_frames"] for row in rows):
        raise ValueError("Actor track leaked before the scheduled release")
    counts = {}
    for level in LEVELS:
        group = [row for row in rows if row["reveal_condition"] == level]
        leads = [row["lead_to_center_s"] for row in group if row["lead_to_center_s"] is not None]
        counts[level] = {
            "runs": len(group),
            "outcomes": dict(Counter(row["outcome"] for row in group)),
            "targets_selected": sum(row["side_selected_s"] is not None for row in group),
            "targets_reached": sum(row["side_reached_s"] is not None for row in group),
            "median_clearance_m": median(row["minimum_gap_m"] for row in group),
            "median_track_lead_s": median(leads),
            "lead_range_s": [min(leads), max(leads)],
            "terminal_states": dict(Counter(row["terminal_state"] for row in group)),
        }
    args.output.mkdir(parents=True, exist_ok=True)
    with (args.output / "trials.csv").open("w", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, rows[0], lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    output = {"trials": len(rows), "scan_frames": sum(row["frames"] for row in rows),
              "removed_returns": sum(row["suppressed_returns"] for row in rows), "conditions": counts}
    text = json.dumps(output, indent=2)
    (args.output / "summary.json").write_text(text + "\n", encoding="utf-8", newline="\n")
    plot(args.runs, attempts, args.output / "trajectories.png")
    print(text)


if __name__ == "__main__":
    main()
