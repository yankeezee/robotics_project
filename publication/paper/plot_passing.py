"""Rebuild publication figures from audited HuNavSim trials and recorded paths."""

import argparse
from collections import Counter
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, FancyBboxPatch


MODES = ("broad-full", "conflict-full", "broad-local", "conflict-local")
MODE_NAMES = ("Broad trigger\nWhole-path release", "Conflict trigger\nWhole-path release",
              "Broad trigger\nLocal release", "Conflict trigger\nLocal release")
COLORS = {"success": "#008477", "pedestrian_collision": "#be4657",
          "obstacle_collision": "#952e52", "timeout": "#7f8eab"}


def save(fig, destination, name):
    fig.savefig(destination / f"{name}.pdf", bbox_inches="tight")
    fig.savefig(destination / f"{name}.png", dpi=180, bbox_inches="tight")
    plt.close(fig)


def diagram(destination):
    figure, axis = plt.subplots(figsize=(11.2, 4))
    axis.set(xlim=(0, 12), ylim=(0, 4.1))
    axis.axis("off")

    def card(x, y, width, header, detail, color):
        axis.add_patch(FancyBboxPatch((x, y), width, 1.04, boxstyle="round,pad=0.1",
                                      facecolor=color, edgecolor="#38505a", linewidth=1))
        axis.text(x + .17, y + .69, header, fontsize=11, weight="bold", color="#16333e")
        axis.text(x + .17, y + .21, detail, fontsize=9, color="#24404b", linespacing=1.35)

    def arrow(a, b):
        axis.annotate("", xy=b, xytext=a, arrowprops={"arrowstyle": "->", "color": "#375965", "lw": 1.3})

    card(.15, 2.45, 2.5, "1  Observe", "Valid lidar + odometry\nForm and update tracks", "#eef4f7")
    card(3.05, 2.45, 2.5, "2  Compare motion", "At matching future times\nDrive and brake, 3 s", "#e4f2f1")
    card(6.05, 2.45, 2.5, "3  Select an action", "Continue, brake, or\nchoose a lateral target", "#e4f2f1")
    card(9.05, 2.45, 2.6, "4  Rejoin after yielding", "Check the near-term\nroute from the turnout", "#e4f2f1")
    for x1, x2 in ((2.78, 2.94), (5.68, 5.94), (8.68, 8.94)):
        arrow((x1, 2.95), (x2, 2.95))
    card(.15, .55, 5.4, "Before the first track", "There is no pedestrian motion to project.\nA map-based speed cap can act while sight is blocked.", "#fff1dc")
    card(6.05, .55, 5.6, "After the first track", "A feasible escape still needs time and free space.\nA safe hold must also allow progress once the conflict passes.", "#fff1dc")
    arrow((1.5, 2.28), (1.5, 1.74))
    arrow((10.4, 2.28), (10.4, 1.74))
    save(figure, destination, "passing-decision")


def outcomes(rows, destination):
    figure, axes = plt.subplots(1, 2, figsize=(11.2, 4.4), sharey=False, layout="constrained")
    groups = ([row for row in rows if row["profile"] != "moving-away"],
              [row for row in rows if row["profile"] == "moving-away"])
    for axis, group, title in zip(axes, groups, ("Oncoming and perturbed pairs", "Moving-away controls")):
        counts = [Counter(row["outcome"] for row in group if row["mode"] == mode) for mode in MODES]
        side_choices = [sum(bool(row["first_moving_aside_s"]) for row in group if row["mode"] == mode)
                        for mode in MODES]
        left = [0] * len(MODES)
        for outcome, label in (("success", "Goal"), ("timeout", "Timeout"),
                               ("pedestrian_collision", "Pedestrian overlap"), ("obstacle_collision", "Obstacle overlap")):
            length = [count[outcome] for count in counts]
            if not any(length):
                continue
            bars = axis.barh(range(len(MODES)), length, left=left, color=COLORS[outcome], label=label)
            for bar, count in zip(bars, length):
                if count:
                    axis.text(bar.get_x() + bar.get_width() / 2, bar.get_y() + bar.get_height() / 2, count,
                              ha="center", va="center", color="white", fontsize=10, weight="bold")
            left = [x + width for x, width in zip(left, length)]
        for i, count in enumerate(side_choices):
            axis.text(len(group) / 4 * 1.03, i, f"{count} side", va="center", color="#16333e", fontsize=9)
        axis.set(yticks=range(len(MODES)), yticklabels=MODE_NAMES, title=title,
                 xlim=(0, len(group) / 4 * 1.26), xlabel="Number of trials")
        axis.invert_yaxis()
        axis.legend(loc="upper center", bbox_to_anchor=(.5, -.18), ncols=2, frameon=False, fontsize=8)
        axis.spines[["top", "right", "left"]].set_visible(False)
    save(figure, destination, "passing-outcomes")


def load_case(root, profile, block, visibility, mode):
    slug = f"{profile}-{block:02d}-{visibility}-{mode}"
    folder = root / profile / slug
    meta = json.loads((folder / "meta.json").read_text(encoding="utf-8"))
    summary = json.loads((folder / "summary.json").read_text(encoding="utf-8"))
    with (folder / "trace.jsonl").open(encoding="utf-8") as file:
        frames = [json.loads(line) for line in file]
    return meta, summary, frames


def example(root, destination):
    profile, block, visibility = "independent", 0, "early"
    figure, axes = plt.subplots(2, 2, figsize=(11.2, 6), layout="constrained",
                               gridspec_kw={"height_ratios": [1.05, .8]})
    for i, mode in enumerate(("broad-full", "broad-local")):
        meta, summary, frames = load_case(root, profile, block, visibility, mode)
        axis = axes[0, i]
        for x, y, r, _ in meta["obstacles"]:
            axis.add_patch(Circle((x, y), r, facecolor="#e8aa73", edgecolor="#813721"))
        for index in range(len(meta["actors"])):
            path = [frame["pedestrians"][index][1:3] for frame in frames]
            axis.plot(*zip(*path), color="#b85271", alpha=.8, linestyle="--", label="Pedestrians" if index == 0 else None)
            axis.scatter(*path[-1], color="#b85271", s=18, zorder=5)
        route = [meta["start"][:2], *summary["route"]]
        axis.plot(*zip(*route), color="#8396a0", linestyle=":", label="Nominal route")
        robot = [f["robot"][:2] for f in frames]
        axis.plot(*zip(*robot), color="#008477", linewidth=2.7, label="Rover")
        axis.scatter(*robot[-1], color="#008477", s=35, zorder=6)
        axis.scatter(*meta["goal"], marker="*", color="#153c4c", s=125, label="Goal", zorder=6)
        axis.axhline(1.6, color="#c6d1da", linewidth=.8)
        axis.axhline(-1.6, color="#c6d1da", linewidth=.8)
        axis.set(xlim=(-4.4, 3.9), ylim=(-1.8, 1.8), xlabel="x (m)", ylabel="y (m)", aspect="equal",
                 title=f"{'Whole-path check' if i == 0 else 'Local check'} | {summary['outcome'].replace('_', ' ')}")
        axis.legend(loc="lower center", ncols=4, fontsize=7, frameon=False)
        axis = axes[1, i]
        axis.plot([frame["t"] for frame in frames], [frame["gap"] for frame in frames], color="#008477")
        axis.axhline(.2, color="#7f8eab", linestyle="--", label="0.20 m study margin")
        for state, color, label in (("checking_passage", "#f0bf74", "Holding"),
                                    ("rejoining", "#a9dfd4", "Rejoining")):
            times = [frame["t"] for frame in frames if frame["yield_state"] == state]
            if times:
                axis.axvspan(min(times), max(times), color=color, alpha=.5, label=label)
        axis.set(xlim=(0, 35.1), ylim=(0, 1.5), xlabel="Elapsed time (s)", ylabel="Boundary gap (m)")
        axis.legend(loc="upper right", fontsize=8, frameon=False)
    save(figure, destination, "passing-example")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path)
    parser.add_argument("trials", type=Path)
    parser.add_argument("destination", type=Path)
    args = parser.parse_args()
    with args.trials.open(encoding="utf-8", newline="") as file:
        rows = list(csv.DictReader(file))
    args.destination.mkdir(parents=True, exist_ok=True)
    diagram(args.destination)
    outcomes(rows, args.destination)
    example(args.runs, args.destination)


if __name__ == "__main__":
    main()
