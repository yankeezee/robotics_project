"""Reproduce the cohort timing, clearance and endpoint figure from audited tables."""

import argparse
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
from matplotlib import pyplot as plt
from matplotlib.ticker import MaxNLocator


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("effects", type=Path)
    parser.add_argument("timing", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    analysis = json.loads(args.effects.read_text(encoding="utf-8"))
    effects = analysis["overall"]
    with args.timing.open(newline="", encoding="utf-8") as stream:
        timing = {row["seed"]: row for row in csv.DictReader(stream)
                  if (row["visibility"], row["planner"]) == ("occluded", "predictive")}
    contrast = effects["contrasts"]
    open_gap = contrast["open_prediction_effect"]["clearance_block_values_m"]
    hidden_gap = contrast["occluded_prediction_effect"]["clearance_block_values_m"]
    seeds = sorted(timing, key=int)
    if not seeds:
        parser.error("No valid occluded predictive trials for the timing panel")

    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 9,
                         "axes.spines.top": False, "axes.spines.right": False})
    fig, axes = plt.subplots(1, 3, figsize=(13.2, 4.8), gridspec_kw={"width_ratios": [1.4, 1, 1.2]})
    navy, blue, amber, gray = "#18263c", "#145c9e", "#c3671a", "#8a98ab"
    fig.suptitle("Crossing under occlusion • paired simulator outcomes", x=.055, y=.98,
                 ha="left", fontsize=16, color=navy, fontweight="bold")
    plt.subplots_adjust(top=.80, bottom=.24, left=.08, right=.985, wspace=.44)

    ax = axes[0]
    for i, seed in enumerate(seeds):
        trial = timing[seed]
        center = float(trial["nominal_crossing_center_s"])
        start = float(trial["motion_start_s"]) - center
        track_text = trial["first_current_track_s"]
        if track_text:
            track = float(track_text) - center
            ax.hlines(i, min(start, track), max(start, track), color=gray, lw=1.1)
            ax.scatter(track, i, c=blue, s=22, zorder=3)
        ax.scatter(start, i, marker="|", c=navy, s=56, zorder=4)
        forecast_text = trial["first_nonzero_forecast_after_motion_s"]
        if forecast_text:
            ax.scatter(float(forecast_text) - center, i + .17, marker="D", c=amber, s=11, zorder=4)
        closest = float(trial["closest_observed_gap_s"]) - center
        ax.scatter(closest, i, marker="^", facecolors="none", edgecolors=navy, s=24, zorder=4)
    ax.axvline(0, color=gray, ls="--", lw=1)
    ax.set(title="A   When a hidden pedestrian is tracked", xlabel="Time relative to scripted crossing center (s)",
           yticks=range(len(seeds)), yticklabels=seeds)
    ax.invert_yaxis()
    ax.scatter([], [], marker="|", c=navy, label="Pedestrian starts")
    ax.scatter([], [], c=blue, label="First observed track")
    ax.scatter([], [], marker="D", c=amber, label="First forecast >0.05 m/s")
    ax.scatter([], [], marker="^", facecolors="none", edgecolors=navy, label="Closest observed gap")
    ax.legend(loc="upper left", bbox_to_anchor=(-.06, -.19), frameon=False, fontsize=8)

    ax = axes[1]
    shared = set(open_gap) & set(hidden_gap)
    colors_by_seed = {}
    for (name, group), color in zip(analysis["assigned_subgroups"].items(), (blue, amber)):
        group_seeds = group["contrasts"]["open_prediction_effect"]["clearance_block_values_m"]
        colors_by_seed.update(dict.fromkeys(group_seeds, color))
        label = "Slower band" if name == "longer_nominal_lead" else "Faster band"
        ax.plot([], [], "o-", color=color, label=label, ms=4, lw=1.5)
    for seed in sorted(shared):
        values = [open_gap[seed], hidden_gap[seed]]
        ax.plot([0, 1], values, "o-", color=colors_by_seed.get(seed, blue), alpha=.60, ms=4, lw=1)
    ax.axhline(0, color=gray, ls="--", lw=1)
    ax.set(title="B   Prediction effect on clearance", ylabel="Predictive − reactive (m)", xticks=[0, 1],
           xticklabels=["Open", "Occluded"], xlim=(-.28, 1.28))
    if colors_by_seed:
        ax.legend(loc="upper left", bbox_to_anchor=(-.05, -.18), frameon=False, fontsize=8)

    ax = axes[2]
    names = ["Open\nReactive", "Open\nPredictive", "Occluded\nReactive", "Occluded\nPredictive"]
    ordered = list(effects["cells"].values())
    stacks = (
        ("Goal with study margin", "#258174", [r["margin_success"] for r in ordered]),
        ("Goal below study margin", "#edbc68", [r["goals"] - r["margin_success"] for r in ordered]),
        ("Geometric collision", "#ad4873", [r["collisions"] for r in ordered]),
        ("Other outcomes", "#a9b5c3", [r["eligible"] - r["goals"] - r["collisions"] for r in ordered]),
    )
    bottom = [0] * len(ordered)
    for label, color, values in stacks:
        if any(values):
            ax.bar(names, values, bottom=bottom, color=color, label=label, width=.66)
        bottom = [a + b for a, b in zip(bottom, values)]
    ax.set(title="C   Route outcomes", ylabel="Technically valid runs")
    ax.yaxis.set_major_locator(MaxNLocator(integer=True))
    ax.legend(loc="upper left", bbox_to_anchor=(-.08, -.18), frameon=False, fontsize=8)
    for ax in axes:
        ax.title.set_color(navy)
        ax.title.set_fontweight("bold")
        ax.title.set_fontsize(9.5)
        ax.grid(axis="y", alpha=.15)
        ax.set_axisbelow(True)
    fig.savefig(args.output, dpi=240, bbox_inches="tight")


if __name__ == "__main__":
    main()
