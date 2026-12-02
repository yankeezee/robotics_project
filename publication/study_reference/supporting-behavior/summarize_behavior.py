"""Reproduce the behavior-specific contrasts and figure from the audited Webots runs."""

import argparse
import json
from pathlib import Path
from statistics import mean

import matplotlib
matplotlib.use("Agg")
from matplotlib import pyplot as plt

CONDITIONS = ("natural", "mid", "late")
FAMILIES = {"diagonal": "Diagonal crossing", "stop_resume": "Stop and resume"}


def describe(data):
    seen = [item for item in data if item is not None]
    return {"n": len(seen), "mean": mean(seen), "min": min(seen), "max": max(seen)} if seen else None


def summarize(results):
    runs_by_family = {name: [r for r in results["runs"] if r["exposure_tier"] == name] for name in FAMILIES}
    complete = {b["seed"]: b for b in results["blocks"] if b["complete"]}
    fields = ("controls_match", "actor_path_matches", "initial_state_matches")
    if any(not all(b[key] for key in fields) for b in complete.values()):
        raise ValueError("A complete block failed the matched-input check")
    summary = {}
    for name, rows in runs_by_family.items():
        ids = sorted({r["seed"] for r in rows})
        blocks = [complete[seed] for seed in ids if seed in complete]
        contrasts = {}
        for condition in CONDITIONS:
            eligible = [r for r in rows if r["reveal_condition"] == condition]
            gains = {b["seed"]: b["predictive_minus_reactive"][condition]["min_pedestrian_clearance_m"] for b in blocks}
            tracks = [r["realized_track_lead_to_center_s"] for r in eligible]
            delta = [gains[b["seed"]] - b["predictive_minus_reactive"]["natural"]["min_pedestrian_clearance_m"]
                     for b in blocks]
            modes = {}
            for mode in ("reactive", "predictive"):
                selected = [r for r in eligible if r["planner"] == mode]
                modes[mode] = {"n": len(selected), "goals": sum(r["outcome"] == "success" for r in selected),
                               "collisions": sum(r["outcome"] == "collision" for r in selected),
                               "margin_pass": sum(r["margin_success"] for r in selected),
                               "min_gap_m": describe([r["min_pedestrian_clearance_m"] for r in selected])}
            contrasts[condition] = {"first_track_lead_to_axis_s": describe(tracks), "modes": modes,
                                    "prediction_gain_m": describe(gains.values()), "gains_by_seed_m": gains,
                                    "change_from_natural_gain_m": describe(delta)}
        summary[name] = {"complete_blocks": len(blocks), "conditions": contrasts}
    return summary


def plot(summary, output):
    plt.rcParams.update({"font.family": "DejaVu Sans", "axes.spines.top": False, "axes.spines.right": False})
    navy, blue, amber = "#18263c", "#145c9e", "#c3671a"
    fig, axes = plt.subplots(1, 2, sharey=True, figsize=(10.7, 4))
    fig.suptitle("Prediction and first observation under two crossing behaviors",
                 x=.07, ha="left", fontsize=15, color=navy, fontweight="bold")
    for i, (name, title) in enumerate(FAMILIES.items()):
        ax = axes[i]
        color = (blue, amber)[i]
        data = summary[name]["conditions"]
        gains = [data[condition]["gains_by_seed_m"] for condition in CONDITIONS]
        for seed in sorted(gains[0]):
            ax.plot(range(3), [row[seed] * 100 for row in gains], "o-", color=color, alpha=.49, ms=5, lw=1.2)
        for x, condition in enumerate(CONDITIONS):
            gain = data[condition]["prediction_gain_m"]
            if gain:
                ax.hlines(gain["mean"] * 100, x - .24, x + .24, color=navy, lw=2.3)
        ax.axhline(0, color="#8a98ab", lw=1, ls="--")
        ax.grid(axis="y", alpha=.17)
        ax.set_axisbelow(True)
        ax.set(title=title, xticks=range(3), xticklabels=["Natural", "Gate at 1.35 s", "Gate at 0.30 s"],
               xlim=(-.48, 2.48))
        ax.title.set_color(navy)
        ax.title.set_fontweight("bold")
    axes[0].set_ylabel("Predictive − reactive minimum clearance (cm)")
    fig.text(.10, .055, "Each line is one matched case; dark bars show the mean. Gates are scheduled relative to the sidewalk axis.",
             color=navy, fontsize=8.5)
    fig.subplots_adjust(left=.10, right=.985, bottom=.22, top=.79, wspace=.23)
    fig.savefig(output, dpi=240)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("audited_results", type=Path)
    parser.add_argument("summary_json", type=Path)
    parser.add_argument("figure", type=Path)
    args = parser.parse_args()
    result = summarize(json.loads(args.audited_results.read_text(encoding="utf-8")))
    args.summary_json.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    plot(result, args.figure)


if __name__ == "__main__":
    main()
