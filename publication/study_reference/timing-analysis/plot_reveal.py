"""Plot assigned observation schedules, observed track lead and paired outcomes."""

import argparse
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
from matplotlib import pyplot as plt
from matplotlib.ticker import MaxNLocator

CONDITIONS = ("natural", "mid", "late")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("audit_csv", type=Path)
    parser.add_argument("effects", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    with args.audit_csv.open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    data = json.loads(args.effects.read_text(encoding="utf-8"))["by_condition"]
    steps = range(len(CONDITIONS))
    labels = ["Native\nvisibility"]
    for level in CONDITIONS[1:]:
        leads = {row["assigned_lead_to_center_s"] for row in rows if row["reveal_condition"] == level}
        lead, = leads
        labels.append(f"Release at\n{float(lead):.2f} s lead")
    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 9.5,
                         "axes.spines.top": False, "axes.spines.right": False})
    navy, blue, teal, amber, gray = "#18263c", "#145c9e", "#258174", "#be557e", "#8a98ab"
    fig, axes = plt.subplots(1, 3, figsize=(13.5, 4.65))
    fig.suptitle("Changing first observation at a fixed pedestrian speed",
                 x=.05, y=.96, ha="left", fontsize=17, color=navy, fontweight="bold")
    plt.subplots_adjust(top=.80, bottom=.22, left=.075, right=.985, wspace=.37)

    ax = axes[0]
    for x, level in zip(steps, CONDITIONS):
        prediction = sorted((row for row in rows if row["planner"] == "predictive"
                             and row["reveal_condition"] == level), key=lambda row: int(row["seed"]))
        for i, row in enumerate(prediction):
            position = x + (i - (len(prediction) - 1) / 2) * .039
            track = row["lead_to_center_s"]
            if track:
                ax.scatter(position, float(track), color=blue, s=22, alpha=.92)
        lead = data[level]["by_planner"]["predictive"]["lead_to_center_s"]
        if lead:
            ax.hlines(lead["median"], x - .24, x + .24, color=navy, lw=1.5)
    ax.set(title="A   First supported track", ylabel="Seconds before scripted sidewalk axis",
           xticks=steps, xticklabels=labels, xlim=(-.48, 2.48))

    ax = axes[1]
    for seed in sorted(set().union(*(set(data[level]["paired_results_by_seed"]) for level in CONDITIONS))):
        gains = [data[level]["paired_results_by_seed"].get(seed, {}).get("gap_gain_m") for level in CONDITIONS]
        ax.plot(steps, gains, "o-", color=blue, alpha=.46, ms=4, lw=1)
    ax.axhline(0, color=gray, ls="--", lw=1)
    for x, level in zip(steps, CONDITIONS):
        gain = data[level]["clearance_gain_m"]
        if gain:
            ax.hlines(gain["mean"], x - .25, x + .25, color=navy, lw=2.2)
    ax.set(title="B   Prediction effect on clearance", ylabel="Predictive − reactive (m)", xticks=steps,
           xticklabels=labels, xlim=(-.48, 2.48))
    ax.plot([], [], "o-", color=blue, alpha=.5, label="Matched case")
    ax.plot([], [], "-", color=navy, lw=2.1, label="Mean at that schedule")
    ax.legend(loc="upper left", bbox_to_anchor=(-.05, -.23), frameon=False, fontsize=8)

    ax = axes[2]
    slot = []
    for x, level in zip(steps, CONDITIONS):
        for offset, label, name in ((-.17, "R", "reactive"), (.17, "P", "predictive")):
            cell = data[level]["by_planner"][name]
            loc = x + offset
            slot.append((loc, cell))
            ax.text(loc, -.035, label, transform=ax.get_xaxis_transform(), ha="center",
                    va="top", fontsize=8.5, color=navy)
    bottoms = [0] * len(slot)
    for name, color, get in (
        ("Goal at ≥0.20 m", teal, lambda cell: cell["margin_pass"]),
        ("Goal below 0.20 m", "#edbc68", lambda cell: cell["goals"] - cell["margin_pass"]),
        ("Geometric collision", amber, lambda cell: cell["collisions"]),
        ("Remaining outcomes", gray, lambda cell: cell["valid"] - cell["goals"] - cell["collisions"]),
    ):
        values = [get(cell) for _, cell in slot]
        if any(values):
            ax.bar([loc for loc, _ in slot], values, bottom=bottoms, width=.29, color=color, label=name)
        bottoms = [bottom + value for bottom, value in zip(bottoms, values)]
    ax.set(title="C   Route outcomes", ylabel="Technically valid runs", xticks=steps,
           xticklabels=labels, xlim=(-.51, 2.51))
    ax.tick_params(axis="x", pad=15)
    ax.yaxis.set_major_locator(MaxNLocator(integer=True))
    ax.legend(loc="upper left", bbox_to_anchor=(-.05, -.30), frameon=False, fontsize=8)
    for ax in axes:
        ax.title.set_color(navy)
        ax.title.set_fontweight("bold")
        ax.title.set_fontsize(9.5)
        ax.grid(axis="y", alpha=.17)
        ax.set_axisbelow(True)
    fig.savefig(args.output, dpi=240, bbox_inches="tight")


if __name__ == "__main__":
    main()
