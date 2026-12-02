"""Reproduce the two scripted-cohort panels from the archived run-level tables."""

import csv
from pathlib import Path
from statistics import mean

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt


ROOT = Path(__file__).resolve().parent


def paired_gains(filename, conditions):
    pairs = {}
    with (ROOT / "data" / filename).open(encoding="utf-8-sig", newline="") as stream:
        for row in csv.DictReader(stream):
            key = (row["seed"], *(row[name] for name in conditions))
            if row["invalid_lidar_frames"] != "0":
                raise ValueError(f"Unresolved invalid LiDAR frame in {key}")
            pair = pairs.setdefault(key, {})
            if row["planner"] in pair:
                raise ValueError(f"Duplicate planner result for {key}")
            pair[row["planner"]] = float(row["min_pedestrian_clearance_m"])
    return {
        key: 100 * (scores["predictive"] - scores["reactive"])
        for key, scores in pairs.items()
    }


def plot_pairs(axis, blocks, conditions, labels, color, title):
    xs = range(len(conditions))
    for block in blocks:
        axis.plot(xs, [block[key] for key in conditions], color=color, alpha=0.25, lw=0.95)
        axis.scatter(xs, [block[key] for key in conditions], color=color, alpha=0.40, s=12)
    centers = [mean(block[key] for block in blocks) for key in conditions]
    axis.plot(xs, centers, marker="D", color=color, lw=2.3, markersize=5)
    axis.axhline(0, color="#70808b", lw=0.8, zorder=0)
    axis.set_xticks(xs, labels)
    axis.set_title(title, fontsize=11, loc="left", fontweight="bold", pad=10)
    axis.set_ylabel("Paired minimum-gap gain (cm)")
    axis.grid(axis="y", alpha=0.24)
    axis.spines[["top", "right"]].set_visible(False)
    return centers


def main():
    fixed = paired_gains("fixed-speed-release.csv", ("reveal_condition",))
    physical = paired_gains("physical-visibility.csv", ("exposure_tier", "visibility"))
    fixed_blocks = sorted({seed for seed, _ in fixed})
    physical_tiers = ("longer_nominal_lead", "shorter_nominal_lead")
    physical_blocks = {
        tier: sorted({seed for seed, label, _ in physical if label == tier})
        for tier in physical_tiers
    }
    if len(fixed_blocks) != 8 or any(len(group) != 6 for group in physical_blocks.values()):
        raise ValueError("Unexpected number of complete scenario blocks")

    fig, axes = plt.subplots(1, 2, figsize=(9.0, 3.0), layout="constrained")
    releases = ("natural", "mid", "late")
    fixed_rows = [{key: fixed[seed, key] for key in releases} for seed in fixed_blocks]
    fixed_means = plot_pairs(
        axes[0], fixed_rows, releases, ("Natural", "Moderate delay", "Late"),
        "#00777d", "A  Controlled timing, 0.70 m/s"
    )
    if any(row["natural"] <= row["mid"] for row in fixed_rows):
        raise ValueError("Reported direction of the timing interaction differs from the data")
    for index, value in enumerate(fixed_means):
        axes[0].annotate(f"{value:.2f}", (index, value), xytext=(0, 7),
                         textcoords="offset points", ha="center", fontsize=9)
    axes[0].set_ylim(-0.55, 5.2)

    views = ("open", "occluded")
    axes[1].set_title("B  Physical LiDAR visibility", fontsize=11, loc="left",
                      fontweight="bold", pad=10)
    for tier, name, color in zip(physical_tiers, ("Slower", "Faster"), ("#3565a4", "#ae5916")):
        rows = [{key: physical[seed, tier, key] for key in views}
                for seed in physical_blocks[tier]]
        for row in rows:
            axes[1].plot((0, 1), [row[key] for key in views], color=color, alpha=0.22, lw=0.95)
        averages = [mean(row[key] for row in rows) for key in views]
        axes[1].plot((0, 1), averages, marker="D", color=color, lw=2.3, markersize=5,
                     label=name)
        print(f"{name} open / occluded (cm): {averages!r}")
    axes[1].set_xticks((0, 1), ("Open", "Occluded"))
    axes[1].set_ylabel("Paired minimum-gap gain (cm)")
    axes[1].set_ylim(0, 13)
    axes[1].grid(axis="y", alpha=0.24)
    axes[1].spines[["top", "right"]].set_visible(False)
    axes[1].legend(frameon=False, loc="lower left", title="Crossing speed")
    print(f"Natural / moderate / late (cm): {fixed_means!r}")
    for extension in ("pdf", "png"):
        fig.savefig(ROOT / "figures" / f"scripted-cohorts.{extension}", dpi=240)
    plt.close(fig)

    fig, axis = plt.subplots(figsize=(6.1, 2.8), layout="constrained")
    plot_pairs(
        axis, fixed_rows, releases, ("Natural", "Moderate delay", "Late"),
        "#00777d", "Fixed-speed timing intervention"
    )
    for index, value in enumerate(fixed_means):
        axis.annotate(f"{value:.2f}", (index, value), xytext=(0, 7),
                      textcoords="offset points", ha="center", fontsize=9)
    axis.set_ylim(-0.55, 5.2)
    for extension in ("pdf", "png"):
        fig.savefig(ROOT / "figures" / f"fixed-speed-release.{extension}", dpi=240)


if __name__ == "__main__":
    main()
