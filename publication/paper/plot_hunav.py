"""Plot all matched HuNavSim forecast and slowing effects by layout."""

import argparse
import json
from pathlib import Path
from statistics import mean

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D


ROOT = Path(__file__).resolve().parent
FAMILY_NAME = {"crossing": "Side-opening crossing", "oncoming": "Oncoming pair"}
CONDITION_NAME = {"early": "Low screen", "late": "Tall screen"}
ARMS = {
    "forecast": ("Forecast effect", "#385994", -0.07),
    "slowing": ("Approach-slowing effect", "#087b6e", 0.07),
}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("summaries", type=Path, nargs="+")
    parser.add_argument("--out", type=Path, default=ROOT / "figures")
    args = parser.parse_args()
    blocks = {}
    for path in args.summaries:
        study = json.loads(path.read_text(encoding="utf-8-sig"))
        for row in study["per_block_contrasts"]:
            if row["endpoint"] != "min_pedestrian_clearance_m":
                continue
            key = row["family"], row["block"]
            if key in blocks:
                raise ValueError(f"Duplicated block in summaries: {key}")
            blocks[key] = row
    families = [family for family in FAMILY_NAME if any(key[0] == family for key in blocks)]
    if not families:
        raise ValueError("No complete HuNavSim blocks in input")
    fig, grid = plt.subplots(1, len(families), squeeze=False, sharey=True,
                             figsize=(4.8 * len(families), 3.2), layout="constrained")
    conditions = ("early", "late")
    for family, axis in zip(families, grid[0]):
        samples = [row for key, row in sorted(blocks.items()) if key[0] == family]
        for arm, (_, color, offset) in ARMS.items():
            xs = [i + offset for i in range(len(conditions))]
            pair_values = [
                [100 * row[f"{arm}_gain_{condition}"] for condition in conditions]
                for row in samples
            ]
            for values in pair_values:
                axis.plot(xs, values, color=color, alpha=0.25, lw=0.9, marker="o", ms=2.7)
            axis.plot(xs, [mean(value) for value in zip(*pair_values)], marker="D", color=color,
                      lw=2.2, ms=5)
        axis.axhline(0, color="#928d87", lw=0.8, zorder=0)
        axis.set_xticks(range(len(conditions)), [CONDITION_NAME[c] for c in conditions])
        axis.set_title(f"{FAMILY_NAME[family]} ({len(samples)} blocks)", fontsize=11, loc="left",
                       fontweight="bold", pad=10)
        axis.grid(axis="y", alpha=0.22)
        axis.spines[["top", "right"]].set_visible(False)
    grid[0, 0].set_ylabel("Paired minimum-gap gain (cm)")
    fig.legend(
        handles=[Line2D([0], [0], color=color, lw=2, marker="D", label=label)
                 for label, color, _ in ARMS.values()],
        frameon=False, loc="outside lower center", ncols=2, fontsize=9,
    )
    args.out.mkdir(parents=True, exist_ok=True)
    for extension in ("pdf", "png"):
        fig.savefig(args.out / f"hunavsim-forecast-gain.{extension}", dpi=240)


if __name__ == "__main__":
    main()
