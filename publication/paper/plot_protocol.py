"""Draw map geometry and factor placement from representative frozen case inputs."""

import argparse
import json
import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Circle, Patch


ROOT = Path(__file__).resolve().parent
NAMES = {"crossing": "Side-opening crossing", "oncoming": "Oncoming pair"}


def draw(axis, case):
    wall = case["half_width"]
    zone = case["slow_zone"]
    axis.axvspan(zone[0], zone[1], color="#098071", alpha=0.16)
    axis.axhline(wall, color="#51606b", lw=1.5)
    axis.axhline(-wall, color="#51606b", lw=1.5)
    for x, y, radius, height in case["obstacles"]:
        axis.add_patch(Circle((x, y), radius, facecolor="#e79a56",
                             edgecolor="#a65c29", lw=1.0, alpha=0.85))
    x, y, yaw = case["start"]
    axis.add_patch(Circle((x, y), case["robot_radius"], facecolor="#375da2", alpha=0.93))
    axis.arrow(x, y, 0.78 * math.cos(yaw), 0.78 * math.sin(yaw),
               width=0.02, color="#375da2", length_includes_head=True)
    gx, gy = case["goal"]
    axis.scatter(gx, gy, marker="*", color="#375da2", s=100, zorder=5)
    for actor in case["actors"]:
        px, py = actor["start"]
        yaw = actor["heading"]
        axis.add_patch(Circle((px, py), actor["radius"], facecolor="#6c4a99", alpha=0.93))
        axis.arrow(px, py, 0.7 * math.cos(yaw), 0.7 * math.sin(yaw),
                   width=0.02, color="#6c4a99", length_includes_head=True)
    bounds = [x, gx, *(person["start"][0] for person in case["actors"])]
    axis.set_xlim(min(bounds) - 0.62, max(bounds) + 0.64)
    axis.set_ylim(-wall - 0.26, wall + 0.26)
    axis.set_aspect("equal")
    axis.set_xlabel("Map x (m)")
    axis.set_title(NAMES[case["family"]], fontsize=11, loc="left", fontweight="bold")
    axis.spines[["top", "right"]].set_visible(False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("plans", type=Path, nargs="+")
    parser.add_argument("--out", type=Path, default=ROOT / "figures")
    args = parser.parse_args()
    cases = {}
    for path in args.plans:
        plan = json.loads(path.read_text(encoding="utf-8-sig"))
        for case in plan:
            if case["block"] == 3 and not case["forecast"] and not case["slowing"]:
                if case["visibility"] == "late":
                    cases[case["family"]] = case
    families = [family for family in NAMES if family in cases]
    if not families:
        raise ValueError("No frozen geometry examples were found")
    fig, grid = plt.subplots(1, len(families), squeeze=False,
                             figsize=(4.8 * len(families), 3.5), layout="constrained")
    for family, axis in zip(families, grid[0]):
        draw(axis, cases[family])
    grid[0, 0].set_ylabel("Map y (m)")
    fig.legend(handles=[
        Line2D([0], [0], marker="o", linestyle="none", color="#375da2", label="Rover start"),
        Line2D([0], [0], marker="*", linestyle="none", color="#375da2", label="Rover goal"),
        Line2D([0], [0], marker="o", linestyle="none", color="#6c4a99", label="Pedestrian start"),
        Patch(facecolor="#e79a56", label="Cylinder footprint"),
        Patch(facecolor="#098071", alpha=0.16, label="Map slowing zone"),
    ], ncols=5 if len(families) > 1 else 3, frameon=False, loc="outside lower center", fontsize=8)
    args.out.mkdir(parents=True, exist_ok=True)
    for extension in ("pdf", "png"):
        fig.savefig(args.out / f"study-layout.{extension}", dpi=240)


if __name__ == "__main__":
    main()
