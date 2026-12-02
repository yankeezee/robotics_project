"""Verify and draw candidate choices directly from instrumented Webots traces."""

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
from matplotlib.lines import Line2D
from matplotlib.patches import Circle
from PIL import Image, ImageDraw

from pack_replay import normal_hunav, replay_frames
from render_media import bounds, draw_map, font, PALETTE

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "study_reference"))
from verify_hunav_runs import read_json, swept_distance, verify_trial


NAMES = {
    "reference": "Reference corridor",
    "mirrored": "Mirrored corridor",
    "shifted-bollard": "Bollard shifted 16 cm",
    "upstream-bollard": "Bollard shifted 71 cm",
}
COLORS = {"blocked_by_map": "#8f969b", "near_track": "#d77523", "feasible": "#468bb8", "selected": "#008477"}


def audit_choice(case, choice):
    x, y, _ = choice["pose"]
    rows = choice["candidates"]
    if len(rows) != 18 or len({tuple(row["target"]) for row in rows}) != 18:
        raise ValueError(f"{case['case_id']}: expected eighteen distinct candidates")
    for row in rows:
        tx, ty = row["target"]
        gap = min(swept_distance((x - ox, y - oy), (tx - ox, ty - oy)) - radius
                  for ox, oy, radius, _ in case["obstacles"])
        if not math.isclose(gap, row["map_gap_m"], abs_tol=1e-10):
            raise ValueError(f"{case['case_id']}: map gap disagrees with logged value")
        status = "blocked_by_map"
        if gap >= choice["map_required_m"]:
            projected = min(math.hypot(tx - px - vx * t, ty - py - vy * t) - radius
                            for px, py, radius, vx, vy in choice["tracks"] for t in (0, 1, 2, 3))
            if not math.isclose(projected, row["track_gap_m"], abs_tol=1e-10):
                raise ValueError(f"{case['case_id']}: pedestrian forecast gap disagrees")
            status = "near_track" if projected < choice["track_required_m"] else "feasible"
            if status == "feasible":
                score = row["advance_m"] + 0.4 * min(projected, 2)
                if not math.isclose(score, row["score"], abs_tol=1e-10):
                    raise ValueError(f"{case['case_id']}: ranking disagrees")
        if status != row["status"]:
            raise ValueError(f"{case['case_id']}: classification disagrees")
    feasible = [row for row in rows if row["score"] is not None]
    chosen = max(feasible, key=lambda row: row["score"])
    if chosen["target"] != choice["selected"]:
        raise ValueError(f"{case['case_id']}: selected point does not maximize the logged score")
    return chosen


def panel(ax, case, frame, selected, title):
    choice = frame["passing"]["candidate_selection"]
    ax.set_facecolor("#f6f9fb")
    x, y, _ = choice["pose"]
    ax.axhline(case["half_width"], color="#9babb4", linewidth=1)
    ax.axhline(-case["half_width"], color="#9babb4", linewidth=1)
    for ox, oy, radius, _ in case["obstacles"]:
        ax.add_patch(Circle((ox, oy), radius, facecolor="#e8aa73", edgecolor="#813721", zorder=3))
    for px, py, radius, vx, vy in choice["tracks"]:
        ax.add_patch(Circle((px, py), radius, facecolor="#f9dbe5", edgecolor="#b14b6e", zorder=4))
        if math.hypot(vx, vy) > 0.03:
            ax.annotate("", (px + 3 * vx, py + 3 * vy), (px, py),
                        arrowprops={"arrowstyle": "->", "color": "#b14b6e", "linestyle": ":"})
    for i, item in enumerate(choice["candidates"]):
        tx, ty = item["target"]
        ax.plot(tx, ty, marker="x" if item["status"] == "blocked_by_map" else "o",
                color=COLORS[item["status"]], markersize=5, zorder=5)
        if item["score"] is not None and item != selected:
            ax.annotate(f'{item["score"]:.2f}', (tx, ty), textcoords="offset points",
                        xytext=(0, (9 + i % 2 * 8) * (1 if ty > 0 else -1)),
                        ha="center", va="center", color="#28516a",
                        fontsize=7.6, zorder=8)
    tx, ty = selected["target"]
    ax.plot([x, tx], [y, ty], color=COLORS["selected"], linewidth=2.2, zorder=4)
    ax.add_patch(Circle((x, y), case["robot_radius"], facecolor="#d3f0e9", edgecolor="#008477", zorder=5))
    ax.annotate("Rover", (x, y), ha="center", va="center", fontsize=8, zorder=8)
    ax.scatter(tx, ty, marker="*", s=190, color="#008477", edgecolor="white", linewidth=.8, zorder=8)
    ax.annotate(f'Winner {selected["score"]:.2f}', (tx, ty), textcoords="offset points",
                xytext=(0, -17 if ty > 0 else 17), ha="center", fontsize=8, weight="bold", color="#006457",
                bbox={"facecolor": "#f6f9fb", "edgecolor": "none", "pad": 1})
    ax.set(title=title, xlim=(-2.95, 2.15), ylim=(-1.76, 1.76), aspect="equal",
           xlabel="x (m) · direction of travel →", ylabel="y (m)")
    ax.spines[["top", "right"]].set_visible(False)


def clip(run, choice, target, title, output):
    box = bounds([run])
    rect = (15, 58, 705, 344)
    left, top, right, bottom = rect
    x0, y0, x1, y1 = box
    scale = min((right - left - 32) / (x1 - x0), (bottom - top - 48) / (y1 - y0))

    def xy(x, y):
        return (left + right) / 2 + scale * (x - (x0 + x1) / 2), (top + bottom) / 2 - scale * (y - (y0 + y1) / 2)

    images = []
    for i in range(math.ceil(run["elapsed_s"] * 4) + 1):
        time = min(run["elapsed_s"], i / 4)
        image = Image.new("RGB", (720, 395), PALETTE["background"])
        draw = ImageDraw.Draw(image)
        draw.text((16, 8), title, font=font(22, True), fill=PALETTE["ink"])
        x, y = target
        draw.text((17, 35), f"Selected ({x:+.2f}, {y:+.2f}) m  •  simulated t = {time:.2f} s",
                  font=font(14), fill=PALETTE["muted"])
        frame = draw_map(draw, rect, run, box, time)
        # Show exactly the logged candidates while the rover starts the maneuver.
        if i < 10:
            for candidate in choice["candidates"]:
                px, py = xy(*candidate["target"])
                color = {"blocked_by_map": "#c1cbd2", "near_track": "#ffba75",
                         "feasible": "#8aceff"}[candidate["status"]]
                if candidate["status"] == "blocked_by_map":
                    draw.line((px-3, py-3, px+3, py+3), fill=color, width=2)
                    draw.line((px-3, py+3, px+3, py-3), fill=color, width=2)
                else:
                    draw.ellipse((px-3, py-3, px+3, py+3), fill=color)
        px, py = xy(x, y)
        draw.line((px-7, py, px+7, py), fill="#f3fac6", width=3)
        draw.line((px, py-7, px, py+7), fill="#f3fac6", width=3)
        state = (run["outcome"] if time >= run["elapsed_s"] else frame["yield_state"]).replace("_", " ")
        draw.text((17, 357), f"{state.capitalize()}  •  current boundary gap {frame['gap']:+.2f} m",
                  font=font(17), fill=PALETTE["ink"])
        images.append(image)
    palette = images[0].quantize(colors=80)
    encoded = [im.quantize(palette=palette, dither=Image.Dither.NONE) for im in images]
    durations = [100] * len(encoded)
    durations[0], durations[-1] = 900, 1400
    encoded[0].save(output, save_all=True, append_images=encoded[1:], duration=durations, loop=0, optimize=True)
    images[-1].save(output.with_suffix(".png"), optimize=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path)
    parser.add_argument("results", type=Path)
    parser.add_argument("assets", type=Path)
    args = parser.parse_args()
    args.results.mkdir(parents=True, exist_ok=True)
    args.assets.mkdir(parents=True, exist_ok=True)
    figure, axes = plt.subplots(2, 2, figsize=(12.8, 10.1))
    results = []
    all_candidates = []
    items = read_json(args.runs / "plan.json")
    if [case["demo"] for case in items] != list(NAMES):
        raise ValueError("Unexpected candidate demo set")
    for case, axis in zip(items, axes.flat):
        folder = args.runs / case["case_id"]
        if (folder / "exit_code.txt").read_text().strip() != "0":
            raise ValueError(f"{folder.name}: Webots process failed")
        outcome = verify_trial(case, args.runs)
        if outcome["invalid_lidar_frames"] or not outcome["hunav_calls"]:
            raise ValueError(f"{folder.name}: invalid lidar or empty HuNavSim integration")
        with (folder / "trace.jsonl").open(encoding="utf-8") as file:
            trace = (json.loads(row) for row in file)
            frame = next(row for row in trace if row["yield_state"] == "moving_aside" and
                         row.get("passing", {}).get("candidate_selection", {}).get("selected"))
        choice = frame["passing"]["candidate_selection"]
        selected = audit_choice(case, choice)
        if selected["target"] != frame["waypoint"]:
            raise ValueError(f"{folder.name}: selected target differs from the active waypoint")
        title = NAMES[case["demo"]]
        panel(axis, case, frame, selected, f"{title} · t = {frame['t']:.2f} s")
        details = normal_hunav(folder, case, outcome)
        run = replay_frames(args.runs, details)
        clip(run, choice, selected["target"], title, args.assets / f"{case['demo']}.gif")
        counts = Counter(row["status"] for row in choice["candidates"])
        results.append({"case": case["demo"], "title": title, "time_s": frame["t"], "selected": selected,
                        "counts": dict(counts), "outcome": outcome["outcome"], "elapsed_s": outcome["elapsed_s"],
                        "minimum_clearance_m": outcome["min_pedestrian_clearance_m"]})
        for row in choice["candidates"]:
            tx, ty = row["target"]
            all_candidates.append({"case": case["demo"], "time_s": frame["t"], "x_m": tx, "y_m": ty,
                                   "selected": row is selected, **{k: v for k, v in row.items() if k != "target"}})
    figure.subplots_adjust(left=.085, right=.985, bottom=.09, top=.885, wspace=.23, hspace=.36)
    figure.suptitle("How the rover ranks eighteen lateral targets", fontsize=21, weight="bold", y=.98)
    figure.text(.5, .932, "Recorded decision frames. Numbers are scores of candidates that passed both filters.",
                ha="center", fontsize=12)
    handles = [Line2D([], [], marker=marker, markersize=8, linestyle="none", color=color, label=label)
               for marker, color, label in (("x", COLORS["blocked_by_map"], "Map rejects approach"),
                                            ("o", COLORS["near_track"], "Forecast rejects endpoint"),
                                            ("o", COLORS["feasible"], "Feasible candidate"),
                                            ("*", COLORS["selected"], "Selected"),
                                            ("o", "#b14b6e", "Lidar track"),
                                            ("s", "#d49767", "Mapped obstacle"))]
    figure.legend(handles=handles, loc="lower center", ncols=6, frameon=False, bbox_to_anchor=(.5, .013))
    figure.savefig(args.assets / "candidate-selection.png", dpi=170)
    figure.savefig(args.results / "candidate-selection.pdf")
    plt.close(figure)
    with (args.results / "candidate-scores.csv").open("w", encoding="utf-8", newline="") as file:
        writer = csv.DictWriter(file, all_candidates[0], lineterminator="\n")
        writer.writeheader()
        writer.writerows(all_candidates)
    (args.results / "summary.json").write_text(json.dumps(results, indent=2) + "\n", encoding="utf-8", newline="\n")
    with ZipFile(args.results / "traces.zip", "w", compression=ZIP_DEFLATED) as archive:
        for name in ("plan.json", "schedule.txt", "freeze.json", "2.xml", "3.xml"):
            archive.write(args.runs / name, name)
        for case in items:
            for name in ("meta.json", "summary.json", "trace.jsonl", "initial_state.json", "hunav.log", "exit_code.txt"):
                path = args.runs / case["case_id"] / name
                archive.write(path, path.relative_to(args.runs))


if __name__ == "__main__":
    main()
