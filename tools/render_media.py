"""Render English presentation media from the same measured frames used by the site."""

import argparse
import bisect
import json
import math
import shutil
import subprocess
from functools import lru_cache
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from PIL import Image, ImageDraw, ImageFont


SITE = Path(__file__).resolve().parents[1]
ASSETS = SITE / "assets"
PALETTE = {
    "background": "#0d2330", "map": "#142f3e", "grid": "#254653", "ink": "#e8f4f8",
    "muted": "#a9c2cf", "robot": "#7ef0c8", "truth": "#ff95ae", "track": "#ffba75",
    "route": "#a6c1d5", "obstacle": "#627e8f",
}
FPS = 12


@lru_cache(maxsize=None)
def font(size, bold=False):
    family = "segoeuib.ttf" if bold else "segoeui.ttf"
    local = Path("C:/Windows/Fonts") / family
    fallback = "DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf"
    return ImageFont.truetype(str(local) if local.is_file() else fallback, size)


def title(value):
    return str(value).replace("_", " ").replace("-", " ").capitalize()


def measure_at(run, time):
    frames = run["frames"]
    times = [frame["t"] for frame in frames]
    return max(0, bisect.bisect_right(times, time + 1e-8) - 1)


def bounds(runs):
    points = []
    for run in runs:
        points.extend((run["start"][:2], run["goal"][:2]))
        for x, y, radius, *rest in run["obstacles"]:
            points.extend(([x - radius, y - radius], [x + radius, y + radius]))
        for frame in run["frames"]:
            x, y, _ = frame["robot"]
            points.append([x, y])
            points.extend(person[1:3] for person in frame["pedestrians"])
    return min(p[0] for p in points) - .45, min(p[1] for p in points) - .45, \
        max(p[0] for p in points) + .45, max(p[1] for p in points) + .45


def dashed(draw, points, color, width, dash=9):
    for i, (start, end) in enumerate(zip(points, points[1:])):
        x0, y0 = start
        x1, y1 = end
        dist = math.hypot(x1 - x0, y1 - y0)
        if dist <= dash:
            if i % 2 == 0:
                draw.line([start, end], fill=color, width=width)
            continue
        for segment in range(0, int(dist) + 1, dash * 2):
            ds = segment / dist
            de = min(1.0, (segment + dash) / dist)
            draw.line([(x0 + ds * (x1 - x0), y0 + ds * (y1 - y0)),
                       (x0 + de * (x1 - x0), y0 + de * (y1 - y0))], fill=color, width=width)


def disc(draw, xy, r, fill, outline, weight=2):
    x, y = xy
    draw.ellipse([x - r, y - r, x + r, y + r], fill=fill, outline=outline, width=weight)


def draw_map(draw, rectangle, run, bbox, t):
    left, top, right, bottom = rectangle
    x0, y0, x1, y1 = bbox
    scale = min((right - left - 32) / (x1 - x0), (bottom - top - 48) / (y1 - y0))

    def xy(p):
        x, y = p[:2]
        return (left + right) / 2 + scale * (x - (x0 + x1) / 2), \
            (top + bottom) / 2 - scale * (y - (y0 + y1) / 2)

    draw.rounded_rectangle(rectangle, radius=12, fill=PALETTE["map"])
    for x in range(math.ceil(x0), math.floor(x1) + 1):
        draw.line([xy([x, y0]), xy([x, y1])], fill=PALETTE["grid"])
    for y in range(math.ceil(y0), math.floor(y1) + 1):
        draw.line([xy([x0, y]), xy([x1, y])], fill=PALETTE["grid"])
    route = [xy(p) for p in run["route"]]
    if route:
        dashed(draw, route, PALETTE["route"], 2, dash=5)
    for x, y, radius, *rest in run["obstacles"]:
        disc(draw, xy([x, y]), scale * radius, "#496475", PALETTE["obstacle"])
    goal = xy(run["goal"])
    disc(draw, goal, 6, None, PALETTE["route"])
    draw.text((min(right - 43, goal[0] + 9), goal[1] - 23), "goal", font=font(15), fill=PALETTE["ink"])
    index = measure_at(run, t)
    history = run["frames"][:index + 1]
    frame = history[-1]
    if len(history) > 1:
        draw.line([xy(f["robot"]) for f in history], fill=PALETTE["robot"], width=4)
    for ident, x, y, radius in frame["pedestrians"]:
        path = [xy(p[1:3]) for f in history for p in f["pedestrians"] if p[0] == ident]
        dashed(draw, path, PALETTE["truth"], 3)
        disc(draw, xy([x, y]), scale * radius, "#523d4f", PALETTE["truth"], 3)
    for ident, x, y, radius in frame.get("tracks", []):
        disc(draw, xy([x, y]), scale * radius + 3, None, PALETTE["track"], 2)
        velocity = next((v[1:3] for v in frame.get("velocities", []) if v[0] == ident), None)
        horizon = run.get("horizon")
        if run["forecast"] and horizon is not None and velocity and math.hypot(*velocity) > .05:
            dx, dy = velocity
            dashed(draw, [xy([x, y]), xy([x + dx * horizon, y + dy * horizon])], PALETTE["track"], 3, dash=6)
    for path in frame.get("forecast_paths", []):
        dashed(draw, [xy(p) for p in path], PALETTE["track"], 3, dash=6)
    robot_x, robot_y, yaw = frame["robot"]
    here = xy(frame["robot"])
    radius = run["robot_radius"]
    if frame.get("waypoint") and not route:
        dashed(draw, [here, xy(frame["waypoint"])], PALETTE["route"], 2, dash=5)
    disc(draw, here, radius * scale, "#155645", PALETTE["robot"], 3)
    arrow = xy([robot_x + math.cos(yaw) * radius, robot_y + math.sin(yaw) * radius])
    draw.line([here, arrow], fill=PALETTE["robot"], width=3)
    baseline = bottom - 19
    draw.line([(left + 14, baseline), (left + 14 + scale, baseline)], fill=PALETTE["route"], width=2)
    draw.text((left + 19 + scale, baseline - 8), "1 m", fill=PALETTE["ink"], font=font(14))
    return frame


def clip_selections(payload):
    cohort = payload["cohorts"][0]
    runs = [run for run in cohort["runs"]
            if run["block"] == cohort.get("default_block", run["block"])]
    rank = {"early": 0, "natural": 0, "middle": 1, "mid": 1, "late": 2}
    for family in sorted({run["family"] for run in runs}, key=lambda name: (name != "Side opening", name)):
        scene = [run for run in runs if run["family"] == family]
        levels = sorted({run["visibility"] for run in scene}, key=lambda v: rank.get(v, 3))
        for level in dict.fromkeys((levels[0], levels[-1])):
            requested = [run for run in scene if run["visibility"] == level and not run["slowing"]]
            pair = sorted(requested, key=lambda r: r["forecast"])
            if len(pair) != 2:
                continue
            if "replay" in pair[0]:
                file = ASSETS.parent / pair[0]["replay"]
                frames = json.loads(file.read_text(encoding="utf-8").partition("] = ")[2].strip().removesuffix(";"))
                pair = [dict(run, frames=frames[run["id"]]) for run in pair]
            yield cohort, pair


def window(pair):
    risks = []
    tracks = []
    for run in pair:
        relevant = [f for f in run["frames"] if f["gap"] is not None]
        if relevant:
            risks.append(min(relevant, key=lambda f: f["gap"])["t"])
        if run["first_track"] is not None:
            tracks.append(run["first_track"])
    end = max(r["frames"][-1]["t"] for r in pair)
    focus = min(risks) if risks else end * .6
    start = max(0, min([focus - 2, *tracks]) - .7)
    stop = min(end, max([focus + 1.8, *(risks or [focus])]))
    if stop - start > 7:
        start = stop - 7
    return start, stop, focus


def label_pair(cohort, pair):
    run = pair[0]
    vis = run.get("visibility_label") or title(run["visibility"]) + " visibility"
    source = "HuNavSim" if cohort["id"] == "hunav" else "Fixed-speed control"
    return f"{source}  /  {title(run['family'])}  /  {vis}"


def pair_frame(cohort, pair, bbox, t, size=(1200, 690)):
    width, height = size
    image = Image.new("RGB", size, PALETTE["background"])
    draw = ImageDraw.Draw(image)
    draw.text((34, 20), label_pair(cohort, pair), font=font(29, True), fill=PALETTE["ink"])
    draw.text((36, 58), f"Recorded Webots frames  ·  Matched block {pair[0]['block']}  ·  t = {t:.2f} s",
              font=font(19), fill=PALETTE["muted"])
    map_width = (width - 92) / 2
    info_y = height - 108
    for i, run in enumerate(pair):
        x = 33 + i * (map_width + 25)
        label = "Predictive" if run["forecast"] else "Reactive"
        outcome = title(run["outcome"])
        draw.text((x, 103), label, font=font(22, True), fill=PALETTE["ink"])
        draw.text((x + map_width, 105), f"Final: {outcome}", font=font(17), fill=PALETTE["muted"], anchor="ra")
        frame = draw_map(draw, (x, 135, x + map_width, info_y - 10), run, bbox, t)
        gap = f"{frame['gap']:.3f} m" if frame.get("gap") is not None else "unavailable"
        tracker = "Invalid scan" if not frame.get("scan_valid") else f"{len(frame.get('tracks', []))} tracked"
        speed = f"  ·  Rover {frame['speed']:.2f} m/s" if frame.get("speed") is not None else ""
        draw.text((x, info_y), f"Clearance {gap}  ·  {tracker}{speed}", font=font(20), fill=PALETTE["ink"])
        if "collision" in run["outcome"] and frame.get("gap") is not None and frame["gap"] <= 0 and frame.get("speed", 1) < .001:
            draw.text((x, info_y + 29), "Contact while the rover was stopped", font=font(18, True), fill=PALETTE["truth"])
    legend = [("robot", "Robot path"), ("truth", "Pedestrian truth"), ("track", "Track / forecast"),
              ("route", "Route / waypoint"), ("obstacle", "Obstacle")]
    x = 36
    for key, name in legend:
        draw.line((x, height - 34, x + 17, height - 34), fill=PALETTE[key], width=4)
        draw.text((x + 23, height - 45), name, font=font(17), fill=PALETTE["muted"])
        x += 38 + draw.textlength(name, font=font(17))
    return image


def chart(payload):
    rows = payload["legacy_rows"]
    labels = [row["label"].replace("Release at ", "Release at\n") for row in rows]
    fig, axis = plt.subplots(figsize=(9, 5.4), dpi=190)
    for replicate in zip(*(row["gains_m"] for row in rows), strict=True):
        axis.plot(labels, [100 * value for value in replicate], marker="o",
                  color="#408f9b", alpha=.55, linewidth=1.6)
    axis.plot(labels, [100 * row["mean_gain_m"] for row in rows], marker="s",
              color="#102633", linewidth=3.0, label="Mean within schedule", zorder=3)
    axis.axhline(0, color="#607987", linewidth=.9)
    axis.set(title="Later tracker access reduces the forecast gain", ylabel="Predictive − reactive clearance (cm)")
    axis.title.set_fontweight("bold")
    axis.title.set_fontsize(16)
    axis.grid(axis="y", alpha=.24)
    axis.legend(loc="upper right", frameon=False)
    axis.spines[["top", "right"]].set_visible(False)
    fig.text(.124, .035, "Scripted pedestrian at 0.70 m/s · 8 matched cases · 48 valid Webots runs",
             fontsize=10, color="#435b69")
    fig.subplots_adjust(left=.125, right=.95, top=.86, bottom=.22)
    fig.savefig(ASSETS / "timing-results.png", facecolor="white")
    plt.close(fig)


def hunav_chart(payload):
    rows = payload.get("hunav_rows", [])
    if not rows:
        return
    by_scene = {name: [r for r in rows if r["family"] == name] for name in sorted({r["family"] for r in rows})}
    fig, axes = plt.subplots(1, len(by_scene), figsize=(6.3 * len(by_scene), 5.6), dpi=170,
                             sharey=True, squeeze=False)
    for axis, (name, group) in zip(axes[0], by_scene.items(), strict=True):
        rank = {"Early": 0, "Middle": 1, "Late": 2}
        levels = sorted({r["visibility"] for r in group}, key=lambda level: rank.get(level, 4))
        for row in group:
            x = levels.index(row["visibility"]) + (.12 if row["slowing"] else -.12)
            color = "#00846d" if row["slowing"] else "#496594"
            for value in row["clearance_gains_m"]:
                axis.scatter(x, value * 100, marker="o", s=18, color=color, alpha=.42)
            axis.scatter(x, row["mean_gain_m"] * 100, marker="D", s=38, color=color)
        axis.set_title(name)
        axis.set_xticks(range(len(levels)), levels)
        axis.axhline(0, color="#506977", linewidth=1)
        axis.grid(axis="y", alpha=.25)
        axis.spines[["top", "right"]].set_visible(False)
    axes[0, 0].set_ylabel("Predictive − reactive clearance (cm)")
    fig.suptitle("Forecast effect across reactive-pedestrian scenes", fontsize=17, weight="bold")
    fig.text(.12, .04, "Dots show cases; diamonds show means.  Indigo: standard approach.  Teal: map-aware slowing.",
             color="#435b69")
    fig.subplots_adjust(bottom=.16, top=.82, wspace=.17)
    fig.savefig(ASSETS / "hunav-results.png", facecolor="white")
    plt.close(fig)


def method_figure():
    image = Image.new("RGB", (1480, 620), "#f8fbfc")
    draw = ImageDraw.Draw(image)
    draw.text((56, 38), "How the experiment separates observation from action", font=font(41, True), fill="#102633")
    rows = (
        ("Simulation", "Webots environment", "Robot, obstacles, and pedestrians", "#24547a"),
        ("Lidar input", "2D scan and tracker", "Visible returns produce track estimates", "#007766"),
        ("Robot policy", "Forecast and speed", "Same scene, different policy settings", "#986027"),
        ("Evaluation", "Paired clearance", "Truth supplies timings and geometry", "#a14f6c"),
    )
    for i, (label, heading, body, color) in enumerate(rows):
        x = 57 + 353 * i
        draw.rounded_rectangle((x, 144, x + 315, 450), radius=13, fill="#ffffff", outline="#cbdbe2", width=2)
        draw.rectangle((x, 144, x + 315, 150), fill=color)
        draw.text((x + 20, 171), label, font=font(25, True), fill=color)
        draw.text((x + 20, 237), heading, font=font(24, True), fill="#102633")
        parts = body.rsplit(" ", 2)
        lines = [parts[0], " ".join(parts[1:])]
        for j, line in enumerate(lines):
            draw.text((x + 20, 292 + j * 31), line, font=font(20), fill="#435b69")
        if i < len(rows) - 1:
            draw.line((x + 321, 295, x + 343, 295), fill="#526c7c", width=2)
            draw.polygon(((x + 343, 289), (x + 350, 295), (x + 343, 301)), fill="#526c7c")
    draw.text((57, 510), "HuNavSim provides reactive pedestrian motion. The scripted control isolates tracker access at a fixed speed.",
              font=font(23), fill="#435b69")
    image.save(ASSETS / "pipeline.png")


def render(payload, ffmpeg):
    sequences = list(clip_selections(payload))
    if not sequences:
        raise ValueError("No complete representative pairs to render")
    montage = Image.new("RGB", (1200, 690 * math.ceil(len(sequences) / 2) // 2 + 76), PALETTE["background"])
    draw = ImageDraw.Draw(montage)
    draw.text((30, 18), "Recorded Webots pairs at closest approach", font=font(32, True), fill=PALETTE["ink"])
    gif_frames = []
    for index, (cohort, pair) in enumerate(sequences):
        _, _, focus = window(pair)
        still = pair_frame(cohort, pair, bounds(pair), focus)
        if index == 0:
            still.save(ASSETS / "hero.png")
        mini = still.resize((600, 345), Image.Resampling.LANCZOS)
        montage.paste(mini, (600 * (index % 2), 76 + 345 * (index // 2)))
    montage.save(ASSETS / "presentation-montage.png")
    if not ffmpeg:
        return
    video_path = ASSETS / "experiment-replay.mp4"
    cmd = [
        ffmpeg, "-hide_banner", "-loglevel", "error", "-y", "-f", "rawvideo", "-pixel_format", "rgb24",
        "-video_size", "1200x690", "-framerate", str(FPS), "-i", "-", "-an", "-c:v", "libx264",
        "-crf", "20", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(video_path),
    ]
    with subprocess.Popen(cmd, stdin=subprocess.PIPE) as encoder:
        for cohort, pair in sequences:
            start, end, _ = window(pair)
            bbox = bounds(pair)
            frame_times = [start] * FPS + [min(end, start + k / FPS) for k in range(math.ceil((end - start) * FPS))]
            frame_times.extend([end] * FPS)
            for frame_index, time in enumerate(frame_times):
                image = pair_frame(cohort, pair, bbox, time)
                encoder.stdin.write(image.tobytes())
                if frame_index % 2 == 0:
                    reduced = image.resize((672, 386), Image.Resampling.LANCZOS)
                    gif_frames.append(reduced.quantize(colors=144, method=Image.Quantize.MEDIANCUT))
        encoder.stdin.close()
        if encoder.wait() != 0:
            raise RuntimeError("H.264 encoding failed")
    gif_frames[0].save(ASSETS / "experiment-replay.gif", save_all=True, append_images=gif_frames[1:],
                       duration=round(2000 / FPS), loop=0, disposal=2, optimize=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ffmpeg", default=shutil.which("ffmpeg"), help="Path to an FFmpeg build with libx264.")
    parser.add_argument("--stills-only", action="store_true", help="Build figures and skip the video and GIF.")
    args = parser.parse_args()
    if not args.ffmpeg and not args.stills_only:
        parser.error("Provide --ffmpeg with the executable path.")
    data = (ASSETS / "study-data.js").read_text(encoding="utf-8").removeprefix("window.STUDY_DATA = ").strip()
    payload = json.loads(data.removesuffix(";"))
    chart(payload)
    hunav_chart(payload)
    method_figure()
    render(payload, None if args.stills_only else args.ffmpeg)


if __name__ == "__main__":
    main()
