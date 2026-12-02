"""Export drive/brake diagnostics and synchronized replay media for the passing ablation."""

import argparse
from collections import defaultdict
from io import BytesIO
import json
from pathlib import Path
import shutil
import subprocess

from PIL import Image, ImageDraw

from pack_replay import normal_hunav, replay_frames
from render_media import bounds, draw_map, font, PALETTE


SITE = Path(__file__).resolve().parents[1]
MODES = ("broad-full", "conflict-full", "broad-local", "conflict-local")
LABELS = ("Broad trigger · whole path", "Forecast trigger · whole path",
          "Broad trigger · local release", "Forecast trigger · local release")
PROFILES = {
    "independent": "Independent walkers", "hesitation": "Hesitation",
    "lane-change": "Lane change", "approach": "Approach the rover", "moving-away": "Walking away",
}


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def write_js(path, prefix, data):
    path.write_text(prefix + json.dumps(data, ensure_ascii=False, allow_nan=False, separators=(",", ":")) + ";\n",
                    encoding="utf-8", newline="\n")


def render_clip(runs, title, path, ffmpeg):
    images = []
    bbox = bounds(runs)
    last = max(run["elapsed_s"] for run in runs)
    fps = 10
    scale = 2.5
    size = (920, 660)
    for i in range(round(last * fps / scale) + 1):
        time = min(last, i / fps * scale)
        image = Image.new("RGB", size, PALETTE["background"])
        draw = ImageDraw.Draw(image)
        draw.text((20, 12), title, font=font(22, True), fill=PALETTE["ink"])
        draw.text((20, 41), f"Recorded Webots and HuNavSim trajectories  •  {time:04.1f} s  •  2.5× playback",
                  font=font(15), fill=PALETTE["muted"])
        for j, (run, label) in enumerate(zip(runs, LABELS)):
            x, y = 16 + (j % 2) * 452, 69 + (j // 2) * 293
            draw.text((x, y), label, font=font(17, True), fill=PALETTE["ink"])
            frame = draw_map(draw, (x, y + 26, x + 435, y + 241), run, bbox, time)
            status = run["outcome"].replace("_", " ") if time >= run["elapsed_s"] else (
                frame["yield_state"].replace("_", " "))
            draw.text((x, y + 245), f"{status.capitalize()}   |   Gap {frame['gap']:+.2f} m",
                      font=font(15), fill=PALETTE["ink"])
        draw.text((20, 644), "Mint: rover     Pink: pedestrian geometry     Amber: lidar estimate",
                  font=font(13), fill=PALETTE["muted"])
        images.append(image)
    images[-1].save(path.with_suffix(".png"), optimize=True)
    palette = images[0].quantize(colors=80)
    gif_frames = [im.quantize(palette=palette, dither=Image.Dither.NONE) for im in images]
    gif_frames[0].save(path.with_suffix(".gif"), save_all=True, append_images=gif_frames[1:],
                       duration=[100] * (len(gif_frames) - 1) + [1600], loop=0, optimize=True)
    if ffmpeg:
        movie = BytesIO()
        for image in images + [images[-1]] * fps:
            image.save(movie, format="BMP")
        subprocess.run([ffmpeg, "-y", "-hide_banner", "-loglevel", "error", "-f", "image2pipe",
                        "-framerate", str(fps), "-vcodec", "bmp", "-i", "-", "-c:v", "libx264",
                        "-crf", "23", "-pix_fmt", "yuv420p", "-movflags", "+faststart",
                        str(path.with_suffix(".mp4"))], input=movie.getbuffer(), check=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path)
    parser.add_argument("results", type=Path)
    parser.add_argument("figures", type=Path)
    parser.add_argument("--ffmpeg")
    parser.add_argument("--skip-media", action="store_true")
    args = parser.parse_args()
    destination = SITE / "assets/passing"
    destination.mkdir(parents=True, exist_ok=True)
    for figure in ("passing-decision", "passing-outcomes", "passing-example"):
        shutil.copyfile(args.figures / (figure + ".png"), destination / (figure + ".png"))
    report = read(args.results / "summary.json")
    groups = []
    clips = []
    for profile, label in PROFILES.items():
        cases = read(args.runs / profile / "plan.json")
        grouped = defaultdict(dict)
        for meta in cases:
            grouped[meta["block"], meta["visibility"]][meta["mode"]] = meta
        for (block, view), modes in sorted(grouped.items()):
            key = f"{profile}-{block:02d}-{view}"
            runs = []
            for mode in MODES:
                case = modes[mode]
                folder = args.runs / profile / case["case_id"]
                run = normal_hunav(folder, case, read(folder / "summary.json"))
                run = replay_frames(folder.parent, run)
                run["mode"] = mode
                with (folder / "trace.jsonl").open(encoding="utf-8") as file:
                    for frame, raw in zip(run["frames"], file):
                        frame["passing"] = json.loads(raw)["passing"]
                runs.append(run)
            # 64 ms source frames are retained in the study archive. The browser replays every other frame.
            packed = [dict(run, frames=run["frames"][0:-1:2] + [run["frames"][-1]]) for run in runs]
            replay_path = f"assets/passing/{key}.js"
            write_js(SITE / replay_path, f"window.PASSING_REPLAYS[{json.dumps(key)}]=", packed)
            groups.append({"key": key, "profile": profile, "label": label, "block": block,
                           "visibility": view, "path": replay_path})
            if block == 0 and not args.skip_media:
                clip = destination / key
                render_clip(packed, f"{label} · {'low' if view == 'early' else 'tall'} screen", clip, args.ffmpeg)
                clips.append({"key": key, "title": f"{label} · {'low' if view == 'early' else 'tall'} screen",
                              "gif": f"assets/passing/{key}.gif", "png": f"assets/passing/{key}.png",
                              "mp4": f"assets/passing/{key}.mp4" if args.ffmpeg else None})
    write_js(destination / "catalog.js", "window.PASSING_CATALOG=",
             {"groups": groups, "clips": clips, "report": report, "labels": LABELS})
    shutil.copyfile(args.results / "trials.csv", SITE / "downloads/passing-trials.csv")
    shutil.copyfile(args.results / "summary.json", SITE / "downloads/passing-summary.json")


if __name__ == "__main__":
    main()
