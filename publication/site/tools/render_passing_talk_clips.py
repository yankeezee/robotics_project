"""Render short, synchronized evidence clips for the course presentation."""

import argparse
import csv
import json
import math
from pathlib import Path

from PIL import Image, ImageDraw

from pack_replay import normal_hunav, replay_frames
from render_media import bounds, draw_map, font, PALETTE


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def frames(path):
    with path.open(encoding="utf-8") as file:
        yield from map(json.loads, file)


def scripted(parent):
    case, = list(parent.glob("00_*"))
    first = next(frames(case / "ground_truth.jsonl"))
    summary, = read(parent / "summary.json")
    config = read(parent / "launch_config.json")
    history = []
    with (case / "trajectory.csv").open(newline="", encoding="utf-8") as file:
        for sample, truth, seen, note in zip(csv.DictReader(file), frames(case / "ground_truth.jsonl"),
                                               frames(case / "observations.jsonl"),
                                               frames(case / "planner_diagnostics.jsonl"), strict=True):
            passing = note.get("trajectory_passing", {})
            history.append({
                "t": truth["time"], "gap": float(sample["pedestrian_clearance_m"]),
                "robot": [truth["pose"][key] for key in ("x", "y", "yaw")],
                "pedestrians": [[i, actor["x"], actor["y"], actor["radius"]]
                                for i, actor in enumerate(truth["pedestrians"])],
                "tracks": [[i, actor["x"], actor["y"], actor["radius"]]
                           for i, actor in zip(seen["pedestrian_ids"], seen["pedestrians"])],
                "waypoint": passing.get("target"), "yield_state": passing.get("state"),
                "release_s": config["controlled_reveal_release_s"],
            })
    return {"start": list(first["pose"].values()), "goal": first["goal"], "robot_radius": config["parameters"]["robot_radius"],
            "obstacles": [[o[k] for k in ("x", "y", "radius")] for o in first["obstacles"]],
            "route": [], "frames": history, "forecast": True, "outcome": summary["outcome"],
            "elapsed_s": summary["elapsed_s"]}


def hunav(parent, slug):
    directory = parent / slug
    meta = read(directory / "meta.json")
    summary = read(directory / "summary.json")
    run = replay_frames(parent, normal_hunav(directory, meta, summary))
    run["route"] = []
    return run


def render(runs, labels, output, start, stop, speed):
    area = bounds(runs)
    frames_out = []
    fps = 9
    for i in range(math.ceil((stop - start) * fps / speed) + 1):
        time = min(stop, start + i * speed / fps)
        img = Image.new("RGB", (872, 320), PALETTE["background"])
        painter = ImageDraw.Draw(img)
        for j, (run, name) in enumerate(zip(runs, labels)):
            x = 12 + j * 432
            painter.text((x, 7), name, font=font(17, True), fill=PALETTE["ink"])
            frame = draw_map(painter, (x, 32, x + 418, 262), run, area, time)
            state = (run["outcome"] if time >= run["elapsed_s"] else frame.get("yield_state") or "running")
            state = state.replace("_", " ").capitalize()
            status = f"{state}  |  {len(frame['tracks'])} track(s)  |  boundary gap {frame['gap']:+.2f} m"
            painter.text((x, 270), status, font=font(14), fill=PALETTE["ink"])
        painter.text((12, 297), f"Simulated time {time:.1f} s  |  Green rover, pink pedestrian, orange LiDAR",
                     font=font(13), fill=PALETTE["muted"])
        frames_out.append(img)
    base = frames_out[0].quantize(colors=96)
    animation = [img.quantize(palette=base, dither=Image.Dither.NONE) for img in frames_out]
    duration = [round(1000 / fps)] * len(animation)
    duration[0] = 550
    duration[-1] = 1400
    animation[0].save(output, save_all=True, append_images=animation[1:], duration=duration, loop=0, optimize=True)
    frames_out[0].save(output.with_suffix(".png"), optimize=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("original", type=Path)
    parser.add_argument("scripted_passing", type=Path)
    parser.add_argument("hunav", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    run = lambda label: scripted(args.original / f"44100-{label}-predictive/attempt-01")
    render([run("natural"), run("mid")], ["Predictive, native detection", "Predictive, delayed detection"],
           args.output / "before-hunav.gif", 6.0, 17.0, 1.7)
    render([hunav(args.hunav, "00-held-predictive"), hunav(args.hunav, "00-held-early-local")],
           ["HuNavSim, no explicit passing", "HuNavSim, early side move and local release"],
           args.output / "hunav-before-after.gif", 3.8, 35., 3.2)
    render([hunav(args.hunav, "03-native-trajectory"), hunav(args.hunav, "03-held-trajectory")],
           ["Trajectory-ranked passing, native detection", "Same policy, detection delayed by 0.448 s"],
           args.output / "hunav-delay.gif", 3.5, 35., 3.0)
    run = lambda label: scripted(args.scripted_passing / f"44100-{label}-predictive")
    render([run("natural"), run("late")], ["Passing, native detection", "Passing, latest detection"],
           args.output / "after-passing.gif", 6.5, 23., 2.4)


if __name__ == "__main__":
    main()
