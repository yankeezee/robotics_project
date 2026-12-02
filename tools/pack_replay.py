"""Publish display-ready coordinates and cohort statistics from measured Webots logs."""

import argparse
import base64
import csv
import gzip
import json
import re
import statistics
from pathlib import Path
from itertools import groupby


SITE = Path(__file__).resolve().parents[1]
LEGACY_CONDITIONS = {
    "natural": "Native visibility",
    "mid": "Release at 1.35 s",
    "late": "Release at 0.30 s",
}


def read(path):
    with path.open(encoding="utf-8-sig") as file:
        return json.load(file)


def point(value):
    if isinstance(value, dict):
        return [value["x"], value["y"]]
    return value


def legacy_runs(html):
    """Extract the fixed-speed blocks from the archived all-case replay."""
    data = re.search(
        r'<script id="replay-data" type="application/json">(.*?)</script>',
        html.read_text(encoding="utf-8"),
        flags=re.DOTALL,
    )
    if data is None:
        raise ValueError(f"{html}: missing embedded Webots replay")
    series = next(
        s for s in json.loads(data.group(1))
        if s["delayed"] and any(b["id"] == "44103" for b in s["blocks"])
    )
    return [trial for block in series["blocks"] for trial in legacy_block(block)]


def legacy_block(block):
    trials = []
    for arm, run in block["conditions"].items():
        replay = json.loads(gzip.decompress(base64.b64decode(run["blob"])))
        scene = run["scene"]
        frames = []
        for row in replay["frames"]:
            time, robot, _, people, tracks, gap, speed, yaw_rate, waypoint, _, valid, _, _ = row
            frames.append({
                "t": time,
                "robot": robot,
                "pedestrians": [[i, *person] for i, person in enumerate(people)],
                "tracks": [[track[6], *track[:3]] for track in tracks],
                "velocities": [[track[6], *track[3:5]] for track in tracks
                               if track[3] is not None and track[4] is not None],
                "scan_valid": valid,
                "command": [speed, yaw_rate],
                "gap": gap,
                "waypoint": point(waypoint),
            })
        trials.append({
            "id": f"{block['id']}-{arm}",
            "family": "Scripted crossing",
            "visibility": run["treatment"],
            "visibility_label": LEGACY_CONDITIONS[run["treatment"]],
            "block": block["id"],
            "forecast": run["planner"] == "predictive",
            "slowing": False,
            "obstacles": [[o["x"], o["y"], o["radius"], run["height"]] for o in scene["obstacles"]],
            "robot_radius": run["robotRadius"],
            "start": point(scene["start"]),
            "goal": scene["goal"],
            "route": [point(p) for p in run["route"]],
            "outcome": run["outcome"],
            "clearance": run["clearance"],
            "first_track": run["firstSupportedTrack"] if run["firstSupportedTrack"] is not None else run["firstTrack"],
            "first_return": run["firstDeliveredSurface"],
            "margin": run["margin"],
            "horizon": run["horizon"],
            "frames": frames,
        })
    return trials


def optional(mapping, *fields):
    for field in fields:
        value = mapping.get(field)
        if value is not None:
            return value
    return None


def normal_hunav(folder, settings, summary):
    return {
        "id": folder.name,
        "family": {"crossing": "Side opening", "oncoming": "Oncoming group"}.get(settings["family"], settings["family"]),
        "visibility": settings["visibility"],
        "block": str(settings["block"]),
        "forecast": settings["forecast"],
        "slowing": settings["slowing"],
        "obstacles": settings["obstacles"],
        "robot_radius": settings["robot_radius"],
        "start": point(settings["start"]),
        "goal": point(settings["goal"]),
        "route": [point(settings["start"]), *[point(p) for p in summary.get("route", [])]],
        "outcome": summary["outcome"],
        "clearance": optional(summary, "clearance", "min_gap_m", "min_clearance_m", "min_pedestrian_clearance_m",
                              "minimum_gap_m", "min_gap"),
        "first_track": optional(summary, "first_track_s", "first_supported_track_s", "first_matched_track_s",
                                "first_matching_track_s", "first_track"),
        "first_return": optional(summary, "first_return_s", "first_valid_return_s", "first_pedestrian_return_s",
                                 "first_return"),
        "margin": optional(settings, "margin", "safety_margin"),
        "horizon": optional(settings, "horizon", "horizon_s"),
        "half_width": settings["half_width"],
        "meets_margin": summary["meets_margin"],
        "observed_lead_s": summary["observed_lead_s"],
        "first_moving_track_s": summary["first_moving_track_s"],
        "closest_time_s": summary["closest_time_s"],
        "elapsed_s": summary["elapsed_s"],
        "frames_logged": summary["frames"],
        "hunav_calls": summary["hunav_calls"],
        "invalid_lidar_frames": summary["invalid_lidar_frames"],
    }


def hunav_groups(all_runs):
    """Summarize every complete forecast pair, separately at each slowing setting."""
    arms = {(r["family"], r["visibility"], r["block"], r["slowing"], r["forecast"]): r
            for r in all_runs}
    if len(arms) != len(all_runs):
        raise ValueError("HuNavSim data contains duplicate family / visibility / block / arm cells")
    groups = {}
    for (family, visibility, block, slowing, forecast), reactive in arms.items():
        if forecast:
            continue
        predictive = arms.get((family, visibility, block, slowing, True))
        if predictive is None or predictive["clearance"] is None or reactive["clearance"] is None:
            continue
        value = groups.setdefault((family, visibility, slowing), {
            "family": family, "visibility": visibility.capitalize(), "slowing": slowing,
            "clearance_gains_m": [], "reactive_collisions": 0, "predictive_collisions": 0,
            "reactive_goals": 0, "predictive_goals": 0, "reactive_margin": 0, "predictive_margin": 0,
        })
        value["clearance_gains_m"].append(predictive["clearance"] - reactive["clearance"])
        for prefix, arm in (("reactive", reactive), ("predictive", predictive)):
            outcome = arm["outcome"]
            value[f"{prefix}_collisions"] += int("collision" in outcome)
            value[f"{prefix}_goals"] += int(outcome in ("success", "goal", "reached"))
            value[f"{prefix}_margin"] += int(arm["meets_margin"])
    rows = list(groups.values())
    for row in rows:
        gains = row["clearance_gains_m"]
        row["mean_gain_m"] = statistics.fmean(gains)
        row["pairs"] = len(gains)
    ordering = {"Early": 0, "Middle": 1, "Late": 2}
    return sorted(rows, key=lambda row: (row["family"] != "Side opening", row["family"],
                                        ordering.get(row["visibility"], 4), row["slowing"]))


def read_hunav(study):
    runs = []
    for path in sorted(study.glob("*/summary.json")):
        folder = path.parent
        exit_code = folder / "exit_code.txt"
        if not exit_code.is_file() or exit_code.read_text(encoding="utf-8-sig").strip() != "0":
            continue
        settings = read(folder / "meta.json")
        summary = read(path)
        if settings["phase"] != "main" or summary["invalid_lidar_frames"] or not summary["hunav_calls"]:
            continue
        runs.append(normal_hunav(folder, settings, summary))
    return runs


def replay_frames(folder, run):
    keep = ("t", "robot", "pedestrians", "tracks", "velocities", "scan_valid",
            "pedestrian_returns", "gap", "waypoint", "cap_active", "command", "speed", "yield_state")
    with (folder / run["id"] / "trace.jsonl").open(encoding="utf-8-sig") as stream:
        frames = [{k: row[k] for k in keep if k in row}
                  for row in (json.loads(line) for line in stream if line.strip())]
    if len(frames) != run["frames_logged"] or len(frames) < 2:
        raise ValueError(f"{run['id']}: trace length does not match the recorded run")
    return dict(run, frames=frames)


def write_replay_pairs(cohort, site):
    """Keep the catalog small and make each matched pair loadable over file://."""
    def pair_key(run):
        return (run["family"] != "Side opening", run["family"], int(run["block"]),
                run["visibility"], run["slowing"])

    def treatment(run):
        return run.get("intervention", run["forecast"])

    directory = site / "assets" / "replays"
    directory.mkdir(parents=True, exist_ok=True)
    for _, pair in groupby(sorted(cohort["runs"], key=pair_key), key=pair_key):
        baseline, active = sorted(pair, key=treatment)
        if treatment(baseline) or not treatment(active):
            raise ValueError(f"{baseline['id']}: expected one baseline and one treatment arm")
        key = baseline["id"]
        if not re.fullmatch(r"[a-z0-9_-]+", key):
            raise ValueError(f"Unexpected replay ID {key}")
        file = directory / f"{key}.js"
        frames = {run["id"]: run.pop("frames") for run in (baseline, active)}
        payload = json.dumps(frames, ensure_ascii=False, allow_nan=False, separators=(",", ":"))
        file.write_text(f"window.STUDY_REPLAYS[{json.dumps(key)}] = {payload};\n",
                        encoding="utf-8", newline="\n")
        for run in (baseline, active):
            run["replay"] = file.relative_to(site).as_posix()


def yielding_cohort(results, baselines, comparison):
    baseline_by_id = {run["id"]: (root, run) for root, runs in baselines for run in runs
                      if run["family"] == "Oncoming group" and run["forecast"] and not run["slowing"]}
    trials = [(folder, run) for folder in results for run in read_hunav(folder)]
    if len(trials) != len(baseline_by_id) or {run["id"] for _, run in trials} != set(baseline_by_id):
        raise ValueError("Yielding results must cover the matched oncoming cases")
    runs = []
    cohort_id, label, description = comparison
    for folder, trial in trials:
        old_folder, old = baseline_by_id[trial["id"]]
        before = replay_frames(old_folder, old)
        after = replay_frames(folder, trial)
        runs.append(dict(before, id=f"{cohort_id}-base-{old['id']}", intervention=False))
        runs.append(dict(after, id=f"{cohort_id}-active-{trial['id']}", intervention=True, route=[]))
    return {
        "id": cohort_id,
        "label": label,
        "comparison": ["Baseline", label],
        "runs": runs,
        "trial_count": len(runs),
        "default_block": "3",
        "description": description,
    }


BEHAVIOR_LABELS = {
    "independent": "Independent walkers",
    "hesitation": "Pause near rover",
    "lane-change": "Lane change",
    "approach": "Approach rover",
}


def behavior_cohort(root, ungrouped):
    runs = []
    for batch, suffix, prefix in ((root, "", ""), (ungrouped, " (independent)", "ind-")):
        if batch is None:
            continue
        for profile, label in BEHAVIOR_LABELS.items():
            if prefix and profile == "independent":
                continue
            folder = batch / profile
            eligible = read_hunav(folder)
            if len(eligible) != 12:
                raise ValueError(f"{folder}: expected all twelve recorded trials")
            for item in eligible:
                adaptive = read(folder / item["id"] / "meta.json")["adaptive"]
                run = replay_frames(folder, item)
                runs.append(dict(run, id=prefix + run["id"], family=label + suffix,
                                 intervention=adaptive, route=[] if adaptive else run["route"]))
    return {
        "id": "behavior",
        "label": "Pedestrian behavior tests",
        "comparison": ["Baseline", "Adaptive passing"],
        "runs": runs,
        "trial_count": len(runs),
        "default_block": "3",
        "description": "Behavior tests cover paired cases and two visibility settings. Both controllers use prediction and the original 35 s limit.",
    }


def behavior_summary(grouped, ungrouped):
    files = ((grouped, ""), (ungrouped, " (independent)"))
    profiles = [
        dict(row, label=BEHAVIOR_LABELS[row["profile"]] + suffix)
        for path, suffix in files if path
        for row in read(path)["profiles"]
    ]
    return {"profiles": profiles} if profiles else None


def newest_assets(site):
    photo_details = {
        "docker-desktop.jpg": ("Docker Desktop", "Docker Desktop shows the Linux images used for the HuNavSim and Webots runs."),
        "webots-scene.png": ("Webots", "A recorded scene in the simulation interface."),
        "webots-scene.jpg": ("Webots", "A recorded scene in the simulation interface."),
        "docker-terminal.png": ("Docker terminal", "Container and software provenance captured from the host."),
        "camera-scripted-natural.jpg": ("Webots front camera", "Original camera output from the scripted control, seed 44100, frame 128. Native tracker access."),
        "camera-scripted-late.jpg": ("Webots front camera", "Original camera output from the scripted control, seed 44100, frame 128. Late tracker access changes which lidar returns reach the tracker."),
        "crossing-early.png": ("Side opening, early visibility", "Webots recorded-pose replay of the representative side-opening scene with early visibility."),
        "crossing-late.png": ("Side opening, late visibility", "Webots recorded-pose replay of the representative side-opening scene with late visibility."),
        "oncoming-early.png": ("Oncoming group, early visibility", "Webots recorded-pose replay of the representative oncoming group with early visibility."),
        "oncoming-late.png": ("Oncoming group, late visibility", "Webots recorded-pose replay of the representative oncoming group with late visibility."),
        "crossing-early-closest.png": ("Side opening at closest approach, early visibility", "Webots recorded-pose replay at minimum clearance in the early-visibility side-opening trial."),
        "crossing-late-closest.png": ("Side opening at closest approach, late visibility", "Webots recorded-pose replay at minimum clearance in the late-visibility side-opening trial."),
        "oncoming-early-closest.png": ("Oncoming group at contact, early visibility", "Webots recorded-pose replay at pedestrian contact under the early-visibility assignment."),
        "oncoming-late-closest.png": ("Oncoming group at contact, late visibility", "Webots recorded-pose replay at pedestrian contact under the late-visibility assignment."),
    }
    return {
        "photos": [
            {"path": "photos/" + filename, "title": title, "caption": caption}
            for filename, (title, caption) in photo_details.items() if (site / "photos" / filename).is_file()
        ],
        "paper_pdf": (site / "downloads" / "paper.pdf").is_file(),
        "hunav_figure": (site / "assets" / "hunav-results.png").is_file(),
        "hunav_csv": (site / "downloads" / "hunav-summary.csv").is_file(),
        "video": (site / "assets" / "experiment-replay.mp4").is_file(),
        "gif": (site / "assets" / "experiment-replay.gif").is_file(),
    }


def results_csv(site, rows):
    fields = ("id", "family", "visibility", "block", "forecast", "slowing", "outcome",
              "clearance", "first_return", "first_track", "first_moving_track_s", "closest_time_s",
              "observed_lead_s", "elapsed_s", "meets_margin", "frames_logged", "hunav_calls",
              "invalid_lidar_frames")
    with (site / "downloads" / "hunav-summary.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields, extrasaction="ignore", lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def contact_audit(path, all_runs):
    if path is None:
        return None
    data = read(path)
    contacts = data["pedestrian_contacts"]
    oncoming = {run["id"] for run in all_runs if run["family"] == "Oncoming group"}
    matched = [row for row in contacts if row["case_id"] in oncoming]
    zero_commands = sum(row["preceding_v_mps"] == 0 for row in matched)
    if not matched or len(matched) != data["runs"] or len(oncoming) != data["runs"] or zero_commands != len(matched):
        raise ValueError(f"{path}: audit contacts do not match the final oncoming trials")
    return {
        "contacts": len(matched),
        "max_rover_speed_mps": max(row["robot_speed_mps"] for row in matched),
        "min_stationary_s": min(row["stationary_duration_s"] for row in matched),
        "max_stationary_s": max(row["stationary_duration_s"] for row in matched),
        "median_stationary_s": statistics.median(row["stationary_duration_s"] for row in matched),
        "zero_preceding_commands": zero_commands,
        "matched_at_contact": sum(row["last_matched_track_age_s"] == 0 for row in matched),
    }


def matched_analysis(path, all_runs):
    if path is None:
        return None
    data = read(path)
    eligible = {row["case_id"] for row in data["episode_status"] if row["technical_status"] == "eligible"}
    if {r["id"] for r in all_runs} != eligible:
        raise ValueError(f"{path}: analysis and website datasets differ")
    return {
        "crossing": [row for row in data["contrasts"] if row["family"] == "crossing"
                     and row["endpoint"] == "min_pedestrian_clearance_m" and row["contrast"] in
                     ("forecast_gain_early", "forecast_gain_late", "slowing_gain_early", "slowing_gain_late")],
        "timing": [row for row in data["timing_fidelity"] if row["quantity"] == "first_moving_track_s"],
        "travel": [row for row in data["travel_time_paired"] if row["family"] == "crossing" and row["change"] == "slowing"],
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--legacy-replay", type=Path)
    parser.add_argument("--legacy-effects", type=Path)
    parser.add_argument("--study", type=Path, action="append", default=[],
                        help="Directory holding the final main case folders. Repeat per family.")
    parser.add_argument("--refresh-assets", action="store_true", help="Refresh metadata for screenshots, figures and paper without reprocessing traces.")
    parser.add_argument("--preview-block", help="Select an alternate recorded case for a preliminary local preview, limiting statistics to completed eight-cell blocks.")
    parser.add_argument("--oncoming-audit", type=Path, help="Independent frame-level audit for the completed oncoming cohort.")
    parser.add_argument("--yield-trials", action="append", type=Path, default=[],
                        help="Directory holding the oncoming trials with refuge yielding enabled.")
    parser.add_argument("--yield-summary", type=Path, help="Audited outcomes for refuge yielding.")
    parser.add_argument("--passing-trials", action="append", type=Path, default=[],
                        help="Directory holding the recorded adaptive-passing trials.")
    parser.add_argument("--passing-summary", type=Path, help="Audited outcomes for adaptive passing.")
    parser.add_argument("--behavior-stress", type=Path, help="Root of the four behavior trial series.")
    parser.add_argument("--behavior-summary", type=Path, help="Audited results by pedestrian behavior.")
    parser.add_argument("--behavior-ungrouped", type=Path, help="Independent-actor repeats of three behaviors.")
    parser.add_argument("--behavior-ungrouped-summary", type=Path, help="Audited independent-actor results.")
    parser.add_argument("--analysis", type=Path, help="Frozen pair-level summary of eligible HuNavSim trials.")
    parser.add_argument("--output", type=Path, default=SITE / "assets" / "study-data.js")
    args = parser.parse_args()
    site = args.output.resolve().parents[1]
    if args.refresh_assets:
        encoded = args.output.read_text(encoding="utf-8").removeprefix("window.STUDY_DATA = ").strip().removesuffix(";")
        payload = json.loads(encoded)
        payload["assets"] = newest_assets(site)
        args.output.write_text(f"window.STUDY_DATA = {json.dumps(payload, ensure_ascii=False, allow_nan=False, separators=(',', ':'))};\n",
                               encoding="utf-8")
        return
    if args.legacy_replay is None or args.legacy_effects is None:
        parser.error("--legacy-replay and --legacy-effects are required unless refreshing assets")
    legacy = read(args.legacy_effects)
    cohorts = [{
        "id": "timing",
        "label": "Fixed-speed timing",
        "runs": legacy_runs(args.legacy_replay),
        "trial_count": legacy["valid_trials"],
        "default_block": "44103",
        "description": "Scripted pedestrian at 0.70 m/s. In the delayed arms, a controlled mask held back pedestrian returns before the tracker.",
    }]
    rows = []
    for key, label in LEGACY_CONDITIONS.items():
        condition = legacy["by_condition"][key]
        rows.append({
            "label": label,
            "pairs": condition["complete_pairs"],
            "mean_gain_m": condition["clearance_gain_m"]["mean"],
            "gains_m": [x["gap_gain_m"] for x in condition["paired_results_by_seed"].values()],
            "reactive_collisions": condition["by_planner"]["reactive"]["collisions"],
            "predictive_collisions": condition["by_planner"]["predictive"]["collisions"],
        })
    hunav_rows = []
    audit = None
    analysis = None
    if args.study:
        per_root = [(root, read_hunav(root)) for root in args.study]
        if args.preview_block is not None:
            eligible = []
            for root, runs in per_root:
                complete = {block for family, block in {(r["family"], r["block"]) for r in runs}
                            if sum(r["family"] == family and r["block"] == block for r in runs) == 8}
                eligible.append((root, [r for r in runs if r["block"] in complete]))
            per_root = eligible
        all_runs = [run for _, runs in per_root for run in runs]
        if all_runs:
            example_block = args.preview_block or "3"
            chosen = [replay_frames(root, run) for root, runs in per_root for run in runs
                      if args.preview_block is None or run["block"] == example_block]
            if not chosen:
                raise ValueError(f"No complete HuNavSim replay for example block {example_block}")
            cohorts.insert(0, {
                "id": "hunav",
                "label": "Reactive HuNavSim pedestrians",
                "runs": chosen,
                "trial_count": len(all_runs),
                "default_block": example_block,
                "description": "Pedestrians follow HuNavSim responses. The robot uses its simulated 2D lidar, and obstacle height changes visibility.",
                "preview": args.preview_block is not None,
            })
            hunav_rows = hunav_groups(all_runs)
            audit = contact_audit(args.oncoming_audit, all_runs)
            analysis = matched_analysis(args.analysis, all_runs)
            results_csv(site, all_runs)
            if args.yield_trials:
                cohorts.append(yielding_cohort(args.yield_trials, per_root, (
                    "yield", "Fixed holding point",
                    "Earlier follow-up using a fixed map point and a 48 s deadline. Both modes use prediction; case 03 was used for development.",
                )))
            if args.passing_trials:
                cohorts.insert(1, yielding_cohort(args.passing_trials, per_root, (
                    "passing", "Adaptive passing",
                    "The rover selects a side using the map and current LiDAR tracks. Both modes use prediction and the original 35 s deadline. Case 03 was used for development.",
                )))
    if args.behavior_stress:
        cohorts.insert(2 if args.passing_trials else 1, behavior_cohort(args.behavior_stress, args.behavior_ungrouped))
    for cohort in cohorts:
        if not cohort.get("preview") and cohort["trial_count"] != len(cohort["runs"]):
            raise ValueError(f"{cohort['label']}: replay catalog does not cover every eligible trial")
        write_replay_pairs(cohort, site)
    payload = {
        "cohorts": cohorts, "legacy_rows": rows, "hunav_rows": hunav_rows, "oncoming_audit": audit,
        "analysis": analysis,
        "yielding": read(args.yield_summary) if args.yield_summary else None,
        "passing": read(args.passing_summary) if args.passing_summary else None,
        "behavior": behavior_summary(args.behavior_summary, args.behavior_ungrouped_summary),
        "assets": newest_assets(site),
    }
    encoded = json.dumps(payload, ensure_ascii=False, allow_nan=False, separators=(",", ":"))
    args.output.write_text(f"window.STUDY_DATA = {encoded};\n", encoding="utf-8")
    print(f"{len(cohorts)} cohort(s), {sum(len(c['runs']) for c in cohorts)} replay runs",
          f"and {len(hunav_rows)} HuNavSim comparison rows")


if __name__ == "__main__":
    main()
