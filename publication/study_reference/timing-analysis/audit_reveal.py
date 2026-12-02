"""Verify that assigned withholding changes only actor returns before tracking."""

import argparse
import csv
import json
import math
from pathlib import Path


def load_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def frames(path):
    with path.open(encoding="utf-8") as stream:
        yield from map(json.loads, stream)


def attributable_beams(cloud, pose, actor, obstacles, half_width):
    """Reconstruct the archived evaluator's attribution from the original cloud."""
    cosine, sine = math.cos(pose["yaw"]), math.sin(pose["yaw"])
    indices = []
    for beam, point in enumerate(cloud):
        if point is None:
            continue
        x = pose["x"] + cosine * point[0] - sine * point[1]
        y = pose["y"] + sine * point[0] + cosine * point[1]
        actor_residual = abs(math.hypot(x - actor["x"], y - actor["y"]) - actor["radius"])
        if actor_residual > 0.025:
            continue
        competitors = [abs(abs(y) - half_width)]
        competitors += [abs(math.hypot(x - item["x"], y - item["y"]) - item["radius"])
                        for item in obstacles]
        if min(competitors) > actor_residual + 0.008:
            indices.append(beam)
    return indices


def inspect(root, attempt):
    run = root / attempt["path"]
    case, = list(run.glob("00_*"))
    scenario = load_json(case / "scenario.json")
    config = load_json(run / "launch_config.json")
    events = dict(scenario["events"])
    release = config["controlled_reveal_release_s"]
    if release != attempt["assigned_release_s"]:
        raise ValueError(f"Different planned and executed release times in {run}")
    times = dict.fromkeys(("first_native_evidence_s", "first_admitted_evidence_s", "first_matched_track_s",
                          "first_supported_track_s", "first_supported_forecast_s", "first_frame_after_release_s"))
    suppressed = suppressed_frames = reported_tracks_before_release = n = 0
    closest_gap, closest_t = math.inf, None
    with (case / "trajectory.csv").open(newline="", encoding="utf-8") as stream:
        zipped = zip(frames(case / "sensors.jsonl"), frames(case / "ground_truth.jsonl"),
                     frames(case / "observations.jsonl"), frames(case / "planner_diagnostics.jsonl"),
                     csv.DictReader(stream), strict=True)
        for sensor, truth, observed, diagnostics, trajectory in zipped:
            now = sensor["time_s"]
            n += 1
            assert max(abs(value - now) for value in (truth["time"], observed["time"], diagnostics["time_s"],
                                                       float(trajectory["time_s"]))) < 1e-8, (case, now)
            assert sensor["frame_valid"], (case, now)
            raw = sensor["point_cloud_sensor_m"]
            keep = sensor["local_points_m"]
            mask = sensor["controlled_reveal"]
            actor, = truth["pedestrians"]
            expected = attributable_beams(raw, truth["pose"], actor, truth["obstacles"], truth["half_width"])
            active = release is not None and now < release
            withheld = expected if active else []
            assert mask["release_s"] == release and mask["active"] == active, (case, now)
            assert mask["native_pedestrian_indices"] == expected, (case, now)
            assert mask["suppressed_indices"] == withheld, (case, now)
            removed = set(withheld)
            assert keep == [None if point is None or i in removed else point[:2]
                            for i, point in enumerate(raw)], (case, now)
            suppressed += len(withheld)
            suppressed_frames += bool(withheld)
            native = len(expected) >= 3
            admitted = len(expected) - len(withheld) >= 3
            tracks = [track for track in sensor["perception"]["tracks"] if track["observed"]
                      and math.hypot(track["x"] - actor["x"], track["y"] - actor["y"]) <= 0.35]
            velocity = dict(zip(observed["pedestrian_ids"], diagnostics.get("estimated_pedestrian_velocity_m_s", [])))
            supported = admitted and bool(tracks)
            used_forecast = supported and any(math.hypot(*velocity.get(track["id"], (0, 0))) > 0.05 for track in tracks)
            reported_tracks_before_release += active and bool(tracks)
            conditions = (native, admitted, bool(tracks), supported, used_forecast, release is not None and not active)
            for name, qualifies in zip(times, conditions, strict=True):
                if qualifies and times[name] is None:
                    times[name] = now
            gap = float(trajectory["pedestrian_clearance_m"])
            if gap < closest_gap:
                closest_gap, closest_t = gap, now
    summary = attempt["summary"]
    if n == 0 or abs(closest_gap - summary["min_pedestrian_clearance_m"]) > 1e-8:
        raise ValueError(f"Summary and aligned traces differ in {run}")
    track = times["first_supported_track_s"]
    forecast = times["first_supported_forecast_s"]
    center = events["pedestrian_crosses_center"]
    return {
        "seed": attempt["seed"],
        "reveal_condition": attempt["reveal_condition"],
        "planner": attempt["planner"],
        "assigned_release_s": release,
        "assigned_lead_to_center_s": attempt["assigned_lead_to_center_s"],
        "pedestrian_motion_start_s": events["pedestrian_starts_crossing"],
        "nominal_crossing_center_s": center,
        **times,
        "lead_to_center_s": None if track is None else center - track,
        "lead_to_closest_gap_s": None if track is None else closest_t - track,
        "forecast_lead_to_closest_gap_s": None if forecast is None else closest_t - forecast,
        "closest_gap_time_s": closest_t,
        "minimum_gap_m": closest_gap,
        "outcome": summary["outcome"],
        "elapsed_s": summary["elapsed_s"],
        "margin_success": summary["outcome"] == "success" and closest_gap >= config["parameters"]["safety_margin"],
        "frames": n,
        "suppressed_returns": suppressed,
        "frames_with_suppression": suppressed_frames,
        "pre_release_near_actor_track_frames": reported_tracks_before_release,
    }


def compare_commands(root, attempts, rows):
    """Date the first difference between the paired command logs."""
    catalog = {(trial["seed"], trial["reveal_condition"], trial["planner"]): trial for trial in attempts}
    measurements = {(row["seed"], row["reveal_condition"], row["planner"]): row for row in rows}

    def command_trace(trial):
        case, = list((root / trial["path"]).glob("00_*"))
        with (case / "trajectory.csv").open(newline="", encoding="utf-8") as stream:
            return [(float(row["time_s"]), float(row["command_v_m_s"]), float(row["command_omega_rad_s"]))
                    for row in csv.DictReader(stream)]

    comparisons = []
    for seed, schedule in sorted({(seed, schedule) for seed, schedule, _ in catalog}):
        reactive, predictive = ((seed, schedule, mode) for mode in ("reactive", "predictive"))
        if reactive not in catalog or predictive not in catalog:
            continue
        left, right = (command_trace(catalog[key]) for key in (reactive, predictive))
        first = None
        for (t_r, v_r, w_r), (t_p, v_p, w_p) in zip(left, right):
            if abs(t_r - t_p) > 1e-8:
                raise ValueError(f"Unmatched control frame: {seed}, {schedule}, {t_r}, {t_p}")
            if max(abs(v_r - v_p), abs(w_r - w_p)) > 1e-8:
                first = t_r
                break
        seen = measurements[predictive]["first_supported_track_s"]
        forecast = measurements[predictive]["first_supported_forecast_s"]
        comparisons.append({
            "seed": seed,
            "reveal_condition": schedule,
            "first_command_difference_s": first,
            "predictive_first_supported_track_s": seen,
            "predictive_first_supported_forecast_s": forecast,
            "difference_minus_first_supported_track_s": None if first is None or seen is None else first - seen,
            "difference_minus_first_supported_forecast_s": None if first is None or forecast is None else first - forecast,
            "matched_trace_lengths": len(left) == len(right),
            "compared_shared_frames": min(len(left), len(right)),
        })
    return comparisons


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run_directory", type=Path)
    parser.add_argument("csv", type=Path)
    parser.add_argument("--pair-json", type=Path)
    args = parser.parse_args()
    attempts = [case for case in load_json(args.run_directory / "attempts.json") if case["technical_gate_pass"]]
    rows = [inspect(args.run_directory, case) for case in attempts]
    if not rows:
        parser.error("No technically valid runs")
    with args.csv.open("x", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    if args.pair_json:
        pairs = compare_commands(args.run_directory, attempts, rows)
        with args.pair_json.open("x", encoding="utf-8") as stream:
            json.dump(pairs, stream, indent=2, allow_nan=False)
            stream.write("\n")
    print(f"Verified {sum(row['frames'] for row in rows)} frames across {len(rows)} runs")


if __name__ == "__main__":
    main()
