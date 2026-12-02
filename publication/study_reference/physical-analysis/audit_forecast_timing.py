"""Audit native scan, current track, and planner forecast timing in matched Webots runs."""

import argparse
import csv
import json
import math
from pathlib import Path


def json_rows(path):
    with path.open(encoding="utf-8") as stream:
        yield from map(json.loads, stream)


def actor_beams(cloud, pose, person, obstacles):
    cosine, sine = math.cos(pose["yaw"]), math.sin(pose["yaw"])
    count = 0
    for point in cloud:
        if point is None:
            continue
        x = pose["x"] + cosine * point[0] - sine * point[1]
        y = pose["y"] + sine * point[0] + cosine * point[1]
        actor_error = abs(math.hypot(x - person["x"], y - person["y"]) - person["radius"])
        if actor_error > 0.06:
            continue
        if all(actor_error < abs(math.hypot(x - wall["x"], y - wall["y"]) - wall["radius"])
               for wall in obstacles):
            count += 1
    return count


def inspect_run(root, attempt):
    case_dirs = list((root / attempt["path"]).glob("00_*"))
    if len(case_dirs) != 1:
        raise ValueError(f"Expected a single scenario directory for {attempt['path']}")
    case = case_dirs[0]
    scenario = json.loads((case / "scenario.json").read_text(encoding="utf-8"))
    events = dict(scenario["events"])
    motion_start = events["pedestrian_starts_crossing"]
    crossing_center = events["pedestrian_crosses_center"]
    result = {key: attempt[key] for key in ("seed", "visibility", "planner")}
    timings = dict.fromkeys((
        "first_raw_evidence_s", "first_current_track_s",
        "first_raw_evidence_after_motion_s", "first_current_track_after_motion_s",
        "first_current_track_four_hits_after_motion_s", "first_nonzero_forecast_after_motion_s",
    ))
    closest_gap, closest_time, last_time = math.inf, None, None
    gap_at_first_track, speed_at_first_track = None, None
    with (case / "trajectory.csv").open(newline="", encoding="utf-8") as stream:
        traces = zip(
            json_rows(case / "sensors.jsonl"),
            json_rows(case / "observations.jsonl"),
            json_rows(case / "ground_truth.jsonl"),
            json_rows(case / "planner_diagnostics.jsonl"),
            csv.DictReader(stream),
            strict=True,
        )
        for sensor, observed, truth, diagnostics, trajectory in traces:
            now = sensor["time_s"]
            last_time = now
            if max(abs(now - row) for row in (observed["time"], truth["time"], diagnostics["time_s"],
                                              float(trajectory["time_s"]))) > 1e-8:
                raise ValueError(f"Frame times disagree in {case} at {now}")
            gap = float(trajectory["pedestrian_clearance_m"])
            if gap < closest_gap:
                closest_gap, closest_time = gap, now
            if not sensor["frame_valid"]:
                raise ValueError(f"Invalid frame in eligible case {case} at {now}")
            person, = truth["pedestrians"]
            raw_evidence = actor_beams(sensor["point_cloud_sensor_m"], truth["pose"], person,
                                       truth["obstacles"]) >= 3
            tracks = sensor["perception"]["tracks"]
            current_tracks = [
                track for track in tracks if track["observed"]
                and math.hypot(track["x"] - person["x"], track["y"] - person["y"]) <= 0.35
            ]
            supported_track = raw_evidence and bool(current_tracks)
            if supported_track and timings["first_current_track_s"] is None:
                gap_at_first_track = gap
                speed_at_first_track = float(trajectory["speed_m_s"])
            after_motion = now >= motion_start
            velocities = dict(zip(observed["pedestrian_ids"],
                                  diagnostics.get("estimated_pedestrian_velocity_m_s", [])))
            active_forecast = supported_track and any(
                math.hypot(*velocities.get(track["id"], (0, 0))) > 0.05 for track in current_tracks
            )
            frame_events = (
                raw_evidence, supported_track, after_motion and raw_evidence,
                after_motion and supported_track,
                after_motion and supported_track and any(track["hits"] >= 4 for track in current_tracks),
                after_motion and active_forecast,
            )
            for key, observed_event in zip(timings, frame_events, strict=True):
                if observed_event and timings[key] is None:
                    timings[key] = now
    if closest_time is None:
        raise ValueError(f"No trajectory frames in {case}")
    closest_terminal = math.isclose(closest_time, last_time, abs_tol=1e-8)
    result.update(timings)
    first_track = timings["first_current_track_s"]
    first_forecast = timings["first_nonzero_forecast_after_motion_s"]
    result.update(
        motion_start_s=motion_start,
        nominal_crossing_center_s=crossing_center,
        first_track_lead_to_crossing_center_s=None if first_track is None else crossing_center - first_track,
        pedestrian_gap_at_first_track_m=gap_at_first_track,
        robot_speed_at_first_track_m_s=speed_at_first_track,
        first_track_lead_to_closest_observed_gap_s=None if first_track is None else closest_time - first_track,
        first_forecast_lead_to_closest_observed_gap_s=None if first_forecast is None else closest_time - first_forecast,
        closest_observed_gap_s=closest_time,
        closest_observed_gap_m=closest_gap,
        closest_gap_at_terminal_frame=closest_terminal,
        outcome=attempt["summary"]["outcome"],
    )
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run_directory", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    attempts = json.loads((args.run_directory / "attempts.json").read_text(encoding="utf-8"))
    rows = [inspect_run(args.run_directory, case) for case in attempts if case["technical_gate_pass"]]
    if not rows:
        parser.error("No technically valid runs")
    with args.output.open("x", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


if __name__ == "__main__":
    main()
