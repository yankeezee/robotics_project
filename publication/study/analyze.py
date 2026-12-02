"""Audit every episode and compute planned paired contrasts without survivor filtering."""
import argparse
from collections import Counter, defaultdict
import csv
import hashlib
import json
import math
from pathlib import Path
import random
from statistics import mean, median
from itertools import product


OUTCOMES = ("success", "pedestrian_collision", "obstacle_collision", "timeout")
ARMS = tuple(product((False, True), repeat=2))


def load(path):
    return json.loads(path.read_text(encoding="utf-8"))


def median_or_none(values):
    return median(values) if values else None


def interval(values_by_family, seed):
    """Block bootstrap for descriptive sensitivity over these tested regimes."""
    rng = random.Random(seed)
    sample_means = []
    for _ in range(6000):
        samples = []
        for values in values_by_family.values():
            samples.extend(rng.choices(values, k=len(values)))
        sample_means.append(mean(samples))
    sample_means.sort()
    return [sample_means[150], sample_means[5849]]


def max_state_difference(first, second):
    return max(abs(a-b) for key in first for a,b in zip(first[key],second[key]))


def interval_gap(robot, human, previous_robot, previous_human, radius):
    a = [previous_robot[i]-previous_human[i+1] for i in range(2)]
    b = [robot[i]-human[i+1] for i in range(2)]
    d = [b[i]-a[i] for i in range(2)]
    norm2 = d[0]**2+d[1]**2
    tau = min(1.0,max(0.0,-(a[0]*d[0]+a[1]*d[1])/norm2)) if norm2 else 0
    return math.hypot(a[0]+tau*d[0],a[1]+tau*d[1])-human[3]-radius


def audit(case, directory):
    summary_path = directory/"summary.json"
    status_path = directory/"exit_code.txt"
    if not status_path.is_file():
        return None, "pending_or_missing"
    if status_path.read_text().strip() != "0":
        return None, "infrastructure_exit"
    if not summary_path.is_file():
        return None, "missing_summary_after_success_exit"
    summary = load(summary_path)
    if any(case[name] != summary[name] for name in ("case_id","family","block","visibility","forecast","slowing")):
        return None, "case_identity_mismatch"
    if summary["outcome"] not in OUTCOMES or summary["hunav_calls"] < 2:
        return None, "invalid_outcome_or_missing_hunav"
    if summary["invalid_lidar_frames"]:
        return None, "lidar_integrity"
    count = 0
    observed_minimum = math.inf
    computed_minimum = math.inf
    old = None
    first_supported = {}
    first_supported_after_activation = {}
    last_supported = {}
    last_moving_time = 0.0
    no_return_frames = 0
    with (directory/"trace.jsonl").open(encoding="utf-8") as lines:
        for count, line in enumerate(lines, start=1):
            frame = json.loads(line)
            if not math.isclose(frame["t"],(count-1)*0.064,abs_tol=1e-10):
                return None, "nonuniform_timestamp"
            if len(frame["ranges"]) != 360 or not frame["scan_valid"]:
                return None, "lidar_integrity"
            no_return_frames += all(x is None for x in frame["ranges"])
            if frame["speed"] > 0.01:
                last_moving_time = frame["t"]
            for person, matched, beams in zip(frame["pedestrians"], frame["matched_by_actor"],frame["returns_by_actor"]):
                if matched and beams >= 3:
                    track = person[0]
                    first_supported.setdefault(track,frame["t"])
                    last_supported[track] = frame["t"]
                    if frame["t"] >= case["starts_at"]:
                        first_supported_after_activation.setdefault(track,frame["t"])
            if old is None:
                minimum = min(math.dist(frame["robot"][:2],person[1:3])-person[3]-case["robot_radius"]
                              for person in frame["pedestrians"])
            else:
                minimum = min(interval_gap(frame["robot"],person,old["robot"],last_person,case["robot_radius"])
                              for person,last_person in zip(frame["pedestrians"],old["pedestrians"]))
            if not math.isclose(minimum,frame["gap"],abs_tol=1e-10):
                return None, "geometry_clearance_mismatch"
            computed_minimum = min(computed_minimum,minimum)
            previous = old
            old = frame
            observed_minimum = min(observed_minimum,frame["gap"])
    if count != summary["frames"] or not all(math.isclose(x,summary["min_pedestrian_clearance_m"],abs_tol=1e-10)
                                             for x in (observed_minimum,computed_minimum)):
        return None, "trace_summary_mismatch"
    summary["trace_sha256"] = hashlib.sha256((directory/"trace.jsonl").read_bytes()).hexdigest()
    summary["overlap_fraction"] = summary["pedestrian_obstacle_overlap_frames"]/count
    summary["all_no_return_frames"] = no_return_frames
    if summary["outcome"]=="pedestrian_collision" and previous is not None:
        j = min(range(len(old["pedestrians"])), key=lambda index: interval_gap(old["robot"],old["pedestrians"][index],
                       previous["robot"],previous["pedestrians"][index],case["robot_radius"]))
        actor_id = old["pedestrians"][j][0]
        activation_track = first_supported_after_activation.get(actor_id)
        summary.update(contact_actor_id=actor_id, contact_speed_m_s=old["speed"],
                       stationary_before_contact_s=old["t"]-last_moving_time,
                       contact_actor_surface_returns=old["returns_by_actor"][j],
                       contact_actor_supported_at_terminal=old["matched_by_actor"][j] and old["returns_by_actor"][j] >= 3,
                       contact_actor_first_track_s=first_supported.get(actor_id),
                       contact_actor_last_track_s=last_supported.get(actor_id),
                       contact_actor_first_post_activation_lead_s=old["t"]-activation_track if activation_track is not None else None)
    return summary, None


def analyze(run_roots):
    plan = [(root,case) for root in run_roots for case in load(root/"plan.json")]
    statuses, episodes, groups = [], [], defaultdict(dict)
    max_start_delta = 0
    starts = defaultdict(list)
    for root, case in plan:
        path = root/case["case_id"]
        row, reason = audit(case,path)
        statuses.append({**{k:case[k] for k in ("case_id","family","block","visibility","forecast","slowing")},
                         "technical_status": reason or "eligible"})
        if row is None:
            continue
        episodes.append(row)
        key = (row["family"],row["block"])
        groups[key][row["visibility"], row["forecast"], row["slowing"]] = row
        starts[key].append(load(path/"initial_state.json"))
    for group in starts.values():
        if len(group) > 1:
            max_start_delta = max(max_start_delta,*(max_state_difference(group[0],x) for x in group[1:]))
    cells = []
    for family, visibility, (forecast,slowing) in product(("crossing","oncoming"),("early","late"),ARMS):
        rows = [e for e in episodes if (e["family"],e["visibility"],e["forecast"],e["slowing"]) == (family,visibility,forecast,slowing)]
        if not rows:
            continue
        outcomes = Counter(e["outcome"] for e in rows)
        cells.append({
            "family":family,"visibility":visibility,"forecast":forecast,"slowing":slowing,
            "n":len(rows), "outcomes": {name:outcomes[name] for name in OUTCOMES},
            "margin_successes":sum(e["meets_margin"] for e in rows),
            "mean_clearance_m":mean(e["min_pedestrian_clearance_m"] for e in rows),
            "median_success_time_s":median_or_none([e["elapsed_s"] for e in rows if e["outcome"]=="success"]),
            "median_first_return_s":median_or_none([e["first_return_s"] for e in rows if e["first_return_s"] is not None]),
            "median_first_moving_track_s":median_or_none([e["first_moving_track_s"] for e in rows if e["first_moving_track_s"] is not None]),
        })
    contrasts = []
    complete = [key for key, group in groups.items() if len(group)==8]
    endpoints = ("min_pedestrian_clearance_m", "meets_margin")
    for family, block in complete:
        group = groups[family,block]
        for endpoint in endpoints:
            gains = {}
            for visibility, slowing in product(("early","late"),(False,True)):
                a,b = (group[visibility,forecast,slowing] for forecast in (False,True))
                gains[visibility,slowing] = float(b[endpoint])-float(a[endpoint])
            row = {"family":family,"block":block,"endpoint":endpoint}
            for visibility in ("early","late"):
                row[f"forecast_gain_{visibility}"] = mean(gains[visibility,b] for b in (False,True))
                row[f"forecast_gain_{visibility}_without_slowing"] = gains[visibility,False]
                row[f"forecast_gain_{visibility}_with_slowing"] = gains[visibility,True]
                row[f"slowing_gain_{visibility}"] = mean(float(group[visibility,mode,True][endpoint])-float(group[visibility,mode,False][endpoint]) for mode in (False,True))
            row["forecast_by_visibility_interaction"] = row["forecast_gain_late"]-row["forecast_gain_early"]
            contrasts.append(row)
    aggregate = []
    for family in ("crossing","oncoming","pooled"):
        for endpoint in endpoints:
            selected = [r for r in contrasts if r["endpoint"]==endpoint and (family=="pooled" or r["family"]==family)]
            if not selected:
                continue
            n = len(selected)
            for key in selected[0]:
                if key in ("family","block","endpoint"):
                    continue
                values = defaultdict(list)
                for row in selected:
                    values[row["family"]].append(row[key])
                aggregate.append({"family":family,"endpoint":endpoint,"contrast":key,"block_count":n,
                                  "mean":mean(r[key] for r in selected),
                                  "median":median(r[key] for r in selected),
                                  "min":min(r[key] for r in selected),"max":max(r[key] for r in selected),
                                  "positive":sum(r[key]>1e-9 for r in selected),"negative":sum(r[key]<-1e-9 for r in selected),
                                  "block_resample_interval":interval(values,170219)})
    timing = []
    for family in ("crossing","oncoming"):
        for condition in ("first_return_s","first_moving_track_s","first_moving_track_any_s","observed_lead_s"):
            changes = []
            for f,block in complete:
                if f != family:
                    continue
                group = groups[f,block]
                for forecast,slowing in ARMS:
                    early, late = (group[v,forecast,slowing].get(condition) for v in ("early","late"))
                    if early is not None and late is not None:
                        changes.append(late-early)
            if changes:
                timing.append({"family":family,"quantity":condition,"paired_arm_count":len(changes),
                               "min_late_minus_early":min(changes),"max_late_minus_early":max(changes),
                               "median_late_minus_early":median(changes)})
    travel = []
    for family, visibility, change in product(("crossing","oncoming"),("early","late"),("forecast","slowing")):
        time_gains = []
        for f, block in complete:
            if f != family:
                continue
            group = groups[f,block]
            for other in (False,True):
                settings = ((False,other),(True,other)) if change=="forecast" else ((other,False),(other,True))
                left, right = (group[(visibility,*s)] for s in settings)
                if left["outcome"]==right["outcome"]=="success":
                    time_gains.append(right["elapsed_s"]-left["elapsed_s"])
        if time_gains:
            travel.append({"family":family,"visibility":visibility,"change":change,
                           "both_success_count":len(time_gains),"median_on_minus_off_s":median(time_gains),
                           "mean_on_minus_off_s":mean(time_gains),"minimum":min(time_gains),"maximum":max(time_gains)})
    contacts = [r for r in episodes if "contact_actor_id" in r]
    contact_summary = {
        "episodes": len(contacts),
        "actor_ids": dict(Counter(r["contact_actor_id"] for r in contacts)),
        "surface_returns_at_terminal_range": [min(r["contact_actor_surface_returns"] for r in contacts),
                                              max(r["contact_actor_surface_returns"] for r in contacts)] if contacts else None,
        "supported_at_terminal": sum(r["contact_actor_supported_at_terminal"] for r in contacts),
        "rover_stationary_at_terminal": sum(r["contact_speed_m_s"]<=0.01 for r in contacts),
        "stationary_duration_s_median": median_or_none([r["stationary_before_contact_s"] for r in contacts]),
        "stationary_duration_s_range": [min(r["stationary_before_contact_s"] for r in contacts),
                                        max(r["stationary_before_contact_s"] for r in contacts)] if contacts else None,
        "median_first_post_activation_track_lead_s": median_or_none([r["contact_actor_first_post_activation_lead_s"] for r in contacts
                                                                    if r["contact_actor_first_post_activation_lead_s"] is not None]),
    }
    return {
        "scheduled_episodes":len(plan),"eligible_episodes":len(episodes),
        "status_counts":dict(Counter(s["technical_status"] for s in statuses)),
        "complete_blocks": [{"family":f,"block":b} for f,b in sorted(complete)],
        "init_state_max_within_block_difference":max_start_delta,
        "episode_status":statuses,"cells":cells,"timing_fidelity":timing,"travel_time_paired":travel,
        "contact_diagnostics":contact_summary,
        "contrasts":aggregate,"per_block_contrasts":contrasts,"episodes":episodes,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--additional-runs", type=Path, action="append", default=[])
    args = parser.parse_args()
    result = analyze([args.runs,*args.additional_runs])
    args.output.mkdir(parents=True,exist_ok=True)
    (args.output/"study_summary.json").write_text(json.dumps(result,indent=2,allow_nan=False)+"\n",encoding="utf-8")
    rows = result["episodes"]
    if rows:
        with (args.output/"episodes.csv").open("w",encoding="utf-8",newline="") as stream:
            keys = list(dict.fromkeys(k for row in rows for k in row))
            writer = csv.DictWriter(stream,fieldnames=keys)
            writer.writeheader()
            writer.writerows(rows)
    print(f"{result['eligible_episodes']} / {result['scheduled_episodes']} eligible episodes, {len(result['complete_blocks'])} complete matched blocks")


if __name__ == "__main__":
    main()
