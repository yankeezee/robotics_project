"""Freeze paired comparisons of the original and trajectory-aware side choice."""

import argparse
from copy import deepcopy
from hashlib import sha256
import json
from pathlib import Path
import shutil
import subprocess
import sys

from prepare_conflict_study import write, write_json


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("study", type=Path)
    parser.add_argument("project", type=Path)
    parser.add_argument("runs", type=Path)
    parser.add_argument("--visibility-guard", action="store_true",
                        help="Also prepare the exploratory tall-screen approach-speed check.")
    args = parser.parse_args()
    here = Path(__file__).resolve().parent
    subprocess.run([sys.executable, here / "prepare_candidate_demos.py",
                    args.study, args.project, args.runs], check=True)
    nav = args.project / "pedestrian_navigation"
    policy = nav / "navigation/trajectory_passing.py"
    shutil.copyfile(here / policy.name, policy)
    controller = nav / "controllers/experiment_controller/experiment_controller.py"
    source = controller.read_text(encoding="utf-8")
    old = "AuditedPassing((start.x, start.y), tuple(case['goal']), p, case['conflict_trigger'], case['local_release'])"
    if source.count(old) != 1:
        raise ValueError("Unexpected frozen controller instantiation")
    new = ("(TrajectoryPassing((start.x, start.y), tuple(case['goal']), p)"
           " if case.get('trajectory_passing') else " + old + ")")
    source = source.replace(old, new).replace(
        "from navigation.candidate_audit import AuditedPassing",
        "from navigation.candidate_audit import AuditedPassing\nfrom navigation.trajectory_passing import TrajectoryPassing")
    if args.visibility_guard:
        anchor = '            cap_steps += cap_active'
        if source.count(anchor) != 1:
            raise ValueError("Unexpected frozen speed-cap block")
        source = source.replace(anchor, '            if case.get("visibility_guard") and yielding.state != "following_route":\n'
                                '                cap_active = False\n' + anchor)
    write(controller, source)
    group = args.runs / "trajectory-study"
    group.mkdir()
    candidate = args.runs / "candidate-demos"
    cases = json.loads((candidate / "plan.json").read_text(encoding="utf-8"))
    for profile, views in (("independent", ("late",)), ("moving-away", ("early", "late"))):
        source = json.loads((args.runs / profile / "plan.json").read_text(encoding="utf-8"))
        for case in source:
            if case["mode"] == "broad-local" and case["visibility"] in views and case["block"] == 0:
                cases.append(dict(case, demo=f"{profile}-{case['visibility']}"))
    paired = []
    for original in cases:
        for treatment in ("baseline", "trajectory"):
            case = deepcopy(original)
            case.update(case_id=f"{case['demo']}-{treatment}", trajectory_passing=treatment == "trajectory")
            directory = group / case["case_id"]
            directory.mkdir()
            write_json(directory / "meta.json", case)
            paired.append(case)
    if args.visibility_guard:
        guard_group = args.runs / "visibility-guard"
        guard_group.mkdir()
        guarded = []
        for original in cases:
            if original["demo"] not in ("independent-late", "moving-away-late"):
                continue
            case = deepcopy(original)
            case.update(case_id=f"{case['demo']}-guard", trajectory_passing=True, visibility_guard=True,
                        slowing=True, slow_zone=[-1.85, 0.24], slow_cap=0.12)
            directory = guard_group / case["case_id"]
            directory.mkdir()
            write_json(directory / "meta.json", case)
            guarded.append(case)
        for name in ("2.xml", "3.xml"):
            shutil.copyfile(candidate / name, guard_group / name)
        write(guard_group / "schedule.txt", "".join(case["case_id"] + "\n" for case in guarded))
        write_json(guard_group / "plan.json", guarded)
    for name in ("2.xml", "3.xml"):
        shutil.copyfile(candidate / name, group / name)
    write(group / "schedule.txt", "".join(case["case_id"] + "\n" for case in paired))
    write_json(group / "plan.json", paired)
    inputs = [controller, policy, nav / "navigation/track_aware.py", nav / "navigation/conflict_passing.py",
              nav / "navigation/candidate_audit.py", args.runs / "run.sh"]
    inputs.extend(group / name for name in ("plan.json", "schedule.txt", "2.xml", "3.xml"))
    write_json(group / "freeze.json", {file.name: sha256(file.read_bytes()).hexdigest() for file in inputs})
    if args.visibility_guard:
        guard_inputs = inputs[:-4] + [guard_group / name for name in ("plan.json", "schedule.txt", "2.xml", "3.xml")]
        write_json(guard_group / "freeze.json", {file.name: sha256(file.read_bytes()).hexdigest() for file in guard_inputs})


if __name__ == "__main__":
    main()
