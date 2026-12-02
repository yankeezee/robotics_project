"""Freeze the 2-by-2 passing ablation and moving-away controls."""

import argparse
from copy import deepcopy
from hashlib import sha256
import json
from pathlib import Path
import random
import shutil
import subprocess
import sys


PROFILES = ("independent", "hesitation", "lane-change", "approach", "moving-away")
MODES = ("broad-full", "conflict-full", "broad-local", "conflict-local")


def write(path, content):
    path.write_text(content, encoding="utf-8", newline="\n")


def write_json(path, value):
    write(path, json.dumps(value, indent=2) + "\n")


def moving_away(case, restricted):
    case["starts_at"] = 0.0
    if not restricted:
        # Leave the lower lane open. In the initial control the row of cylinders
        # deflected even actors whose assigned goals pointed away from the rover.
        height = 0.30 if case["visibility"] == "early" else 1.20
        case["obstacles"] = [[0.06, 1.25, 0.18, height]]
    for i, actor in enumerate(case["actors"]):
        if restricted:
            actor.update(start=[-0.72 + 0.78 * i, -1.26], goal=[4.30, -1.26], heading=0.0, via=[])
        else:
            actor.update(start=[-0.20 + 1.15 * i, -0.95], goal=[4.30 + 0.85 * i, -0.95], heading=0.0, via=[])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("study", type=Path)
    parser.add_argument("project", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--restricted-away-pilot", action="store_true")
    args = parser.parse_args()
    here = Path(__file__).resolve().parent
    subprocess.run([sys.executable, here / "behavior_stress/prepare.py", args.study,
                    args.project, args.output, "--ungrouped"], check=True)
    nav = args.project / "pedestrian_navigation"
    shutil.copyfile(here / "conflict_passing.py", nav / "navigation/conflict_passing.py")
    controller = nav / "controllers/experiment_controller/experiment_controller.py"
    code = controller.read_text(encoding="utf-8")
    changes = {
        "from navigation.track_aware import TrackAwarePassing":
            "from navigation.conflict_passing import ConflictPassing",
        "TrackAwarePassing((start.x, start.y), tuple(case['goal']), p) if case['adaptive'] else None":
            "ConflictPassing((start.x, start.y), tuple(case['goal']), p, "
            "case['conflict_trigger'], case['local_release'])",
        '                "yield_state": yielding.state if yielding else None,':
            '                "yield_state": yielding.state if yielding else None,\n'
            '                "passing": yielding.diagnostic if valid else {},',
    }
    for old, new in changes.items():
        if code.count(old) != 1:
            raise ValueError(f"Unexpected frozen runner code near {old!r}")
        code = code.replace(old, new)
    write(controller, code)
    randomize = random.Random(681719)
    control_template = json.loads((args.output / "independent/plan.json").read_text(encoding="utf-8"))
    for profile in PROFILES:
        cohort = args.output / profile
        if profile == "moving-away":
            cohort.mkdir()
            source = args.output / "independent"
            for name in ("2.xml", "3.xml"):
                shutil.copyfile(source / name, cohort / name)
        else:
            source = cohort
        cases = []
        template = control_template if profile == "moving-away" else json.loads(
            (source / "plan.json").read_text(encoding="utf-8"))
        for item in template:
            if item["adaptive"] or item.get("mode"):
                continue
            for mode in MODES:
                case = deepcopy(item)
                case.update(
                    case_id=f"{profile}-{case['block']:02d}-{case['visibility']}-{mode}",
                    behavior_profile=profile, mode=mode, conflict_trigger=mode.startswith("conflict"),
                    local_release=mode.endswith("local"),
                )
                if profile == "moving-away":
                    moving_away(case, args.restricted_away_pilot)
                directory = cohort / case["case_id"]
                directory.mkdir()
                write_json(directory / "meta.json", case)
                cases.append(case)
        if len(cases) != 24:
            raise ValueError(f"{profile}: expected 24 trials, found {len(cases)}")
        randomize.shuffle(cases)
        write(cohort / "schedule.txt", "".join(case["case_id"] + "\n" for case in cases))
        write_json(cohort / "plan.json", cases)
    sources = {"controller": controller,
               "broad_policy": nav / "navigation/track_aware.py",
               "conflict_policy": nav / "navigation/conflict_passing.py",
               "launcher": args.output / "run.sh"}
    for profile in PROFILES:
        for name in ("plan.json", "schedule.txt", "2.xml", "3.xml"):
            sources[f"{profile}/{name}"] = args.output / profile / name
    write_json(args.output / "freeze.json",
               {name: sha256(path.read_bytes()).hexdigest() for name, path in sources.items()})


if __name__ == "__main__":
    main()
