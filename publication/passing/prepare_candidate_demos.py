"""Prepare diagnostic Webots/HuNavSim cases with recorded target scoring."""

import argparse
from copy import deepcopy
from hashlib import sha256
import json
from pathlib import Path
import shutil
import subprocess
import sys

from prepare_conflict_study import write, write_json


AUDITED_WRAPPER = '''from navigation.conflict_passing import ConflictPassing


class AuditedPassing(ConflictPassing):
    def choose_side(self, obs, traffic):
        candidates = []
        choice = super().choose_side(obs, traffic, audit=candidates)
        p = self.parameters
        self.diagnostic["candidate_selection"] = {
            "pose": [obs.pose.x, obs.pose.y, obs.pose.yaw],
            "map_required_m": p.robot_radius + p.safety_margin + p.route_buffer,
            "track_required_m": p.robot_radius + p.safety_margin,
            "tracks": [[actor.x, actor.y, actor.radius, vx, vy] for actor, vx, vy in traffic],
            "candidates": candidates,
            "selected": choice,
        }
        return choice
'''


def mirror(case):
    case["start"][1] *= -1
    case["start"][2] *= -1
    case["goal"][1] *= -1
    for obstacle in case["obstacles"]:
        obstacle[1] *= -1
    for actor in case["actors"]:
        actor["heading"] *= -1
        for point in (actor["start"], actor["goal"], *actor["via"]):
            point[1] *= -1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("study", type=Path)
    parser.add_argument("project", type=Path)
    parser.add_argument("runs", type=Path)
    args = parser.parse_args()
    here = Path(__file__).resolve().parent
    subprocess.run([sys.executable, here / "prepare_conflict_study.py",
                    args.study, args.project, args.runs], check=True)
    navigation = args.project / "pedestrian_navigation"
    wrapper = navigation / "navigation/candidate_audit.py"
    write(wrapper, AUDITED_WRAPPER)
    controller = navigation / "controllers/experiment_controller/experiment_controller.py"
    source = controller.read_text(encoding="utf-8")
    old_import = "from navigation.conflict_passing import ConflictPassing"
    if source.count(old_import) != 1:
        raise ValueError("Unexpected frozen controller import")
    write(controller, source.replace(old_import, "from navigation.candidate_audit import AuditedPassing")
          .replace("ConflictPassing(", "AuditedPassing("))
    template = args.runs / "independent"
    cases = json.loads((template / "plan.json").read_text(encoding="utf-8"))
    reference = next(case for case in cases if case["mode"] == "broad-local"
                     and case["visibility"] == "early" and case["block"] == 0)
    group = args.runs / "candidate-demos"
    group.mkdir()
    variants = []
    for name in ("reference", "mirrored", "shifted-bollard", "upstream-bollard"):
        case = deepcopy(reference)
        case.update(case_id=f"target-{name}", demo=name)
        if name == "mirrored":
            mirror(case)
        if name in ("shifted-bollard", "upstream-bollard"):
            case["obstacles"][-1][0] = -0.10 if name == "shifted-bollard" else -0.65
        folder = group / case["case_id"]
        folder.mkdir()
        write_json(folder / "meta.json", case)
        variants.append(case)
    for name in ("2.xml", "3.xml"):
        shutil.copyfile(template / name, group / name)
    write(group / "schedule.txt", "".join(case["case_id"] + "\n" for case in variants))
    write_json(group / "plan.json", variants)
    source_files = [controller, wrapper, navigation / "navigation/track_aware.py",
                    navigation / "navigation/conflict_passing.py"]
    plan_files = [group / name for name in ("plan.json", "schedule.txt", "2.xml", "3.xml")]
    write_json(group / "freeze.json",
               {file.name: sha256(file.read_bytes()).hexdigest() for file in source_files + plan_files})


if __name__ == "__main__":
    main()
