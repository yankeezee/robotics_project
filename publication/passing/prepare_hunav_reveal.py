"""Prepare a paired native-versus-held LiDAR trial for three HuNavSim rover policies."""

import argparse
from copy import deepcopy
from hashlib import sha256
import json
from pathlib import Path
import shutil
import subprocess
import sys

from prepare_conflict_study import write, write_json


MODES = ("predictive", "early-local", "trajectory")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("study", type=Path)
    parser.add_argument("mask_source", type=Path)
    parser.add_argument("project", type=Path)
    parser.add_argument("runs", type=Path)
    args = parser.parse_args()
    here = Path(__file__).resolve().parent
    subprocess.run([sys.executable, here / "prepare_trajectory_study.py",
                    args.study, args.project, args.runs], check=True)
    nav = args.project / "pedestrian_navigation"
    mask = nav / "navigation/controlled_reveal.py"
    frozen_path = here.parent / "study_reference/fixed-speed/frozen_reveal_plan.json"
    frozen = json.loads(frozen_path.read_text(encoding="utf-8"))
    key = "pedestrian_navigation/navigation/controlled_reveal.py"
    if sha256(args.mask_source.read_bytes()).hexdigest() != frozen["source_hashes"][key]:
        raise ValueError("Mask source differs from the original release intervention")
    shutil.copyfile(args.mask_source, mask)
    controller = nav / "controllers/experiment_controller/experiment_controller.py"
    code = controller.read_text(encoding="utf-8")
    changes = {
        "from navigation.trajectory_passing import TrajectoryPassing":
            "from navigation.trajectory_passing import TrajectoryPassing\n"
            "from navigation.controlled_reveal import native_pedestrian_indices",
        "    pair_conflict_intervals = 0":
            "    if case['passing_mode'] == 'predictive':\n"
            "        yielding = None\n"
            "    first_native_frame = None\n"
            "    pair_conflict_intervals = 0",
        "            if valid:\n                tracks, ids = perception.update(t, estimated_pose, local_points, obstacles, case[\"half_width\"])":
            "            admitted = local_points\n"
            "            native = native_pedestrian_indices(raw, pose, actual_actors, obstacles, case['half_width']) if valid else []\n"
            "            if first_native_frame is None and len(native) >= 3:\n"
            "                first_native_frame = frame\n"
            "            release_frame = None if first_native_frame is None else first_native_frame + case['hold_frames']\n"
            "            mask_active = case['hold_frames'] > 0 and (release_frame is None or frame < release_frame)\n"
            "            suppressed = native if mask_active else []\n"
            "            if suppressed:\n"
            "                admitted = list(local_points)\n"
            "                for index in suppressed:\n"
            "                    admitted[index] = None\n"
            "            if valid:\n"
            "                tracks, ids = perception.update(t, estimated_pose, admitted, obstacles, case[\"half_width\"])",
        '                "passing": yielding.diagnostic if valid else {},':
            '                "passing": yielding.diagnostic if valid and yielding else {},\n'
            '                "reveal": {"first_native_frame": first_native_frame, "release_frame": release_frame,\n'
            '                           "active": mask_active, "native": native, "suppressed": suppressed},',
    }
    for old, new in changes.items():
        if code.count(old) != 1:
            raise ValueError(f"Unexpected frozen controller code near {old!r}")
        code = code.replace(old, new)
    write(controller, code)
    source = args.runs / "independent"
    template = json.loads((source / "plan.json").read_text(encoding="utf-8"))
    cohort = args.runs / "hunav-reveal"
    cohort.mkdir()
    cases = []
    for base in sorted(template, key=lambda case: case["block"]):
        if base["mode"] != "broad-local" or base["visibility"] != "late":
            continue
        for label, hold in (("native", 0), ("held", 7)):
            for mode in MODES:
                case = deepcopy(base)
                case.update(case_id=f"{base['block']:02d}-{label}-{mode}", passing_mode=mode,
                            hold_frames=hold, trajectory_passing=mode == "trajectory")
                trial = cohort / case["case_id"]
                trial.mkdir()
                write_json(trial / "meta.json", case)
                cases.append(case)
    if len(cases) != 18:
        raise ValueError("Expected 18 trials")
    for name in ("2.xml", "3.xml"):
        shutil.copyfile(source / name, cohort / name)
    write(cohort / "schedule.txt", "".join(case["case_id"] + "\n" for case in cases))
    write_json(cohort / "plan.json", cases)
    inputs = [controller, mask, args.runs / "run.sh"]
    inputs.extend(cohort / name for name in ("plan.json", "schedule.txt", "2.xml", "3.xml"))
    write_json(cohort / "freeze.json", {p.name: sha256(p.read_bytes()).hexdigest() for p in inputs})


if __name__ == "__main__":
    main()
