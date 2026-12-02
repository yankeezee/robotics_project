"""Prepare the adaptive passing policy on the frozen Webots rover overlay."""

import argparse
import json
from pathlib import Path
import shutil
import subprocess
import sys


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("study", type=Path)
    parser.add_argument("project", type=Path)
    parser.add_argument("runs", type=Path)
    parser.add_argument("blocks", type=int, nargs="+")
    parser.add_argument("--empty", action="store_true", help="Run the same corridor without pedestrians.")
    parser.add_argument("--mirror", action="store_true", help="Mirror the scene across the corridor axis.")
    args = parser.parse_args()
    here = Path(__file__).resolve().parent
    subprocess.run([sys.executable, here.parent / "yielding" / "prepare.py",
                    args.study, args.project, args.runs, *map(str, args.blocks)], check=True)
    nav = args.project / "pedestrian_navigation"
    shutil.copyfile(here / "track_aware.py", nav / "navigation" / "track_aware.py")
    controller = nav / "controllers/experiment_controller/experiment_controller.py"
    text = controller.read_text(encoding="utf-8").replace(
        "from navigation.refuge_yield import RefugeYield",
        "from navigation.track_aware import TrackAwarePassing"
    ).replace(
        "    yielding = RefugeYield(case['refuge'], (start.x, start.y), tuple(case['goal']),\n"
        "                           obstacles, case['half_width'], p) if 'refuge' in case else None",
        "    yielding = TrackAwarePassing((start.x, start.y), tuple(case['goal']), p)"
    )
    if "TrackAwarePassing(" not in text:
        raise ValueError("Could not attach the passing policy to the frozen rover")
    if args.empty:
        text = text.replace("            if returns[0]", "            if (returns or [0])[0]")
        text = text.replace("            if actor_matched[0] and returns[0]", "            if any(actor_matched) and returns[0]")
        text = text.replace('"pedestrian_returns": returns[0]', '"pedestrian_returns": (returns or [0])[0]')
        text = text.replace("            human.step(frame, t, pose, velocity)",
                            "            if actual_actors:\n                human.step(frame, t, pose, velocity)")
        text = text.replace("    write_json(output/\"summary.json\", metrics)",
                            "    if not case['actors']:\n        metrics['min_pedestrian_clearance_m'] = None\n"
                            "    write_json(output/\"summary.json\", metrics)")
        text = text.replace('"gap": gap,', '"gap": gap if actual_actors else None,')
    controller.write_text(text, encoding="utf-8", newline="\n")
    plan = args.runs / "plan.json"
    cases = json.loads(plan.read_text(encoding="utf-8"))
    for case in cases:
        del case["refuge"]
        case["timeout"] = 35.0
        if args.empty:
            case["actors"] = []
        if args.mirror:
            case["start"][1] *= -1
            case["start"][2] *= -1
            case["goal"][1] *= -1
            for obstacle in case["obstacles"]:
                obstacle[1] *= -1
            for actor in case["actors"]:
                actor["start"][1] *= -1
                actor["goal"][1] *= -1
                actor["heading"] *= -1
                for point in actor["via"]:
                    point[1] *= -1
        (args.runs / case["case_id"] / "meta.json").write_text(json.dumps(case, indent=2) + "\n", encoding="utf-8")
    plan.write_text(json.dumps(cases, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
