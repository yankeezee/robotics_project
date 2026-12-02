"""Prepare an opt-in yielding trial from the frozen oncoming Webots overlay."""

import argparse
import json
from pathlib import Path
import shutil
import zipfile


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("study", type=Path)
    parser.add_argument("project", type=Path)
    parser.add_argument("runs", type=Path)
    parser.add_argument("blocks", type=int, nargs="+")
    args = parser.parse_args()
    here = Path(__file__).parent
    with zipfile.ZipFile(args.study / "oncoming_source_overlay.zip") as source:
        source.extractall(args.project)
    nav = args.project / "pedestrian_navigation"
    shutil.copyfile(here / "refuge_yield.py", nav / "navigation" / "refuge_yield.py")
    controller = nav / "controllers" / "experiment_controller" / "experiment_controller.py"
    code = controller.read_text(encoding="utf-8")
    changes = {
        "from navigation.routing import static_route":
            "from navigation.routing import static_route\nfrom navigation.refuge_yield import RefugeYield",
        "    for _ in range(8):":
            "    yielding = RefugeYield(case['refuge'], (start.x, start.y), tuple(case['goal']),\n"
            "                           obstacles, case['half_width'], p) if 'refuge' in case else None\n"
            "    for _ in range(8):",
        "            elif not valid:\n                command":
            "            elif not valid:\n                if yielding:\n"
            "                    yielding.hold_on_invalid_scan()\n                command",
        "                command = planner.command(obs, previous, dt)":
            "                command = (yielding.command(planner, obs, previous, dt) if yielding\n"
            "                           else planner.command(obs, previous, dt))",
        '                "cap_active": cap_active,':
            '                "yield_state": yielding.state if yielding else None,\n'
            '                "cap_active": cap_active,',
        '"waypoint": list(route[waypoint]),':
            '"waypoint": list(yielding.waypoint if yielding else route[waypoint]),',
        '        "route": route,':
            '        "route": route,\n        "yield_state": yielding.state if yielding else None,',
    }
    for old, new in changes.items():
        if code.count(old) != 1:
            raise ValueError(f"Unexpected frozen runner code near {old!r}")
        code = code.replace(old, new)
    controller.write_text(code, encoding="utf-8", newline="\n")

    frozen = args.study / "oncoming-runs" / "plan.json"
    cases = json.loads(frozen.read_text(encoding="utf-8"))
    cases = [case for case in cases if case["block"] in args.blocks
             and case["forecast"] and not case["slowing"]]
    args.runs.mkdir(parents=True, exist_ok=True)
    for case in cases:
        case.update(refuge=[-1.25, 0.88], timeout=48.0, capture=False)
        directory = args.runs / case["case_id"]
        directory.mkdir(exist_ok=True)
        (directory / "meta.json").write_text(json.dumps(case, indent=2) + "\n", encoding="utf-8")
    (args.runs / "schedule.txt").write_text(
        "".join(case["case_id"] + "\n" for case in cases), encoding="utf-8", newline="\n")
    (args.runs / "plan.json").write_text(json.dumps(cases, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
