"""Freeze paired HuNavSim behavior variants on the oncoming corridor."""

import argparse
from copy import deepcopy
import hashlib
import json
from pathlib import Path
import random
import subprocess
import sys

PROFILES = ("independent", "hesitation", "lane-change", "approach")
BLOCKS = (0, 3, 7)


def tree(action):
    return f"""<root BTCPP_format="4" main_tree_to_execute="StudyMovement">
  <BehaviorTree ID="StudyMovement">
    <Fallback>
      <Sequence>
        <IsRobotClose agent_id="{{id}}" threshold="1.60"/>
        <Inverter><TimeExpiredCondition seconds="1.60" ts="{{dt}}" only_once="true"/></Inverter>
        {action}
      </Sequence>
      <Sequence>
        <Inverter><IsGoalReached agent_id="{{id}}"/></Inverter>
        <RegularNav agent_id="{{id}}" time_step="{{dt}}"/>
      </Sequence>
      <UpdateGoal agent_id="{{id}}"/>
    </Fallback>
  </BehaviorTree>
</root>
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("study", type=Path)
    parser.add_argument("project", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--profiles", nargs="+", choices=PROFILES, default=PROFILES)
    parser.add_argument("--ungrouped", action="store_true", help="Disable the HuNavSim group attraction.")
    args = parser.parse_args()
    here = Path(__file__).resolve().parent
    args.output.mkdir(parents=True, exist_ok=False)
    subprocess.run([sys.executable, here.parent / "prepare.py",
                    args.study, args.project, args.output / "template", *map(str, BLOCKS)], check=True)
    controller = args.project / "pedestrian_navigation/controllers/experiment_controller/experiment_controller.py"
    code = controller.read_text(encoding="utf-8")
    old = "    yielding = TrackAwarePassing((start.x, start.y), tuple(case['goal']), p)"
    assert code.count(old) == 1
    controller.write_text(code.replace(old, old + " if case['adaptive'] else None"),
                          encoding="utf-8", newline="\n")
    template = json.loads((args.output / "template/plan.json").read_text(encoding="utf-8"))
    normal = (args.study / "oncoming_behavior.xml").read_text(encoding="utf-8")
    responses = {
        "hesitation": tree('<SurprisedNav agent_id="{id}" time_step="{dt}"/>'),
        "approach": tree('<CuriousNav agent_id="{id}" time_step="{dt}" agent_vel="0.70" stop_distance="1.0"/>'),
    }
    randomize = random.Random(226055)
    for profile in args.profiles:
        cohort = args.output / profile
        cohort.mkdir()
        cases = []
        for item in template:
            for adaptive in (False, True):
                case = deepcopy(item)
                case["behavior_profile"] = profile
                case["adaptive"] = adaptive
                case["case_id"] = f"{profile}-{case['block']:02d}-{case['visibility']}-a{int(adaptive)}"
                if profile == "independent" or args.ungrouped:
                    for actor in case["actors"]:
                        actor["group"] = -1
                if profile == "lane-change":
                    case["actors"][1]["via"].append([-1.40, 0.65])
                trials = cohort / case["case_id"]
                trials.mkdir()
                (trials / "meta.json").write_text(json.dumps(case, indent=2) + "\n", encoding="utf-8")
                cases.append(case)
        randomize.shuffle(cases)
        (cohort / "schedule.txt").write_text("".join(c["case_id"] + "\n" for c in cases),
                                             encoding="utf-8", newline="\n")
        (cohort / "plan.json").write_text(json.dumps(cases, indent=2) + "\n", encoding="utf-8")
        (cohort / "2.xml").write_text(normal, encoding="utf-8", newline="\n")
        (cohort / "3.xml").write_text(responses.get(profile, normal), encoding="utf-8", newline="\n")
    runner = (args.study / "run_study.sh").read_text(encoding="utf-8")
    assert 'cp /study/oncoming_behavior.xml "$tree_dir/study__agent_${id}_bt.xml"' in runner
    runner = runner.replace('cp /study/oncoming_behavior.xml', 'cp "$runs/$id.xml"')
    if args.ungrouped:
        # A previous manager hung during shutdown. Bound cleanup after Webots returns.
        stop = '        kill -TERM "$manager_pid" 2>/dev/null'
        runner = runner.replace(stop, '        (sleep 3; kill -KILL "$manager_pid" 2>/dev/null || true) &\n' + stop)
    (args.output / "run.sh").write_text(runner, encoding="utf-8", newline="\n")
    sources = {"controller": controller,
               "adaptive_policy": args.project / "pedestrian_navigation/navigation/track_aware.py",
               "launcher": args.output / "run.sh"}
    for profile in args.profiles:
        for name in ("plan.json", "schedule.txt", "2.xml", "3.xml"):
            sources[f"{profile}/{name}"] = args.output / profile / name
    hashes = {name: hashlib.sha256(path.read_bytes()).hexdigest() for name, path in sources.items()}
    (args.output / "freeze.json").write_text(json.dumps(hashes, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
