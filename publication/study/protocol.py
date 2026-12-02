"""Freeze a paired Webots/HuNavSim case plan before running a batch."""
import argparse
from itertools import product
import json
import math
from pathlib import Path
import random


def build_case(family, block, visibility, forecast, slowing, phase):
    family_index = ("crossing", "oncoming").index(family)
    if phase == "calibration":
        start_x = -2.35
        timing_offset = (block - 1) * 0.24
    else:
        rng = random.Random(924100 + 100*family_index + block)
        start_x = -2.35 + rng.uniform(-0.035, 0.035)
        timing_offset = (block-3.5)*0.073 + rng.uniform(-0.015,0.015)
    height = 0.3 if visibility == "early" else 1.2
    if family == "crossing":
        actors = [{"id": 2, "group": -1, "start":[0,-1.30], "goal":[0,1.35],
                   "heading":math.pi/2, "radius":0.25}]
        obstacles = [[x,-0.72,0.18,height] for x in (-1.52,-1.22,-0.92,-0.62,-0.32)]
        starts_at = 6.75 + timing_offset
        slow_zone = [-1.22,0.20]
    else:
        actors = [{"id": 2,"group":1,"start":[1.30,-1.13],"via":[[-0.74,-1.15]],"goal":[-3.95,-0.22],"heading":math.pi,
                   "radius":0.20,"behavior_radius":0.25},
                  {"id": 3,"group":1,"start":[1.88,-1.19],"via":[[-0.77,-1.16]],"goal":[-3.46,-0.70],"heading":math.pi,
                   "radius":0.20,"behavior_radius":0.25}]
        obstacles = [[x,-0.73,0.17,height] for x in (-0.40,-0.10,0.20,0.50,0.80,1.10)]
        obstacles.append((0.06,1.25,0.18,1.2))
        starts_at = 3.95 + timing_offset
        slow_zone = [-1.35,0.24]
    return {
        "case_id": f"{family}-{block:02d}-{visibility}-f{int(forecast)}s{int(slowing)}",
        "phase":phase, "family":family, "block":block, "visibility":visibility,
        "forecast":forecast,"slowing":slowing, "start":[start_x,0,0], "goal":[1.6,0],
        "robot_radius":0.4, "half_width":1.6, "pedestrian_speed":0.7,
        "starts_at":starts_at, "actors":actors,"obstacles":obstacles,"slow_zone":slow_zone,
        "slow_cap":0.16,"timeout":35.0,"horizon_s":2.0,"capture":block == (1 if phase == "calibration" else 3),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("phase", choices=("calibration", "main"))
    parser.add_argument("output", type=Path)
    parser.add_argument("--family", choices=("crossing", "oncoming"))
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    design = random.Random(481953 + (args.phase == "main"))
    blocks = (0, 1, 2) if args.phase == "calibration" else range(8)
    arms = ((False,False),(True,False)) if args.phase == "calibration" else tuple(product((False,True),repeat=2))
    cases = []
    families = (args.family,) if args.family else ("crossing", "oncoming")
    for family, block in product(families, blocks):
        labels = list(product(("early","late"), arms))
        design.shuffle(labels)
        for visibility, (forecast,slowing) in labels:
            case = build_case(family,block,visibility,forecast,slowing,args.phase)
            path = args.output/case["case_id"]
            path.mkdir()
            (path/"meta.json").write_text(json.dumps(case,indent=2)+"\n", encoding="utf-8")
            cases.append(case)
    (args.output/"plan.json").write_text(json.dumps(cases,indent=2)+"\n", encoding="utf-8")
    (args.output/"schedule.txt").write_text("".join(case["case_id"]+"\n" for case in cases), encoding="utf-8", newline="\n")
    print(f"{args.phase}: {len(cases)} scheduled cases")


if __name__ == "__main__":
    main()
