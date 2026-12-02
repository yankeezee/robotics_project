"""Export native Webots views by replaying the recorded poses, without rerunning control."""

import json
import os
from pathlib import Path

from controller import Supervisor


def load(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


def cylinder(definition, x, y, radius, height, color):
    return f"""DEF {definition} Solid {{
      translation {x} {y} {height / 2}
      children [ Shape {{
        appearance PBRAppearance {{ baseColor {color} roughness 1 }}
        geometry Cylinder {{ radius {radius} height {height} subdivision 32 }}
      }} ]
    }}"""


def run():
    folder = Path(os.environ["CAPTURE_CASE"])
    output = Path(os.environ["CAPTURE_PREFIX"])
    case = load(folder / "meta.json")
    summary = load(folder / "summary.json")
    with (folder / "trace.jsonl").open(encoding="utf-8-sig") as file:
        rows = [json.loads(line) for line in file if line.strip()]
    supervisor = Supervisor()
    step = int(supervisor.getBasicTimeStep())
    robot = supervisor.getSelf()
    pose = robot.getField("translation")
    heading = robot.getField("rotation")
    z = load(folder / "initial_state.json")["position"][2]
    children = supervisor.getRoot().getField("children")
    for i, (x, y, radius, height) in enumerate(case["obstacles"]):
        children.importMFNodeFromString(-1, cylinder(f"WALL_{i}", x, y, radius, height, "0.91 0.51 0.24"))
    pedestrians = {}
    for ident, x, y, radius in rows[0]["pedestrians"]:
        name = f"PERSON_{ident}"
        children.importMFNodeFromString(-1, cylinder(name, x, y, radius, 0.9, "0.29 0.73 0.96"))
        pedestrians[ident] = supervisor.getFromDef(name).getField("translation")
    def update(row):
        x, y, yaw = row["robot"]
        pose.setSFVec3f([x, y, z])
        heading.setSFRotation([0, 0, 1, yaw])
        robot.resetPhysics()
        for ident, x, y, _ in row["pedestrians"]:
            pedestrians[ident].setSFVec3f([x, y, 0.45])

    scene = {"crossing": "Side opening", "oncoming": "Oncoming group"}[case["family"]]
    visibility = case["visibility"].capitalize()
    captures = (("", case["starts_at"] + .9), ("-closest", summary["closest_time_s"]))
    if "mode" in case:
        scene = f"{case['behavior_profile'].replace('-', ' ').title()} | {case['mode']}"
        transition = next((frame["t"] for frame in rows if frame["yield_state"] == "rejoining"), None)
        if transition is None:
            transition = next((frame["t"] for frame in rows if frame["yield_state"] == "moving_aside"), 5.0)
        captures = (("-decision", transition), ("-closest", summary["closest_time_s"]), ("-final", rows[-1]["t"]))
    for suffix, scheduled in captures:
        index, row = min(enumerate(rows), key=lambda sample: abs(sample[1]["t"] - scheduled))
        update(row)
        supervisor.setLabel(0, f"{scene}  |  {visibility} visibility", 0.024, 0.024, 0.045, 0xFFFFFF)
        supervisor.setLabel(1, f"HuNavSim pose replay  |  {row['t']:.3f} s", 0.024, 0.076, 0.033, 0xA3CDDF)
        for _ in range(4):
            if supervisor.step(step) == -1:
                raise RuntimeError("Webots ended during the image replay")
            update(row)
        supervisor.exportImage(f"{output}{suffix}.png", 97)
        if supervisor.step(step) == -1:
            raise RuntimeError("Webots ended before exporting the image")
        print(f"CAPTURE {folder.name} {index} {row['t']:.3f} {output.name}{suffix}.png", flush=True)
    supervisor.simulationQuit(0)


if __name__ == "__main__":
    run()
