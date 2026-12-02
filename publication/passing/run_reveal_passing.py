"""Re-run the fixed-speed Webots cohort with the published trajectory passing policy."""

import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys


HERE = Path(__file__).resolve().parent
PLAN = HERE.parent / "study_reference/fixed-speed/frozen_reveal_plan.json"


def prepare(source, project):
    shutil.copytree(source, project, ignore=shutil.ignore_patterns("__pycache__", ".pytest_cache", "results"))
    navigation = project / "pedestrian_navigation/navigation"
    for name in ("track_aware.py", "conflict_passing.py", "trajectory_passing.py"):
        shutil.copyfile(HERE / name, navigation / name)
    controller = project / "pedestrian_navigation/controllers/navigation_supervisor/navigation_supervisor.py"
    code = controller.read_text(encoding="utf-8")
    patches = {
        "from navigation.controlled_reveal import native_pedestrian_indices":
            "from navigation.controlled_reveal import native_pedestrian_indices\n"
            "from navigation.trajectory_passing import TrajectoryPassing",
        "        waypoint_index = 0\n        translation":
            "        waypoint_index = 0\n"
            "        passing_policy = TrajectoryPassing((scenario.start.x, scenario.start.y), scenario.goal, p)\n"
            "        translation",
        "else planner.command(obs,previous,dt)) if do_plan else Command()":
            "else passing_policy.command(planner,obs,previous,dt)) if do_plan else Command()",
        "                diagnostics.write(json.dumps(dict(time_s=elapsed, **diagnostic))":
            "                small_status = {}\n"
            "                if do_plan:\n"
            "                    small_status = {k: v for k, v in passing_policy.diagnostic.items()\n"
            "                                    if k != 'trajectory_selection'}\n"
            "                    search = passing_policy.diagnostic.get('trajectory_selection')\n"
            "                    if search is not None:\n"
            "                        small_status['target_search'] = {'selected': search['selected'],\n"
            "                            'statuses': [row['status'] for row in search['candidates']]}\n"
            "                diagnostic['trajectory_passing'] = {\n"
            "                    'state': passing_policy.state, 'target': passing_policy.target, **small_status}\n"
            "                diagnostics.write(json.dumps(dict(time_s=elapsed, **diagnostic))",
    }
    for old, new in patches.items():
        if code.count(old) != 1:
            raise ValueError(f"Unexpected source near {old!r}")
        code = code.replace(old, new)
    controller.write_text(code, encoding="utf-8", newline="\n")


def run(case, root, archival, project, webots, workers, index):
    name = f"{case['seed']}-{case['reveal_condition']}-predictive"
    original = archival / name / "attempt-01"
    if not (original / "summary.json").is_file():
        raise ValueError(f"Missing archived configuration in {original}")
    launch = json.loads((original / "launch_config.json").read_text(encoding="utf-8"))
    if launch["controlled_reveal_release_s"] != case["assigned_release_s"]:
        raise ValueError(f"Release schedule differs for case {name}")
    run_dir = root / name
    run_dir.mkdir()
    launch.update(output_dir=str(run_dir), world="worlds/yandex_sensor_walkway.wbt")
    config = run_dir / "launch_config.json"
    config.write_text(json.dumps(launch, indent=2), encoding="utf-8")
    env = dict(os.environ, NAV_RUN_CONFIG=str(config), WEBOTS_HOME=str(webots.parents[3]))
    env["PATH"] = str(Path(sys.executable).parent) + os.pathsep + env["PATH"]
    cmd = [str(webots), "--batch", "--mode=fast", "--stdout", "--stderr", "--minimize",
           "--no-rendering", f"--port={12740 + index % workers}",
           str(project / "pedestrian_navigation/worlds/yandex_sensor_walkway.wbt")]
    with (run_dir / "webots.log").open("w", encoding="utf-8") as log:
        process = subprocess.run(cmd, env=env, cwd=project / "pedestrian_navigation",
                                 stdout=log, stderr=subprocess.STDOUT, timeout=160)
    summary, = json.loads((run_dir / "summary.json").read_text(encoding="utf-8"))
    if process.returncode or summary["invalid_lidar_frames"]:
        raise ValueError(f"Webots failed or reported invalid scans for {name}")
    print(name, summary["outcome"], flush=True)
    return {**case, "path": name, "summary": summary}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("archival", type=Path)
    parser.add_argument("workspace", type=Path)
    parser.add_argument("--webots", type=Path, required=True)
    parser.add_argument("--workers", type=int, default=2)
    args = parser.parse_args()
    frozen = json.loads(PLAN.read_text(encoding="utf-8"))
    for relative, expected in frozen["source_hashes"].items():
        if relative == "experiment_tools/run_visibility_pilot.py":
            # The archive's source snapshot omits the original batch orchestrator.
            continue
        file = args.source / relative
        if hashlib.sha256(file.read_bytes()).hexdigest() != expected:
            raise ValueError(f"Frozen source differs: {file}")
    cases = [case for case in frozen["cases"] if case["planner"] == "predictive"]
    project = args.workspace / "source"
    prepare(args.source, project)
    results = args.workspace / "runs"
    results.mkdir()
    # Each worker owns a port. Consecutive trials in a slot run serially.
    def worker(slot):
        return [run(case, results, args.archival, project, args.webots.resolve(), args.workers, i)
                for i, case in enumerate(cases) if i % args.workers == slot]
    with ThreadPoolExecutor(max_workers=args.workers) as pool:
        done = [trial for batch in pool.map(worker, range(args.workers)) for trial in batch]
    (results / "attempts.json").write_text(json.dumps(done, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
