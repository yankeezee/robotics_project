"""Actual Webots empty/static controls with raw command and metric checks."""
from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict
import csv
import hashlib
import json
import math
from pathlib import Path
import subprocess
import sys
import zipfile

REPO=Path(__file__).resolve().parents[2]
ROOT=REPO/'pedestrian_navigation'
sys.path.insert(0,str(ROOT))
from navigation.core import Parameters,Command,wheel_speeds
from tools.experiment_integrity import source_manifest,audit_pair


def main():
    out=REPO/'experiments/webots_recovery_v9_controls'
    out.mkdir(exist_ok=False)
    p=Parameters(**json.loads((ROOT/'config/recovery_v9.json').read_text()))
    frozen=source_manifest(REPO)
    jobs=[(family,mode) for family in ('empty','static') for mode in ('reactive','predictive')]
    def execute(job):
        family,mode=job;folder=out/'raw'/family/mode
        command=[sys.executable,str(ROOT/'run.py'),'--scenario',family,'--planner',mode,'--seed','30',
                 '--parameters',str(ROOT/'config/recovery_v9.json'),'--output-dir',str(folder),
                 '--port',str(15600+jobs.index(job))]
        result=subprocess.run(command,cwd=ROOT,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,encoding='utf-8',errors='replace')
        if folder.exists(): (folder/'launcher.log').write_text(result.stdout,encoding='utf-8')
        if result.returncode: raise RuntimeError(result.stdout[-2000:])
        assert source_manifest(REPO)==frozen
        assert json.loads((folder/'source_manifest.json').read_text())==frozen
        trial=next(folder.glob('00_*'));summary=json.loads((trial/'summary.json').read_text())
        rows=list(csv.DictReader((trial/'trajectory.csv').open()))
        previous=Command();maximum=0.
        for i,row in enumerate(rows[:-1]):
            assert abs(float(row['time_s'])-i*.064)<1e-6
            cmd=Command(float(row['command_v_m_s']),float(row['command_omega_rad_s']))
            maximum=max(maximum,-cmd.v,cmd.v-p.max_speed,abs(cmd.omega)-p.max_turn_rate,
                max(map(abs,wheel_speeds(cmd,p)))-p.max_wheel_speed,
                abs(cmd.v-previous.v)-p.max_acceleration*.064,
                abs(cmd.omega-previous.omega)-p.max_angular_acceleration*.064)
            previous=cmd
        assert maximum<1e-8
        path=sum(math.hypot(float(b['x_m'])-float(a['x_m']),float(b['y_m'])-float(a['y_m'])) for a,b in zip(rows,rows[1:]))
        wait=sum(.064 for row in rows[1:] if float(row['speed_m_s'])<p.waiting_speed)
        assert abs(path-summary['path_length_m'])<1e-6
        assert abs(wait-summary['waiting_s'])<1e-6
        assert summary['outcome']=='success'
        assert float(rows[-1]['goal_distance_m'])<=p.goal_tolerance
        assert summary['min_obstacle_clearance_m']>=p.safety_margin
        return dict(summary=summary,max_command_bound_excess=maximum,path_wait_recomputed=True)
    with ThreadPoolExecutor(max_workers=2) as pool: records=list(pool.map(execute,jobs))
    pairs=[audit_pair(out/'raw'/family/'reactive',out/'raw'/family/'predictive') for family in ('empty','static')]
    protocol=dict(phase='development_controls',parameters=asdict(p),source_manifest=frozen,
        cases=jobs,seed=30,records=records,pairs=pairs,
        role='Empty/static live regressions, separate from pedestrian evaluation')
    (out/'verification.json').write_text(json.dumps(protocol,indent=2))
    with zipfile.ZipFile(out/'raw_logs.zip','w',zipfile.ZIP_DEFLATED) as z:
        for path in sorted((out/'raw').rglob('*')):
            if path.is_file(): z.write(path,path.relative_to(out))
    lines=['# V9 empty and static Webots controls','',
        'Four fresh actual Webots runs; two paired controls. All succeed. Raw command limits, path/wait recomputation, goal tolerance, static clearance and identical starting states were checked. No pedestrian metrics are defined for these controls.','']
    for r in records:
        s=r['summary'];lines.append(f"- {s['scenario']} / {s['planner']}: {s['outcome']}, {s['elapsed_s']:.3f}s, path {s['path_length_m']:.3f}m, minimum static/wall gap {s['min_obstacle_clearance_m']:.3f}m.")
    (out/'RESULTS.md').write_text('\n'.join(lines)+'\n')
    hashes={x.relative_to(out).as_posix():hashlib.sha256(x.read_bytes()).hexdigest() for x in out.rglob('*') if x.is_file()}
    (out/'artifact_manifest.json').write_text(json.dumps(dict(files=hashes),indent=2))
    print(json.dumps(records,indent=2))


if __name__=='__main__': main()
