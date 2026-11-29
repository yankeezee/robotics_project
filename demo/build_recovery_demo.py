"""Render three selected five-person recorded cases in Webots, same playback speed."""
import argparse
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import zipfile

ROOT=Path(__file__).resolve().parent
REPO=ROOT.parent
sys.path.insert(0,str(REPO/'pedestrian_navigation'))
from run import find_webots


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--experiment',required=True,type=Path)
    p.add_argument('--seed',type=int,default=8000)
    p.add_argument('--count',type=int,default=5)
    p.add_argument('--ffmpeg',required=True)
    p.add_argument('--output',type=Path,default=REPO/'deliverables/recovery/video')
    p.add_argument('--preview',action='store_true')
    args=p.parse_args()
    experiment=args.experiment.resolve()
    cases=[(f'multi_{f}_{args.count}' if args.count>1 else f,args.seed) for f in ('crossing','oncoming','stop_turn')]
    with (experiment/'summary.csv').open(encoding='utf-8',newline='') as f:
        rows=list(csv.DictReader(f))
    total=0
    for scenario,seed in cases:
        group=[r for r in rows if r['scenario']==scenario and int(r['seed'])==seed]
        if len(group)!=2: raise ValueError('Missing complete selected pair: '+scenario)
        total+=max(float(r['elapsed_s']) for r in group)
    speed=max(1.25,math.ceil(total/130*4)/4)
    args.output.mkdir(parents=True,exist_ok=True)
    env=os.environ.copy()
    env.update(NAV_DEMO_OUTPUT=str(args.output.resolve()),NAV_FFMPEG=str(Path(args.ffmpeg).resolve()),
        NAV_DEMO_TEST='1' if args.preview else '0',NAV_DEMO_EXPERIMENT=str(experiment),
        NAV_DEMO_CASES=json.dumps(cases),NAV_DEMO_SPEED=str(speed))
    env['PATH']=str(Path(sys.executable).parent)+os.pathsep+env.get('PATH','')
    cmd=[find_webots(),'--batch','--mode=fast','--minimize','--no-rendering','--stdout','--stderr',
        '--port=12491',str(ROOT/'worlds/recovery_comparison.wbt')]
    with (args.output/'render.log').open('w',encoding='utf-8') as log:
        process=subprocess.Popen(cmd,env=env,cwd=ROOT,stdout=log,stderr=subprocess.STDOUT)
        try: status=process.wait(timeout=1800)
        except (KeyboardInterrupt,subprocess.TimeoutExpired):
            if os.name=='nt': subprocess.run(['taskkill','/PID',str(process.pid),'/T','/F'],capture_output=True)
            else: process.terminate()
            raise
    if status: raise RuntimeError((args.output/'render.log').read_text(errors='replace'))
    if not args.preview:
        sources=[ROOT/'build_recovery_demo.py',ROOT/'controllers/recovery_replay/recovery_replay.py',ROOT/'worlds/recovery_comparison.wbt']
        with zipfile.ZipFile(args.output/'renderer_source.zip','w',zipfile.ZIP_DEFLATED) as z:
            for path in sources: z.write(path,path.relative_to(REPO))
        manifest=args.output/'demo_manifest.json';v=json.loads(manifest.read_text())
        v['experiment']=experiment.relative_to(REPO).as_posix()
        v['renderer_source_hashes']={path.relative_to(REPO).as_posix():hashlib.sha256(path.read_bytes()).hexdigest() for path in sources}
        v['renderer_archive_sha256']=hashlib.sha256((args.output/'renderer_source.zip').read_bytes()).hexdigest()
        manifest.write_bytes((json.dumps(v,indent=2)+'\n').encode('utf-8'))
        print('Completed',v['duration_s'],'seconds, playback',speed)


if __name__=='__main__': main()
