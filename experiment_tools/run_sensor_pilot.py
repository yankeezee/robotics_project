"""Fresh-process oracle versus lidar+odometry development pilot."""
import argparse,concurrent.futures,csv,hashlib,json,subprocess,sys,zipfile
from pathlib import Path
from sensor_audit import audit_sensor_run
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'pedestrian_navigation'))
from tools.experiment_integrity import audit_pair,source_manifest

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',required=True,type=Path)
    p.add_argument('--family',default='interactive_oncoming');p.add_argument('--seed',type=int,default=110)
    p.add_argument('--timeout',type=float,default=75.)
    p.add_argument('--localization',choices=('wheel','wheel_gyro'),default='wheel')
    p.add_argument('--perceptions',nargs='+',choices=('oracle','lidar'),default=['oracle','lidar'])
    p.add_argument('--parameters',type=Path,default=ROOT/'pedestrian_navigation/config/yandex_interactive_v2.json')
    args=p.parse_args();out=args.output.resolve();out.mkdir(parents=True,exist_ok=False)
    freeze=source_manifest(ROOT)
    protocol=dict(role='development integration pilot; one seed, no statistical or production claims',family=args.family,seed=args.seed,
        timeout_s=args.timeout,perceptions=args.perceptions,localization=args.localization,shared_parameters=json.loads(args.parameters.read_text()),source_manifest=freeze,
        execution_sources={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in (Path(__file__),Path(__file__).with_name('sensor_audit.py'))})
    (out/'protocol.json').write_text(json.dumps(protocol,indent=2))
    audits={};summaries=[]
    def run(task):
        perception,mode=task;base=out/'raw'/perception/args.family/f'seed_{args.seed:06d}'/mode
        cmd=[sys.executable,str(ROOT/'pedestrian_navigation/run.py'),'--scenario',args.family,'--seed',str(args.seed),'--planner',mode,
            '--perception',perception,'--localization',args.localization,'--world','worlds/yandex_sensor_walkway.wbt','--parameters',str(args.parameters.resolve()),
            '--timeout',str(args.timeout),'--output-dir',str(base),'--port',str(12531 if mode=='reactive' else 12532),'--wall-timeout','480']
        result=subprocess.run(cmd,cwd=ROOT,capture_output=True,text=True)
        if result.returncode:raise RuntimeError(result.stdout+result.stderr)
        audit=audit_sensor_run(base)
        summary=json.loads((base/'summary.json').read_text())[0];summary['perception']=perception
        print(json.dumps({k:summary[k] for k in ('perception','planner','outcome','elapsed_s','min_pedestrian_clearance_m')}),flush=True)
        return base,summary,audit
    for perception in args.perceptions:
        with concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:
            for base,summary,audit in pool.map(run,[(perception,m) for m in ('reactive','predictive')]):
                summaries.append(summary);audits[base.relative_to(out).as_posix()]=audit
        base=out/'raw'/perception/args.family/f'seed_{args.seed:06d}'
        audits[perception+'_pair']=audit_pair(base/'reactive',base/'predictive')
    assert source_manifest(ROOT)==freeze,'Source changed during pilot'
    (out/'audit.json').write_text(json.dumps(audits,indent=2))
    keys=list(dict.fromkeys(k for s in summaries for k in s))
    with (out/'summary.csv').open('w',newline='',encoding='utf-8') as f:
        w=csv.DictWriter(f,fieldnames=keys);w.writeheader();w.writerows({k:json.dumps(v) if isinstance(v,(list,dict)) else v for k,v in s.items()} for s in summaries)
    with zipfile.ZipFile(out/'raw_logs.zip','w',zipfile.ZIP_DEFLATED) as z:
        for f in sorted((out/'raw').rglob('*')):
            if f.is_file():z.write(f,f.relative_to(out))
    (out/'artifact_manifest.json').write_text(json.dumps(dict(files={f.relative_to(out).as_posix():hashlib.sha256(f.read_bytes()).hexdigest() for f in sorted(out.rglob('*')) if f.is_file() and f.name!='artifact_manifest.json'}),indent=2))
    print('SENSOR_PILOT_COMPLETE',out)

if __name__=='__main__':main()
