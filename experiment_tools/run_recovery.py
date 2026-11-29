"""Freeze, run and audit paired Webots cases for a separately versioned controller.

Count 1 uses the original scenario families; larger counts use multi_* scripts.
Failed outcomes are observations. Infrastructure failures block completion.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor,as_completed
from dataclasses import asdict
from datetime import datetime,timezone
import hashlib
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import threading
import zipfile

HERE=Path(__file__).resolve().parent
REPO=HERE.parent
ROOT=REPO/'pedestrian_navigation'
sys.path.insert(0,str(ROOT))
sys.path.insert(0,str(HERE))
from navigation.core import Parameters
from navigation.scenarios import make_scenario
from tools.experiment_integrity import audit_pair,audit_trial,read_json,source_files,source_manifest
from analyze_recovery import analyze

MODES=('reactive','predictive')


def write_json(path,value):
    temp=path.with_suffix(path.suffix+'.tmp')
    temp.write_text(json.dumps(value,indent=2,allow_nan=False)+'\n',encoding='utf-8')
    os.replace(temp,path)


def scenario_names(families,counts):
    return [family if count==1 else f'multi_{family}_{count}' for family in families for count in counts]


def tool_manifest():
    return {p.relative_to(REPO).as_posix():hashlib.sha256(p.read_bytes()).hexdigest()
            for p in sorted(HERE.glob('*.py'))}


def validate_resume(protocol,seeds,scenarios,parameters,runtime,tooling,phase):
    expected=dict(seeds=seeds,scenarios=scenarios,parameters=parameters,
                  source_manifest=runtime,tool_manifest=tooling,phase=phase)
    mismatches=[key for key,value in expected.items() if protocol.get(key)!=value]
    if mismatches:
        raise ValueError('Resume refused; frozen fields differ: '+', '.join(mismatches))


def audit_folder(folder,scenario,seed,mode,parameters,manifest):
    if read_json(folder/'source_manifest.json')!=manifest:
        raise ValueError('Actual controller source differs from freeze')
    config=read_json(folder/'run_config.json')
    if (config['scenarios'],config['seed'],config['planner'],config['parameters'])!=([scenario],seed,mode,parameters):
        raise ValueError('Actual run configuration differs from frozen case')
    audit=audit_trial(folder)
    records=read_json(folder/'summary.json')
    if len(records)!=1 or (records[0]['scenario'],records[0]['seed'],records[0]['planner'])!=(scenario,seed,mode):
        raise ValueError('Actual summary differs from frozen case')
    return audit,records[0]


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--seed-start',type=int,default=30)
    p.add_argument('--trials',type=int,default=1)
    p.add_argument('--counts',type=int,nargs='+',choices=range(1,6),default=[1,2,5])
    p.add_argument('--families',nargs='+',choices=('crossing','oncoming','stop_turn'),default=['crossing','oncoming','stop_turn'])
    p.add_argument('--parameters',type=Path)
    p.add_argument('--output-root',type=Path,required=True)
    p.add_argument('--workers',type=int,choices=(1,2),default=2)
    p.add_argument('--development',action='store_true')
    p.add_argument('--resume',action='store_true')
    p.add_argument('--analyze-only',action='store_true',help='Audit completed frozen cases and regenerate reports; no simulation launches')
    p.add_argument('--webots')
    p.add_argument('--snapshot',action='store_true')
    p.add_argument('--wall-timeout',type=float,default=900)
    args=p.parse_args()
    if args.trials<1 or args.wall_timeout<=0 or args.seed_start<0:
        p.error('Use positive trials/watchdog and nonnegative seeds')
    if len(args.counts)!=len(set(args.counts)) or len(args.families)!=len(set(args.families)):
        p.error('Duplicate counts/families are not allowed')
    if not args.development and args.seed_start<8000:
        p.error('Prospective runs require unused reserved seeds >=8000; development needs --development')
    phase='development' if args.development else 'prospective_evaluation'
    out=args.output_root.resolve()
    seeds=list(range(args.seed_start,args.seed_start+args.trials))
    scenarios=scenario_names(args.families,args.counts)
    values=read_json(args.parameters) if args.parameters else {}
    parameters=asdict(Parameters(**values))
    runtime,tooling=source_manifest(REPO),tool_manifest()
    cases=[make_scenario(f,s).to_dict() for s in seeds for f in scenarios]
    if args.resume or args.analyze_only:
        protocol=read_json(out/'protocol.json')
        validate_resume(protocol,seeds,scenarios,parameters,runtime,tooling,phase)
        if read_json(out/'cases.json')!=json.loads(json.dumps(cases)):
            raise ValueError('Generated scenes differ from frozen cases')
    else:
        dirty=subprocess.check_output(['git','status','--porcelain'],cwd=REPO,text=True).strip()
        if dirty and not args.development:
            raise ValueError('Commit source/tools/config before prospective evaluation')
        out.mkdir(parents=True,exist_ok=False)
        protocol=dict(created_utc=datetime.now(timezone.utc).isoformat(),phase=phase,
            backend='webots',seeds=seeds,scenarios=scenarios,families=args.families,counts=args.counts,
            n_pairs=len(seeds)*len(scenarios),n_runs=2*len(seeds)*len(scenarios),
            parameters=parameters,source_manifest=runtime,tool_manifest=tooling,
            git_commit=subprocess.check_output(['git','rev-parse','HEAD'],cwd=REPO,text=True).strip(),
            dirty_status_at_freeze=dirty,python_executable=sys.executable,
            process_policy='One fresh Webots process for each individual trial; same initial state audited within pair',
            order_policy='Seed then scenario order; planner launch order alternates with seed parity',
            physics_seed_policy='World randomSeed0 fixed for both planners; seed controls deterministic pedestrian script',
            future_script_access='Supervisor only; planners receive current observations and stable IDs',
            metric_policy='Outcomes/gaps/waiting include failures; travel time/path use jointly successful pairs only',
            version_policy='Separate outputs from original120 evaluation and all failed development versions; no pooling')
        write_json(out/'protocol.json',protocol)
        write_json(out/'parameters.json',parameters)
        write_json(out/'cases.json',cases)
        with zipfile.ZipFile(out/'frozen_source.zip','w',zipfile.ZIP_DEFLATED) as z:
            for path in [*source_files(REPO),*sorted(HERE.glob('*.py'))]:
                z.write(path,path.relative_to(REPO))
    jobs=[(scenario,seed,mode) for seed in seeds for scenario in scenarios
          for mode in (MODES if seed%2==0 else tuple(reversed(MODES)))]
    completed={};errors=[];lock=threading.Lock();ports=set()

    def check_freeze():
        if source_manifest(REPO)!=runtime or tool_manifest()!=tooling:
            raise RuntimeError('Source changed after freeze; create a new version rather than mixing runs')

    def execute(job):
        scenario,seed,mode=job
        check_freeze()
        folder=out/'raw'/scenario/f'seed_{seed:06d}'/mode
        if folder.exists():
            if not (args.resume or args.analyze_only):
                raise FileExistsError(folder)
        else:
            if args.analyze_only:
                raise FileNotFoundError('Cannot analyze incomplete experiment: '+str(folder))
            with lock:
                while True:
                    with socket.socket() as sock:
                        sock.bind(('127.0.0.1',0));port=sock.getsockname()[1]
                    if port not in ports:
                        ports.add(port);break
            cmd=[sys.executable,str(ROOT/'run.py'),'--scenario',scenario,'--planner',mode,'--seed',str(seed),
                '--parameters',str(out/'parameters.json'),'--output-dir',str(folder),'--port',str(port),
                '--wall-timeout',str(args.wall_timeout)]
            if args.webots: cmd+=['--webots',args.webots]
            if args.snapshot: cmd+=['--snapshot']
            proc=subprocess.run(cmd,cwd=ROOT,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,
                                text=True,encoding='utf-8',errors='replace')
            if folder.exists():
                (folder/'launcher.log').write_text(proc.stdout,encoding='utf-8')
            if proc.returncode:
                raise RuntimeError(f'Infrastructure error in {job}: '+proc.stdout[-2000:])
        check_freeze()
        audit,summary=audit_folder(folder,scenario,seed,mode,parameters,runtime)
        return dict(folder=folder,audit=audit,summary=summary)

    def checkpoint(status):
        pairs=[]
        for scenario in scenarios:
            for seed in seeds:
                if all((scenario,seed,m) in completed for m in MODES):
                    pairs.append(audit_pair(*(completed[(scenario,seed,m)]['folder'] for m in MODES)))
        write_json(out/'integrity_audit.json',dict(trials=[r['audit'] for r in completed.values()],pairs=pairs,errors=errors))
        write_json(out/'progress.json',dict(status=status,completed_runs=len(completed),expected_runs=len(jobs),
            completed_pairs=len(pairs),completed=[dict(job=list(job),result=r['summary']) for job,r in sorted(completed.items())],errors=errors))

    with ThreadPoolExecutor(max_workers=args.workers) as pool:
        futures={pool.submit(execute,job):job for job in jobs}
        for future in as_completed(futures):
            job=futures[future]
            try:
                result=future.result();completed[job]=result
                r=result['summary']
                print(f"{len(completed)}/{len(jobs)} {job}: {r['outcome']} t={r['elapsed_s']:.3f}s gap={r['min_pedestrian_clearance_m']:.3f}m",flush=True)
            except Exception as error:
                errors.append(dict(job=list(job),error=str(error)))
                print('INFRASTRUCTURE_ERROR '+json.dumps(errors[-1]),flush=True)
            checkpoint('running')
    checkpoint('complete' if not errors and len(completed)==len(jobs) else 'incomplete')
    if errors or len(completed)!=len(jobs):
        raise RuntimeError('Incomplete experiment; inspect progress.json. Existing partial trial folders are never overwritten.')
    check_freeze()
    analyze(out)
    print(f'COMPLETE {len(jobs)//2} pairs / {len(jobs)} runs -> {out}',flush=True)


if __name__=='__main__':
    main()
