"""Audited development smoke suite for optional 2/5-pedestrian Webots scenes.

These six pairs are development evidence, not a held-out performance estimate.
No parameters are tuned and failures remain in all outputs.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor,as_completed
from dataclasses import asdict
import csv
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import zipfile

ROOT=Path(__file__).resolve().parents[1]
REPO=ROOT.parent
sys.path.insert(0,str(ROOT))
from navigation.core import Parameters
from navigation.scenarios import make_scenario
from navigation.pedestrian_behaviors import validate_scripts
from tools.experiment_integrity import audit_pair,audit_trial,source_manifest,source_files


def write_json(path,value):
    path.write_text(json.dumps(value,indent=2,allow_nan=False)+'\n',encoding='utf-8')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-root',type=Path,default=REPO/'experiments/webots_multi_development_2026-11-29')
    parser.add_argument('--seed',type=int,default=30)
    parser.add_argument('--workers',type=int,choices=(1,2),default=2)
    parser.add_argument('--analyze-only',action='store_true',help='Audit and summarize completed raw logs without rerunning simulations.')
    args=parser.parse_args()
    out=args.output_root.resolve()
    if args.analyze_only:
        protocol=json.loads((out/'protocol.json').read_text())
        args.seed=protocol['seed']
        families=protocol['families']
        manifest=protocol['source_manifest']
        parameters=protocol['parameters']
    else:
        out.mkdir(parents=True,exist_ok=False)
        families=[f'multi_{kind}_{count}' for kind in ('crossing','oncoming','stop_turn') for count in (2,5)]
        cases=[make_scenario(f,args.seed) for f in families]
        manifest=source_manifest(REPO)
        parameters=asdict(Parameters())
        write_json(out/'parameters.json',parameters)
        write_json(out/'cases.json',[c.to_dict() for c in cases])
        write_json(out/'script_validation.json',{c.family:validate_scripts(c) for c in cases})
        write_json(out/'protocol.json',dict(phase='development',backend='webots',seed=args.seed,
            families=families,n_runs=len(families)*2,n_pairs=len(families),parameters=parameters,
            source_manifest=manifest,git_commit=subprocess.check_output(['git','rev-parse','HEAD'],cwd=REPO,text=True).strip(),
            changes='Optional multi-person script generator only; frozen planner/guidance/control parameters unchanged.',
            process_policy='One fresh Webots process per family/planner, fixed physics seed0, identical scripted paths per pair.',
            selection=f'One declared development seed{args.seed}, counts2 and5; neither tuning nor independent evaluation.',
            outcomes='Retain collisions, timeouts, close passes and infrastructure failures; do not select on success.',
            future_script_access='Only Supervisor; planners receive current positions and stable index IDs.'))
        with zipfile.ZipFile(out/'frozen_source.zip','w',zipfile.ZIP_DEFLATED) as archive:
            for p in source_files(REPO):
                archive.write(p,p.relative_to(REPO))
    jobs=[(f,m) for f in families for m in ('reactive','predictive')]
    def execute(index,job):
        family,mode=job
        if source_manifest(REPO)!=manifest:
            raise RuntimeError('Runtime source changed after development freeze')
        folder=out/'raw'/family/f'seed_{args.seed:06d}'/mode
        cmd=[sys.executable,str(ROOT/'run.py'),'--scenario',family,'--planner',mode,'--seed',str(args.seed),
             '--parameters',str(out/'parameters.json'),'--output-dir',str(folder),'--port',str(13700+index),'--snapshot']
        proc=subprocess.run(cmd,cwd=ROOT,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,encoding='utf-8',errors='replace')
        folder.mkdir(parents=True,exist_ok=True)
        (folder/'launcher.log').write_text(proc.stdout,encoding='utf-8')
        if proc.returncode:
            raise RuntimeError(f'Webots launch failed in {family}/{mode}: '+proc.stdout[-1000:])
        if json.loads((folder/'source_manifest.json').read_text())!=manifest:
            raise RuntimeError('Actual controller source differs from declared freeze')
        return dict(folder=folder,summary=json.loads((folder/'summary.json').read_text())[0],audit=audit_trial(folder))
    completed={}
    errors=[]
    if args.analyze_only:
        for family,mode in jobs:
            folder=out/'raw'/family/f'seed_{args.seed:06d}'/mode
            if json.loads((folder/'source_manifest.json').read_text())!=manifest:
                raise RuntimeError('Archived controller source differs from declared execution freeze')
            completed[(family,mode)]=dict(folder=folder,
                summary=json.loads((folder/'summary.json').read_text())[0],audit=audit_trial(folder))
    else:
        with ThreadPoolExecutor(max_workers=args.workers) as pool:
            pending={pool.submit(execute,i,job):job for i,job in enumerate(jobs)}
            for future in as_completed(pending):
                job=pending[future]
                try:
                    result=future.result()
                    completed[job]=result
                    summary=result['summary']
                    print(f"{len(completed)}/{len(jobs)} {job}: {summary['outcome']}, {summary['elapsed_s']:.3f}s, min gap {summary['min_pedestrian_clearance_m']:.3f}m",flush=True)
                except Exception as error:
                    errors.append(dict(family=job[0],planner=job[1],error=str(error)))
                    print('INFRASTRUCTURE_ERROR',errors[-1],flush=True)
                write_json(out/'progress.json',dict(completed=[dict(family=f,**r['summary']) for (f,m),r in completed.items()],errors=errors))
    write_json(out/'progress.json',dict(completed=[dict(family=f,**r['summary']) for (f,m),r in completed.items()],errors=errors))
    pair_audits=[]
    for family in families:
        if all((family,m) in completed for m in ('reactive','predictive')):
            pair_audits.append(audit_pair(*(completed[(family,m)]['folder'] for m in ('reactive','predictive'))))
    write_json(out/'integrity_audit.json',dict(trials=[r['audit'] for r in completed.values()],pairs=pair_audits,errors=errors))
    summaries=[completed[j]['summary'] for j in jobs if j in completed]
    if summaries:
        fields=[k for k in summaries[0] if k not in ('events_reached','collision_definition')]
        with (out/'summary.csv').open('w',newline='',encoding='utf-8') as f:
            writer=csv.DictWriter(f,fieldnames=fields,extrasaction='ignore')
            writer.writeheader()
            writer.writerows(summaries)
    write_json(out/'event_coverage.json',[dict(scenario=r['scenario'],planner=r['planner'],outcome=r['outcome'],events_reached=r['events_reached']) for r in summaries])
    # Archive raw scenes, observations, diagnostics, logs and source snapshots.
    with zipfile.ZipFile(out/'raw_logs.zip','w',zipfile.ZIP_DEFLATED) as archive:
        for p in sorted((out/'raw').rglob('*')):
            if p.is_file():
                archive.write(p,p.relative_to(out))
    if len(completed)==len(jobs):
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        import numpy as np
        fig,axes=plt.subplots(2,3,figsize=(13,7))
        metrics=[('success','Goal arrival (0/1)'),('collision','Collision (0/1)'),('elapsed_s','Elapsed until termination (s)'),
                 ('path_length_m','Path before termination (m)'),('min_pedestrian_clearance_m','Minimum boundary gap (m)'),('waiting_s','Waiting (s)')]
        x=np.arange(len(families))
        for ax,(key,label) in zip(axes.flat,metrics):
            for mode,shift,color in [('reactive',-.18,'#266c9f'),('predictive',.18,'#d8762c')]:
                vals=[]
                for family in families:
                    row=completed[(family,mode)]['summary']
                    vals.append(int(row['outcome']==key) if key in ('success','collision') else row[key])
                ax.bar(x+shift,vals,width=.36,color=color,label=mode)
            ax.set_title(label)
            ax.set_xticks(x,[f.replace('multi_','').replace('stop_turn','stop/turn').replace('_',' N=') for f in families],rotation=40,ha='right',fontsize=8)
            if key=='min_pedestrian_clearance_m':
                ax.axhline(.2,ls='--',color='red',lw=1)
        axes[0,0].legend()
        fig.suptitle(f'DEVELOPMENT only: one seed ({args.seed}), two/five scripted people; failed outcomes retained')
        fig.tight_layout()
        fig.savefig(out/'comparison.png',dpi=160)
        plt.close(fig)
    lines=['# Multi-pedestrian Webots development verification','',
           'This is a development smoke suite, not a held-out estimate of planner performance. It remains separate from the original 120-run evaluation.',
           '', '| Scenario | Planner | Outcome | Time (s) | Path (m) | Min gap (m) | Waiting (s) | Gap <0.20m |',
           '|---|---|---|---:|---:|---:|---:|---|']
    for row in summaries:
        lines.append(f"| {row['scenario']} | {row['planner']} | {row['outcome']} | {row['elapsed_s']:.3f} | {row['path_length_m']:.3f} | {row['min_pedestrian_clearance_m']:.3f} | {row['waiting_s']:.3f} | {row['clearance_violation']} |")
    lines+=['','Elapsed time and path above include failed runs through their termination; shorter collision runs are not efficient journeys. See `event_coverage.json`: an early collision can prevent later scripted events, so it is not evidence about those later behaviors.',
        '','Scripts are deterministic open-loop motion: crossing at separate stations; oncoming caravan with preserved separation; stop/turn followed by clearing back to the starting side. People never react to the robot.',
        '','`script_validation.json` checks complete piecewise trajectories for pedestrian-pedestrian clearance, wall containment, speed and non-overlap with the initial robot. It does not certify robot avoidance.',
        '',f'Completed {len(completed)}/{len(jobs)} trials, {len(pair_audits)} audited pairs; infrastructure errors: {len(errors)}.',
        '','Both planners retain identical parameters, robot, control limits and pedestrian scripts. Runtime snapshots and raw logs are in `raw_logs.zip`; parameters, seed, scene definitions and source hashes are adjacent.',
        '','![Development comparison](comparison.png)',
        '','Do not combine these observations with the report benchmark or tune on seeds6000РІР‚вЂњ6019. Future evaluation needs a new code freeze and unused reserved seeds.']
    (out/'RESULTS.md').write_text('\n'.join(lines)+'\n',encoding='utf-8')
    hashes={p.relative_to(out).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in out.rglob('*') if p.is_file() and 'raw' not in p.relative_to(out).parts and p.name!='artifact_manifest.json'}
    write_json(out/'artifact_manifest.json',dict(files=hashes))
    return 1 if errors else 0


if __name__=='__main__':
    raise SystemExit(main())
