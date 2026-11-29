"""Summarize responsive-pedestrian DEVELOPMENT runs; retain failed outcomes."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import statistics
import zipfile

MODES=('reactive','predictive')
PED_METRICS=('pedestrian_yield_time_s','pedestrian_delay_s','pedestrian_path_length_m',
             'pedestrian_transition_count','pedestrian_constraint_violations')


def read_json(path):return json.loads(Path(path).read_text(encoding='utf-8'))


def write_json(path,value):
    Path(path).write_text(json.dumps(value,indent=2,allow_nan=False)+'\n',encoding='utf-8')


def save_csv(path,rows):
    if not rows:return
    fields=list(dict.fromkeys(k for row in rows for k in row))
    with Path(path).open('w',newline='',encoding='utf-8') as f:
        w=csv.DictWriter(f,fieldnames=fields);w.writeheader();w.writerows(rows)


def median(values):return statistics.median(values) if values else None


def summaries(records):
    pairs={}
    for row in records:
        key=row['scenario'],row['seed'];mode=row['planner']
        if mode not in MODES or mode in pairs.setdefault(key,{}):raise ValueError('Unknown mode or duplicate run')
        pairs[key][mode]=row
    if any(set(pair)!=set(MODES) for pair in pairs.values()):raise ValueError('Incomplete planner pair')
    tables=[];diffs=[]
    for family in sorted({key[0] for key in pairs}):
        group=[pair for key,pair in pairs.items() if key[0]==family]
        good=[pair for pair in group if all(pair[m]['outcome']=='success' for m in MODES)]
        for mode in MODES:
            rows=[pair[mode] for pair in group]
            result=dict(family=family,planner=mode,n=len(rows),successes=sum(r['outcome']=='success' for r in rows),
                success_rate=sum(r['outcome']=='success' for r in rows)/len(rows),
                collisions=sum(r['outcome']=='collision' for r in rows),timeouts=sum(r['outcome']=='timeout' for r in rows),
                clearance_violations=sum(r['clearance_violation'] for r in rows),both_success_pairs=len(good),
                median_time_both_success_s=median([p[mode]['elapsed_s'] for p in good]),
                median_path_both_success_m=median([p[mode]['path_length_m'] for p in good]),
                median_min_gap_all_m=median([r['min_pedestrian_clearance_m'] for r in rows]),
                worst_min_gap_all_m=min(r['min_pedestrian_clearance_m'] for r in rows),
                median_wait_all_s=median([r['waiting_s'] for r in rows]))
            for name in PED_METRICS:
                values=[r[name] for r in rows if isinstance(r.get(name),(int,float))]
                result['median_'+name]=median(values)
                if name=='pedestrian_constraint_violations':result['total_'+name]=sum(values)
            tables.append(result)
    for (family,seed),pair in sorted(pairs.items()):
        r,p=(pair[m] for m in MODES);good=r['outcome']==p['outcome']=='success'
        row=dict(family=family,seed=seed,reactive_outcome=r['outcome'],predictive_outcome=p['outcome'],both_success=good,
            delta_time_both_success_s=p['elapsed_s']-r['elapsed_s'] if good else None,
            delta_path_both_success_m=p['path_length_m']-r['path_length_m'] if good else None,
            delta_gap_all_m=p['min_pedestrian_clearance_m']-r['min_pedestrian_clearance_m'],
            delta_wait_all_s=p['waiting_s']-r['waiting_s'])
        for key in PED_METRICS:
            row['delta_'+key]=(p[key]-r[key]) if all(isinstance(v.get(key),(int,float)) for v in (r,p)) else None
        diffs.append(row)
    return tables,diffs,pairs


def plots(folder,tables,pairs):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import numpy as np
    families=sorted({r['family'] for r in tables});colors={'reactive':'#266c9f','predictive':'#d8762c'}
    fig,axes=plt.subplots(2,3,figsize=(15,8),layout='constrained')
    metrics=[('success_rate','Success rate: all outcomes'),('collisions','Collisions: all outcomes'),
        ('median_time_both_success_s','Travel time: jointly successful (s)'),
        ('median_path_both_success_m','Path: jointly successful (m)'),('worst_min_gap_all_m','Worst minimum gap: all (m)'),
        ('median_wait_all_s','Median robot waiting: all (s)')]
    for ax,(key,title) in zip(axes.flat,metrics):
        for mode,shift in [('reactive',-.18),('predictive',.18)]:
            values=[next(r[key] for r in tables if r['family']==family and r['planner']==mode) for family in families]
            ax.bar(np.arange(len(families))+shift,[np.nan if v is None else v for v in values],width=.36,color=colors[mode],label=mode)
            for i,v in enumerate(values):
                if v is None:ax.text(i+shift,.03,'n/a',rotation=90,transform=ax.get_xaxis_transform(),fontsize=8)
        # Explicit domain matters when every bar is n/a; text must not inflate the figure.
        ax.set_xlim(-.65,len(families)-.35)
        ax.set_xticks(range(len(families)),[f.replace('interactive_','').replace('_',' ') for f in families],rotation=35,ha='right',fontsize=8)
        ax.set_title(title,fontsize=10);ax.grid(axis='y',alpha=.2)
        if key=='success_rate':ax.set_ylim(0,1.1)
        if key=='worst_min_gap_all_m':ax.axhline(.2,color='red',ls='--',lw=1)
    axes[0,0].legend()
    fig.suptitle('DEVELOPMENT: responsive pedestrians, shared initial scenes; realised paths can differ')
    fig.savefig(folder/'comparison.png',dpi=160);fig.savefig(folder/'comparison.svg');plt.close(fig)
    fig,axes=plt.subplots(1,4,figsize=(15,4.8),layout='constrained')
    keys=[('elapsed_s','Travel time (s)',True),('path_length_m','Path length (m)',True),
          ('min_pedestrian_clearance_m','Minimum gap (m)',False),('waiting_s','Robot waiting (s)',False)]
    for ax,(key,title,joint) in zip(axes,keys):
        for i,family in enumerate(families):
            rows=[p for (f,s),p in pairs.items() if f==family and (not joint or all(p[m]['outcome']=='success' for m in MODES))]
            for pair in rows:
                ax.plot([i-.17,i+.17],[pair[m][key] for m in MODES],color='#a5aab0',lw=.8,zorder=1)
                for mode,shift in [('reactive',-.17),('predictive',.17)]:ax.scatter(i+shift,pair[mode][key],c=colors[mode],s=23,zorder=2)
            if not rows:ax.text(i,.05,'n/a',transform=ax.get_xaxis_transform(),ha='center',fontsize=8)
        ax.set_xlim(-.65,len(families)-.35);ax.set_title(title+('\nJoint successes only' if joint else '\nAll outcomes'),fontsize=10)
        ax.set_xticks(range(len(families)),[f.replace('interactive_','').replace('_',' ') for f in families],rotation=40,ha='right',fontsize=8)
        ax.grid(axis='y',alpha=.2)
    fig.suptitle('Paired seed links: grey lines connect the two robot policies, not identical realised pedestrian paths')
    fig.savefig(folder/'paired_metrics.png',dpi=160);fig.savefig(folder/'paired_metrics.svg');plt.close(fig)


def analyze(out):
    out=Path(out);protocol=read_json(out/'protocol.json');records=[]
    for family in protocol['families']:
        for seed in protocol['seeds']:
            for mode in MODES:
                folder=out/'raw'/family/f'seed_{seed:06d}'/mode
                data=read_json(folder/'summary.json')
                if len(data)!=1 or (data[0]['scenario'],data[0]['seed'],data[0]['planner'])!=(family,seed,mode):raise ValueError('Wrong/missing summary')
                records.extend(data)
    tables,diffs,pairs=summaries(records)
    folder=out/'analysis';folder.mkdir(exist_ok=True)
    save_csv(out/'summary.csv',[{k:json.dumps(v) if isinstance(v,(dict,list)) else v for k,v in r.items()} for r in records])
    save_csv(folder/'metrics_by_family.csv',tables);save_csv(folder/'paired_differences.csv',diffs)
    write_json(folder/'summary.json',dict(phase='development',metrics=tables,
        causal_scope='Shared initial scenes and behavioral rules; trajectories depend on robot actions and may diverge between modes.',
        pedestrian_metrics='Copied from controller summaries; robot motion/gaps independently audited by runner.'))
    plots(folder,tables,pairs)
    lines=['# Responsive-pedestrian DEVELOPMENT comparison','',
        f"{len(records)} runs /{len(pairs)} pairs, seeds {protocol['seeds']}. New scenes and controller configuration; separate from every previous benchmark.",'',
        '| Family | Planner | Success | Collisions | Timeouts | Margin violations | Time, joint successes(s) | Path, joint successes(m) | Worst gap, all(m) | Robot wait, all(s) | Ped. yield(s) | Ped. delay(s) |',
        '|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|']
    def fmt(v):return 'n/a' if v is None else f'{v:.3f}'
    for r in tables:
        lines.append(f"| {r['family']} | {r['planner']} | {r['successes']}/{r['n']} | {r['collisions']} | {r['timeouts']} | {r['clearance_violations']} | {fmt(r['median_time_both_success_s'])} | {fmt(r['median_path_both_success_m'])} | {fmt(r['worst_min_gap_all_m'])} | {fmt(r['median_wait_all_s'])} | {fmt(r['median_pedestrian_yield_time_s'])} | {fmt(r['median_pedestrian_delay_s'])} |")
    lines+=['','Same initial scene, parameters, robot limits, behavior rules and source are checked within each pair. Pedestrians respond to the robot, so realised positions and paths can differ. The comparison evaluates resulting interactions, not two robots replaying an identical pedestrian script.',
        '', 'Failed runs remain in success/collision/timeout, gap and waiting metrics. Time/path are compared only where both planners succeed. Waiting/delay in a failed trial are truncated by termination; report them with outcomes. Pedestrian summary measures are controller-reported and are not independent human comfort measurements.',
        '', 'No held-out or statistical significance claim is made. The 0.20 m monitor is a project threshold, not a certified safe distance. Grey paired lines connect seeds/initial conditions, not necessarily identical realised encounters.',
        '', '![Six metrics](analysis/comparison.png)','', '![Paired metrics](analysis/paired_metrics.png)','']
    (out/'RESULTS.md').write_text('\n'.join(lines),encoding='utf-8')
    with zipfile.ZipFile(out/'raw_logs.zip','w',zipfile.ZIP_DEFLATED) as z:
        for path in sorted((out/'raw').rglob('*')):
            if path.is_file():z.write(path,path.relative_to(out))
    paths=[p for p in out.rglob('*') if p.is_file() and p.name!='artifact_manifest.json']
    write_json(out/'artifact_manifest.json',dict(files={p.relative_to(out).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(paths)}))
    return tables


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',required=True,type=Path)
    analyze(p.parse_args().output)
