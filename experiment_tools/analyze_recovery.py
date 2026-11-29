"""Descriptive paired summaries for a recovery version; preserve every outcome."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import statistics
import zipfile

MODES=('reactive','predictive')
COLORS={'reactive':'#266c9f','predictive':'#d8762c'}


def read_json(path):
    return json.loads(Path(path).read_text(encoding='utf-8'))


def write_json(path,value):
    Path(path).write_text(json.dumps(value,indent=2,allow_nan=False)+'\n',encoding='utf-8')


def save_csv(path,rows):
    if not rows:
        return
    with Path(path).open('w',newline='',encoding='utf-8') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)


def median(values):
    return statistics.median(values) if values else None


def decode_family(scenario):
    if scenario.startswith('multi_'):
        family,count=scenario[6:].rsplit('_',1)
        return family,int(count)
    return scenario,1


def summarize(records):
    """Pure helper: outcomes stay unconditional; efficiency needs paired success."""
    groups={}
    for row in records:
        family,count=decode_family(row['scenario'])
        key=(family,count,row['seed'])
        if row['planner'] in groups.setdefault(key,{}):
            raise ValueError(f'Duplicate run: {key}/{row["planner"]}')
        groups[key][row['planner']]=row
    if any(set(pair)!=set(MODES) for pair in groups.values()):
        raise ValueError('Incomplete planner pair')
    summaries=[]; differences=[]
    for family,count in sorted({key[:2] for key in groups}):
        pairs=[pair for key,pair in groups.items() if key[:2]==(family,count)]
        both=[pair for pair in pairs if all(pair[m]['outcome']=='success' for m in MODES)]
        for mode in MODES:
            rows=[pair[mode] for pair in pairs]
            gaps=[r['min_pedestrian_clearance_m'] for r in rows]
            summaries.append(dict(family=family,pedestrians=count,planner=mode,n=len(rows),
                successes=sum(r['outcome']=='success' for r in rows),
                success_rate=sum(r['outcome']=='success' for r in rows)/len(rows),
                collisions=sum(r['outcome']=='collision' for r in rows),
                timeouts=sum(r['outcome']=='timeout' for r in rows),
                clearance_violations=sum(r['clearance_violation'] for r in rows),
                both_success_pairs=len(both),
                median_travel_time_both_success_s=median([p[mode]['elapsed_s'] for p in both]),
                median_path_both_success_m=median([p[mode]['path_length_m'] for p in both]),
                median_min_gap_all_m=median(gaps),worst_gap_all_m=min(gaps),
                median_wait_all_s=median([r['waiting_s'] for r in rows]),
                median_wait_both_success_s=median([p[mode]['waiting_s'] for p in both])))
    for (family,count,seed),pair in sorted(groups.items()):
        r,p=(pair[m] for m in MODES)
        success=r['outcome']==p['outcome']=='success'
        differences.append(dict(family=family,pedestrians=count,seed=seed,
            reactive_outcome=r['outcome'],predictive_outcome=p['outcome'],both_success=success,
            predictive_minus_reactive_time_s=p['elapsed_s']-r['elapsed_s'] if success else None,
            predictive_minus_reactive_path_m=p['path_length_m']-r['path_length_m'] if success else None,
            predictive_minus_reactive_wait_all_s=p['waiting_s']-r['waiting_s'],
            predictive_minus_reactive_gap_all_m=p['min_pedestrian_clearance_m']-r['min_pedestrian_clearance_m']))
    return summaries,differences


def analyze(out,archive=True):
    out=Path(out)
    protocol=read_json(out/'protocol.json')
    expected={(family,seed,mode) for family in protocol['scenarios'] for seed in protocol['seeds'] for mode in MODES}
    records=[]; events=[]
    for family,seed,mode in sorted(expected):
        folder=out/'raw'/family/f'seed_{seed:06d}'/mode
        rows=read_json(folder/'summary.json')
        if len(rows)!=1:
            raise ValueError('Each Webots process must contain exactly one trial')
        row=rows[0]
        if (row['scenario'],row['seed'],row['planner'])!=(family,seed,mode):
            raise ValueError('Summary does not match its frozen case')
        records.append(row)
        for name,reached in row.get('events_reached',{}).items():
            events.append(dict(scenario=family,seed=seed,planner=mode,outcome=row['outcome'],event=name,reached=reached))
    summaries,differences=summarize(records)
    analysis=out/'analysis'; analysis.mkdir(exist_ok=True)
    save_csv(analysis/'metrics_by_family_count.csv',summaries)
    save_csv(analysis/'paired_differences.csv',differences)
    save_csv(analysis/'event_coverage.csv',events)
    write_json(analysis/'event_coverage.json',events)
    plain=[{k:v for k,v in row.items() if k not in ('events_reached','collision_definition')} for row in records]
    save_csv(out/'summary.csv',plain)
    write_json(analysis/'summary.json',dict(phase=protocol['phase'],metrics=summaries,
        event_counts=dict(reached=sum(e['reached'] for e in events),declared=len(events)),
        populations='Success/collisions/timeouts/gaps/waiting: all outcomes. Travel time/path: only jointly successful pairs.',
        interpretation='Descriptive results; neither independent effect of population count nor causal ablation claimed.'))
    plot_summary(analysis,summaries)
    phase='Development' if protocol['phase']=='development' else 'Prospective evaluation'
    lines=[f'# {phase}: shared recovery controller','',
        f"{len(expected)//2} paired cases / {len(expected)} Webots runs. Seeds: {protocol['seeds']}. This version is separate from the original single-person evaluation and the first failed multi-person suite.",'',
        '| Family | People | Planner | Success | Collisions | Timeouts | Gap <margin | Median time, both succeed (s) | Median path, both succeed (m) | Worst gap, all (m) | Median waiting, all (s) |',
        '|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|']
    def fmt(x):
        return 'n/a' if x is None else f'{x:.3f}'
    for row in summaries:
        lines.append(f"| {row['family']} | {row['pedestrians']} | {row['planner']} | {row['successes']}/{row['n']} | {row['collisions']} | {row['timeouts']} | {row['clearance_violations']} | {fmt(row['median_travel_time_both_success_s'])} | {fmt(row['median_path_both_success_m'])} | {fmt(row['worst_gap_all_m'])} | {fmt(row['median_wait_all_s'])} |")
    lines += ['', 'All failures remain in outcome, gap and waiting statistics. Failed terminal time is time to failure, not successful travel time. A stopped robot can still be approached by a scripted pedestrian; collision-free results are not a safety guarantee.',
        '',f"Event coverage: {sum(e['reached'] for e in events)}/{len(events)} declared per-run events reached. Inspect `analysis/event_coverage.csv` before interpreting stop/turn performance. Early failures may prevent the intended event from occurring.",
        '', 'Comparison fairness: within each pair the same robot, complete parameters, script, seed, initial state, source and environment are audited. Only the planner pedestrian-motion model differs. Population changes also change positions/timing; count is not isolated as a causal factor.',
        '', '![Six metrics](analysis/comparison.png)', '']
    (out/'RESULTS.md').write_text('\n'.join(lines),encoding='utf-8')
    if archive:
        with zipfile.ZipFile(out/'raw_logs.zip','w',zipfile.ZIP_DEFLATED) as z:
            for path in sorted((out/'raw').rglob('*')):
                if path.is_file():
                    z.write(path,path.relative_to(out))
    files=[p for p in out.rglob('*') if p.is_file() and p.name!='artifact_manifest.json']
    write_json(out/'artifact_manifest.json',dict(files={p.relative_to(out).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(files)}))
    return summaries


def plot_summary(folder,rows):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import numpy as np
    cells=sorted({(r['family'],r['pedestrians']) for r in rows})
    fig,axes=plt.subplots(2,3,figsize=(15,8))
    metrics=[('success_rate','Success rate: all'),('collisions','Collisions: all'),
        ('median_travel_time_both_success_s','Median time: jointly successful (s)'),
        ('median_path_both_success_m','Median path: jointly successful (m)'),
        ('worst_gap_all_m','Worst minimum gap: all (m)'),('median_wait_all_s','Median waiting: all (s)')]
    for ax,(metric,title) in zip(axes.flat,metrics):
        for mode,shift in [('reactive',-.18),('predictive',.18)]:
            vals=[next(r[metric] for r in rows if (r['family'],r['pedestrians'],r['planner'])==(*cell,mode)) for cell in cells]
            ax.bar(np.arange(len(cells))+shift,[np.nan if v is None else v for v in vals],width=.36,color=COLORS[mode],label=mode)
            for i,v in enumerate(vals):
                if v is None:
                    ax.text(i+shift,.02,'n/a',rotation=90,transform=ax.get_xaxis_transform(),fontsize=7)
        ax.set_title(title,fontsize=10)
        ax.set_xticks(range(len(cells)),[f'{f.replace("stop_turn","stop/turn")} N={n}' for f,n in cells],rotation=45,ha='right',fontsize=8)
        ax.set_xlim(-.65,len(cells)-.35)
        ax.grid(axis='y',alpha=.2)
        if metric=='success_rate': ax.set_ylim(0,1.1)
        if metric=='worst_gap_all_m':
            ax.axhline(.2,color='red',ls='--',lw=1,label='0.20 m monitor')
            ax.axhline(0,color='black',lw=.7)
    axes[0,0].legend()
    fig.suptitle('Paired Webots recovery version: all outcomes retained; n/a means no jointly successful pair')
    fig.tight_layout(rect=(0,0,1,.95))
    fig.savefig(folder/'comparison.png',dpi=170)
    fig.savefig(folder/'comparison.svg')
    plt.close(fig)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--experiment',required=True,type=Path)
    analyze(p.parse_args().experiment)
