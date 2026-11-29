"""Reproduce supplementary report diagnostics directly from the frozen raw archive.

Run from anywhere: python deliverables/report/analysis/analyze_logs.py
No planner code is imported. Original experiments are never rewritten.
"""
import csv
import hashlib
import io
import json
import math
from pathlib import Path
import statistics
import zipfile

HERE=Path(__file__).resolve().parent
REPO=HERE.parents[2]
EXP=REPO/'experiments/webots_paired_2026-11-24'


def write_csv(name,rows):
    with (HERE/name).open('w',newline='',encoding='utf-8') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)


def main():
    archive=EXP/'raw_logs.zip'
    digest=hashlib.sha256(archive.read_bytes()).hexdigest()
    manifest=json.loads((EXP/'artifact_manifest.json').read_text())['files']
    if digest != manifest['raw_logs.zip']:
        raise ValueError('Original raw archive checksum failed')
    shares=[]; braking=[]; lag=[]
    with zipfile.ZipFile(archive) as z:
        for family in ('crossing','oncoming','stop_turn'):
            for seed in range(6000,6020):
                for mode in ('reactive','predictive'):
                    prefix=f'raw/{family}/seed_{seed:06d}/{mode}/00_{family}_seed{seed}/'
                    rows=list(csv.DictReader(io.StringIO(z.read(prefix+'trajectory.csv').decode())))
                    controls=[r for r in rows if r['planner_mode']!='terminated']
                    limited=sum(float(r['proximity_speed_limit_m_s'])<.2-1e-12 for r in controls)
                    brake=[r for r in controls if r['planner_mode']=='braking']
                    shares.append(dict(family=family,seed=seed,planner=mode,n_control_steps=len(controls),
                                       speed_limited_percent=100*limited/len(controls),
                                       braking_percent=100*len(brake)/len(controls)))
                    if family=='oncoming' and seed==6008:
                        first=brake[0] if brake else None
                        braking.append(dict(planner=mode,first_braking_s=float(first['time_s']) if first else None,
                                            first_braking_y_m=float(first['y_m']) if first else None,
                                            minimum_logged_gap_m=min(float(r['pedestrian_clearance_m']) for r in rows)))
                    if family=='stop_turn' and mode=='predictive':
                        scenario=json.loads(z.read(prefix+'scenario.json'))
                        events=dict(scenario['events'])
                        diagnostics=[json.loads(line) for line in z.read(prefix+'planner_diagnostics.jsonl').splitlines()]
                        for event,target,deadline in [('pedestrian_0_stops',(0.,0.),events['pedestrian_0_turns']),
                                                      ('pedestrian_0_turns',(.4,0.),events['pedestrian_0_finishes'])]:
                            when=events[event]
                            match=next((d for d in diagnostics if when<=d['time_s']<deadline and
                                        'estimated_pedestrian_velocity_m_s' in d and
                                        math.dist(d['estimated_pedestrian_velocity_m_s'][0],target)<=.01),None)
                            lag.append(dict(seed=seed,event=event,event_time_s=when,
                                            first_estimate_within_0_01_m_s=match['time_s'] if match else None,
                                            response_delay_s=match['time_s']-when if match else None))
    summary=[]
    for family in ('crossing','oncoming','stop_turn'):
        for mode in ('reactive','predictive'):
            group=[r for r in shares if r['family']==family and r['planner']==mode]
            summary.append(dict(family=family,planner=mode,n_runs=len(group),
                                median_speed_limited_percent=statistics.median(r['speed_limited_percent'] for r in group),
                                median_braking_percent=statistics.median(r['braking_percent'] for r in group)))
    lag_summary={}
    for event in ('pedestrian_0_stops','pedestrian_0_turns'):
        values=[r['response_delay_s'] for r in lag if r['event']==event and r['response_delay_s'] is not None]
        lag_summary[event]=dict(n=len(values),median_s=statistics.median(values),min_s=min(values),max_s=max(values))
    write_csv('planner_modes_per_run.csv',shares)
    write_csv('planner_modes_summary.csv',summary)
    write_csv('oncoming_seed6008_braking.csv',braking)
    write_csv('stop_turn_estimator_response.csv',lag)
    output=dict(raw_archive_sha256=digest,n_runs=len(shares),control_step_s=.064,
                definitions=dict(speed_limited='Logged proximity_speed_limit_m_s < 0.2 - 1e-12; terminal row excluded',
                                 braking='Logged planner_mode equals braking; terminal row excluded',
                                 estimator_response='First sample after scripted event within Euclidean velocity error 0.01 m/s of new true velocity; only predictive stop_turn',
                                 interpretation='Retrospective descriptive diagnostics; no causal ablation and no new held-out evaluation'),
                mode_summary=summary,oncoming_seed6008=braking,estimator_response=lag_summary)
    (HERE/'diagnostics.json').write_text(json.dumps(output,indent=2)+'\n',encoding='utf-8')
    print(json.dumps(output,indent=2))


if __name__=='__main__':
    main()
