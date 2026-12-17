"""Reproduce the delay-paired tables from the Webots + Pi run directory.
No simulator, camera or network. Secondary outcomes remain separate from the primary endpoint.
"""
import argparse, csv, gzip, json, statistics, math, collections, re
from pathlib import Path
import numpy as np
from statistics import median,mean
DIR=Path(__file__).resolve().parent
RES=DIR/'results'
MODES=['original','strict','age','adaptive']
MAIN=['original','strict','adaptive']
def saved(p,a):
    with p.open('w',newline='',encoding='utf-8') as file:
        w=csv.DictWriter(file,fieldnames=a[0].keys());w.writeheader()
        for row in a:w.writerow({k:(round(float(v),6) if isinstance(v,(float,np.floating)) else v) for k,v in row.items()})
def rows(p):
    return [json.loads(r) for r in p.read_text().splitlines() if r]
def grp(r):
    return re.sub(r'\d','',r['scene'])
def clean20(r):
    return int(r['clean'] and r['min_gap_m']>=.2)
def split(r):
    return dict(block=r['block'],scene=r['scene'],family=grp(r),schedule=r['schedule'],group=r['group'],p=int(r['predictive']))
def enrich(x):
    with gzip.open(RES/'logs'/(x['key']+'.json.gz'),'rt') as f:z=json.load(f)
    c=z['calls'];u=z['steps']
    i={row['id']:row for row in c}
    pos=next((v[0]-1 for v in u if v[8]>.001),None)
    stop=collections.Counter()
    for v in u:
        if max(map(abs,v[8:10]))>1e-6:continue
        if v[10] is None:stop['no_answer']+=1
        elif max(map(abs,i[v[10]]['cmd']))>1e-6:stop['expired']+=1
        else:stop['chosen']+=1
    pts=next((a['step'] for a in c if a['point'] is not None),None)
    closest=min(u,key=lambda r:r[6])[0]
    clip=next((a['step'] for a in c if any(b[-1]>=.45 for b in a['boxes'])),None)
    last=None
    if x['group']!='control':
        f=(DIR/'paths' if x['group']=='additional' else DIR.parent.parent/'dec16/webots')/(x['scene']+'.json')
        last=len(json.loads(f.read_text()))-1
    contact=x['reason']=='person'
    return dict(**split(x),mode=x['mode'],reason=x['reason'],clean=x['clean'],contact=int(contact),clean20=clean20(x),
                end_s=x['end_s'],gap_cm=x['min_gap_m']*100 if x['scene'] not in ['empty','prop'] else None,
                prop_gap_cm=x['min_prop_m']*100 if x['min_prop_m'] is not None else None,
                goal_shortfall_cm=100*max(0.,x['goal_error_m']-.18),path_m=x['length_m'],peak_y=x['peak_y_m'],
                first_motion_s=pos*.032 if pos is not None else None,
                first_detection_s=clip*.032 if clip is not None else None,first_point_s=pts*.032 if pts is not None else None,
                gap_time_s=closest*.032,recorded_tail_s=last*.032 if last is not None else None,
                gap_on_held_tail=last is not None and closest>last,wait_s=x['wait_s'],
                no_answer_s=stop['no_answer']*.032,expired_s=stop['expired']*.032,chosen_zero_s=stop['chosen']*.032,
                delivered_late_moving_s=.032*sum(1 for v in u if v[10] in i and i[v[10]]['late'] and max(map(abs,v[8:10]))>1e-6),
                edge_creep_s=.032*sum(1 for v in u if v[10] in i and i[v[10]].get('creep') and v[8]>.0001),
                committed_s=.032*sum(1 for v in u if v[10] in i and i[v[10]].get('guard')=='committed_pass' and v[8]>.0001),
                requests=x['sent'],late=x['late'],skipped=x['skipped'],recovered=x['recovered'],fresh_frames=x['fresh'])
def compare(base,mode,a,b):
    assert a['block']==b['block']
    ok=a['clean'] and b['clean']
    return dict(**{s:a[s] for s in ('block','scene','family','schedule','group','p')},
                baseline=base,mode=mode,before=a['reason'],after=b['reason'],
                gain=int(b['clean'])-int(a['clean']),gain20=b['clean20']-a['clean20'],
                gap_before_cm=a['gap_cm'],gap_after_cm=b['gap_cm'],
                change_gap_cm=(b['gap_cm']-a['gap_cm']) if a['gap_cm'] is not None else None,
                shared_finish=ok,change_s=b['end_s']-a['end_s'] if ok else None,
                old_zero_s=a['no_answer_s']+a['expired_s'],new_zero_s=b['no_answer_s']+b['expired_s'],
                active_late_s=b['delivered_late_moving_s'])
def detail(pool):
    g=collections.defaultdict(dict)
    for x in pool:g[x['block']][x['mode']]=x
    out=[]
    for block,sub in g.items():
        for before,after in [('original','strict'),('original','adaptive'),('strict','adaptive'),('strict','age'),('age','adaptive')]:
            if before in sub and after in sub:out.append(compare(before,after,sub[before],sub[after]))
    return out
def paired_summary(p):
    def med(k):
        a=[r[k] for r in p if r[k]!=None]
        return median(a) if a else None
    return dict(n=len(p),won=sum(r['gain']>0 for r in p),lost=sum(r['gain']<0 for r in p),
       shared=sum(r['shared_finish'] for r in p),neither=sum(r['before']!='goal' and r['after']!='goal' for r in p),
       delta_pp=100*mean(r['gain'] for r in p),won20=sum(r['gain20']>0 for r in p),lost20=sum(r['gain20']<0 for r in p),
       paired_delta_s=med('change_s'),delta_gap_cm=med('change_gap_cm'))
def group_summary(a):
    t=[r['end_s'] for r in a if r['clean']]
    return dict(n=len(a),goals=len(t),overlaps=sum(r['contact'] for r in a),timeouts=sum(r['reason']=='timeout' for r in a),
      below20=sum(r['gap_cm']<20 for r in a),goals20=sum(r['clean20'] for r in a),median_gap_cm=median(r['gap_cm'] for r in a),
      worst_cm=min(r['gap_cm'] for r in a),median_finished_s=median(t) if t else None,
      median_silent_s=median(r['no_answer_s']+r['expired_s'] for r in a),late_commands_used=sum(r['recovered'] for r in a),
      gap_in_hold=sum(r['gap_on_held_tail'] for r in a))
def summarise(pool,pairs):
    groups={'additional':lambda q:q['group']=='additional',
            'familiar':lambda q:q['group']=='familiar',
            'fixed':lambda q:q['group']=='fixed',
            'all_P1':lambda q:q['group'] in ('familiar','additional'),
            'age_test':lambda q:q['group'] in ('familiar','additional') and q['schedule'].startswith('live')}
    for k in ['cross','diagonal','oncoming']:
        groups['additional_'+k]=lambda q,k=k:q['group']=='additional' and q['family']==k
    for s in ['live','edge']:
        groups['additional_'+s]=lambda q,s=s:q['group']=='additional' and q['schedule'].startswith(s)
    table=[];differences=[]
    for group,f in groups.items():
        modes=MODES if group=='age_test' else MAIN
        for m in modes:
            a=[r for r in pool if f(r) and r['mode']==m]
            if a:table.append(dict(group=group,mode=m,**group_summary(a)))
        for b,m in [('original','strict'),('original','adaptive'),('strict','adaptive'),('strict','age'),('age','adaptive')]:
            a=[r for r in pairs if f(r) and r['baseline']==b and r['mode']==m]
            if a and b in modes and m in modes:differences.append(dict(group=group,baseline=b,mode=m,**paired_summary(a)))
    return table,differences
def sensitivity(pairs):
    out=[]
    for b,m in [('original','strict'),('original','adaptive'),('strict','adaptive')]:
        sub=[r for r in pairs if r['group']=='additional' and r['baseline']==b and r['mode']==m]
        paths=sorted({r['scene'] for r in sub})
        assert len(paths)==10 and len(sub)==20
        def cells(f):
            a=collections.defaultdict(list)
            for r in sub:a[f(r)].append(r['gain'])
            return list(a.values())
        def jack(g):
            return [100*(sum(x['gain'] for x in sub)-sum(a))/(len(sub)-len(a)) for a in g]
        path_group=cells(lambda r:r['scene'])
        assert all(len(q)==2 for q in path_group)
        v=np.array([mean(q) for q in path_group])
        boot=np.random.default_rng(20261216).choice(v,(10000,len(v))).mean(axis=1)*100
        lo,hi=np.percentile(boot,[2.5,97.5])
        geom=jack(cells(lambda r:tuple(json.loads((DIR/'paths'/(r['scene']+'.json')).read_text())[0])))
        lag=jack(cells(lambda r:r['schedule']))
        out.append(dict(baseline=b,mode=m,paths=len(paths),net_wins=int((v>0).sum()),net_losses=int((v<0).sum()),
            pp=100*v.mean(),lo=lo,hi=hi,omit_start_min=min(geom),omit_start_max=max(geom),omit_lag_min=min(lag),omit_lag_max=max(lag)))
    return out
def margins(pool):
    out=[]
    for mode in MAIN:
        runs=[r for r in pool if r['group']=='additional' and r['mode']==mode]
        assert len(runs)==20
        by_path=collections.defaultdict(list)
        for r in runs:by_path[r['scene']].append(r)
        assert len(by_path)==10 and all(len(a)==2 for a in by_path.values())
        for cm in [0,2,5,9,10,15,20,25,30]:
            success=lambda r:r['clean'] and r['gap_cm']>=cm
            out.append(dict(mode=mode,margin_cm=cm,successful=sum(map(success,runs)),
                both_delays=sum(all(map(success,a)) for a in by_path.values()),
                one_delay=sum(sum(map(success,a))==1 for a in by_path.values()),
                neither=sum(not any(map(success,a)) for a in by_path.values())))
    return out
def main(partial=False):
    a=rows(RES/'progress.jsonl')
    if not partial:assert len(a)==json.loads((RES/'complete.json').read_text())['n']==125
    pool=[enrich(x) for x in a]
    pairs=detail(pool)
    groups,diffs=summarise(pool,pairs)
    for item in groups[:12]:print(*[item[k] if not isinstance(item[k],float) else round(item[k],2) for k in list(item)[:10]])
    if partial:return
    stats=[('drives',pool),('pairs',pairs),('groups',groups),('effects',diffs),('margins',margins(pool)),
           ('sensitivity',sensitivity(pairs)),('controls',[r for r in pool if r['group']=='control'])]
    assert len(set(q['block'] for q in pool))==37
    dest=DIR/'tables'
    dest.mkdir(exist_ok=True)
    for name,q in stats:saved(dest/(name+'.csv'),q)
if __name__=='__main__':
    a=argparse.ArgumentParser()
    a.add_argument('--partial',action='store_true')
    main(a.parse_args().partial)
