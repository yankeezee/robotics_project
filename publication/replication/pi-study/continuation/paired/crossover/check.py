"""Read local historical and recomputed episodes, validate, then write paired CSVs."""
from pathlib import Path
import math,csv,hashlib,gzip,json,sys
from collections import Counter

HERE=Path(__file__).resolve().parent
PROJECT=HERE.parents[1]
ARCH=PROJECT/'runs'
sys.path.insert(0,str(PROJECT))
from public_archive import model_digest
SERIES={'original':'rgb-live','strict':'rgb-edge-live'}
MODES=['original','strict']
SCHEDULES=['original','strict','local']
KEYS=[f'{scene}-p{p}' for scene in ('cross511','oncoming511','oncoming512','cross512') for p in (0,1)]


def read(p):return list(map(json.loads,p.read_text().splitlines()))


def save(name,rows):
    with (HERE/name).open('w',encoding='utf-8',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=rows[0])
        writer.writeheader()
        for row in rows:
            writer.writerow({k:round(v,8) if isinstance(v,float) else v for k,v in row.items()})


def validate(r,plan):
    with gzip.open(HERE/'logs'/(r['key']+'.json.gz'),'rt') as f:
        z=json.load(f)
    c=z['condition']
    calls=z['calls']
    steps=z['steps']
    assert len(steps)*.032==r['end_s'] and len(steps)<=630
    assert min(s[6] for s in steps)==r['min_gap_m']
    assert min(s[7] for s in steps)==r['min_wall_m']
    assert math.hypot(steps[-1][1]-3.2,steps[-1][2])==r['goal_error_m']
    assert r['clean']==(r['goal_error_m']<.18 and r['min_gap_m']>0 and r['min_wall_m']>0)
    assert len(calls)==r['sent'] and sum(q['late'] for q in calls)==r['late']
    assert sum(q['repeat'] for q in calls)==r['repeated']
    assert len(calls)+r['skipped']==math.ceil(len(steps)/6)
    key=c['historical']
    pace=c['schedule']
    source=ARCH/SERIES.get(pace,'rgb-live')/key
    old=read(source/'responses.jsonl')
    expected=plan['schedules'][pace][key]
    nxt=0
    by_id={q['id']:q for q in calls}
    assert len(by_id)==len(calls)
    for n,q in enumerate(calls):
        assert all(q[k]==v for k,v in expected[n].items())
        s=old[n%len(old)]
        assert q['step']==nxt
        assert q['repeat']==(n>=len(old))
        if pace=='local':
            assert q['lag_steps']==math.ceil(s['pi_ms']/32)
            assert q['late']==(q['lag_steps']>6)
        elif q['repeat']:
            assert q['lag_steps']==math.ceil(s['rtt']/.032)
            assert q['late']==(q['lag_steps']>6)
        else:
            assert (q['step'],q['lag_steps'],q['late'])==(s['step'],s['lag_steps'],s['late'])
        if q['late']:assert not q['applied']
        nxt+=6*math.ceil(q['lag_steps']/6)
    assert nxt>=len(steps)
    active_steps=Counter()
    for j,s in enumerate(steps):
        assert j+1==s[0]
        if max(map(abs,s[8:10]))>1e-6:
            q=by_id[s[10]]
            assert not q['late'] and q['arrival']<=j and j-q['step']<12
            assert s[8:10]==q['cmd'] and -.00001<=s[11]<=.400001
            active_steps[q['id']]+=1
    assert all(active_steps[q['id']]==q['applied'] for q in calls if max(map(abs,q['cmd']))>1e-6)
    if pace!=c['mode']:return None
    ref=next(x for x in read(source.parent/'progress.jsonl') if x['key']==key)
    old_steps=read(source/'physics.jsonl')
    pairs=list(zip(calls,old))
    assert all(a['step']==b['step'] for a,b in pairs)
    return dict(historical=key,schedule=pace,historical_reason=ref['reason'],replayed_reason=r['reason'],
                match=int(r['reason']==ref['reason']),historical_gap_m=ref['min_gap_m'],
                replayed_gap_m=r['min_gap_m'],gap_difference_m=r['min_gap_m']-ref['min_gap_m'],
                historical_end_s=ref['end_s'],replayed_end_s=r['end_s'],end_difference_s=r['end_s']-ref['end_s'],
                common_calls=len(pairs),historical_calls=len(old),replayed_calls=len(calls),
                same_jpeg=sum(a['jpeg']==hashlib.sha256((source/f"{a['step']:03}.jpg").read_bytes()).hexdigest() for a,b in pairs),
                same_label=sum(a['label']==b['label'] for a,b in pairs),
                same_action_1e5=sum(math.dist(a['cmd'],b['cmd'])<=1e-5 for a,b in pairs),
                max_common_position_difference_m=max(math.dist(a[1:3],b[1:3]) for a,b in zip(steps,old_steps)))


def contrast(matrix,kind,name,left,right):
    out=[]
    for key in KEYS:
        a,b=[matrix[key,j,k] for j,k in (left,right)]
        out.append(dict(historical=key,comparison=kind,held_fixed=name,
                 before=left[1] if kind=='change_mode' else left[0],
                 after=right[1] if kind=='change_mode' else right[0],
                 first_reason=a['reason'],second_reason=b['reason'],delta_goal=int(b['clean'])-int(a['clean']),
                 first_gap_m=a['min_gap_m'],second_gap_m=b['min_gap_m'],delta_gap_m=b['min_gap_m']-a['min_gap_m'],
                 first_stop_s=a['wait_s'],second_stop_s=b['wait_s'],first_end_s=a['end_s'],second_end_s=b['end_s'],
                 first_repeat=a['repeated'],second_repeat=b['repeated']))
    return out


def main():
    rows=read(HERE/'progress.jsonl')
    plan=json.loads((HERE/'design.json').read_text())
    assert len(rows)==len(plan['cases'])==json.loads((HERE/'complete.json').read_text())['n']==48
    for name,h in plan['hashes'].items():
        if name=='output/mono/pi/native.onnx':
            assert model_digest()==h,name
        else:
            assert hashlib.sha256((PROJECT.parents[1]/name).read_bytes()).hexdigest()==h,name
    replay=[]
    for r in rows:
        rec=validate(r,plan)
        if rec:replay.append(rec)
    assert len(replay)==16
    matrix={(r['historical'],r['schedule'],r['mode']):r for r in rows}
    assert len(matrix)==48
    save('runs.csv',rows)
    save('replication.csv',replay)
    groups=[]
    for schedule in SCHEDULES:
        for mode in MODES:
            sub=[matrix[key,schedule,mode] for key in KEYS]
            groups.append(dict(schedule=schedule,mode=mode,n=len(sub),goals=sum(x['clean'] for x in sub),
                         contacts=sum(x['overlap'] for x in sub),timeouts=sum(x['reason']=='timeout' for x in sub),
                         **{f'goal_and_gap_{cm}cm':sum(x['clean'] and x['min_gap_m']>=cm*.01 for x in sub)
                            for cm in [2,5,9,10,20]},
                         below_20cm=sum(x['min_gap_m']<.2 for x in sub),late=sum(x['late'] for x in sub),
                         sent=sum(x['sent'] for x in sub),extended=sum(x['repeated']>0 for x in sub),
                         extra_requests=sum(x['repeated'] for x in sub)))
    save('summary.csv',groups)
    pairs=[]
    for pace in SCHEDULES:
        pairs+=contrast(matrix,'change_mode',pace,(pace,'original'),(pace,'strict'))
    for mode in MODES:
        pairs+=contrast(matrix,'change_schedule',mode,('original',mode),('strict',mode))
    save('contrasts.csv',pairs)
    print('Exact outcome replications',sum(r['match'] for r in replay),'/16')
    print('Common source calls',sum(r['common_calls'] for r in replay))
    for k in ('same_jpeg','same_label','same_action_1e5'):print(k,sum(r[k] for r in replay))
    print('Maximum absolute gap difference',max(abs(r['gap_difference_m']) for r in replay))
    for line in groups:print(*line.values())
    for p in pairs:
        if p['first_reason']!=p['second_reason']:
            print(p['comparison'],p['held_fixed'],p['historical'],p['first_reason'],p['second_reason'])


if __name__=='__main__':main()
