"""Reproduce the supplemental tables and audit physical-step logs. No simulator or network."""
from pathlib import Path
import math, json, statistics, gzip, hashlib, csv, itertools, collections
from statistics import median, mean
from plant import ROOT,sha,STEP,gap,N
from public_archive import source_matches, model_digest
from scenarios import cases,person
from follow import design
RUN=ROOT/'runs'
def read(p):return list(map(json.loads,p.read_text().splitlines()))
def save(name,rows):
    with (ROOT/name).open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
def batch(name):
    p=RUN/name
    d=json.loads((p/'design.json').read_text())
    for k,h in d['hashes'].items():
        assert source_matches(k,h),(name,k)
    runs=read(p/'progress.jsonl')
    assert len(runs)==json.loads((p/'complete.json').read_text())['n']==len(d['conditions'])==len(set(r['key'] for r in runs))
    for c,r in zip(d['conditions'],runs,strict=True):
        assert c['key']==r['key']
        assert r['clean']==(r['goal_error_m']<.18 and r['min_gap_m']>0 and r['min_wall_m']>0 and (r['min_prop_m'] or 1)>0)
        assert not r['overlap'] or r['reason']=='person'
        assert r['end_s']<=20.160001
    return d,runs
def primary():
    d,runs=batch('main')
    assert len(runs)==240
    p=RUN/'main'
    with gzip.open(p/'physics.jsonl.gz','rt') as f, gzip.open(p/'policy.jsonl.gz','rt') as decisions:
        physical=0
        for c,r in zip(d['conditions'],runs):
            n=int(round(r['end_s']/STEP))
            path=[person(c,i*STEP) for i in range(n+1)]
            mg=mw=999
            for i in range(1,n+1):
                key,j,x,y,a,px,py,g,w,v,z=json.loads(next(f))
                assert key==r['key'] and j==i and (px,py)==path[i]
                assert abs(gap((x,y,a),(px,py))-g)<1e-8
                if (i-1)%6==0:
                    ident,index,masked,plan=json.loads(next(decisions))
                    assert ident==key and index==i-1 and masked==(index==c['mask_step'])
                    assert plan['coast']==masked
                    if not masked: assert math.dist(plan['used'],path[index])<1e-7
                assert [v,z]==plan['cmd'] and i*STEP-plan['last_seen']<=.400001
                mg=min(g,mg);mw=min(mw,w)
                physical+=1
            assert mg==r['min_gap_m'] and mw==r['min_wall_m']
        assert next(f,None) is None and next(decisions,None) is None
    print('Main physics steps verified:',physical)
    return runs
def arms(sub):
    return dict(n=len(sub),clean=sum(x['clean'] for x in sub),people=sum(x['overlap'] for x in sub),
            timeout=sum(x['reason']=='timeout' for x in sub),inside20=sum(x['min_gap_m']<.2 for x in sub),
            gap_med=round(median(x['min_gap_m'] for x in sub),4),
            clean_time_med=round(median(x['end_s'] for x in sub if x['clean']),4) if any(x['clean'] for x in sub) else None)
def actions(name,d,runs):
    from follow import extra
    checks=0
    with gzip.open(RUN/name/'actions.jsonl.gz','rt') as f:
        for c,r in zip(d['conditions'],runs,strict=True):
            u=[0.,0.]
            first=None
            labels=collections.Counter()
            for i in range(0,round(r['end_s']/STEP),6):
                key,idx,pose,point,vel,plan,cmd,tag=json.loads(next(f))
                assert key==c['key'] and idx==i
                p=[c['x'],c['side']*c['y0']] if c['scene']=='side' else list(person(c,i*STEP))
                assert point==(p if i>=c['acquire'] else None)
                if point is not None and first is None:first=i*STEP
                expected=extra(pose,u,point,plan,vel) if c['guard'] and point is not None else (plan,'nominal')
                assert (cmd,tag)==expected
                u=cmd
                labels[tag]+=1
                checks+=1
            assert first==r['first'] and r['slow']==labels['slow_edge'] and r['yield_n']==labels['yield_strip']
        assert next(f,None) is None
    print(name,'control updates checked:',checks)
def supplement(name):
    d,runs=batch(name)
    actions(name,d,runs)
    vis=name=='visibility'
    assert d['conditions']==design(vis)
    assert len(runs)==(720 if vis else 320)
    assert len({r['seed'] for r in runs})==(60 if vis else 80)
    if not vis:assert {r['seed'] for r in runs}.isdisjoint({r['seed'] for r in cases()})
    families=['all','cross','oncoming','stop_turn']+([] if vis else ['side'])
    table=[]
    for group in families:
        sample=[r for r in runs if (group=='all' and r['scene']!='side') or r['scene']==group]
        for x in ([-1,12,9,6,3,0] if vis else [False,True]):
            for p in (False,True):
                sub=[r for r in sample if r['predictive']==p and r['lead' if vis else 'guard']==x]
                assert len(sub)==(60 if group=='all' else 20)
                row=dict(scene=group,condition=('full' if x==-1 else round(x*.192,3)) if vis else str(x),predictive=int(p),**arms(sub))
                if vis:row['before_acquisition']=sum(r['first'] is None for r in sub)
                table.append(row)
    save(name+'.csv',table)
    for r in table:
        if r['scene'] in ('all','side'):print(name,*r.values())
    return runs
def pairs(primary,vis,extra):
    rows=[]
    for group in ['all','cross','oncoming','stop_turn','side']:
        for p in (False,True):
            for contrast in ['guard','lose_hold','lose_cv']:
                if group=='side' and contrast!='guard':continue
                def get(seq):return {r['seed']:r for r in seq if r['predictive']==p and ((group=='all' and r['scene']!='side') or r['scene']==group)}
                if contrast=='guard':
                    a=get(r for r in extra if not r['guard'])
                    b=get(r for r in extra if r['guard'])
                else:
                    a=get(r for r in vis if r['lead']==-1)
                    b=get(r for r in primary if r['memory']==(contrast=='lose_cv'))
                assert a.keys()==b.keys()
                wins=sum(b[i]['clean'] and not a[i]['clean'] for i in a)
                losses=sum(a[i]['clean'] and not b[i]['clean'] for i in a)
                dt=[b[i]['end_s']-a[i]['end_s'] for i in a if b[i]['clean'] and a[i]['clean']]
                rows.append(dict(scene=group,p=int(p),contrast=contrast,n=len(a),win=wins,loss=losses,both=len(dt),
                     delta_time=round(median(dt),4) if dt else None,
                     gain_gap_cm=round(median((b[i]['min_gap_m']-a[i]['min_gap_m'])*100 for i in a),2)))
    save('supplement-pairs.csv',rows)
def time_test(vis):
    import timed
    design0,test=batch('timed')
    actions('timed',design0,test)
    assert design0['conditions']==timed.design() and len(test)==360
    orig={x['key']:x for x in json.loads((RUN/'visibility/design.json').read_text())['conditions']}
    base={x['key']:x for x in vis}
    out=[]
    for c,r in zip(design0['conditions'],test):
        k=c['key'].replace('-g1-','-g0-')
        assert c==dict(orig[k],guard=True,key=c['key'])
        assert r['first']==base[k]['first']
        r['base']=base[k]
        r['fixed']=base[k.replace('-p1-','-p0-')]
    for group in ('all','cross','oncoming','stop_turn'):
        for i in [-1,12,9,6,3,0]:
            sub=[x for x in test if x['lead']==i and (group=='all' or x['scene']==group)]
            assert len(sub)==(60 if group=='all' else 20)
            win=sum(x['clean'] and not x['base']['clean'] for x in sub)
            loss=sum(not x['clean'] and x['base']['clean'] for x in sub)
            dt=[x['end_s']-x['base']['end_s'] for x in sub if x['clean'] and x['base']['clean']]
            row=dict(scene=group,lead='full' if i==-1 else round(i*.192,3),
              hold=sum(r['fixed']['clean'] for r in sub),predict=sum(r['base']['clean'] for r in sub),
              **arms(sub),prior_end=sum(r['first'] is None for r in sub),gained=win,lost=loss,
              both=len(dt),paired_delta_s=round(median(dt),4) if dt else None)
            out.append(row)
            if group=='all':print('timed',*row.values())
    save('timed.csv',out)
def camera():
    rows=[];stats=[]
    for label in ('rgb-live','rgb-sync','rgb-guard','rgb-edge','rgb-edge-live','rgb-side'):
        if not (RUN/label/'complete.json').exists():
            print('Not included, not complete:',label)
            continue
        d,runs=batch(label)
        assert len(runs)==(11 if label in ('rgb-live','rgb-sync') else 4 if label=='rgb-side' else 8)
        logs=[]
        for r in runs:
            b=RUN/label/r['key']
            calls=read(b/'responses.jsonl')
            phys=read(b/'physics.jsonl')
            ident=json.loads((b/'identity.json').read_text())
            assert ident['machine']=='aarch64' and ident['node']=='robotpi'
            assert ident['model']==model_digest()
            edge=label.startswith('rgb-edge') or (label=='rgb-side' and r['key'].startswith('edge'))
            here=ROOT/'edge' if edge else ROOT/'transfer' if label in ('rgb-guard','rgb-side') else ROOT
            assert ident['files']=={'board.py':sha(here/'board.py'),'policy.py':sha(ROOT/'policy.py'),'yolo.py':sha(ROOT.parents[1]/'output/mono/pi/yolo.py')}
            assert len(phys)==round(r['end_s']/STEP) and len(calls)==r['sent']
            assert min(z[6] for z in phys)==r['min_gap_m']
            assert sum(s['point'] is not None for s in calls)==r['matches']
            if label=='rgb-side':
                assert all(z[4:6]==[1.35,.95*r['seed']] for z in phys)
            if edge:
                assert all(not s['clear'] or all(box[-1]<.45 for box in s['boxes']) for s in calls)
            active={c['id']:c for c in calls}
            nbad=0;peak=0;moving=0
            for j,x,y,a,px,py,g,w,v,z,idx,age,elapsed in phys:
                assert abs(g-gap((x,y,a),(px,py)))<1e-8
                if max(abs(v),abs(z))>1.e-6:
                    s=active[idx]
                    assert [v,z]==s['cmd'] and not s['late']
                    assert s['step']+s['lag_steps']<=j-1
                    seen=s['step']*STEP if s['clear'] else s['last_seen']
                    assert abs(age-(j*STEP-seen))<1e-6
                    assert age<=.400001
                    peak=max(peak,age);moving+=1
            for s in calls:
                assert (b/f"{s['step']:03}.jpg").is_file()
                if not s['clear']:continue
                x,y,a=s['truth'];dx=s['person'][0]-x;dy=s['person'][1]-y
                u=dx*math.cos(a)+dy*math.sin(a)-.24
                v=dy*math.cos(a)-dx*math.sin(a)
                if math.hypot(max(.53-u,0,u-1.80),max(abs(v)-.39,0))<.30:nbad+=1
            rows.append(dict(series=label,key=r['key'],reason=r['reason'],duration=r['end_s'],
                x=r['last_x'],min_gap=r['min_gap_m'] if r['scene'] not in ('empty','prop') else None,min_prop=r['min_prop_m'],
                issued=len(calls),late=r['late'],skipped=r['skipped'],measurements=r['matches'],clear=r['free'],
                clear_strip_conflicts=nbad,nonzero= moving,max_age=peak))
            if r['seed']!=0:logs.extend(calls)
        if label=='rgb-side':continue
        sub=[r for r in runs if r['seed']!=0]
        stats.append(dict(series=label,**arms(sub),issued=len(logs),late=sum(c['late'] for c in logs),skipped=sum(r['skipped'] for r in sub),
                 pi_p50_ms=round(median(c['pi_ms'] for c in logs),2),
                 rtt_p50_ms=round(1000*median(c['rtt'] for c in logs),2),
                 rtt_p95_ms=round(1000*statistics.quantiles([c['rtt'] for c in logs],n=100,method='inclusive')[94],2),
                 all_clear=sum(r['clear'] for r in rows if r['series']==label and r['key'] not in ('empty','prop','leave_prop')),
                 false_clear=sum(r['clear_strip_conflicts'] for r in rows if r['series']==label and r['key'] not in ('empty','prop','leave_prop'))))
    save('hardware.csv',rows);save('hardware-timing.csv',stats)
    for r in stats:print(r)
if __name__=='__main__':
    a=primary()
    if (RUN/'yielding/complete.json').exists():b=supplement('yielding')
    if (RUN/'visibility/complete.json').exists():
        v=supplement('visibility')
        if 'b' in globals():pairs(a,v,b)
        if (RUN/'timed/complete.json').exists():time_test(v)
    if (RUN/'rgb-sync/complete.json').exists():camera()
