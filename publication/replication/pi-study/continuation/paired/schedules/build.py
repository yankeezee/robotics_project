"""Deterministic replay delays for the paired Webots study. Standard library only.
No SSH, simulator or hardware APIs. The only generated file is schedules.json.
"""
from pathlib import Path
from collections import Counter
import argparse,hashlib,itertools,json,math,statistics
HERE=Path(__file__).resolve().parent
RUNS=HERE.parents[1]/'runs'
DEST=HERE/'schedules.json'
SOURCES=(('rgb-live','live'),('rgb-edge-live','edge'))
STEP=.032
PERIOD=6
N=105
COUNT=5

def frames(series):
    """Read the single-link transaction order. Handshake IDs do not measure an image."""
    root=RUNS/series
    trials=[json.loads(line) for line in (root/'progress.jsonl').read_text().splitlines()]
    result=[]
    prev_id=0
    prev_time=-math.inf
    for t in trials:
        path=root/t['key']/'responses.jsonl'
        rows=[json.loads(s) for s in path.read_text().splitlines()]
        assert rows and len(rows)==t['sent']==t['n']
        assert sum(r['late'] for r in rows)==t['late']
        assert t['pace']=='live' and rows[0]['step']==0
        # The intervening id opens a run and receives the board fingerprint.
        assert rows[0]['id']==prev_id+2
        prev_id+=1
        for line,r in enumerate(rows,1):
            assert r['id']==prev_id+1 and r['start']>prev_time
            assert r['rtt']>0 and math.isfinite(r['rtt']) and r['step']%PERIOD==0
            lag=math.ceil(r['rtt']/STEP)
            assert lag>=1 and r['late']==(lag>PERIOD), (series,t['key'],line)
            prev_id,prev_time=r['id'],r['start']
            r.update(series=series,trial=t['key'],line=line,lag=lag,final=line==len(rows))
        result.append((t,rows))
    assert json.loads((root/'complete.json').read_text())==dict(n=len(trials),msgs=prev_id)
    return result

def provenance():
    """Return original identifiers and timing. A schedule uses sequential image requests."""
    for series,name in SOURCES:
        grouped=frames(series)
        core=[r for t,rs in grouped if t['seed'] in (511,512) for r in rs]
        assert len({r['trial'] for r in core})==8
        assert COUNT*N<=len(core)<(COUNT+1)*N
        for j in range(COUNT):
            subset=core[j*N:(j+1)*N]
            assert len(subset)==N
            assert all(y['id']==x['id']+(2 if x['final'] else 1) for x,y in zip(subset,subset[1:]))
            yield name+f'{j+1:02}',subset

def build():
    out={};used=set()
    for name,rows in provenance():
        out[name]=[]
        for r in rows:
            key=r['series'],r['id']
            assert key not in used
            used.add(key)
            out[name].append(r['lag'])
    assert len(used)==COUNT*N*len(SOURCES)
    return out

def events(delays,end_step=PERIOD*N):
    """(request index, send step, receipt step, missed deadline).
    Poll completed requests before dispatch on equal ticks. A busy tick consumes no index.
    A receipt at/after end_step cannot cause an action in [0,end_step).
    """
    next_free=0
    i=0
    for step in range(0,end_step,PERIOD):
        if step<next_free:continue
        delay=delays[i]
        assert type(delay) is int and delay>=1
        next_free=step+delay
        yield i,step,next_free,delay>PERIOD
        i+=1

def sources():
    for name,rs in provenance():
        parts=[]
        for trial,block in itertools.groupby(rs,key=lambda r:r['trial']):
            block=list(block)
            parts.append(f"{trial} L{block[0]['line']}–{block[-1]['line']}")
        ev=list(events([r['lag'] for r in rs]))
        print(name,rs[0]['id'],rs[-1]['id'],sum(r['late'] for r in rs),len(ev),sum(z[-1] for z in ev),' + '.join(parts))
    for series,_ in SOURCES:
        h=hashlib.sha256()
        for trial,_ in frames(series):
            if trial['seed'] not in (511,512):continue
            data=(RUNS/series/trial['key']/'responses.jsonl').read_bytes().replace(b'\r\n',b'\n')
            h.update(data)
        print(series,'concatenated normalized core SHA-256',h.hexdigest())

def pct(seq,q):
    vals=sorted(seq);idx=(len(vals)-1)*q
    a,b=math.floor(idx),math.ceil(idx)
    return vals[a]+(idx-a)*(vals[b]-vals[a])

def audit():
    for series,_ in SOURCES:
        grouped=frames(series)
        for tag in ('all','core'):
            trials=[xs for t,xs in grouped if tag=='all' or t['seed'] in (511,512)]
            rows=sum(trials,[])
            print(series,tag,'n',len(rows),'late',sum(r['late'] for r in rows),
                  'logged minus rounded',dict(Counter(r['lag_steps']-r['lag'] for r in rows)),
                  'late class mismatches from lag_steps',sum((r['lag_steps']>6)!=r['late'] for r in rows))
            if tag!='core':continue
            for key,vals in [('rtt_ms',[1000*r['rtt'] for r in rows]),
                        ('pi_ms',[r['pi_ms'] for r in rows]),
                        ('outside_pi_ms',[1000*r['rtt']-r['pi_ms'] for r in rows]),
                        ('vision_ms',[r['vision_ms'] for r in rows])]:
                print(key,'p50 p95 max',*[round(pct(vals,q),2) for q in (.5,.95,1.)])
            print('lag correlation',( [round(statistics.correlation(
                [float(r['late']) for xs in trials for r in xs[:-k]],
                [float(r['late']) for xs in trials for r in xs[k:]]),3) for k in range(1,9)] ))
            for gap in (1,4):
                counts=Counter((a['late'],b['late']) for xs in trials for a,b in zip(xs,xs[gap:]))
                print('lag',gap,'late / opportunities grouped by preceding late flag',
                      [(prior,counts[prior,True],counts[prior,True]+counts[prior,False]) for prior in (False,True)])
            for xs in trials:
                # The actual send ticks should also be reproduced by the quantized sequence.
                for a,b in zip(xs,xs[1:]):
                    assert b['step']==a['step']+PERIOD*math.ceil(a['lag']/PERIOD)
            print('validated within-run dispatch intervals',sum(len(xs)-1 for xs in trials))
            print('post-vision board ms p50 p95 max',
                  [round(pct([r['pi_ms']-r['vision_ms'] for r in rows],q),2) for q in (.5,.95,1)])
            phases=Counter()
            for trial,xs in grouped:
                if trial['seed'] not in (511,512):continue
                byid={r['id']:r for r in xs}
                lines=(RUNS/series/trial['key']/'physics.jsonl').read_text().splitlines()
                before=phases['expired']
                for line in lines:
                    z=json.loads(line)
                    if z[10] is None:phases['inactive']+=1
                    elif max(abs(z[8]),abs(z[9]))>1e-6:phases['commanded']+=1
                    elif max(map(abs,byid[z[10]]['cmd']))<=1e-6:phases['requested_zero']+=1
                    else:phases['expired']+=1
                assert phases['expired']-before==trial['expired']
            print('physical command ticks',dict(phases))
            print('late bursts',dict(Counter(len(list(items)) for xs in trials
                for late,items in itertools.groupby(xs,key=lambda r:r['late']) if late)))
            print('over 400ms',sum(r['rtt']>.400 for r in rows),'over 192ms on board',sum(r['pi_ms']>192 for r in rows))

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check',action='store_true',help='verify stored values without updating the file')
    parser.add_argument('--sources',action='store_true',help='print source lines, ids and hashes')
    parser.add_argument('--audit',action='store_true',help='print measured timing diagnostics')
    args=parser.parse_args()
    out=build()
    assert list(events([6,7,5],end_step=24))==[(0,0,6,False),(1,6,13,True),(2,18,23,False)]
    if not args.check:
        DEST.write_text('{\n'+',\n'.join('  '+json.dumps(k)+': '+json.dumps(v) for k,v in out.items())+'\n}\n',encoding='utf-8')
    data=json.loads(DEST.read_text(encoding='utf-8'))
    assert data==out and all(type(z) is int and z>=1 for a in data.values() for z in a)
    if args.sources:sources()
    if args.audit:audit()
    print('Verified',len(data),'schedules x',N,'requests')

if __name__=='__main__':main()
