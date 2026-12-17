"""Independent checks for the eight additional, uncached real-time runs."""
from pathlib import Path
import math, json, statistics, gzip, hashlib,csv
import numpy as np
from statistics import median
import cv2 as cv
DIR=Path(__file__).resolve().parent
P=DIR/'paced'
import sys
sys.path.insert(0,str(DIR.parent))
from public_archive import source_matches, model_digest
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def summary(ls):
    return dict(n=len(ls),goal=sum(r['reason']=='goal' for r in ls),overlap=sum(r['reason']=='person' for r in ls),
                timeout=sum(r['reason']=='timeout' for r in ls),under20=sum(r['gap_cm']<20 for r in ls))
def check():
    lock=json.loads((P/'design.json').read_text())
    for name,h in lock['hashes'].items():assert source_matches(name,h),name
    rows=list(map(json.loads,(P/'progress.jsonl').read_text().splitlines()))
    assert len(rows)==len(lock['conditions'])==json.loads((P/'complete.json').read_text())['n']==8
    tables=[];allcmd=[]
    for c,r in zip(lock['conditions'],rows):
        assert c['key']==r['key'] and c['mode']=='adaptive' and c['memory']
        pts=json.loads((DIR.parents[1]/'dec16/webots'/(c['scene']+str(c['seed'])+'.json')).read_text())
        with gzip.open(P/'logs'/(c['key']+'.json.gz'),'rt') as f:z=json.load(f)
        assert z['condition']==c
        identity=z['identity'];calls=z['calls'];u=z['steps']
        assert identity['machine']=='aarch64' and identity['node']=='robotpi'
        assert identity['model']==model_digest()
        for s,file in [('service.py',DIR/'uncached.py'),('adaptive.py',DIR/'adaptive.py'),('board.py',DIR.parent/'board.py'),
            ('edge_board.py',DIR.parent/'edge/board.py'),('policy.py',DIR.parent/'policy.py'),('yolo.py',DIR.parents[2]/'output/mono/pi/yolo.py')]:
            assert identity['files'][s]==sha(file)
        assert len(calls)==r['fresh']==r['sent']
        assert len(u)==round(r['end_s']/.032)
        allcmd.extend(calls)
        schedule={}
        expected=0
        for a in calls:
            assert not a['hit'] and a['step']==expected and a['arrival']==a['step']+a['lag']
            assert a['late']==(a['lag']>6 or a['wall_ms']>192)
            assert a['discard']==(a['lag']>=12 or a['wall_ms']>=384)
            expected=6*math.ceil(a['arrival']/6)
            img=P/'images'/(a['jpeg']+'.jpg')
            assert sha(img)==a['jpeg']
            rgb=cv.imdecode(np.frombuffer(img.read_bytes(),np.uint8),1)[:,:,::-1]
            assert hashlib.sha256(rgb.tobytes()).hexdigest()==a['rgb_sha256']
            schedule[a['arrival']]=None if a['discard'] else a
        active=None;gap=10;age_max=0
        for j,s in enumerate(u,1):
            t,x,y,a,px,py,g,wall,v,w,idx,age,elapsed=s
            assert j==t and [px,py]==pts[min(j,len(pts)-1)]
            if j-1 in schedule:active=schedule[j-1]
            assert idx==(active['id'] if active else None)
            choice=[0.,0.]
            if active:
                last=active['step']*.032 if active['clear'] or active['creep'] else active['last_seen']
                if last is None:assert age is None
                else:
                    assert abs(age-(j*.032-last))<1e-8
                    if 0<=age<=.400001 and j-active['step']<=12:choice=active['cmd']
            assert [v,w]==choice
            if max(abs(v),abs(w))>.000001:age_max=max(age_max,age)
            dx=px-x;dy=py-y
            gg=math.hypot(max(0.,abs(dx*math.cos(a)+dy*math.sin(a))-.24),max(0.,abs(dy*math.cos(a)-dx*math.sin(a))-.21))-.3
            assert abs(g-gg)<1e-8
            gap=min(gap,g)
        assert gap==r['min_gap_m'] and age_max<=.400001
        assert r['reason']==('person' if gap<=0 else 'goal' if math.hypot(x-3.2,y)<.18 else 'timeout')
        tables.append(dict(key=r['key'],reason=r['reason'],gap_cm=gap*100,end_s=r['end_s'],requests=len(calls),
             late=r['late'],skipped=r['skipped'],recovered=r['recovered'],peak_age_s=age_max,
             pi_median_ms=median(x['pi_ms'] for x in calls),rtt_median_ms=median(x['wall_ms'] for x in calls)))
    summary_row=dict(**summary(tables),requests=len(allcmd),late=sum(c['late'] for c in allcmd),skipped=sum(t['skipped'] for t in tables),
            recovered=sum(t['recovered'] for t in tables),pi_ms=median(c['pi_ms'] for c in allcmd),
            rtt_ms=median(c['wall_ms'] for c in allcmd),p95_ms=float(np.percentile([c['wall_ms'] for c in allcmd],95)))
    with (P/'drives.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=tables[0]);w.writeheader();w.writerows(tables)
    (P/'summary.json').write_text(json.dumps(summary_row,indent=2))
    print(summary_row)
if __name__=='__main__':check()
