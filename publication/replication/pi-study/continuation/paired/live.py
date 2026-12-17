"""Independent uncached, wall-clock-paced check of the new method on the eight earlier runs.
No matching of response times here. Do not mix these records into the paired design.
"""
import base64, json, math, sys, time, gzip, hashlib, subprocess
from pathlib import Path
import numpy as np
import cv2 as cv
DIR=Path(__file__).resolve().parent
sys.path.insert(0,str(DIR.parent))
from plant import ROOT,STEP,Plant,sha,dump,emit,N
import embedded,series
def design():
    return [dict(c,mode='adaptive',group='live') for c in embedded.design('live') if c['seed']!=0]
def trial(plant,cam,encoders,bridge,c,root):
    pts=embedded.path(c)
    plant.reset(pts[0],math.pi/2,None)
    bridge.send(predictive=c['predictive'],memory=True,mode=c['mode'])
    _,hello=bridge.get(True)
    assert hello['node']=='robotpi' and hello['machine']=='aarch64'
    assert hello['model']==sha(ROOT.parents[1]/'output/mono/pi/native.onnx')
    assert hello['files']=={s:sha(DIR/'uncached.py' if s=='service.py' else p) for s,p in series.files.items()}
    prev=[x.getValue() for x in encoders]
    request=active=None
    log=[];steps=[];changes=[];ages=[]
    skipped=expired=0
    u=[0.,0.]
    def receive(j,wait=False):
        nonlocal request,active
        res=bridge.get(wait)
        if res is None:return
        end,reply=res
        lag=j-request['step']
        elapsed=end-request['start']
        request.update(reply,wall_ms=elapsed*1000,applied=0,lag=lag,arrival=j,late=elapsed>.192 or lag>6)
        assert not request['hit']
        request['discard']=lag>=12 or elapsed>=.384
        active=None if request['discard'] else request
        log.append(request);request=None
    begin=time.perf_counter()
    while not plant.reason:
        j=plant.j
        time.sleep(max(0.,begin+j*STEP-time.perf_counter()))
        if request:receive(j)
        if j%6==0:
            if request:skipped+=1
            else:
                start=time.perf_counter()
                img=np.frombuffer(cam.getImage(),dtype=np.uint8).reshape((240,320,4))[:,:,:3].copy()
                ok,jpg=cv.imencode('.jpg',img,[cv.IMWRITE_JPEG_QUALITY,92]);assert ok
                bridge.send(t=j*STEP,encoders=changes,prior=u,jpeg=base64.b64encode(jpg).decode('ascii'))
                digest=hashlib.sha256(jpg).hexdigest()
                request=dict(step=j,start=start,truth=plant.last,person=pts[j],
                             jpeg=digest,prior=u,encoders=changes)
                changes=[]
                target=root/'images'/(digest+'.jpg')
                if not target.exists():target.write_bytes(jpg.tobytes())
        u=[0.,0.]
        age=None
        if active:
            last=active['step']*STEP if active['clear'] or active['creep'] else active['last_seen']
            age=None if last is None else (j+1)*STEP-last
            ok=age is not None and -.00001<=age<=.400001 and j-active['step']<12
            if ok:
                u=active['cmd'];active['applied']+=1
            elif max(map(abs,active['cmd']))>1e-6:expired+=1
        if max(map(abs,u))>1.e-6:
            assert age is not None and age<=.400001
            ages.append(age)
        step=plant.advance(u,pts[j+1])
        now=[x.getValue() for x in encoders]
        changes.append([z-w for z,w in zip(now,prev)])
        prev=now
        steps.append([*step,active['id'] if active else None,age,time.perf_counter()-begin])
    plant.motion([0.,0.])
    if request:receive(plant.j,True)
    with gzip.open(root/'logs'/(c['key']+'.json.gz'),'wt',encoding='utf-8',compresslevel=2) as f:
        json.dump(dict(identity=hello,condition=c,calls=log,steps=steps),f,separators=(',',':'),allow_nan=False)
    return dict(plant.finish(c,0,0),mode=c['mode'],group=c['group'],
              sent=len(log),late=sum(z['late'] for z in log),skipped=skipped,temp=hello['cpu_millideg']/1000,
              recovered=sum(z['late'] and z['applied']>0 and max(map(abs,z['cmd']))>1.e-6 for z in log),
              fresh=sum(not z['hit'] for z in log),expired=expired,peak_used_age=max(ages,default=None),
              wall_s=steps[-1][-1],last_x=plant.last[0])
class LiveLink(embedded.Link):
    def __init__(self,root):
        raise RuntimeError("Offline publication. The board transport is disabled.")
def run(bot,label):
    assert label=='paced'
    root=DIR/'paced'
    root.mkdir(exist_ok=True)
    for d in ['logs','images']:(root/d).mkdir(exist_ok=True)
    part=design()
    lock=dict(conditions=part,hashes={str(p.relative_to(ROOT)):sha(p) for p in [DIR/'live.py',DIR/'adaptive.py',
        DIR/'uncached.py',ROOT/'board.py',ROOT/'edge/board.py',ROOT/'policy.py',ROOT/'plant.py',ROOT/'embedded.py']},
        step_schema=['j','x','y','yaw','px','py','person_gap','wall_gap','v','w','request','age_end_s','wall_s'])
    if (root/'design.json').exists():assert lock==json.loads((root/'design.json').read_text())
    else:dump(root/'design.json',lock)
    previous=root/'progress.jsonl'
    done=list(map(json.loads,previous.read_text().splitlines())) if previous.exists() else []
    assert [r['key'] for r in done]==[r['key'] for r in part[:len(done)]]
    plant=Plant(bot)
    cam=bot.getDevice('camera');cam.enable(32)
    encoders=[bot.getDevice(side+' encoder') for side in ('left','right')]
    for e in encoders:e.enable(32)
    bridge=LiveLink(root)
    try:
        with previous.open('a') as out:
            for c in part[len(done):]:
                result=trial(plant,cam,encoders,bridge,c,root)
                emit(out,result);out.flush()
        dump(root/'complete.json',dict(n=len(part)))
    finally:bridge.close()
if __name__=='__main__':
    dest=DIR/'controllers/pacedrun'
    dest.mkdir(exist_ok=True,parents=True)
    def write(p,t):
        if p.exists():assert p.read_text()==t
        else:p.write_text(t)
    write(DIR/'uncached.py',(DIR/'service.py').read_text().replace('self.hit=self.digest in self.memo','self.hit=False').replace('Exact image memoization for deterministic replay only.','Uncached wall-clock experiment.'))
    write(dest/'runtime.ini',(ROOT/'controllers/drive/runtime.ini').read_text())
    write(dest/'pacedrun.py',(DIR/'controllers/matchedrun/matchedrun.py').read_text().replace('matched','paced').replace('from series import run','from live import run'))
    write(DIR/'protos/PacedRover.proto',(DIR/'protos/MatchedRover.proto').read_text().replace('MatchedRover','PacedRover').replace('matchedrun','pacedrun'))
    write(DIR/'worlds/paced.wbt',(DIR/'worlds/matched.wbt').read_text().replace('MatchedRover','PacedRover').replace('matched','paced'))
    assert len(design())==8
