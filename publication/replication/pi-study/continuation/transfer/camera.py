"""Independent virtual camera check. Never transmits scene, timestamps of masks, or truth pose to Pi."""
import subprocess,threading,queue,json,time,math,base64,gzip,sys
import cv2 as cv
import numpy as np
from pathlib import Path
from plant import ROOT,STEP,Plant,sha,dump,emit,N
ARCH=ROOT.parent/'dec16/webots'
def design(label):
    out=[]
    for k in ('empty','prop','leave_prop'):
        out.append(dict(scene=k,seed=0,key=k,mask_step=-1,predictive=True,memory=True))
    for i,base in enumerate(('cross511','oncoming511','oncoming512','cross512')):
        for p in ([False,True] if i%2==0 else [True,False]):
            out.append(dict(scene=base[:-3],seed=int(base[-3:]),key=base+'-p'+str(int(p)),mask_step=-1,
                            predictive=p,memory=True))
    return out

class Link:
    def __init__(self,root):
        raise RuntimeError("Offline publication. The board transport is disabled.")
    def send(self,**params):
        self.i+=1
        self.proc.stdin.write((json.dumps(dict(params,id=self.i))+'\n').encode());self.proc.stdin.flush()
    def get(self,wait):
        try:end,z=self.q.get(timeout=40. if wait else 0)
        except queue.Empty:
            if wait:raise TimeoutError("no response from Pi")
            return None
        if not z or z['id']!=self.i:raise RuntimeError('invalid Pi reply')
        return end,z
    def close(self):
        self.proc.stdin.close()
        self.proc.wait(timeout=12)
        self.err.close()

def path(c):
    if c['scene'] in ('empty','prop'):return [(-5.,4.)]*(N+1)
    if c['scene']=='leave_prop':
        return [(1.98,min(1.7,-.31+.53*max(0.,j*STEP-.5))) for j in range(N+1)]
    pts=json.loads((ARCH/(c['scene']+str(c['seed'])+'.json')).read_text())
    return [pts[min(j,len(pts)-1)] for j in range(N+1)]

def trial(plant,cam,encoders,bridge,c,folder,live):
    folder.mkdir()
    pts=path(c)
    # Frozen avatar yaw as in Dec16 HuNavSim trace replay, never used for position correction.
    box=(1.34,.0) if c['scene'] in ('prop','leave_prop') else None
    plant.reset(pts[0],math.pi/2,box)
    bridge.send(predictive=c['predictive'],memory=c['memory'])
    _,hello=bridge.get(True)
    assert hello['node']=='robotpi' and hello['machine']=='aarch64'
    assert hello['model']==sha(ROOT.parents[1]/'output/mono/pi/native.onnx')
    for f,h in hello['files'].items():assert h==sha((ROOT/'transfer' if f=='board.py' else ROOT if f!='yolo.py' else ROOT.parents[1]/'output/mono/pi')/f)
    dump(folder/'identity.json',hello)
    prev=[x.getValue() for x in encoders]
    request=active=None
    log=[];steps=[];changes=[];age_records=[]
    skipped=expired=late=0
    u=[0.,0.]
    def receive(j,wait=False):
        nonlocal request,active,late
        result=bridge.get(wait)
        if result is None:return
        end,reply=result
        elapsed=end-request['start']
        lag=j-request['step']
        miss=live and (elapsed>.192 or lag>6)
        request.update(reply,lag_steps=lag,rtt=elapsed,late=miss,applied=0)
        if miss:late+=1
        active=request if not miss else None
        log.append(request);request=None
    begin=time.perf_counter()
    while not plant.reason:
        j=plant.j
        if live:
            time.sleep(max(0.,begin+j*STEP-time.perf_counter()))
            if request:receive(j)
        if j%6==0:
            if request:skipped+=1
            else:
                start=time.perf_counter()
                img=np.frombuffer(cam.getImage(),dtype=np.uint8).reshape((240,320,4))[:,:,:3].copy()
                ok,jpg=cv.imencode('.jpg',img,[cv.IMWRITE_JPEG_QUALITY,92]);assert ok
                bridge.send(t=j*STEP,encoders=changes,prior=u,jpeg=base64.b64encode(jpg).decode('ascii'))
                request=dict(step=j,start=start,truth=plant.last,person=pts[j])
                changes=[]
                (folder/f'{j:03}.jpg').write_bytes(jpg.tobytes())
                if not live:receive(j,True)
        u=[0.,0.]
        age=None
        if active:
            last=active['step']*STEP if active['clear'] else active['last_seen']
            age=None if last is None else (j+1)*STEP-last
            ok=age is not None and -.00001<=age<=.400001 and j-active['step']<(12 if live else 6)
            if ok:
                u=active['cmd'];active['applied']+=1
            elif max(map(abs,active['cmd']))>1e-6:expired+=1
        if max(map(abs,u))>1.e-6:
            assert age is not None and age<=.400001
            age_records.append(age)
        step=plant.advance(u,pts[j+1])
        now=[x.getValue() for x in encoders]
        changes.append([z-w for z,w in zip(now,prev)])
        prev=now
        steps.append([*step,active['id'] if active else None,age,time.perf_counter()-begin])
    plant.motion([0.,0.])
    if request:receive(plant.j,True)
    with (folder/'responses.jsonl').open('x') as out:
        for record in log:emit(out,record)
    with (folder/'physics.jsonl').open('x') as out:
        for record in steps:emit(out,record)
    return dict(plant.finish(c,0,0),pace='live' if live else 'sync',n=len(log),sent=len(log),late=late,skipped=skipped,
        matches=sum(z['point'] is not None for z in log),free=sum(z['clear'] for z in log),
        expired=expired,peak_used_age=max(age_records,default=None),
        rtt_p50_ms=1000*float(np.median([z['rtt'] for z in log])),pi_p50_ms=float(np.median([z['pi_ms'] for z in log])),
        wall_s=steps[-1][-1],last_x=plant.last[0])
def run(bot,label):
    root=ROOT/'runs'/label
    root.mkdir(exist_ok=False,parents=True)
    part=[c for c in design(label) if c["seed"]!=0]
    dump(root/'design.json',dict(conditions=part,live='live' in label,
         step_schema=['j','x','y','yaw','px','py','person_gap','wall_gap','v','w','request','age_end_s','elapsed'],
         hashes={f:sha(ROOT/f) for f in ('transfer/board.py','plant.py','policy.py','transfer/camera.py','follow.py')}))
    plant=Plant(bot)
    cam=bot.getDevice('camera');cam.enable(32)
    encoders=[bot.getDevice(side+' encoder') for side in ('left','right')]
    for e in encoders:e.enable(32)
    bridge=Link(root)
    try:
        with (root/'progress.jsonl').open('x') as out:
            for c in part:
                result=trial(plant,cam,encoders,bridge,c,root/c['key'],'live' in label)
                emit(out,result);out.flush()
        dump(root/'complete.json',dict(n=len(part),msgs=bridge.i))
    finally:bridge.close()
