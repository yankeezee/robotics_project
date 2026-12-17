"""Common-delay Webots HIL replay. Send identical timestamp schedules, not identical images.
Responses are computed on the real Pi but only released at a preassigned simulation step.
"""
import base64, json, math, sys, time, gzip, hashlib, subprocess
from pathlib import Path
import numpy as np
import cv2 as cv
DIR=Path(__file__).resolve().parent
sys.path.insert(0,str(DIR.parent))
from plant import ROOT,STEP,Plant,sha,dump,emit,N
import embedded
SCHEDULES=json.loads((DIR/'schedules/schedules.json').read_text())
OLD=['cross511','oncoming511','oncoming512','cross512']
NEW=['cross514','diagonal711','oncoming513','diagonal712','oncoming514','oncoming515','diagonal713','oncoming516','diagonal714','oncoming517']
CTRL=['side_left','side_right','empty','prop','leave_prop']
def design():
    cases=[]
    def add(name,pred,sched,cat,ablate):
        block=f"{name}-p{int(pred)}-{sched}"
        modes=['original','strict','adaptive']+(['age'] if ablate else [])
        k=len(cases)//3%len(modes)
        for m in modes[k:]+modes[:k]:
            cases.append(dict(scene=name,key=f"{block}-{m}",block=block,schedule=sched,mode=m,
                        group=cat,seed=int(name[-3:]) if name[-3:].isdigit() else 0,
                        mask_step=-1,predictive=pred,memory=True))
    for k,n in enumerate(OLD):
        add(n,True,'live0'+str(k+1),'familiar',True)
        add(n,False,'live0'+str(k+1),'fixed',False)
    for k,n in enumerate(CTRL):
        add(n,True,'edge0'+str(k+1),'control',False)
    for typ in ['live','edge']:
        for k,n in enumerate(NEW):
            add(n,True,typ+'0'+str(k%5+1),'additional',typ=='live')
    for k,n in enumerate(OLD):
        add(n,True,'edge0'+str(k+1),'familiar',False)
    return cases
def path(c):
    name=c['scene']
    if name.startswith('side_'):return [[1.35,.95 if name=='side_left' else -.95]]*(N+1)
    if name in CTRL:return embedded.path(c)
    p=DIR/'paths' if name in NEW else ROOT.parent/'dec16/webots'
    points=json.loads((p/(name+'.json')).read_text())
    return [points[min(j,len(points)-1)] for j in range(N+1)]
class Link(embedded.Link):
    def __init__(self,root):
        raise RuntimeError("Offline publication. The board transport is disabled.")
files={'board.py':ROOT/'board.py','edge_board.py':ROOT/'edge/board.py','policy.py':ROOT/'policy.py',
       'service.py':DIR/'service.py','adaptive.py':DIR/'adaptive.py','yolo.py':ROOT.parents[1]/'output/mono/pi/yolo.py'}
def trial(plant,cam,encoders,bridge,c,root):
    pts=path(c)
    box=(1.34,.0) if c['scene'] in ('prop','leave_prop') else None
    plant.reset(pts[0],math.pi/2,box)
    bridge.send(predictive=c['predictive'],memory=True,mode=c['mode'])
    _,hello=bridge.get(True)
    assert hello['node']=='robotpi' and hello['machine']=='aarch64'
    assert hello['model']==sha(ROOT.parents[1]/'output/mono/pi/native.onnx')
    assert hello['files']=={s:sha(p) for s,p in files.items()}
    prev=[x.getValue() for x in encoders]
    request=active=None
    log=[];steps=[];changes=[];ages=[]
    skipped=expired=0
    u=[0.,0.]
    begin=time.perf_counter()
    delays=SCHEDULES[c['schedule']]
    recover=c['mode'] in ['adaptive','age']
    def receive():
        nonlocal request,active
        end,reply=bridge.get(True)
        request.update(reply,wall_ms=(end-request['start'])*1000,applied=0)
        request['discard']=request['lag']>=(12 if recover else 7)
        active=None if request['discard'] else request
        log.append(request)
        request=None
    while not plant.reason:
        j=plant.j
        if request and j==request['arrival']:receive()
        if j%6==0:
            if request:skipped+=1
            else:
                img=np.frombuffer(cam.getImage(),dtype=np.uint8).reshape((240,320,4))[:,:,:3].copy()
                ok,jpg=cv.imencode('.jpg',img,[cv.IMWRITE_JPEG_QUALITY,92]);assert ok
                start=time.perf_counter()
                bridge.send(t=j*STEP,encoders=changes,prior=u,jpeg=base64.b64encode(jpg).decode('ascii'))
                lag=delays[len(log)]
                digest=hashlib.sha256(jpg).hexdigest()
                request=dict(step=j,lag=lag,arrival=j+lag,late=lag>6,start=start,truth=plant.last,person=pts[j],
                             jpeg=digest,prior=u,encoders=changes)
                changes=[]
                target=root/'images'/(digest+'.jpg')
                if not target.exists():target.write_bytes(jpg.tobytes())
        u=[0.,0.]
        age=None
        if active:
            last=active['step']*STEP if active['clear'] or active.get('creep') else active['last_seen']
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
        steps.append([*step,active['id'] if active else None,age])
    plant.motion([0.,0.])
    if request:receive()
    with gzip.open(root/'logs'/(c['key']+'.json.gz'),'wt',encoding='utf-8',compresslevel=2) as f:
        json.dump(dict(identity=hello,condition=c,calls=log,steps=steps),f,separators=(',',':'),allow_nan=False)
    return dict(plant.finish(c,0,0),mode=c['mode'],block=c['block'],schedule=c['schedule'],group=c['group'],
              sent=len(log),late=sum(z['late'] for z in log),skipped=skipped,temp=hello['cpu_millideg']/1000,
              recovered=sum(z['late'] and z['applied']>0 and max(map(abs,z['cmd']))>1.e-6 for z in log),
              fresh=sum(not z['hit'] for z in log),expired=expired,peak_used_age=max(ages,default=None),
              wall_s=time.perf_counter()-begin,last_x=plant.last[0])
def run(bot,label):
    assert label=='matched'
    root=DIR/'results'
    root.mkdir(exist_ok=True)
    for d in ['logs','images']:(root/d).mkdir(exist_ok=True)
    part=design()
    lock=dict(conditions=part,hashes={str(p.relative_to(ROOT)):sha(p) for p in [DIR/'series.py',DIR/'adaptive.py',
        DIR/'service.py',DIR/'schedules/schedules.json',DIR/'DESIGN.md',ROOT/'board.py',ROOT/'edge/board.py',ROOT/'policy.py',ROOT/'plant.py',ROOT/'embedded.py']},
        path_hashes={c['scene']:hashlib.sha256(json.dumps(path(c)).encode()).hexdigest() for c in part},
        step_schema=['j','x','y','yaw','px','py','person_gap','wall_gap','v','w','request','age_end_s'])
    if (root/'design.json').exists():assert lock==json.loads((root/'design.json').read_text())
    else:dump(root/'design.json',lock)
    previous=root/'progress.jsonl'
    done=list(map(json.loads,previous.read_text().splitlines())) if previous.exists() else []
    assert [r['key'] for r in done]==[r['key'] for r in part[:len(done)]]
    plant=Plant(bot)
    cam=bot.getDevice('camera');cam.enable(32)
    encoders=[bot.getDevice(side+' encoder') for side in ('left','right')]
    for e in encoders:e.enable(32)
    bridge=Link(root)
    try:
        with previous.open('a') as out:
            for c in part[len(done):]:
                result=trial(plant,cam,encoders,bridge,c,root)
                emit(out,result);out.flush()
        dump(root/'complete.json',dict(n=len(part)))
    finally:bridge.close()
if __name__=='__main__':
    dest=DIR/'controllers/matchedrun'
    dest.mkdir(exist_ok=True,parents=True)
    for d in ['protos','worlds']:(DIR/d).mkdir(exist_ok=True)
    def write(p,t):
        if p.exists():assert p.read_text()==t
        else:p.write_text(t)
    write(dest/'runtime.ini',(ROOT/'controllers/drive/runtime.ini').read_text())
    write(dest/'matchedrun.py',(ROOT/'controllers/drive/drive.py').read_text().replace("if label.startswith('rgb'):","if label=='matched':").replace('from embedded import run','from series import run'))
    write(DIR/'protos/MatchedRover.proto',(ROOT/'protos/DriveRover.proto').read_text().replace('DriveRover','MatchedRover').replace('controller "drive"','controller "matchedrun"'))
    write(DIR/'worlds/matched.wbt',(ROOT/'worlds/rgb-sync.wbt').read_text().replace('DriveRover','MatchedRover').replace('rgb-sync','matched').replace('avatar/standing.obj','../../worlds/avatar/standing.obj'))
    assert len(design())==125
    for c in design():assert len(path(c))==631
    print(len(design()),len(set(c['block'] for c in design())))
