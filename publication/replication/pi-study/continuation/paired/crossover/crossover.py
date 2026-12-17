"""Only virtual Webots wheels, local YOLO and recorded release schedules."""
import sys
sys.dont_write_bytecode=True
import base64, json, os, math, hashlib, gzip, platform, importlib.util
from pathlib import Path
os.environ['OPENBLAS_NUM_THREADS']=os.environ['OMP_NUM_THREADS']='1'
HERE=Path(__file__).resolve().parent
PROJECT=HERE.parents[1]
PIMODEL=PROJECT.parents[1]/'output/mono/pi'
sys.path[:0]=[str(PROJECT),str(PIMODEL)]
import cv2 as cv
import numpy as np
import onnxruntime as ort
from plant import STEP, N, Plant, sha, emit, dump
from yolo import Person
cv.setNumThreads(1)
RUN=HERE/'logs'
ARCH=PROJECT.parent/'dec16/webots'
SOURCES={'original':'rgb-live','strict':'rgb-edge-live'}
BOARDS={'original':PROJECT/'board.py','strict':PROJECT/'edge/board.py'}
KEYS=[f'{scene}-p{p}' for scene in ('cross511','oncoming511','oncoming512','cross512') for p in (0,1)]


def boards():
    instances={}
    for name,p in BOARDS.items():
        spec=importlib.util.spec_from_file_location('offline_'+name,p)
        module=importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        instances[name]=module.CameraRun
    return instances


def source_dir(key, schedule):
    folder=SOURCES['original' if schedule=='local' else schedule]
    return PROJECT/'runs'/folder/key


def timeline(key, schedule):
    """Match original release events exactly up to the end of each recording."""
    folder=source_dir(key,schedule)
    raw=list(map(json.loads,(folder/'responses.jsonl').read_text().splitlines()))
    events=[]
    j=0
    while j<N:
        i=len(events)
        r=raw[i%len(raw)]
        repeated=i>=len(raw)
        if schedule=='local':
            lag=max(1,math.ceil(r['pi_ms']/(1000*STEP)))
            late=lag>6
        elif not repeated:
            assert j==r['step'] and r['lag_steps']>0
            lag=r['lag_steps']
            late=r['late']
        else:
            # Cycle the original RTT array, avoiding the artificially truncated
            # final lag that can occur when the source run reaches a terminal state.
            lag=max(1,math.ceil(r['rtt']/STEP))
            late=lag>6
        events.append(dict(step=j,lag_steps=lag,late=late,arrival=j+lag,repeat=repeated,
                           source_index=i%len(raw),source_id=r['id'],source_step=r['step'],
                           source_ms=r['pi_ms'] if schedule=='local' else r['rtt']*1000))
        j+=6*max(1,math.ceil(lag/6))
    if schedule!='local':assert len(events)>=len(raw)
    return events


def design():
    cases=[]
    schedules={}
    hashes={}
    for schedule in ('original','strict','local'):
        schedules[schedule]={}
        for idx,key in enumerate(KEYS):
            scene=key.split('-')[0]
            schedules[schedule][key]=timeline(key,schedule)
            d=source_dir(key,schedule)
            identity=json.loads((d/'identity.json').read_text())
            assert identity['model']==sha(PIMODEL/'native.onnx')
            board=BOARDS[schedule if schedule!='local' else 'original']
            assert identity['files']=={'board.py':sha(board),'policy.py':sha(PROJECT/'policy.py'),'yolo.py':sha(PIMODEL/'yolo.py')}
            hashes[str((d/'responses.jsonl').relative_to(PROJECT.parents[1]).as_posix())]=sha(d/'responses.jsonl')
            for mode in (('original','strict') if idx%2==0 else ('strict','original')):
                cases.append(dict(scene=scene[:-3], seed=int(scene[-3:]), historical=key,
                                  key=f'{key}_{schedule}_{mode}', memory=True, predictive=key.endswith('1'),
                                  mask_step=-1, schedule=schedule,mode=mode))
    files=[*BOARDS.values(),PROJECT/'policy.py',PROJECT/'plant.py',PIMODEL/'native.onnx',
           PIMODEL/'yolo.py', HERE/'crossover.py', HERE/'worlds/crossover.wbt',
           HERE/'protos/CrossRover.proto', HERE/'controllers/crossrun/crossrun.py',
           *[ARCH/(k.split('-')[0]+'.json') for k in KEYS]]
    hashes.update({f.relative_to(PROJECT.parents[1]).as_posix():sha(f) for f in files})
    return dict(cases=cases,schedules=schedules,hashes=hashes,
        steps=['j','x','y','yaw','px','py','person_gap','wall_gap','v','w','request','age_end_s'],
        environment=dict(python=platform.python_version(),arch=platform.machine(),
          numpy=np.__version__,onnxruntime=ort.__version__,opencv=cv.__version__,threads=1))


def trial(c, schedule, plant, cam, encoders, ctor, detector):
    pts=json.loads((ARCH/(c['historical'].split('-')[0]+'.json')).read_text())
    def pos(j):return pts[min(j,len(pts)-1)]
    plant.reset(pos(0),math.pi/2,None)
    ctrl=ctor(c)
    prev=[x.getValue() for x in encoders]
    u=[0.,0.]
    pending=active=None
    changes=[];calls=[];steps=[];ages=[]
    expired=skipped=0
    while not plant.reason:
        j=plant.j
        if pending and j==pending['arrival']:
            active=None if pending['late'] else pending
            pending=None
        if j%6==0:
            if pending:
                skipped+=1
            else:
                event=schedule[len(calls)]
                assert event['step']==j
                img=np.frombuffer(cam.getImage(),dtype=np.uint8).reshape((240,320,4))[:,:,:3].copy()
                ok,jpg=cv.imencode('.jpg',img,[cv.IMWRITE_JPEG_QUALITY,92])
                assert ok
                req=dict(t=j*STEP,encoders=changes,prior=u,jpeg=base64.b64encode(jpg).decode('ascii'))
                ans=ctrl.step(req,detector)
                pending=dict(event,**ans,id=len(calls)+1,applied=0,jpeg=hashlib.sha256(jpg).hexdigest(),
                             truth=plant.last,person=pos(j),encoders=changes,prior=u)
                calls.append(pending)
                changes=[]
        u=[0.,0.]
        age=None
        if active:
            last=active['step']*STEP if active['clear'] else active['last_seen']
            age=None if last is None else (j+1)*STEP-last
            ok=age is not None and -.00001<=age<=.400001 and j-active['step']<12
            if ok:
                u=active['cmd']
                active['applied']+=1
            elif max(map(abs,active['cmd']))>1e-6:expired+=1
        if max(map(abs,u))>1.e-6:
            assert age is not None and age<=.400001
            ages.append(age)
        step=plant.advance(u,pos(j+1))
        now=[x.getValue() for x in encoders]
        changes.append([z-w for z,w in zip(now,prev)])
        prev=now
        steps.append([*step,active['id'] if active else None,age])
    plant.motion([0.,0.])
    with gzip.open(RUN/(c['key']+'.json.gz'),'xt',encoding='utf-8',compresslevel=2) as f:
        json.dump(dict(condition=c,calls=calls,steps=steps),f,separators=(',',':'),allow_nan=False)
    return dict(plant.finish(c,0,0),mode=c['mode'],schedule=c['schedule'],historical=c['historical'],
              sent=len(calls),late=sum(z['late'] for z in calls),skipped=skipped,
              repeated=sum(z['repeat'] for z in calls),expired=expired,
              peak_used_age=max(ages,default=None),last_x=plant.last[0])


def run(bot):
    plan=design()
    RUN.mkdir(exist_ok=True)
    file=HERE/'design.json'
    if file.exists():assert plan==json.loads(file.read_text())
    else:dump(file,plan)
    progress=HERE/'progress.jsonl'
    done=list(map(json.loads,progress.read_text().splitlines())) if progress.exists() else []
    assert [r['key'] for r in done]==[r['key'] for r in plan['cases'][:len(done)]]
    detector=Person(PIMODEL/'native.onnx',threads=1)
    detector.detect(np.zeros((240,320,3),np.uint8))
    modes=boards()
    plant=Plant(bot)
    cam=bot.getDevice('camera');cam.enable(32)
    encoders=[bot.getDevice(side+' encoder') for side in ('left','right')]
    for e in encoders:e.enable(32)
    with progress.open('a') as out:
        for c in plan['cases'][len(done):]:
            res=trial(c,plan['schedules'][c['schedule']][c['historical']],plant,cam,encoders,modes[c['mode']],detector)
            emit(out,res);out.flush()
    dump(HERE/'complete.json',dict(n=len(plan['cases'])))


if __name__=='__main__':
    dest=HERE/'controllers/crossrun'
    dest.mkdir(exist_ok=True,parents=True)
    for d in ['protos','worlds']:(HERE/d).mkdir(exist_ok=True)
    def write(p,t):
        if p.exists():assert p.read_text()==t
        else:p.write_text(t)
    write(dest/'runtime.ini',(PROJECT/'controllers/drive/runtime.ini').read_text())
    write(HERE/'protos/CrossRover.proto',(PROJECT/'protos/DriveRover.proto').read_text().replace('DriveRover','CrossRover').replace('controller "drive"','controller "crossrun"'))
    write(HERE/'worlds/crossover.wbt',(PROJECT/'worlds/rgb-live.wbt').read_text().replace('DriveRover','CrossRover').replace('rgb-live','crossover').replace('avatar/standing.obj','../../../worlds/avatar/standing.obj'))
    plan=design()
    print('conditions',len(plan['cases']))
    print('board types',list(boards()))
    assert len(plan['cases'])==48
