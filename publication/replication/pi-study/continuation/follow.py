"""Supplementary Webots experiments, separated from the locked primary experiment."""
import math, json, time, gzip, random, inspect
from plant import ROOT, STEP, N, Plant, emit, sha, dump, Policy
import scenarios

def new_starts():
    src=inspect.getsource(scenarios.cases)
    assert '26121700' in src
    # Change only the seed base, leaving every distribution fixed.
    scope=vars(scenarios).copy()
    exec(src.replace('26121700','26131700'),scope)
    out=scope['cases']()
    for i in range(20):
        seed=26132000+i
        rng=random.Random(seed)
        out.append(dict(scene='side',seed=seed,side=rng.choice((-1,1)),x=rng.uniform(1.48,2.26),
                   y0=rng.uniform(1.39,1.69),mask_step=-1))
    return out

def design(visibility):
    tasks=[]
    for i,c in enumerate(scenarios.cases() if visibility else new_starts()):
        if visibility:
            event=6*round(c['event']/(6*STEP))
            modes=[(p,False,lead,0 if lead==-1 else max(0,event-lead*6))
                   for lead in [-1,12,9,6,3,0] for p in (False,True)]
        else:
            modes=[(False,False,-1,0),(True,True,-1,0),(False,True,-1,0),(True,False,-1,0)]
        k=i%len(modes)
        for p,a,lead,start in modes[k:]+modes[:k]:
            tasks.append(dict(c,predictive=p,memory=False,acquire=start,guard=a,lead=lead,
                              key=f"{c['seed']}-p{int(p)}-g{int(a)}-l{lead}"))
    return tasks

def extra(pose,u,point,cmd,velocity):
    x,y,a=pose
    dx=point[0]-x
    py=point[1]
    vx,vy=velocity
    if not (.22<dx<=2.35) or abs(vx)>.26:return cmd,'nominal'
    # Any laterally approaching walker close enough to reach the lane, plus
    # a short hysteresis strip on the far side of the centre line.
    inward=py*vy<0 and abs(vy)>.045
    in_strip=abs(py)<.83
    v,w=cmd
    if in_strip or inward and abs(py)<=1.80:
        # Keep the front at least 0.84m before the lateral path, if feasible.
        limit=min(.16,max(0.,(dx-.84)*1.6))
        why='yield_strip'
    elif .83<=abs(py)<=1.80 and abs(vy)<=.045:
        limit=.137
        why='slow_edge'
    else:return cmd,'nominal'
    v2=min(v,max(limit,u[0]-.72*.192,0.))
    # Centre the rover on the route while braking instead of turning across the walker.
    steer=max(-1.12,min(1.12,2.*(math.atan2(-y,.8)-a)))
    if v2<.005:steer=0.
    w2=max(u[1]-2.6*.192,min(u[1]+2.6*.192,steer))
    return [v2,w2],why

def trial(plant,c,fp):
    p=Policy(c['predictive'],False)
    if c['scene']=='side':
        pts=[(c['x'],c['side']*c['y0'])]*(N+1)
    else:pts=[scenarios.person(c,i*STEP) for i in range(N+1)]
    plant.reset(pts[0],math.pi/2 if c['scene']=='oncoming' else (0 if c['side']>0 else math.pi))
    u=[0.,0.]
    last=None
    n_slow=n_yield=0
    while not plant.reason:
        i=plant.j
        point=pts[i] if i>=c['acquire'] else None
        r=p.step(i*STEP,plant.last,u,point,point is None)
        control=r['cmd']
        label='nominal'
        if c['guard'] and point is not None:
            control,label=extra(plant.last,u,point,control,r['velocity'])
        if label=='slow_edge':n_slow+=1
        if label=='yield_strip':n_yield+=1
        if point is not None and last is None:last=i*STEP
        u=control
        emit(fp,[c['key'],i,plant.last,point,r['velocity'],r['cmd'],control,label])
        for h in range(6):
            plant.advance(u,pts[plant.j+1])
            if plant.reason:break
    return dict(plant.finish(c,0,0),guard=c['guard'],lead=c['lead'],acquire=c['acquire'],
                first=last,slow=n_slow,yield_n=n_yield)

def run(robot,name):
    out=ROOT/'runs'/name
    out.mkdir(exist_ok=False)
    tasks=design(name.startswith('visibility'))
    files=['plant.py','scenarios.py','policy.py','follow.py','FOLLOWUP.md','controllers/followup/followup.py']
    dump(out/'design.json',dict(conditions=tasks,hashes={f:sha(ROOT/f) for f in files}))
    start=time.monotonic()
    plant=Plant(robot)
    with gzip.open(out/'actions.jsonl.gz','xt',compresslevel=2) as fp,(out/'progress.jsonl').open('x') as outp:
        for i,c in enumerate(tasks):
            emit(outp,trial(plant,c,fp));outp.flush()
            if i%80==0:print(name,i+1,flush=True)
    dump(out/'complete.json',dict(n=len(tasks),elapsed=time.monotonic()-start))

if __name__=='__main__':
    dest=ROOT/'controllers/followup'
    (dest/'runtime.ini').write_bytes((ROOT/'controllers/drive/runtime.ini').read_bytes())
    for name in ['visibility','yielding']:
        test=design(name=='visibility')
        assert len(test)==(720 if name=='visibility' else 320)
        for c in test:
            if c['scene']!='side':
                for i in range(N+1):scenarios.person(c,i*STEP)
        proto=(ROOT/'protos/DriveRover.proto').read_text().replace('DriveRover','TestRover').replace('controller "drive"','controller "followup"')
        (ROOT/'protos/TestRover.proto').write_text(proto)
        w=(ROOT/'worlds/main.wbt').read_text().replace('DriveRover','TestRover').replace('runLabel "main"',f'runLabel "{name}"')
        (ROOT/'worlds'/(name+'.wbt')).write_text(w)
        print(name,len(test))
