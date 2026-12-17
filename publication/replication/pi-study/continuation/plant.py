"""Fixed virtual plant, shared by ideal-sensor and embedded RGB experiments."""
from pathlib import Path
import math, json, hashlib, sys, os, time, gzip, platform
from policy import Policy
from scenarios import cases, person

ROOT=Path(__file__).resolve().parent
STEP=.032
CYCLE=6
N=630
MODES=[(False,False),(True,True),(False,True),(True,False)]
def dump(p,d):
    p.write_text(json.dumps(d,ensure_ascii=True,indent=2,allow_nan=False))
def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()
def emit(fp,r):
    print(json.dumps(r,separators=(',',':'),allow_nan=False),file=fp)
def series():
    out=[]
    for i,c in enumerate(cases()):
        j=i%4
        for pred,mem in MODES[j:]+MODES[:j]:
            out.append(dict(c,predictive=pred,memory=mem,key=f"{c['scene']}-{c['seed']}-p{int(pred)}m{int(mem)}"))
    return out
def gap(q,p):
    x,y,a=q
    dx=p[0]-x;dy=p[1]-y
    ca=math.cos(a);sa=math.sin(a)
    return math.hypot(max(0.,abs(dx*ca+dy*sa)-.24),max(0.,abs(dy*ca-dx*sa)-.21))-.30
class Plant:
    def __init__(self,bot):
        self.bot=bot
        self.m=bot.getSelf()
        self.motors=[bot.getDevice(n+' motor') for n in ('left','right')]
        for v in self.motors:v.setPosition(float('inf'))
        self.motion([0.,0.])
        self.person=bot.getFromDef('PERSON')
        self.p=self.person.getField('translation')
        self.rot=self.person.getField('rotation')
        self.box=bot.getFromDef('PROP')
    def motion(self,cmd):
        v,w=cmd
        assert 0<=v<=.340001 and abs(w)<=1.12001 and v+.19*abs(w)<=.60001
        for m,k in zip(self.motors,(-1.,1.)):m.setVelocity((v+k*.19*w)/.08)
    def pose(self):
        x,y,_=self.m.getPosition()
        O=self.m.getOrientation()
        return x,y,math.atan2(O[3],O[0])
    def place(self,p):
        self.p.setSFVec3f([*p,0.])
    def reset(self,p,angle,box=None):
        self.motion([0.,0.])
        # Settle wheel velocities before teleporting the rover between paired starts.
        for i in range(10):
            if self.bot.step(32)<0:raise RuntimeError('brake interrupted')
        self.m.getField('translation').setSFVec3f([-.1,0,0])
        self.m.getField('rotation').setSFRotation([0,0,1,0])
        self.place(p)
        self.rot.setSFRotation([0,0,1,angle])
        if self.box:self.box.getField('translation').setSFVec3f([*(box or [-4.,4.]),.21])
        self.bot.simulationResetPhysics()
        for i in range(24):
            if self.bot.step(32)<0:raise RuntimeError('reset interrupted')
        # Remove residual sub-mm motion from the previous trial.
        self.m.getField('translation').setSFVec3f([0,0,0])
        self.m.getField('rotation').setSFRotation([0,0,1,0])
        self.bot.simulationResetPhysics()
        for i in range(24):self.bot.step(32)
        self.start=self.last=self.pose()
        assert math.hypot(*self.start[:2])<.002 and abs(self.start[2])<.002,self.start
        self.length=self.wait=0.
        self.window=0.
        self.min_gap=self.min_wall=self.min_prop=99.
        self.j=0
        self.flags=0
        self.box_xy=box
        self.reason=None
        self.peak=0.
    def advance(self,cmd,p):
        self.place(p)
        self.motion(cmd)
        if self.bot.step(32)<0:raise RuntimeError('simulation interrupted')
        q=self.pose()
        x,y,a=q
        self.j+=1
        g=gap(q,p)
        wall=2.1-abs(y)-.24*abs(math.sin(a))-.21*abs(math.cos(a))
        if self.box_xy:
            self.min_prop=min(self.min_prop,gap(q,self.box_xy)+.30-.18)
        self.min_gap=min(g,self.min_gap)
        self.min_wall=min(wall,self.min_wall)
        distance=math.dist(self.last[:2],q[:2])
        self.last=q
        self.length+=distance
        self.window+=distance
        self.peak=max(self.peak,abs(y))
        if g<=0:self.reason='person'
        elif self.min_prop<=0:self.reason='prop'
        elif wall<=0:self.reason='wall'
        elif math.hypot(x-3.2,y)<.18:self.reason='goal'
        elif self.j>=N:self.reason='timeout'
        if self.j%6==0 or self.reason:
            duration=(self.j%6 or 6)*STEP
            if self.window<.01*duration:self.wait+=duration
            self.window=0.
        return [self.j,x,y,a,*p,g,wall,*cmd]
    def finish(self,c,nmask,applied):
        self.motion([0.,0.])
        return dict(**{k:c[k] for k in ('scene','seed','key','mask_step','predictive','memory')},
                    end_s=self.j*STEP,goal=self.reason=='goal',goal_error_m=math.dist(self.last[:2],(3.2,0.)),
                    min_gap_m=self.min_gap,min_wall_m=self.min_wall,min_prop_m=self.min_prop if self.box_xy else None,
                    reason=self.reason,clean=self.reason=='goal' and min(self.min_gap,self.min_prop,self.min_wall)>0.,
                    overlap=self.min_gap<=0.,wait_s=self.wait,length_m=self.length_m,peak_y_m=self.peak,
                    masked_sent=nmask,masked_applied=applied,init_x=self.start[0],init_y=self.start[1],init_yaw=self.start[2])
    @property
    def length_m(self):return self.length

def trial(plant,c,fp,detail):
    policy=Policy(c['predictive'],c['memory'])
    path=[person(c,k*STEP) for k in range(N+1)]
    plant.reset(path[0],math.pi/2 if c['scene']=='oncoming' else (0 if c['side']>0 else math.pi))
    nmask=applied=expired=0
    u=[0.,0.]
    while not plant.reason:
        i=plant.j
        mask=i==c['mask_step']
        if mask:nmask+=1
        r=policy.step(i*STEP,plant.last,u,None if mask else path[i],False)
        emit(detail,[c['key'],i,mask,r])
        for h in range(6):
            dead=r['last_seen'] is None or (plant.j+1)*STEP-r['last_seen']>.4000001
            if dead:expired+=1
            u=[0.,0.] if dead else r['cmd']
            if h==0 and mask and not dead and r['coast']:applied+=1
            emit(fp,[c['key'],*plant.advance(u,path[plant.j+1])])
            if plant.reason:break
    return dict(plant.finish(c,nmask,applied),expired_steps=expired)

def main(bot,label):
    root=ROOT/'runs'/label
    root.mkdir(exist_ok=False,parents=True)
    part=series()
    if label.startswith("pilot"):
        part=[dict(scene='cross',seed=991,side=1,x=1.73,y0=1.52,far=1.47,speed=.8,start=2.4,ramp=.48,mask_step=120,
                  predictive=p,memory=m,key=f"pilot-p{int(p)}m{int(m)}") for p,m in MODES]
    files=['policy.py','scenarios.py','plant.py','controllers/drive/drive.py','protos/DriveRover.proto','worlds/main.wbt','DESIGN.md']
    dump(root/'design.json',dict(python=platform.python_version(),hashes={f:sha(ROOT/f) for f in files if (ROOT/f).exists()},
                schema=['key','step','x','y','yaw','px','py','gap','wall','v','w'],steps=N,period_s=STEP,conditions=part))
    t=time.monotonic()
    plant=Plant(bot)
    with gzip.open(root/'physics.jsonl.gz','xt',compresslevel=2) as fp,gzip.open(root/'policy.jsonl.gz','xt',compresslevel=2) as detail,(root/'progress.jsonl').open('x') as out:
        for i,c in enumerate(part):
            res=trial(plant,c,fp,detail)
            emit(out,res);out.flush()
            if i%10==0:print(label,i+1,round(time.monotonic()-t,1),flush=True)
    dump(root/'complete.json',dict(n=len(part),elapsed=time.monotonic()-t))
