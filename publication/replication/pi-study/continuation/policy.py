"""Single-pedestrian velocity sampling for the virtual Webots rover.

All observations are world-frame measurements at capture time. The caller must
check age again when applying an action. This module has no hardware access.
"""
import math
import numpy as np

DT=.192
MAX_AGE=.4
GOAL=3.2
VMAX=.34
WMAX=1.12
ACC=.72
ALPHA=2.6
YAW=1.20
RESERVE=.09
N=15
TIMES=np.arange(1,N+1)*DT
HEADINGS=(-1.10,-.82,-.56,-.30,0.,.30,.56,.82,1.10)


def _sample(pose,previous,target,velocity):
    """Simulate a grid of speed/heading references and execute only the first step."""
    x,y,a=pose
    pv,pw=previous
    desired=math.atan2(-y,max(.24,min(1.0,GOAL-x)))
    desired=max(-1.05,min(1.05,desired))
    cruise=min(VMAX,max(0.,(GOAL-x)*1.5))
    angles=np.array((desired,)+HEADINGS)
    if target is None:
        angles=angles[:1]
    h=np.tile(angles,3)
    speeds=np.repeat([cruise,cruise*.50,0.],len(angles))
    v=pv+np.clip(speeds[:,None]-pv,-ACC*TIMES,ACC*TIMES)
    # Each candidate accelerates toward its heading and maintains it. No spin
    # in place on the zero-speed candidate except to remove previous yaw rate.
    theta=np.empty_like(v)
    prev_a=a
    w=pw
    for k in range(N):
        desired_w=np.clip(3.0*(h-prev_a),-WMAX,WMAX)
        desired_w=np.where(v[:,k]>.005,desired_w,0.)
        w=w+np.clip(desired_w-w,-ALPHA*DT,ALPHA*DT)
        if k==0:first_w=w.copy()
        prev_a=prev_a+w*DT
        theta[:,k]=prev_a
    mid=.5*(theta+np.column_stack([np.full(len(h),a),theta[:,:-1]]))
    X=x+np.cumsum(v*DT*np.cos(mid),axis=1)
    Y=y+np.cumsum(v*DT*np.sin(mid),axis=1)
    s,c=np.sin(theta),np.cos(theta)
    wall=2.1-np.abs(Y)-.24*np.abs(s)-.21*np.abs(c)
    allowed=(np.max(np.abs(theta),axis=1)<=YAW)&(np.min(wall,axis=1)>=RESERVE)
    # Forward progress, steering effort and terminal displacement from the route.
    score=2.*(X[:,-1]-x)-.95*np.abs(Y[:,-1])-.12*np.abs(h)-.05*np.abs(first_w-pw)
    score-=3.*np.maximum(0.,X[:,-1]-GOAL)
    gap=None
    if target is not None:
        dx=target[0]+velocity[0]*TIMES-X
        dy=target[1]+velocity[1]*TIMES-Y
        gap=np.hypot(np.maximum(0.,np.abs(dx*c+dy*s)-.24),
                     np.maximum(0.,np.abs(dy*c-dx*s)-.21))-.30
        margin=RESERVE+np.minimum(.18,.065*TIMES)
        score-=6*np.maximum(0.,.14+margin-gap).max(axis=1)
        score-=60*np.maximum(0.,RESERVE-gap).max(axis=1)
        # If every candidate overlaps, retain the least dangerous escape
        # rather than assuming a stationary robot cannot be hit.
        if np.any(allowed & (gap.min(axis=1)>=RESERVE)):
            allowed &= gap.min(axis=1)>=RESERVE
    if not np.any(allowed):
        return [0.,0.],'stop_limit',None
    best=int(np.argmax(np.where(allowed,score,-np.inf)))
    cmd=[float(np.clip(v[best,0],0.,VMAX)),float(np.clip(first_w[best],-WMAX,WMAX))]
    closest=float(gap[best].min()) if gap is not None else None
    state='drive'
    if closest is not None and closest<RESERVE:
        state='least_violation'
    elif speeds[best]<=.005:
        state='yield'
    elif abs(h[best]-desired)>.1:
        state='avoid'
    elif abs(y)>.05:
        state='return'
    return cmd,state,closest


class Policy:
    """Prediction controls future motion. Memory controls only gap extrapolation."""
    def __init__(self,predictive:bool,memory:bool):
        self.predictive=bool(predictive)
        self.memory=bool(memory)
        self.history=[]

    def step(self,t,pose,previous,point,clear):
        t=float(t)
        pose=tuple(map(float,pose))
        previous=tuple(map(float,previous))
        if point is not None:
            point=tuple(map(float,point))
            if not all(math.isfinite(z) for z in point):
                raise ValueError('invalid measurement')
            if self.history and t<=self.history[-1][0]:
                raise ValueError('timestamps must increase')
            if self.history and t-self.history[-1][0]>.60:
                self.history=[]
            self.history=(self.history+[(t,point)])[-4:]
        elif clear:
            self.history=[]
        last=self.history[-1][0] if self.history else None
        age=t-last if last is not None else None
        velocity=(0.,0.)
        if len(self.history)>1:
            # Causal least squares with a bounded speed. No scene labels.
            m=sum(z[0] for z in self.history)/len(self.history)
            den=sum((z[0]-m)**2 for z in self.history)
            velocity=tuple(sum((s-m)*(p[j]-self.history[-1][1][j]) for s,p in self.history)/den for j in (0,1))
            norm=max(1.,math.hypot(*velocity)/1.8)
            velocity=tuple(z/norm for z in velocity)
        target=point
        coast=point is None and not clear and age is not None and 0<=age<=MAX_AGE+1e-8
        if coast:
            target=tuple(p+(age*v if self.memory else 0.) for p,v in zip(self.history[-1][1],velocity))
        forecast=velocity if self.predictive else (0.,0.)
        cmd=[0.,0.]
        gap=None
        if math.hypot(GOAL-pose[0],pose[1])<=.14:
            state='arrived'
        elif target is None and not clear:
            state='unknown'
        else:
            cmd,state,gap=_sample(pose,previous,target,forecast)
        return dict(cmd=cmd,state=state,last_seen=last,coast=bool(coast),age=age,
                    velocity=list(velocity),rollout_velocity=list(forecast),
                    used=list(target) if target is not None else None,
                    gap=gap,limits='virtual rover, one target, 0.4 s at application; sampled gaps')
