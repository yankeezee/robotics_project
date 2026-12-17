"""Causal velocity sampling with an edge approach and committed lateral pass.
The Pi gets no world truth, labels, schedule, future trajectory or simulated clock advance.
"""
import math
from edge_board import CameraRun as Strict, integrate, see, extra
from board import see as centre_check
from policy import ACC,ALPHA,DT,VMAX,WMAX
def bound(x,a,b):
    return min(b,max(a,x))
def approach(a,b,step):
    return bound(b,a-step,a+step)

class Adaptive(Strict):
    def __init__(self,r):
        super().__init__(r)
        self.stripe=0
        self.edge_until=-1
        self.commit_until=-1
        self.commit_side=0
        self.lateral_goal=0.
        self.recent=[]
        self.predictive=r['predictive']
    def step(self,r,detector):
        for delta in r['encoders']:self.q=integrate(self.q,delta)
        t=r['t']
        point,clear,note=see(self.q,r['jpeg'],detector)
        strong=[b for b in note['boxes'] if b[-1]>=.45]
        # Partial detections are never counted as a clear corridor. Authorize only
        # low-speed progress on a *freshly observed* empty central strip, and
        # only when the entire strong detection is peripheral and side-clipped.
        peripheral=(point is None and len(strong)==1 and note['floor']<42 and
          ((strong[0][0]<=1 and strong[0][2]<108) or (strong[0][2]>=319 and strong[0][0]>212)))
        self.stripe=self.stripe+1 if peripheral else 0
        self.streak=self.streak+1 if clear else 0
        verified=self.streak>=2
        ans=self.p.step(t,self.q,r['prior'],point,verified)
        x,y,a=self.q
        oldv,oldw=r['prior']
        v,w=ans['cmd']
        vx,vy=ans['velocity']
        tag='nominal'
        if point is not None:
            self.recent=[(s,p) for s,p in self.recent if t-s<=.92]+[(t,point)]
            self.edge_until=-1
            dx=point[0]-x
            # At least three samples. Require forward closure and predict which
            # half of the passage is occupied when longitudinal positions coincide.
            if t>self.commit_until and len(self.recent)>=3 and .78<dx<2.8 and vx<-.24 and abs(point[1])<.85:
                horizon=bound(dx/(.32-vx),1.,2.55)
                at=point[1]+bound(vy,-.65,.65)*horizon
                side=-1 if at>=0 else 1
                self.commit_side=side
                self.lateral_goal=side*bound(.86-abs(at)*.56,.36,.64)
                self.commit_until=t+bound(dx/(.16-vx)+1.2,2.4,5.25)
        if peripheral and t>self.commit_until:
            self.edge_until=t+1.15
        creep=False
        if t<=self.commit_until:
            # Commit only the lane preference. Motion always requires a current
            # position, a valid short coast, or a fresh strip observation.
            if (point is not None or verified or ans['coast']) and x<2.8 and abs(y)<1.40:
                h=bound(math.atan2(self.lateral_goal-y,.51),-.95,.95)
                v=approach(oldv,.34,ACC*DT)
                w=approach(oldw,bound(2.2*(h-a),-WMAX,WMAX),ALPHA*DT)
                tag='committed_pass'
            else: tag='wait_during_pass'
        elif point is not None:
            (v,w),tag=extra(self.q,r['prior'],point,(v,w),(vx,vy))
        elif self.stripe>=2 and not self.recent and abs(a)<.27 and abs(y)<.21 and x<2.9:
            creep=True
            v=approach(oldv,.075,ACC*DT)
            w=approach(oldw,bound(-2*a,-WMAX,WMAX),ALPHA*DT)
            tag='edge_creep'
        elif verified and t<self.edge_until and abs(a)<.35:
            v=min(v,max(.105,oldv-ACC*DT))
            tag='edge_exit'
        ans.update(guard=tag,unmodified=ans['cmd'],cmd=[v,w],odom=self.q,point=point,clear=verified,
                   creep=creep,side=self.commit_side,commit_until=self.commit_until,**note)
        return ans
