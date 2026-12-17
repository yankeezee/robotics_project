"""JPEG + virtual wheel displacements only. No physical camera, motors or other hardware.
The colour check is specific to the flat, uniform Webots floor. It is an extra sensing
assumption, tested separately from ideal geometry. No invisible region is certified.
"""
import os
os.environ['OPENBLAS_NUM_THREADS']=os.environ['OMP_NUM_THREADS']='1'
import sys,json,time,math,base64,platform,hashlib
from pathlib import Path
import cv2 as cv
import numpy as np
from policy import Policy
from yolo import Person
cv.setNumThreads(1)
def integrate(q,delta):
    x,y,a=q
    l,r=delta
    ds=.08*(l+r)/2
    da=.08*(r-l)/.38
    return (x+ds*math.cos(a+da/2),y+ds*math.sin(a+da/2),a+da)
def see(q,frame,detector):
    if frame is None:return None,False,dict(label='lost',boxes=[],floor=None)
    image=cv.imdecode(np.frombuffer(base64.b64decode(frame),np.uint8),1)
    assert image.shape==(240,320,3)
    boxes=detector.detect(image[:,:,::-1])
    strong=[b for b in boxes if b[-1]>=.45]
    # Near forward strip 0.53 to 1.80 m in front of lens. Only calibrated for this world.
    band=image[152:229,35:285].astype(np.int16)
    y,x=np.ogrid[152:229,35:285]
    roi=np.abs(x-160) <= (.39/.36)*(y-120)
    dark=(np.abs(band-np.array([140,130,121],dtype=np.int16)).max(axis=2)>28)
    occupied=int(np.count_nonzero(dark & roi))
    floor=occupied<42
    candidates=[]
    for u,t,w,b,s in strong:
        if u<=1 or w>=319 or b>=237 or b<=127 or b-t<30:continue
        z=.36*160/(b-120)
        if not .25<z<4.2:continue
        lat=(160-(u+w)*.5)*z/160
        a=q[2]
        candidates.append([q[0]+(.24+z)*math.cos(a)-lat*math.sin(a),
                           q[1]+(.24+z)*math.sin(a)+lat*math.cos(a)])
    p=candidates[0] if len(candidates)==1 else None
    blocked=any(b[0]<202 and b[2]>118 for b in strong)
    clear=p is None and floor and not blocked and len(strong)<2
    label='projected' if p is not None else 'open_strip' if clear else 'unknown'
    return p,clear,dict(label=label,boxes=boxes,floor=occupied)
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

class CameraRun:
    def __init__(self,r):
        self.p=Policy(r['predictive'],r['memory'])
        self.q=(0.,0.,0.)
        self.streak=0
    def step(self,r,detector):
        for delta in r['encoders']:self.q=integrate(self.q,delta)
        t0=time.perf_counter()
        point,clear,note=see(self.q,r['jpeg'],detector)
        ms=1000*(time.perf_counter()-t0)
        self.streak=self.streak+1 if clear else 0
        # Always require two fresh confirmations before releasing an untracked corridor.
        verified=self.streak>=2
        ans=self.p.step(r['t'],self.q,r['prior'],point,verified)
        ans['guard']='nominal'
        ans['unmodified']=list(ans['cmd'])
        if point is not None:
            ans['cmd'],ans['guard']=extra(self.q,r['prior'],point,ans['cmd'],ans['velocity'])
        ans.update(vision_ms=ms,odom=self.q,point=point,clear=verified,**note)
        return ans
def main():
    path=Path.home()/'team19/mono-v1/native.onnx'
    det=Person(path,threads=4)
    det.detect(np.zeros((240,320,3),np.uint8))
    def digest(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
    info=dict(node=platform.node(),machine=platform.machine(),model=digest(path),
              files={p:digest(p) for p in ('board.py','policy.py','yolo.py')})
    for line in sys.stdin:
        r=json.loads(line)
        start=time.perf_counter()
        if 'predictive' in r:
            ctrl=CameraRun(r)
            ans=dict(info)
        else:ans=ctrl.step(r,det)
        ans.update(id=r['id'],pi_ms=(time.perf_counter()-start)*1e3)
        print(json.dumps(ans,allow_nan=False),flush=True)
if __name__=='__main__':main()
