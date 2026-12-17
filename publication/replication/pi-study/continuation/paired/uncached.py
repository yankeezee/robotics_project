"""Raspberry Pi worker. Uncached wall-clock experiment."""
import os
os.environ['OPENBLAS_NUM_THREADS']=os.environ['OMP_NUM_THREADS']='1'
import sys,json,time,platform,hashlib
from pathlib import Path
import numpy as np
from board import CameraRun as Original
from edge_board import CameraRun as Strict
from adaptive import Adaptive
from yolo import Person
def sha(f):return hashlib.sha256(Path(f).read_bytes()).hexdigest()
class Vision:
    def __init__(self,path):
        self.model=Person(path,threads=4)
        self.model.detect(np.zeros((240,320,3),np.uint8))
        self.memo={}
        self.fresh=0
    def detect(self,image):
        self.digest=hashlib.sha256(image.tobytes()).hexdigest()
        self.hit=False
        if not self.hit:
            self.memo[self.digest]=self.model.detect(image)
            self.fresh+=1
        return self.memo[self.digest]
def main():
    path=Path.home()/'team19/mono-v1/native.onnx'
    det=Vision(path)
    info=dict(node=platform.node(),machine=platform.machine(),model=sha(path),files={p:sha(p) for p in
          ('board.py','edge_board.py','policy.py','yolo.py','service.py','adaptive.py')})
    for line in sys.stdin:
        r=json.loads(line)
        start=time.perf_counter()
        if 'predictive' in r:
            ctrl=dict(original=Original,strict=Strict,adaptive=Adaptive,age=Strict)[r['mode']](r)
            ans=dict(info)
            ans['cpu_millideg']=int(Path('/sys/class/thermal/thermal_zone0/temp').read_text())
        else:
            ans=ctrl.step(r,det)
            ans.update(hit=det.hit,rgb_sha256=det.digest)
        ans.update(id=r['id'],pi_ms=(time.perf_counter()-start)*1e3)
        print(json.dumps(ans,allow_nan=False),flush=True)
if __name__=='__main__':main()
