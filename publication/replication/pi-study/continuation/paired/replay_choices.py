"""Re-evaluate the exact on-board controller from the archived detections and encoder deltas.
No model inference, Webots, board or network. Independent from the geometric audit.
"""
from pathlib import Path
import math,sys,base64,gzip,json,importlib.util,argparse
from collections import Counter
HERE=Path(__file__).resolve().parent
PROJECT=HERE.parent
sys.path[:0]=[str(PROJECT),str(PROJECT.parents[1]/'output/mono/pi')]
spec=importlib.util.spec_from_file_location('edge_board',PROJECT/'edge/board.py')
edge=importlib.util.module_from_spec(spec)
sys.modules['edge_board']=edge
spec.loader.exec_module(edge)
import board,adaptive
class Saved:
    def detect(self,image):return self.current
def eq(a,b):
    if isinstance(a,(list,tuple)):return len(a)==len(b) and all(eq(x,y) for x,y in zip(a,b))
    if type(a)==float:return abs(a-b)<1.e-7
    return a==b
def check(folder,partial=False):
    totals=Counter()
    root=HERE/folder
    progress=list(map(json.loads,(root/'progress.jsonl').read_text().splitlines()))
    if not partial:assert len(progress)==(125 if folder=='results' else 8)
    for r in progress:
        with gzip.open(root/'logs'/(r['key']+'.json.gz'),'rt') as f:z=json.load(f)
        cls={'strict':edge.CameraRun,'age':edge.CameraRun,'original':board.CameraRun,'adaptive':adaptive.Adaptive}[r['mode']]
        controller=cls(z['condition'])
        v=Saved()
        for row in z['calls']:
            v.current=row['boxes']
            jpg=(root/'images'/(row['jpeg']+'.jpg')).read_bytes()
            event=dict(t=row['step']*.032,encoders=row['encoders'],prior=row['prior'],jpeg=base64.b64encode(jpg).decode())
            ans=controller.step(event,v)
            for k,val in ans.items():
                if k!='vision_ms' and not eq(val,row[k]):raise AssertionError((r['key'],row['step'],k,val,row[k]))
            totals[r['mode']]+=1
    print(folder,len(progress),sum(totals.values()),dict(totals))
if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--partial',action='store_true')
    a=p.parse_args()
    check('results',a.partial)
    if not a.partial:check('paced')
