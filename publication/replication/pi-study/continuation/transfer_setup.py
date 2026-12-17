"""Freeze a reproducible camera transfer variant, preserving the previous packages and their hashes."""
from pathlib import Path
import inspect
from follow import extra
from plant import ROOT
s=ROOT/'transfer'
s.mkdir(exist_ok=True)
def write(path,text):
    if path.exists():assert path.read_text()==text
    else:path.write_text(text)
b=(ROOT/'board.py').read_text()
assert b.count('        ans.update(vision_ms')==1
b=b.replace('class CameraRun:',inspect.getsource(extra)+'\nclass CameraRun:')
b=b.replace('        ans.update(vision_ms',"""        ans['guard']='nominal'
        ans['unmodified']=list(ans['cmd'])
        if point is not None:
            ans['cmd'],ans['guard']=extra(self.q,r['prior'],point,ans['cmd'],ans['velocity'])
        ans.update(vision_ms""")
write(s/'board.py',b)
e=(ROOT/'embedded.py').read_text().replace('~/team19/continuation-dec16','~/team19/continuation-guard-dec16')
e=e.replace('part=design(label)','part=[c for c in design(label) if c["seed"]!=0]')
e=e.replace("sha((ROOT if f!='yolo.py' else ROOT.parents[1]/'output/mono/pi')/f)","sha((ROOT/'transfer' if f=='board.py' else ROOT if f!='yolo.py' else ROOT.parents[1]/'output/mono/pi')/f)")
e=e.replace("('board.py','plant.py','policy.py','embedded.py')","('transfer/board.py','plant.py','policy.py','transfer/camera.py','follow.py')")
write(s/'camera.py',e)
write(ROOT/'controllers/transfer/runtime.ini',(ROOT/'controllers/drive/runtime.ini').read_text())
write(ROOT/'protos/GuardRover.proto',(ROOT/'protos/DriveRover.proto').read_text().replace('DriveRover','GuardRover').replace('controller "drive"','controller "transfer"'))
write(ROOT/'worlds/rgb-guard.wbt',(ROOT/'worlds/rgb-sync.wbt').read_text().replace('DriveRover','GuardRover').replace('rgb-sync','rgb-guard'))
