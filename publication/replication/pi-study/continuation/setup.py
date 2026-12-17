"""Create once, produce a single world for each run. Sensor-enabled runs have an OBJ avatar."""
import shutil,sys
from pathlib import Path
root=Path(__file__).resolve().parent
src=root.parent/'dec16/webots'
name=sys.argv[1]
assert name.replace('-','').isalnum() and not (root/'runs'/name).exists()
for k in ('protos','worlds','controllers/drive','runs'): (root/k).mkdir(exist_ok=True,parents=True)
def fixed(p,txt):
    if p.exists():assert p.read_text()==txt
    else:p.write_text(txt)
text=(src/'protos/DriveRover.proto').read_text()
text=text.replace('PROTO DriveRover [','PROTO DriveRover [\n  field SFString runLabel "pilot"').replace('supervisor TRUE','supervisor TRUE\n    customData IS runLabel')
for s in ('left','right'):
    q=f'name "{s} motor" maxVelocity 8 maxTorque 5 }}'
    text=text.replace(q,q+f' PositionSensor {{ name "{s} encoder" }}')
fixed(root/'protos/DriveRover.proto',text)
fixed(root/'controllers/drive/runtime.ini','[python]\nCOMMAND = '+Path(sys.executable).as_posix()+'\n')
w=(src/'worlds/walk.wbt').read_text().replace('DEF ROVER DriveRover {}','DEF ROVER DriveRover { runLabel "'+name+'" }')
if name.startswith('rgb'):
    if not (root/'worlds/avatar').exists():shutil.copytree(src/'worlds/avatar',root/'worlds/avatar')
    w+='''
DEF PROP Solid {
 translation -4 4 .21
 children [ Shape {
  appearance PBRAppearance { baseColor .81 .11 .03 roughness .95 metalness 0 }
  geometry Cylinder { radius .18 height .42 }
 } ]
}
'''
else:
    w=w.replace('CadShape { url [ "avatar/standing.obj" ] }','Shape { geometry Cylinder { radius .30 height 1.68 } }')
fixed(root/'worlds'/(name+'.wbt'),w)
