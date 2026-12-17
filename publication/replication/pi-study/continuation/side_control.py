"""Paired stationary negative controls. Hold the initial position of cross511 fixed, and mirror it.
P=1 M=1 and early slowing in both. The only board-side change is the open-strip test.
"""
from pathlib import Path
from plant import ROOT,N,Plant,emit,dump,sha
def run(bot,name):
    assert name=='rgb-side'
    from transfer import camera as original
    from edge import camera as strict
    initial=original.path(dict(scene='cross',seed=511))[0]
    assert list(initial)==[1.35,.95]
    out=ROOT/'runs'/name
    out.mkdir(exist_ok=False)
    files=['side_control.py','plant.py','policy.py','transfer/board.py','edge/board.py','transfer/camera.py','edge/camera.py','controllers/sidecheck/sidecheck.py']
    tasks=[dict(key=f"{tag}-{s}",scene='side',mask_step=-1,seed=s,predictive=True,memory=True,variant=tag,fixed=[initial[0],initial[1]*s]) for tag in ('guard','edge') for s in (1,-1)]
    dump(out/'design.json',dict(conditions=tasks,hashes={f:sha(ROOT/f) for f in files}))
    plant=Plant(bot)
    cam=bot.getDevice('camera');cam.enable(32)
    encoders=[bot.getDevice(side+' encoder') for side in ('left','right')]
    for e in encoders:e.enable(32)
    with (out/'progress.jsonl').open('x') as outp:
        for i,mod in enumerate([original,strict]):
            mod.path=lambda c:[c['fixed']]*(N+1)
            folder=out/('bridge'+str(i))
            folder.mkdir()
            bridge=mod.Link(folder)
            try:
                for c in tasks[2*i:2*i+2]:
                    r=mod.trial(plant,cam,encoders,bridge,c,out/c['key'],False)
                    emit(outp,r);outp.flush()
            finally:bridge.close()
    dump(out/'complete.json',dict(n=len(tasks)))
if __name__=='__main__':
    dest=ROOT/'controllers/sidecheck'
    dest.mkdir(exist_ok=True)
    def write(p,t):
        if p.exists():assert p.read_text()==t
        else:p.write_text(t)
    write(dest/'runtime.ini',(ROOT/'controllers/drive/runtime.ini').read_text())
    write(dest/'sidecheck.py',(ROOT/'controllers/edgecheck/edgecheck.py').read_text().replace('from edge.camera import run','from side_control import run').replace('rgb-edge','rgb-side'))
    write(ROOT/'protos/SideRover.proto',(ROOT/'protos/EdgeRover.proto').read_text().replace('EdgeRover','SideRover').replace('controller "edgecheck"','controller "sidecheck"'))
    write(ROOT/'worlds/rgb-side.wbt',(ROOT/'worlds/rgb-edge.wbt').read_text().replace('EdgeRover','SideRover').replace('rgb-edge','rgb-side'))
