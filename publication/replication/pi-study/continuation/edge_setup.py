"""One post-hoc intervention on the same development replays. Only the clear-strip test changes."""
from pathlib import Path
from plant import ROOT
def variant(src,dst,*changes):
    p=ROOT/dst
    text=(ROOT/src).read_text()
    for a,b in changes:
        assert a in text,a
        text=text.replace(a,b)
    p.parent.mkdir(parents=True,exist_ok=True)
    if p.exists(): assert p.read_text()==text
    else:p.write_text(text)
variant('transfer/board.py','edge/board.py',('not blocked and len(strong)<2','not blocked and not strong'))
variant('transfer/camera.py','edge/camera.py',('continuation-guard-dec16','continuation-edge-dec16'),("'transfer'","'edge'"),("'transfer/","'edge/"))
variant('transfer/__init__.py','edge/__init__.py')
variant('controllers/transfer/transfer.py','controllers/edgecheck/edgecheck.py',('from transfer.camera','from edge.camera'),('rgb-guard','rgb-edge'))
variant('controllers/transfer/runtime.ini','controllers/edgecheck/runtime.ini')
variant('protos/GuardRover.proto','protos/EdgeRover.proto',('GuardRover','EdgeRover'),('controller "transfer"','controller "edgecheck"'))
variant('worlds/rgb-guard.wbt','worlds/rgb-edge.wbt',('GuardRover','EdgeRover'),('rgb-guard','rgb-edge'))
variant('worlds/rgb-edge.wbt','worlds/rgb-edge-live.wbt',('rgb-edge','rgb-edge-live'))
