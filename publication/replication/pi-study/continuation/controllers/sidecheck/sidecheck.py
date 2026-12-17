from pathlib import Path
import sys,traceback
root=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(root))
r=None
try:
    from controller import Supervisor
    r=Supervisor()
    from side_control import run
    run(r,r.getCustomData())
    r.simulationQuit(0)
except Exception:
    (root/'error-rgb-side.txt').write_text(traceback.format_exc(),encoding='utf-8')
    if r is not None:r.simulationQuit(1)
    raise
