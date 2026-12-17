import traceback,sys
from pathlib import Path
root=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(root))
r=None
try:
    from controller import Supervisor
    r=Supervisor()
    label=r.getCustomData()
    assert label in ('timed',)
    from timed import run
    run(r,label)
    r.simulationQuit(0)
except Exception:
    (root/('error-'+globals().get('label','start')+'.txt')).write_text(traceback.format_exc(),encoding='utf-8')
    if r is not None:r.simulationQuit(1)
    raise
