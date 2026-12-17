"""One immutable experiment per Webots instance. No robot hardware access."""
from pathlib import Path
import sys,traceback
root=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(root))
r=None
try:
    from controller import Supervisor
    r=Supervisor()
    label=r.getCustomData()
    if not label.replace('-','').isalnum():raise ValueError(label)
    if label=='matched':
        from series import run
        run(r,label)
    else:
        from plant import main
        main(r,label)
    r.simulationQuit(0)
except Exception:
    (root/('error-'+globals().get('label','start')+'.txt')).write_text(traceback.format_exc(),encoding='utf-8')
    if r is not None:r.simulationQuit(1)
    raise
