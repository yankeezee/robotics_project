"""Private, local Webots batch. No external processes or device access."""
import sys, traceback
sys.dont_write_bytecode=True
from pathlib import Path
here=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(here))
r=None
try:
    from controller import Supervisor
    r=Supervisor()
    assert r.getCustomData()=='crossover'
    from crossover import run
    run(r)
    r.simulationQuit(0)
except Exception:
    with (here/'error.log').open('a',encoding='utf-8') as err:err.write(traceback.format_exc())
    if r is not None:r.simulationQuit(1)
    raise
