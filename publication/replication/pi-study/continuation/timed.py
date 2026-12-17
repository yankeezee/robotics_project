"""Paired exploratory timing test. Compare to the existing visibility block at identical starts.
Keep only P=1, add the unchanged early rule at all six acquisition settings.
No new independent scenarios. Include encounters ending before observation.
"""
from pathlib import Path
import time, gzip, json
from plant import ROOT, Plant, emit, sha, dump
import follow
def design():
    return [dict(row,guard=True,key=row['key'].replace('-g0-','-g1-'))
            for row in follow.design(True) if row['predictive']]
def run(robot,name):
    assert name=='timed'
    out=ROOT/'runs'/name
    out.mkdir(exist_ok=False)
    tasks=design()
    files=['plant.py','scenarios.py','policy.py','follow.py','timed.py','controllers/timed/timed.py']
    source=json.loads((ROOT/'runs/visibility/design.json').read_text())
    for f in files[:4]:assert sha(ROOT/f)==source['hashes'][f]
    assert len(tasks)==360
    dump(out/'design.json',dict(conditions=tasks,hashes={f:sha(ROOT/f) for f in files}))
    start=time.monotonic()
    plant=Plant(robot)
    with gzip.open(out/'actions.jsonl.gz','xt',compresslevel=2) as fp,(out/'progress.jsonl').open('x') as outp:
        for i,c in enumerate(tasks):
            emit(outp,follow.trial(plant,c,fp));outp.flush()
            if i%60==0:print(name,i+1,flush=True)
    dump(out/'complete.json',dict(n=len(tasks),elapsed=time.monotonic()-start))
if __name__=='__main__':
    dest=ROOT/'controllers/timed'
    dest.mkdir(exist_ok=True)
    def write(path,text):
        if path.exists():assert path.read_text()==text
        else:path.write_text(text)
    write(dest/'runtime.ini',(ROOT/'controllers/drive/runtime.ini').read_text())
    write(dest/'timed.py',(ROOT/'controllers/followup/followup.py').read_text().replace("('visibility','yielding')","('timed',)").replace('from follow import run','from timed import run'))
    write(ROOT/'protos/TimedRover.proto',(ROOT/'protos/TestRover.proto').read_text().replace('TestRover','TimedRover').replace('controller "followup"','controller "timed"'))
    write(ROOT/'worlds/timed.wbt',(ROOT/'worlds/visibility.wbt').read_text().replace('TestRover','TimedRover').replace('visibility','timed'))
    assert len(design())==360
