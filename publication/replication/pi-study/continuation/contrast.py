"""Additional descriptive comparisons of the same starts across acquisition schedules."""
from pathlib import Path
import numpy as np
from verify import batch,save
from scenarios import cases
def contrasts():
    _,v=batch('visibility')
    _,a=batch('timed')
    cells={(r['seed'],r['lead'],r['predictive'],r['guard']):r for r in v+a}
    assert len(cells)==1080
    seeds=[x['seed'] for x in sorted(cases(),key=lambda z:(z['scene'],z['seed']))]
    assert len(seeds)==60 and len(set(seeds))==60
    rng=np.random.default_rng(20261216)
    sample=np.hstack([rng.integers(i,i+20,(10000,20)) for i in [0,20,40]])
    def cell(lead,mode):
        return [cells[s,lead,mode!=0,mode==2] for s in seeds]
    def y(lead,mode):
        return np.array([int(r['clean']) for r in cell(lead,mode)])
    def ci(val):
        return [round(x,3) for x in 100*np.percentile(val[sample].mean(axis=1),[2.5,97.5])]
    out=[]
    for lead in [-1,12,9,6,3,0]:
        for old,new,cut in [(0,1,'prediction'),(1,2,'slow_given_prediction'),(0,2,'both')]:
            gain=y(lead,new)-y(lead,old)
            erosion=y(-1,new)-y(-1,old)-gain
            seen=np.array([r['first'] is not None for r in cell(lead,new)])
            assert all([r['first'] is not None for r in cell(lead,k)]==seen.tolist() for k in [0,1,2])
            lo,hi=ci(gain)
            ll,hh=ci(erosion)
            out.append(dict(lead='full' if lead==-1 else round(lead*.192,3),contrast=cut,n=60,wins=int(sum(gain>0)),
                losses=int(sum(gain<0)),gain_pp=round(100*gain.mean(),3),lo=lo,hi=hi,
                erosion_pp=round(100*erosion.mean(),3),erosion_lo=ll,erosion_hi=hh,
                reached=int(sum(seen)),old_goal_when_seen=sum(y(lead,old)[seen]),new_goal_when_seen=sum(y(lead,new)[seen])))
    save('timing-contrasts.csv',out)
if __name__=='__main__':contrasts()
