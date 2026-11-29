"""Paired scientific figure from the frozen reserved-cohort summary CSV."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import statistics
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D

FAMILIES=('crossing','oncoming','stop_turn')
MODES=('reactive','predictive')
COLORS={'reactive':'#266c9f','predictive':'#d8762c'}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--experiment',required=True,type=Path)
    args=parser.parse_args();exp=args.experiment.resolve()
    manifest=json.loads((exp/'artifact_manifest.json').read_text())['files']
    source=exp/'summary.csv';digest=hashlib.sha256(source.read_bytes()).hexdigest()
    assert digest==manifest['summary.csv']
    with source.open(encoding='utf-8',newline='') as f: rows=list(csv.DictReader(f))
    pairs={}
    for r in rows:
        family=r['scenario'][6:].rsplit('_',1)[0] if r['scenario'].startswith('multi_') else r['scenario']
        key=(family,int(r['seed']))
        assert r['planner'] not in pairs.setdefault(key,{})
        pairs[key][r['planner']]=r
    assert all(set(pair)==set(MODES) for pair in pairs.values())
    fig,axes=plt.subplots(2,3,figsize=(13,7.6),layout='constrained')
    labels=('Crossing','Oncoming','Stop/turn')
    for i,family in enumerate(FAMILIES):
        group=[p for (f,seed),p in sorted(pairs.items()) if f==family]
        for j,mode in enumerate(MODES):
            x=i+(-.15 if j==0 else .15)
            success=sum(p[mode]['outcome']=='success' for p in group)
            collision=sum(p[mode]['outcome']=='collision' for p in group)
            axes[0,0].bar(x,100*success/len(group),width=.27,color=COLORS[mode])
            axes[0,0].text(x,100*success/len(group)+2,f'{success}/{len(group)}',ha='center',fontsize=8)
            axes[0,1].bar(x,collision,width=.27,color=COLORS[mode])
            axes[0,1].text(x,collision+.025,str(collision),ha='center',fontsize=9)
    metrics=[(axes[0,2],'elapsed_s','Travel time: jointly successful (s)',True),
             (axes[1,0],'path_length_m','Path length: jointly successful (m)',True),
             (axes[1,1],'min_pedestrian_clearance_m','Minimum pedestrian gap: all (m)',False),
             (axes[1,2],'waiting_s','Waiting: all (s)',False)]
    for ax,key,title,successful in metrics:
        for i,family in enumerate(FAMILIES):
            group=[p for (f,seed),p in sorted(pairs.items()) if f==family and
                   (not successful or all(p[m]['outcome']=='success' for m in MODES))]
            for k,pair in enumerate(group):
                jitter=0 if len(group)==1 else -.035+.07*k/(len(group)-1)
                xs=[i-.15+jitter,i+.15+jitter]
                ys=[float(pair[m][key]) for m in MODES]
                ax.plot(xs,ys,color='#b8b8b8',lw=.8,zorder=1)
                for mode,x,y in zip(MODES,xs,ys): ax.scatter(x,y,s=20,color=COLORS[mode],zorder=3)
            for mode,shift in [('reactive',-.15),('predictive',.15)]:
                values=[float(p[mode][key]) for p in group]
                if values:
                    med=statistics.median(values)
                    ax.plot([i+shift-.10,i+shift+.10],[med,med],lw=2.3,color=COLORS[mode],zorder=4)
        ax.set_title(title,fontsize=10)
    axes[0,0].set_title('Goal arrival (%)',fontsize=10);axes[0,0].set_ylim(0,112)
    axes[0,1].set_title('Collisions (runs)',fontsize=10)
    axes[0,1].set_ylim(0,max(1,max(sum(p[m]['outcome']=='collision' for (f,s),p in pairs.items() if f==family) for family in FAMILIES for m in MODES))+.1)
    axes[0,1].set_yticks(range(int(axes[0,1].get_ylim()[1])+1))
    axes[1,1].axhline(.2,color='#b33',ls='--',lw=1)
    for ax in axes.flat:
        ax.set_xticks(range(3),labels,fontsize=9);ax.set_xlim(-.5,2.5)
        ax.grid(axis='y',alpha=.18);ax.set_axisbelow(True)
    fig.legend(handles=[Line2D([0],[0],color=COLORS[m],marker='o',label=m.capitalize()) for m in MODES],
               loc='outside lower center',ncols=2,frameon=False)
    fig.suptitle(f'Prospective V9 Webots validation: {len(pairs)} paired cases, five scripted pedestrians\nGrey lines match seeds; horizontal marks are medians; dashed gap line = 0.20 m',fontsize=11)
    out=Path(__file__).resolve().parent/'figures';out.mkdir(exist_ok=True)
    for suffix in ('png','svg'):fig.savefig(out/f'paired_validation.{suffix}',dpi=180)
    plt.close(fig)
    files={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in out.glob('paired_validation.*')}
    (out.parent/'figure_manifest.json').write_bytes((json.dumps(dict(source_summary_sha256=digest,
        source_experiment=exp.name,script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),files=files),indent=2)+'\n').encode())
    print(out/'paired_validation.png')


if __name__=='__main__':main()
