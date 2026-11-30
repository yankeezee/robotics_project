"""Reproduce the single-case controller ablation; no aggregate success claims."""
import csv,hashlib,json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT=Path(__file__).resolve().parents[1]
SOURCES={
    'Original':'webots_interactive_pilot',
    'Margin recovery':'webots_margin_recovery_v3',
    'Protected reserve':'webots_protected_reserve_pilot',
    'Near-field guard':'webots_near_field_guard_pilot',
}

def main():
    out=ROOT/'experiments/safety_ablation_2026-11-30';out.mkdir(exist_ok=True)
    rows=[];hashes={};scene=None;start=None
    for version,dataset in SOURCES.items():
        for mode in ('reactive','predictive'):
            base=ROOT/'experiments'/dataset/'raw/interactive_oncoming/seed_000110'/mode
            trial=next(base.glob('00_*'))
            current=json.loads((trial/'scenario.json').read_text())
            initial=json.loads((trial/'initial_state.json').read_text())
            if scene is None:scene=current;start=initial
            assert current==scene,'Scene/latent policy changed across this ablation'
            assert max(abs(x-y) for k in initial for x,y in zip(initial[k],start[k]))<1e-9
            s=json.loads((trial/'summary.json').read_text())
            rows.append(dict(version=version,planner=mode,outcome=s['outcome'],duration_s=s['elapsed_s'],
                waiting_s=s['waiting_s'],min_gap_m=s['min_pedestrian_clearance_m'],
                path_m=s['path_length_m'],margin_violation=s['clearance_violation']))
            for p in (trial/'summary.json',trial/'scenario.json',base/'run_config.json',base/'source_manifest.json'):
                hashes[p.relative_to(ROOT).as_posix()]=hashlib.sha256(p.read_bytes()).hexdigest()
    with (out/'comparison.csv').open('w',newline='',encoding='utf-8') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    fig,axes=plt.subplots(1,2,figsize=(12,5),layout='constrained')
    versions=list(SOURCES)
    for mode,delta,color in [('reactive',-.18,'#27749c'),('predictive',.18,'#d77728')]:
        subset=[r for r in rows if r['planner']==mode];xs=[versions.index(r['version'])+delta for r in subset]
        for ax,key in zip(axes,['min_gap_m','waiting_s']):
            ax.bar(xs,[r[key] for r in subset],width=.35,color=color,label=mode)
            for x,r in zip(xs,subset):
                ax.annotate('goal' if r['outcome']=='success' else r['outcome'],(x,r[key]),xytext=(0,4),
                    textcoords='offset points',ha='center',rotation=60,fontsize=8)
    axes[0].axhline(.2,color='red',ls='--',lw=1,label='0.20 m monitor')
    axes[0].set_ylabel('Minimum measured boundary gap (m)');axes[0].set_ylim(0,.3)
    axes[1].set_ylabel('Robot waiting until termination (s)');axes[1].set_ylim(0,82)
    for ax in axes:
        ax.set_xticks(range(len(versions)),['Original','Margin\nrecovery','Protected\nreserve','Common near-field\nguard'])
        ax.grid(axis='y',alpha=.2)
    axes[0].legend(fontsize=8)
    fig.suptitle('DEVELOPMENT ABLATION: oncoming, seed 110, one pair per version\nSame initial scene and policy; responsive trajectories differ')
    fig.savefig(out/'comparison.png',dpi=150);fig.savefig(out/'comparison.svg');plt.close(fig)
    lines=['# Safety/progress ablation — 30 November 2026','',
        'One oncoming development seed (110), 75 s timeout, same rover, control limits, pedestrian policy and latent events. Initial physical states match within 1e-9. This is a targeted controller ablation, not a population success rate or held-out evaluation.','',
        '| Shared controller | Planner | Outcome | End time (s) | Waiting (s) | Min gap (m) |',
        '|---|---|---|---:|---:|---:|']
    for r in rows:lines.append(f"| {r['version']} | {r['planner']} | {r['outcome']} | {r['duration_s']:.3f} | {r['waiting_s']:.3f} | {r['min_gap_m']:.3f} |")
    lines+=['','![Comparison](comparison.png)','',
        'All runs remain in the table. End time and waiting in a timeout are censored at termination; they must not be interpreted as completed travel efficiency. There are no collisions in these eight runs, but all except the near-field reactive run enter the 0.20 m monitoring margin.',
        '', 'Margin recovery solves the original liveness trap in this seed but still violates clearance. Protecting the extra model reserve does not improve predictive clearance and restores a timeout. The common near-field guard improves reactive minimum gap to 0.226 m while predictive still times out at 0.144 m. None of the experimental options establishes a generally safe or superior controller.',
        '', 'The near-field variant gives BOTH planners a causal two-position velocity estimate and a 0.4 s acceleration uncertainty envelope. Its baseline is therefore reactive navigation WITH a common short-horizon guard, not pure stationary-person reactive navigation. Beyond that guard, stationary versus constant-velocity rollouts remain the navigation-model difference. The two original controller variants remain available unchanged by default.',
        '', 'At the predictive near-field minimum (65.152 s), the preceding decision had zero feasible candidates and 104 guard rejections, followed by bounded braking. A checked planner action must be distinguished from this unchecked fallback: braking can still leave the robot exposed to a moving person. This is the next controller limitation to investigate, rather than claiming the guard guarantees safety.',
        '', 'Raw observations, bot states, commands, diagnostics, complete source snapshots, configurations, seeds and independent audits are archived in each source dataset. `inputs.json` hashes the inputs used here. Actor violations of their own 1 cm policy buffer remain logged separately; the actor policy is heuristic and not a validated human model.','']
    (out/'RESULTS.md').write_text('\n'.join(lines),encoding='utf-8')
    (out/'inputs.json').write_text(json.dumps(dict(sources=hashes,script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()),indent=2))
    (out/'artifact_manifest.json').write_text(json.dumps(dict(files={f.name:hashlib.sha256(f.read_bytes()).hexdigest() for f in sorted(out.iterdir()) if f.is_file() and f.name!='artifact_manifest.json'}),indent=2))
    print(out)

if __name__=='__main__':main()
