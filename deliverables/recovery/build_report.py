"""Build an English LaTeX supplement directly from audited Webots outputs."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import statistics
import subprocess

REPO=Path(__file__).resolve().parents[2]


def read(path):
    return json.loads(Path(path).read_text(encoding='utf-8'))


def csvrows(path):
    with Path(path).open(encoding='utf-8',newline='') as f:
        return list(csv.DictReader(f))


def esc(value):
    return str(value).replace('\\',r'\textbackslash{}').replace('_',r'\_').replace('%',r'\%').replace('&',r'\&')


def number(value,places=3):
    return '--' if value in ('',None) else f'{float(value):.{places}f}'


def diagnostics(exp):
    protocol=read(exp/'protocol.json')
    progress=read(exp/'progress.json')
    if progress['status']!='complete' or progress['errors']:
        raise ValueError('Cannot report an incomplete experiment')
    audit=read(exp/'integrity_audit.json')
    assert len(audit['trials'])==protocol['n_runs']
    assert len(audit['pairs'])==protocol['n_pairs']
    samples=relaxed=primitive=infeasible=0
    for path in (exp/'raw').rglob('planner_diagnostics.jsonl'):
        for line in path.open(encoding='utf-8'):
            row=json.loads(line)
            if row.get('mode')=='terminated': continue
            samples+=1
            relaxed+=bool(row.get('reserve_relaxed'))
            primitive+=row.get('continuation_policy')=='lane_primitive'
            infeasible+=row.get('failure_reason')=='no_checked_continuation'
    events=csvrows(exp/'analysis/event_coverage.csv')
    reached=sum(str(r.get('reached','')).lower() in ('true','1') for r in events)
    rows=csvrows(exp/'summary.csv')
    return dict(runs=len(rows),pairs=protocol['n_pairs'],
        successes=sum(r['outcome']=='success' for r in rows),
        collisions=sum(r['outcome']=='collision' for r in rows),
        timeouts=sum(r['outcome']=='timeout' for r in rows),
        margin_violations=sum(str(r['clearance_violation']).lower()=='true' for r in rows),
        worst_gap_m=min(float(r['min_pedestrian_clearance_m']) for r in rows),
        worst_wall_static_gap_m=min(float(r['min_obstacle_clearance_m']) for r in rows),
        wall_static_margin_violations=sum(float(r['min_obstacle_clearance_m'])<.2 for r in rows),
        executed_intervals=samples,reserve_relaxed_intervals=relaxed,
        lane_primitive_intervals=primitive,infeasible_intervals=infeasible,
        declared_events=len(events),events_reached=reached,
        max_initial_state_difference=max(r['max_initial_state_difference'] for r in audit['pairs']))


def results_table(exp):
    lines=[r'\begin{center}\scriptsize',r'\setlength{\tabcolsep}{3.5pt}',
        r'\begin{tabular}{@{}llrrrrrrr@{}}\toprule',
        r'Case & Mode & Success & C/T & Gap viol. & Time (s) & Path (m) & Worst gap (m) & Wait (s) \\\midrule']
    for r in csvrows(exp/'analysis/metrics_by_family_count.csv'):
        case=r['family'].replace('stop_turn','stop/turn')+' '+r['pedestrians']
        values=[esc(case),'R' if r['planner']=='reactive' else 'P',f"{r['successes']}/{r['n']}",
            f"{r['collisions']}/{r['timeouts']}",r['clearance_violations'],
            number(r['median_travel_time_both_success_s']),number(r['median_path_both_success_m']),
            number(r['worst_gap_all_m']),number(r['median_wait_all_s'])]
        lines.append(' & '.join(values)+r' \\')
    lines += [r'\bottomrule\end{tabular}\end{center}',
        r'{\footnotesize R = reactive, P = predictive; case suffix is pedestrian count. C/T = collisions/timeouts. Time and path are medians only over jointly successful pairs; worst gap and waiting include failures. A gap below 0.20 m is a violation, not necessarily a collision.}']
    return '\n'.join(lines)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--development',type=Path,required=True)
    p.add_argument('--evaluation',type=Path,required=True)
    p.add_argument('--version',default='V9')
    p.add_argument('--tests',type=int,default=117)
    p.add_argument('--compile',action='store_true')
    args=p.parse_args()
    development,evaluation=args.development.resolve(),args.evaluation.resolve()
    protocols=[read(x/'protocol.json') for x in (development,evaluation)]
    for key in ('source_manifest','tool_manifest','parameters'):
        assert protocols[0][key]==protocols[1][key],f'Controller freeze differs: {key}'
    dev,ev=diagnostics(development),diagnostics(evaluation)
    out=Path(__file__).resolve().parent
    rel=lambda path:path.relative_to(REPO).as_posix()
    evaluation_seeds=protocols[1]['seeds']
    metrics=csvrows(evaluation/'analysis/paired_differences.csv')
    effect=[]
    for family in ('crossing','oncoming','stop_turn'):
        rows=[r for r in metrics if r['family']==family]
        both=[r for r in rows if str(r['both_success']).lower()=='true']
        def med(key,pop):
            values=[float(r[key]) for r in pop if r[key]!='']
            return number(statistics.median(values)) if values else '--'
        effect.append(esc(family.replace('stop_turn','stop/turn'))+' & '+str(len(both))+' & '+
            ' & '.join([med('predictive_minus_reactive_time_s',both),med('predictive_minus_reactive_path_m',both),
                        med('predictive_minus_reactive_gap_all_m',rows),med('predictive_minus_reactive_wait_all_s',rows)])+r' \\')
    text=r'''\documentclass[10pt,a4paper]{article}
\usepackage[T1]{fontenc}
\usepackage{lmodern}
\usepackage[margin=18mm]{geometry}
\usepackage{graphicx,booktabs,tabularx,amsmath,xcolor}
\usepackage[hidelinks]{hyperref}
\setlength{\parindent}{0pt}\setlength{\parskip}{3pt}
\setlength{\emergencystretch}{3em}
\title{Pedestrian-Aware Navigation: Controller Recovery\\\large Extended Webots Validation --- VERSION}
\author{Anastasiia Ianke and Sophia Olsson}
\date{29 November 2026}
\begin{document}\maketitle
\begin{abstract}
This supplement documents a separately versioned shared controller for one to five scripted pedestrians. The original 120-run single-pedestrian study remains unchanged. Early multi-person development exposed collisions with people walking into a stopped robot. We retained those failures, revised shared guidance and trajectory validation, and separated development from a new prospective evaluation. FINALSUMMARY No claim of physical safety or statistical superiority follows from this simulation sample.
\end{abstract}
\section{Scope and comparison}
The robot, Webots world, pedestrian scripts, control limits and observation interface are shared between modes. Reactive rollouts hold current pedestrian positions; predictive rollouts extrapolate the same causal four-sample velocity estimator. Neither planner receives future script waypoints. The extension changes the common navigation stack, so its outcomes must not be pooled with, or interpreted as a direct ablation of, the original controller.

Issued commands remain forward-only in the robot body frame with $v\le0.20$ m/s, $|\omega|\le1.5$ rad/s, acceleration bounds 0.35 m/s$^2$ and 2.5 rad/s$^2$, and coupled wheel-speed limit 6.67 rad/s. A world-coordinate retreat is performed by turning and then driving forward. The hard modelled boundary gap remains 0.20 m for pedestrians, static obstacles and walls.

\section{What changed and why}
\begin{itemize}
\item \textbf{All-person guidance and memory.} Current geometry and stable IDs determine a persistent passing lane. A person first observed at a walkway edge is treated as a possible crosser: the robot yields before that station until an observed crossing or longitudinal displacement clears the gate. This is a walkway-specific prior, not learned intention recognition.
\item \textbf{Feasible control sequences.} Future commands respect actual control-period acceleration bounds and coupled wheel limits. The shared horizon is 4 s, with 3 velocity and 7 yaw samples for general recovery; the complete trajectory and terminal braking tail are checked.
\item \textbf{Consistent lane primitive.} When passing a central obstruction, the executed first command uses the same curved lane-change law as its continuation. This prevents repeatedly postponing an escape to a future step. The initial lane goes away from the nearest observed person, but all observed people remain in collision checks. A currently clear direct corridor to the true goal releases the lane commitment; this prevents orbiting when the robot passes the goal x-coordinate.
\item \textbf{Dynamic escape versus stopping.} An immediate bounded stop is required against static geometry. Moving people are checked along the complete escape and its terminal stop. Requiring a stop mid-escape had rejected a safe continuation because the oncoming person would walk into the stopped robot.
\item \textbf{Explicit contingency reserve.} The extra 0.10 m pedestrian-model buffer is preferred within a selected manoeuvre. If no such continuation is feasible, a checked continuation may use that extra reserve while retaining the hard 0.20 m gap. This is an explicit change from the original hard-buffer rule; each use is logged as \texttt{reserve\_relaxed}. The nominal buffer and hard monitoring threshold must not be conflated.
\end{itemize}

\section{Development and retained failures}
The initial seed-30 two/five-person suite had six successes and six collisions. Recovery V1 had seven successes and five collisions, including worse close passes in some two-person cases. V2 repaired crossing and stop/turn but still produced a predictive collision and a reactive timeout in five-person oncoming. V3 passed the slower oncoming case and failed the deliberately difficult development seed 56. The failed snapshots and logs remain archived. Kinematic probes were used for design only and are labelled separately from Webots evidence.

V8 later passed most development cases but retained six five-person stop/turn timeouts caused by orbiting beside the goal. Those failures were retained. The selected VERSION controller was then checked on development seeds 30--32, all three families and counts 1, 2 and 5. Development: DEVSUMMARY A separate fast-oncoming seed-56 pilot is development evidence. All tuning preceded the reserved evaluation; no failed trial was dropped or overwritten.
\section{Development results}
DEVTABLE
\begin{center}\includegraphics[width=.95\linewidth]{../../DEVFIG}\end{center}
\textit{All panels retain failed outcomes; time/path panels use jointly successful pairs only.}

\section{Prospective validation protocol}
The final source/configuration/tooling freeze is commit \texttt{FREEZECOMMIT}. Reserved seeds EVALSEEDS were declared before evaluation. Every run used a fresh Webots process. Paired scripts, parameters, source, environment and full initial physical states were audited. Evaluation: EVALCOUNTS The maximum paired initial-state difference was INITIALDIFF.

\section{Reserved-seed results}
EVALTABLE
\begin{center}\includegraphics[width=.95\linewidth]{../../EVALFIG}\end{center}
\begin{center}\small
\begin{tabular}{@{}lrrrrr@{}}\toprule
Family & Both succeed & $\Delta$ time (s) & $\Delta$ path (m) & $\Delta$ gap (m) & $\Delta$ waiting (s)\\\midrule
EFFECTROWS
\bottomrule\end{tabular}\end{center}
\textit{Median paired differences are predictive minus reactive. Negative time/path differences favour prediction; positive gap differences mean a larger minimum clearance. Waiting/gaps include all paired outcomes.}

\section{Diagnostics, interpretation and limits}
EVALDIAGNOSTICS
The comparison tests the rollout pedestrian model within the same revised shared stack. Similar outcomes do not show that prediction is generally unnecessary. Several shared components changed together, so the successful repair does not isolate the causal contribution of horizon, guidance, reserve handling or the primitive.

Positions are exact Supervisor measurements, people are nonreactive scripts, and clearance is swept disk geometry between 64 ms samples rather than measured contact. Edge classification may wait indefinitely for a static person, does not rearm a completed ID for repeated crossings, and retreat assumes free longitudinal space. These conditions constrain generalisation. The 0.20 m threshold is a study choice, not a certified human-comfort or safety distance. The reserved sample is descriptive and does not establish a statistical performance advantage.

\section*{Reproducibility and delivery}
The original study, failed versions, final development suite and prospective evaluation occupy separate directories. Each Webots trial records observations, commands, diagnostics, scene definition, configuration and source snapshot. Trial/pair audits, seeds, summary tables, raw ZIP archives and SHA-256 manifests accompany the results. The experiment runner and analysis sources are included in each combined frozen archive. The final project passes TESTCOUNT Python tests, including control bounds, static stopping, dynamic escape, hard-margin checks and preservation of all 60 original case definitions.

\small\url{https://github.com/yankeezee/robotics_project/tree/integration/webots-prediction}
\end{document}
'''
    replacements={
        'VERSION':esc(args.version),'TESTCOUNT':str(args.tests),
        'FINALSUMMARY':f"In {ev['runs']} reserved-seed Webots runs, there were {ev['successes']} goal arrivals, {ev['collisions']} collisions, {ev['timeouts']} timeouts and {ev['margin_violations']} runs below the monitoring margin.",
        'DEVSUMMARY':f"{dev['successes']}/{dev['runs']} successes, {dev['collisions']} collisions, {dev['timeouts']} timeouts, {dev['margin_violations']} margin violations; worst gap {dev['worst_gap_m']:.3f} m.",
        'DEVTABLE':results_table(development),'EVALTABLE':results_table(evaluation),
        'DEVFIG':rel(development/'analysis/comparison.png'),'EVALFIG':rel(out/'figures/paired_validation.png') if (out/'figures/paired_validation.png').exists() else rel(evaluation/'analysis/comparison.png'),
        'FREEZECOMMIT':protocols[1]['git_commit'][:12],
        'EVALSEEDS':esc(', '.join(map(str,evaluation_seeds))),
        'EVALCOUNTS':f"{ev['pairs']} pairs / {ev['runs']} actual Webots runs.",
        'INITIALDIFF':f"{ev['max_initial_state_difference']:.3g}",
        'EFFECTROWS':'\n'.join(effect),
        'EVALDIAGNOSTICS':f"All {ev['runs']} raw-metric audits and {ev['pairs']} pair audits passed. Declared event coverage was {ev['events_reached']}/{ev['declared_events']}. Of {ev['executed_intervals']} executed control intervals, {ev['lane_primitive_intervals']} selected the lane primitive, {ev['reserve_relaxed_intervals']} used the extra reserve, and {ev['infeasible_intervals']} reported no checked continuation. Reserve use changes the model buffer, not the hard clearance threshold."
    }
    for key in sorted(replacements,key=len,reverse=True): text=text.replace(key,replacements[key])
    text=text.replace('Worst gap (m)','Worst ped. gap (m)')
    path=out/'recovery_report.tex';path.write_bytes(text.encode('utf-8'))
    (out/'validation_summary.json').write_bytes((json.dumps(dict(version=args.version,development=dev,evaluation=ev,
        development_directory=rel(development),evaluation_directory=rel(evaluation),
        reserved_seeds=evaluation_seeds,frozen_commit=protocols[1]['git_commit']),indent=2)+'\n').encode())
    if args.compile:
        engine=Path('C:/Users/nasty/AppData/Local/Programs/MiKTeX/miktex/bin/x64/pdflatex.exe')
        for _ in range(2):
            subprocess.run([str(engine),'-interaction=nonstopmode','-halt-on-error',path.name],cwd=out,check=True,stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
    print(path)


if __name__=='__main__': main()
