"""Controlled oracle/sensor comparison; ground truth is evaluation-only."""
import csv,hashlib,json,math
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT=Path(__file__).resolve().parents[1]

def main():
    out=ROOT/'experiments/sensor_comparison_2026-11-30';out.mkdir(exist_ok=True)
    datasets=[('Oracle','webots_sensor_pilot_2026-11-30','oracle'),
        ('Lidar + wheels','webots_sensor_pilot_2026-11-30','lidar'),
        ('Lidar + wheels + gyro','webots_sensor_gyro_pilot_2026-11-30','lidar')]
    rows=[];hashes={};first_scene=first_start=first_parameters=None
    for label,name,perception in datasets:
        dataset=ROOT/'experiments'/name;audits=json.loads((dataset/'audit.json').read_text())
        for mode in ('reactive','predictive'):
            key=f'raw/{perception}/interactive_oncoming/seed_000110/{mode}';base=dataset/key;trial=next(base.glob('00_*'))
            config=json.loads((base/'run_config.json').read_text());scene=json.loads((trial/'scenario.json').read_text());start=json.loads((trial/'initial_state.json').read_text())
            if first_scene is None:first_scene,first_start,first_parameters=scene,start,config['parameters']
            assert scene==first_scene and config['parameters']==first_parameters
            assert max(abs(x-y) for k in start for x,y in zip(start[k],first_start[k]))<1e-9
            s=json.loads((trial/'summary.json').read_text());a=audits[key]
            rows.append(dict(condition=label,planner=mode,outcome=s['outcome'],duration_s=s['elapsed_s'],path_m=s['path_length_m'],
                waiting_s=s['waiting_s'],min_person_gap_m=s['min_pedestrian_clearance_m'],min_static_gap_m=s['min_obstacle_clearance_m'],
                odometry_rmse_m=a.get('odometry_position_rmse_m'),odometry_max_error_m=a.get('odometry_max_position_error_m'),
                detection_coverage=a.get('visible_person_detection_coverage'),unmatched_cluster_detections=a.get('unmatched_cluster_detections')))
            for f in (base/'run_config.json',trial/'summary.json',trial/'scenario.json',trial/'initial_state.json',base/'source_manifest.json',dataset/'audit.json'):
                hashes[f.relative_to(ROOT).as_posix()]=hashlib.sha256(f.read_bytes()).hexdigest()
    with (out/'comparison.csv').open('w',newline='',encoding='utf-8') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    fig,axes=plt.subplots(2,3,figsize=(15,9),layout='constrained')
    specs=[('duration_s','End time (s): failures are censored'),('min_person_gap_m','Minimum true person gap (m)'),
        ('path_m','Distance until termination (m)'),('waiting_s','Waiting until termination (s)'),
        ('odometry_rmse_m','Sensor-run odometry position RMSE (m)'),('detection_coverage','Visible-reference detection coverage')]
    for ax,(key,title) in zip(axes.flat,specs):
        chosen=[r for r in rows if r[key] is not None];colors=['#26769b' if r['planner']=='reactive' else '#d47a30' for r in chosen]
        ax.bar(range(len(chosen)),[r[key] for r in chosen],color=colors)
        ax.set_xticks(range(len(chosen)),[r['condition'].replace(' + ','\n')+'\n'+r['planner'] for r in chosen],rotation=25,ha='right',fontsize=8)
        ax.set_title(title,fontsize=10);ax.grid(axis='y',alpha=.2)
        if key=='min_person_gap_m':ax.axhline(.2,color='red',ls='--',lw=1)
        if key=='detection_coverage':ax.set_ylim(0,1.05)
        if key=='duration_s':
            ax.set_ylim(0,90)
            for i,r in enumerate(chosen):ax.text(i,r[key]+1,r['outcome'],ha='center',rotation=45,fontsize=8)
    fig.suptitle('DEVELOPMENT: oracle versus onboard sensing/localization | oncoming, seed 110\nOne trial per condition/mode; no general success-rate or significance claim')
    fig.savefig(out/'comparison.png',dpi=150);fig.savefig(out/'comparison.svg');plt.close(fig)
    def fmt(v):return 'n/a' if v is None else f'{v:.3f}'
    text=['# Oracle versus onboard sensing — 30 November 2026','',
        'Six fresh-process Webots runs, one oncoming development seed (110), identical initial scene/latent behavior rules and robot control parameters. Initial physical states agree within 1e-9. The gyro follow-up has a separate frozen source snapshot; it adds a massless native Gyro and an optional odometry update. Default wheel-only behavior and all earlier logs are preserved.',
        '', '| Inputs/localization | Planner | Outcome | End time (s) | Min person gap (m) | Min wall/static gap (m) | Odom RMSE (m) | Visible coverage |',
        '|---|---|---|---:|---:|---:|---:|---:|']
    for r in rows:text.append(f"| {r['condition']} | {r['planner']} | {r['outcome']} | {r['duration_s']:.3f} | {r['min_person_gap_m']:.3f} | {r['min_static_gap_m']:.3f} | {fmt(r['odometry_rmse_m'])} | {fmt(r['detection_coverage'])} |")
    text+=['','![Comparison](comparison.png)','',
        'Oracle outcomes exactly reproduce the prior margin-recovery regression (44.992 s / 64.448 s). Wheel-only sensor runs terminate on conservative wall/static footprint overlap while encoder position errors grow to 0.650 m / 1.071 m. The gyro stage tests one practical source of drift without giving the controller true pose. Failure is defined by the predeclared circular footprint monitor; it is not a claim that every visual mesh made physical contact.',
        '', 'Lidar mode reads the native Webots point cloud with a 180-degree field of view, 5 m range and nominal 1 cm Gaussian range noise. Scan clustering and geometric circle/size-prior fitting produce UNMAPPED OBSTACLE hypotheses, not semantic person detections. IDs come from gated association of past observations; occluded tracks persist for at most 0.512 s with expanding uncertainty. Camera RGB frames are recorded for inspection and are not used by a person detector.',
        '', 'Pose comes from wheel encoders initialized at the calibrated start. In the gyro condition, trapezoidal integration of native body-z angular rate replaces the wheel-difference yaw increment. The Gyro has no injected noise/bias; its physical angular-rate measurement is still a sensor input, not a Supervisor pose lookup. The static map/goal remain known. This is not SLAM, camera-based navigation, semantic human recognition or a production-ready localization stack.',
        '', 'True robot/person states are logged separately for metric evaluation. Each sensor run replays raw point-cloud coordinates, encoder angles and optional gyro samples through the complete odometry/cluster/tracker pipeline and reproduces every planner observation and generated track ID. Both planners use the same perception pipeline and parameters; reactive holds its input obstacle positions stationary and predictive estimates their velocity from past inputs.',
        '', 'Visible-reference coverage is an evaluation proxy: a true cylinder is considered visible when at least three native scan hits lie within 5 cm of its surface; a detection must match within 0.5 m. Matching errors include odometry error. Unmatched clusters and identity ambiguity remain possible. This is not a general person-detector recall benchmark.',
        '', 'This comparison changes visibility, measurement noise, tracking, shape uncertainty and localization together. It does not isolate one perception effect, and one seed cannot establish either planner as superior. Travel/path/waiting metrics for unsuccessful trials are truncated at termination. All raw scans, camera frames, observations, truth logs, configuration, source and audits are retained in the source datasets.','']
    (out/'RESULTS.md').write_text('\n'.join(text),encoding='utf-8')
    (out/'inputs.json').write_text(json.dumps(dict(files=hashes,analysis_source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()),indent=2))
    (out/'artifact_manifest.json').write_text(json.dumps(dict(files={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in out.iterdir() if p.is_file() and p.name!='artifact_manifest.json'}),indent=2))
    print(out)

if __name__=='__main__':main()
