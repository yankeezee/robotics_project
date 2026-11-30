"""Small reproducible DEVELOPMENT pilot with responsive pedestrians."""
import argparse,concurrent.futures,csv,hashlib,json,math,subprocess,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'pedestrian_navigation'))
from navigation.core import Parameters,Command,segment_distance,wheel_speeds
from tools.experiment_integrity import audit_pair,source_manifest
from analyze_interactive import analyze

def audit(folder,measurement_file="observations.jsonl"):
    read=lambda p:json.loads(p.read_text(encoding='utf-8'))
    t=next(folder.glob('00_*'));p=Parameters(**read(folder/'run_config.json')['parameters'])
    obs=[json.loads(x) for x in (t/measurement_file).read_text().splitlines()]
    people=[json.loads(x) for x in (t/'pedestrian_states.jsonl').read_text().splitlines()]
    rows=list(csv.DictReader((t/'trajectory.csv').open()))
    assert len(rows)==len(obs)==len(people)>1
    gap=static=math.inf;path=wait=0.;previous=Command()
    for i,(o,h,r) in enumerate(zip(obs,people,rows)):
        assert abs(o['time']-h['time_s'])<1e-8
        assert abs(o['pose']['x'])<4.5, 'Robot left declared test area'
        states={s['id']:s for s in h['states']}
        for key,c in zip(o['pedestrian_ids'],o['pedestrians']):
            s=states[key]
            assert math.hypot(s['x']-c['x'],s['y']-c['y'])<1e-7
        pose=o['pose'];xy=(pose['x'],pose['y'])
        static=min(static,o['half_width']-abs(xy[1])-p.robot_radius)
        for c in o['pedestrians']:
            gap=min(gap,math.dist(xy,(c['x'],c['y']))-p.robot_radius-c['radius'])
        if i:
            old=obs[i-1];a=old['pose'];dt=o['time']-old['time']
            path+=math.dist(xy,(a['x'],a['y']))
            if float(r['speed_m_s'])<p.waiting_speed:wait+=dt
            for c,d in zip(old['pedestrians'],o['pedestrians']):
                gap=min(gap,segment_distance((a['x']-c['x'],a['y']-c['y']),(xy[0]-d['x'],xy[1]-d['y']))-p.robot_radius-d['radius'])
            for c in o['obstacles']:
                static=min(static,segment_distance((a['x']-c['x'],a['y']-c['y']),(xy[0]-c['x'],xy[1]-c['y']))-p.robot_radius-c['radius'])
        command=Command(float(r['command_v_m_s']),float(r['command_omega_rad_s']))
        assert abs(command.v)<=p.max_speed+1e-8 and abs(command.omega)<=p.max_turn_rate+1e-8
        assert max(map(abs,wheel_speeds(command,p)))<=p.max_wheel_speed+1e-8
        if i<len(rows)-1:
            assert abs(command.v-previous.v)<=p.max_acceleration*.064+1e-8
            assert abs(command.omega-previous.omega)<=p.max_angular_acceleration*.064+1e-8
        previous=command
    s=read(t/'summary.json')
    for key,value in [('min_pedestrian_clearance_m',gap),('min_obstacle_clearance_m',static),('path_length_m',path),('waiting_s',wait)]:
        assert abs(s[key]-value)<1e-7,(key,s[key],value)
    return dict(samples=len(rows),measurement_file=measurement_file,metrics_recomputed=True,current_pedestrian_observations_verified=True,command_limits_verified=True)

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',required=True,type=Path);p.add_argument('--resume',action='store_true')
    p.add_argument('--families',nargs='+',default=['interactive_'+k for k in ('crossing','oncoming','negotiation','stop_turn')])
    p.add_argument('--parameters',type=Path,help='Shared configuration for both planners; historical default stays unchanged')
    p.add_argument('--seeds',nargs='+',type=int,default=[110]);p.add_argument('--timeout',type=float,default=75.)
    args=p.parse_args();out=args.output.resolve();out.mkdir(parents=True,exist_ok=args.resume)
    freeze=source_manifest(ROOT)
    protocol=dict(role='development smoke pilot; no statistical or held-out claims',families=args.families,seeds=args.seeds,timeout_s=args.timeout,source_manifest=freeze,
        parameters_file=str(args.parameters.resolve()) if args.parameters else None,
        execution_sources={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in (Path(__file__),Path(__file__).with_name('analyze_interactive.py'))})
    protocol_file=out/'protocol.json'
    if protocol_file.exists():assert json.loads(protocol_file.read_text())==protocol
    else:protocol_file.write_text(json.dumps(protocol,indent=2))
    tasks=[(f,s,m) for f in args.families for s in args.seeds for m in ('reactive','predictive')]
    def run(task):
        f,s,m=task;folder=out/'raw'/f/f'seed_{s:06d}'/m
        if folder.exists():assert args.resume and (folder/'summary.json').exists()
        else:
            cmd=[sys.executable,str(ROOT/'pedestrian_navigation/run.py'),'--scenario',f,'--planner',m,'--seed',str(s),'--timeout',str(args.timeout),'--output-dir',str(folder),'--port',str(12511 if m=='reactive' else 12512),'--wall-timeout','360']
            if args.parameters:cmd += ['--parameters',str(args.parameters.resolve())]
            result=subprocess.run(cmd,cwd=ROOT,capture_output=True,text=True)
            if result.returncode:raise RuntimeError(result.stdout+result.stderr)
        print(f'{f} seed={s} {m}: '+(folder/'summary.json').read_text(),flush=True)
        return audit(folder)
    checks=[]
    # One pair at a time: distinct dedicated ports and no uncontrolled process fanout.
    for i in range(0,len(tasks),2):
        with concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:checks.extend(pool.map(run,tasks[i:i+2]))
    assert source_manifest(ROOT)==freeze,'Source changed during pilot'
    pairs=[]
    for f in args.families:
        for s in args.seeds:
            base=out/'raw'/f/f'seed_{s:06d}';pairs.append(audit_pair(base/'reactive',base/'predictive'))
    (out/'audit.json').write_text(json.dumps(dict(trials=checks,pairs=pairs),indent=2))
    analyze(out)

if __name__=='__main__':main()
