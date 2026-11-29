"""Animate measured Webots motion and the actual logged local planning sequence.

No planner is imported or rerun. Forecasts are reconstructed only from logged
causal estimates. Rejected candidate trajectories are never invented.
"""
import argparse
import bisect
import csv
from functools import lru_cache
import hashlib
import json
import math
from pathlib import Path
import shutil
import subprocess

from PIL import Image,ImageDraw,ImageFont

W,H=1600,900
BG='#101c30';PANEL='#17283e';GRID='#30435b';WHITE='#eef4fc'
ACTUAL='#f0f3fa';PLAN='#44e5d4';PED='#6cb6ff';FORECAST='#ffd36c';GOAL='#80e39a';TARGET='#ee9bff'


@lru_cache(maxsize=30)
def font(size,bold=False):
    path=Path('C:/Windows/Fonts')/('segoeuib.ttf' if bold else 'segoeui.ttf')
    return ImageFont.truetype(str(path) if path.exists() else 'DejaVuSans.ttf',size)


def label(draw,xy,value,size=23,fill=WHITE,bold=False):
    draw.text(xy,str(value),font=font(size,bold),fill=fill)


def read_json(path):
    return json.loads(path.read_text(encoding='utf-8'))


def advance(pose,v,omega,dt):
    """Exact unicycle integration, matching the documented planner kinematics."""
    x,y,yaw=pose
    if abs(omega)<1e-9:
        return x+v*math.cos(yaw)*dt,y+v*math.sin(yaw)*dt,yaw+omega*dt
    new=yaw+omega*dt
    return x+v/omega*(math.sin(new)-math.sin(yaw)),y-v/omega*(math.cos(new)-math.cos(yaw)),new


def continuation(pose,diagnostic):
    """Return only the stored chosen sequence, not a newly optimised route."""
    points=[pose]; phases=[]
    commands=diagnostic.get('continuation_commands',[])
    elapsed=0.
    for cmd in commands:
        start=float(cmd['start_s']);duration=float(cmd['duration_s'])
        if abs(start-elapsed)>1e-6 or duration<=0:
            raise ValueError('Non-contiguous logged continuation')
        # Draw arcs finely even when the final braking interval is long.
        steps=max(1,math.ceil(duration/.04))
        for _ in range(steps):
            pose=advance(pose,float(cmd['v_m_s']),float(cmd['omega_rad_s']),duration/steps)
            points.append(pose);phases.append(cmd.get('phase','continuation'))
        elapsed+=duration
    return points,phases


class Run:
    def __init__(self,path):
        self.root=Path(path).resolve()
        self.trial=self.root if (self.root/'trajectory.csv').exists() else next(self.root.glob('00_*'))
        self.config=read_json(self.trial.parent/'run_config.json')
        self.scene=read_json(self.trial/'scenario.json')
        self.summary=read_json(self.trial/'summary.json')
        self.route=read_json(self.trial/'static_route.json')
        with (self.trial/'trajectory.csv').open(newline='',encoding='utf-8') as f:
            self.rows=list(csv.DictReader(f))
        self.obs=[json.loads(s) for s in (self.trial/'observations.jsonl').read_text().splitlines()]
        self.diag=[json.loads(s) for s in (self.trial/'planner_diagnostics.jsonl').read_text().splitlines()]
        if not len(self.rows)==len(self.obs)==len(self.diag):
            raise ValueError('Mismatched observation, trajectory and diagnostic lengths')
        state_file=self.trial/'pedestrian_states.jsonl'
        self.people=[json.loads(line) for line in state_file.read_text().splitlines()] if state_file.exists() else []
        if self.people and len(self.people)!=len(self.obs):raise ValueError('Misaligned pedestrian state log')
        self.times=[o['time'] for o in self.obs]
        if any(abs(float(r['time_s'])-o['time'])>1e-8 for r,o in zip(self.rows,self.obs)):
            raise ValueError('Misaligned measured timestamps')
        self.poses=[(o['pose']['x'],o['pose']['y'],o['pose']['yaw']) for o in self.obs]
        self.plans=[continuation(p,d) for p,d in zip(self.poses,self.diag)]
        self.hashes={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in self.trial.iterdir()
                     if p.name in ('trajectory.csv','observations.jsonl','planner_diagnostics.jsonl','scenario.json','summary.json','static_route.json','pedestrian_states.jsonl')}

    def index(self,t):
        return max(0,min(len(self.times)-1,bisect.bisect_right(self.times,t)-1))

    def pedestrian_state(self,index,j):
        if self.people:
            key=self.obs[index]['pedestrian_ids'][j]
            return next(state['state'] for state in self.people[index]['states'] if state['id']==key)
        # Label measured past motion, not scripted intentions or future truth.
        i0=max(0,index-3)
        dt=self.times[index]-self.times[i0]
        if dt<=0:
            return 'observing'
        ids=self.obs[index]['pedestrian_ids'];key=ids[j]
        oldids=self.obs[i0]['pedestrian_ids']
        if key not in oldids:return 'new'
        a=self.obs[i0]['pedestrians'][oldids.index(key)];b=self.obs[index]['pedestrians'][j]
        vx,vy=(b['x']-a['x'])/dt,(b['y']-a['y'])/dt
        if math.hypot(vx,vy)<.03:return 'standing'
        before=max(0,i0-3)
        if before<i0 and key in self.obs[before]['pedestrian_ids']:
            c=self.obs[before]['pedestrians'][self.obs[before]['pedestrian_ids'].index(key)]
            old=(a['x']-c['x'],a['y']-c['y'])
            if math.hypot(*old)>.005 and abs(math.atan2(old[0]*vy-old[1]*vx,old[0]*vx+old[1]*vy))>.5:return 'turning'
        return 'walking'


def dashed(draw,points,fill,width=2,dash=9):
    for a,b in zip(points,points[1:]):
        distance=math.dist(a,b)
        if not distance:continue
        for i in range(0,math.ceil(distance),dash*2):
            lo=i/distance;hi=min(i+dash,distance)/distance
            draw.line((a[0]+(b[0]-a[0])*lo,a[1]+(b[1]-a[1])*lo,
                       a[0]+(b[0]-a[0])*hi,a[1]+(b[1]-a[1])*hi),fill=fill,width=width)


def arrow(draw,a,b,fill,width=3):
    draw.line((*a,*b),fill=fill,width=width)
    angle=math.atan2(b[1]-a[1],b[0]-a[0]);length=10
    draw.polygon([b,(b[0]-length*math.cos(angle-.4),b[1]-length*math.sin(angle-.4)),
                    (b[0]-length*math.cos(angle+.4),b[1]-length*math.sin(angle+.4))],fill=fill)


class Renderer:
    def __init__(self,r,p):
        self.runs=[r,p]
        self.duration=max(x.times[-1] for x in self.runs)
        self.same_people=self.compare_people()

    def compare_people(self):
        # Compare realised measured states, not just the shared generator config.
        for t in self.runs[0].times:
            ia=self.runs[0].index(t);ib=self.runs[1].index(t)
            a,b=(r.obs[i]['pedestrians'] for r,i in zip(self.runs,(ia,ib)))
            if len(a)!=len(b) or any(math.hypot(x['x']-y['x'],x['y']-y['y'])>1e-6 for x,y in zip(a,b)):
                return False
        return True

    def viewport(self,run,index,size,centre,world_width,overview=False):
        width,height=size
        im=Image.new('RGB',size,PANEL);d=ImageDraw.Draw(im)
        half=run.scene['half_width']
        scale=min(width/world_width,height/(2*half+.5))
        px=lambda xy:(width/2+(xy[0]-centre[0])*scale,height/2-(xy[1]-centre[1])*scale)
        def circle(xy,r,fill=None,outline=None,line=2):
            x,y=px(xy);q=r*scale
            d.ellipse((x-q,y-q,x+q,y+q),fill=fill,outline=outline,width=line)
        for x in range(-5,6):d.line((*px((x,-half)),*px((x,half))),fill=GRID,width=1)
        for y in (-1,0,1):d.line((*px((-5,y)),*px((5,y))),fill=GRID,width=1)
        for y in (-half,half):d.line((*px((-5,y)),*px((5,y))),fill='#8b9aad',width=4)
        obs=run.obs[index];diag=run.diag[index];pose=run.poses[index]
        start=run.poses[0][:2]
        dashed(d,[px(v) for v in [start,*run.route]],'#8e9eb5',width=2)
        goal=run.scene['goal'];circle(goal,run.config['parameters']['goal_tolerance'],fill='#244d40',outline=GOAL)
        if not overview:label(d,(px(goal)[0]+8,px(goal)[1]-24),'GOAL',17,GOAL,True)
        for c in obs.get('obstacles',[]):circle((c['x'],c['y']),c['radius'],fill='#9c754a',outline='#e9be8a')
        trail=run.poses[:index+1:2]+[pose]
        if len(trail)>1:d.line([px(v) for v in trail],fill=ACTUAL,width=3 if not overview else 2)
        if not overview:
            path,phases=run.plans[index]
            for a,b,phase in zip(path,path[1:],phases):
                d.line((*px(a),*px(b)),fill='#aaefd9' if phase=='braking_tail' else PLAN,width=5)
            target=diag.get('target')
            if target and len(target)==2:
                x,y=px(target);d.line((x-8,y,x+8,y),fill=TARGET,width=3);d.line((x,y-8,x,y+8),fill=TARGET,width=3)
        for j,ped in enumerate(obs['pedestrians']):
            xy=(ped['x'],ped['y']);radius=ped['radius']
            if not overview:
                # Safety outline is a monitoring geometry, not certification.
                x,y=px(xy);r=(radius+run.config['parameters']['robot_radius']+run.config['parameters']['safety_margin'])*scale
                for startangle in range(0,360,24):d.arc((x-r,y-r,x+r,y+r),startangle,startangle+12,fill='#65788e',width=1)
                estimates=diag.get('estimated_pedestrian_velocity_m_s')
                horizon=run.config['parameters']['horizon']
                if estimates and j<len(estimates):
                    vx,vy=estimates[j]
                    end=(xy[0]+vx*horizon,xy[1]+vy*horizon)
                    dashed(d,[px(xy),px(end)],FORECAST,width=3,dash=8)
                    if math.hypot(vx,vy)>.03:arrow(d,px((end[0]-vx*.2,end[1]-vy*.2)),px(end),FORECAST,3)
                elif run.summary['planner']=='reactive':
                    circle(xy,radius+.045,outline=FORECAST,line=2)
            circle(xy,radius,fill='#31587f',outline=PED,line=2)
            x,y=px(xy)
            if not overview:
                # Simple person glyph inside the exact circular footprint.
                rr=radius*scale
                d.ellipse((x-rr*.18,y-rr*.58,x+rr*.18,y-rr*.22),fill='#d8eaff')
                d.line((x,y-rr*.16,x,y+rr*.4),fill='#d8eaff',width=3)
                d.line((x-rr*.33,y+rr*.1,x+rr*.33,y+rr*.1),fill='#d8eaff',width=2)
                d.line((x,y+rr*.3,x-rr*.23,y+rr*.62),fill='#d8eaff',width=2)
                d.line((x,y+rr*.3,x+rr*.23,y+rr*.62),fill='#d8eaff',width=2)
                label(d,(x-10,y-rr-40),f'P{j}',16,PED,True)
                label(d,(x-29,y-rr-20),run.pedestrian_state(index,j),15,PED)
        robot_radius=run.config['parameters']['robot_radius']
        circle(pose,robot_radius,fill='#e8f0f8',outline='#ffffff',line=2)
        direction=(pose[0]+max(robot_radius,.22)*math.cos(pose[2]),pose[1]+max(robot_radius,.22)*math.sin(pose[2]))
        arrow(d,px(pose),px(direction),'#ff8b75',4 if not overview else 2)
        if not overview:
            label(d,(14,11),'ENCOUNTER ZOOM  |  equal spatial scale',17,'#a7b9ce',True)
            length=scale
            d.line((18,height-19,18+length,height-19),fill=WHITE,width=2)
            label(d,(22,height-44),'1 metre',15,'#b6c8dc')
        return im

    def frame(self,t,rate=1.):
        indices=[r.index(t) for r in self.runs]
        robotx=sum(r.poses[i][0] for r,i in zip(self.runs,indices))/2
        # Common camera follows the same encounter for both panels.
        near=[]
        for r,i in zip(self.runs,indices):
            pose=r.poses[i]
            if r.obs[i]['pedestrians']:
                ped=min(r.obs[i]['pedestrians'],key=lambda p:math.hypot(p['x']-pose[0],p['y']-pose[1]))
                if abs(ped['x']-pose[0])<2:near.append(ped['x'])
        centre=((robotx+sum(near)/len(near))/2 if near else robotx,0)
        im=Image.new('RGB',(W,H),BG);d=ImageDraw.Draw(im)
        scene=self.runs[0].scene
        title=scene['family'].replace('_',' ').title()
        label(d,(28,14),f'{title}  |  seed {scene["seed"]}  |  simulation t = {min(t,self.duration):05.2f} s',31,bold=True)
        label(d,(28,58),f'MEASURED WEBOTS LOGS + LOGGED LOCAL PLAN  |  playback {rate:.2f}x  |  full path above, encounter below',20,'#aabed4')
        for k,(run,index) in enumerate(zip(self.runs,indices)):
            x=k*800
            color='#72b9fc' if k==0 else '#ffba75'
            label(d,(x+24,103),run.summary['planner'].upper(),27,color,True)
            label(d,(x+250,110),'Pedestrians frozen in rollout' if k==0 else 'Forecast from past observations',19,color)
            overview=self.viewport(run,index,(752,170),(0,0),8.2,True)
            im.paste(overview,(x+24,147))
            d=ImageDraw.Draw(im);label(d,(x+38,155),'GLOBAL ROUTE + MEASURED PROGRESS',16,'#a7b9ce')
            zoom=self.viewport(run,index,(752,355),centre,4.8)
            im.paste(zoom,(x+24,337));d=ImageDraw.Draw(im)
            row=run.rows[index];diag=run.diag[index]
            gap=float(row['pedestrian_clearance_m'])
            risk='BELOW MONITOR MARGIN' if gap<.2 else 'ABOVE MONITOR MARGIN'
            label(d,(x+28,708),f"Speed {float(row['speed_m_s']):.2f} m/s  |  measured gap {gap:.3f} m",24)
            label(d,(x+28,744),risk,18,'#ff9088' if gap<.2 else '#96d7bd',True)
            mode=('GOAL REACHED' if run.summary['outcome']=='success' else run.summary['outcome'].upper()) if t>=run.times[-1] else diag.get('guidance_reason',diag.get('mode',''))
            label(d,(x+28,773),mode.replace('_',' ').upper(),19,color,True)
            commands=diag.get('continuation_commands',[])
            label(d,(x+28,805),f"Chosen command: v={float(row['command_v_m_s']):.2f} m/s, turn={float(row['command_omega_rad_s']):+.2f} rad/s",18)
        d.line((800,99,800,835),fill=GRID,width=2)
        label(d,(28,846),'WHITE: measured trail   TEAL: chosen local continuation   GOLD: pedestrian model   MAGENTA: local target',18,'#bfd0e2')
        caption='Identical measured pedestrian paths.' if self.same_people else 'Responsive people: realised paths differ; shared behavioral rules, synchronized clock.'
        label(d,(28,874),caption+'  Dashed envelopes: 0.20 m monitor, not a safety guarantee. Rejected paths are not logged.',15,'#a6bad0')
        return im


def encode(path,frames,ffmpeg,fps):
    log=path.with_suffix('.encoding.log')
    with log.open('wb') as err:
        p=subprocess.Popen([ffmpeg,'-y','-hide_banner','-loglevel','warning','-f','rawvideo','-pixel_format','rgb24',
            '-video_size',f'{W}x{H}','-framerate',str(fps),'-i','pipe:0','-an','-c:v','libx264','-preset','fast',
            '-crf','21','-pix_fmt','yuv420p','-movflags','+faststart',str(path)],stdin=subprocess.PIPE,stderr=err)
        try:
            for i,im in enumerate(frames):
                p.stdin.write(im.tobytes())
                if i%250==0:print('FRAME',i,flush=True)
            p.stdin.close()
            if p.wait(timeout=120):raise RuntimeError('Video encoding failed: '+str(log))
        except BaseException:
            p.kill();p.wait();raise


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--reactive',required=True,type=Path);p.add_argument('--predictive',required=True,type=Path)
    p.add_argument('--output-dir',required=True,type=Path);p.add_argument('--ffmpeg',default=shutil.which('ffmpeg'))
    p.add_argument('--duration',type=float,default=75,help='Full-video seconds; simulation clock has one common playback scale')
    p.add_argument('--fps',type=int,default=20)
    p.add_argument('--gif-duration',type=float,default=12)
    args=p.parse_args()
    if not args.ffmpeg or args.duration<=0 or args.fps<1:p.error('Working FFmpeg, positive duration/fps required')
    out=args.output_dir.resolve();out.mkdir(parents=True,exist_ok=False)
    r,q=Run(args.reactive),Run(args.predictive)
    if (r.summary['planner'],q.summary['planner'])!=('reactive','predictive'):raise ValueError('Modes reversed')
    if (r.summary['scenario'],r.summary['seed'])!=(q.summary['scenario'],q.summary['seed']):raise ValueError('Different cases')
    renderer=Renderer(r,q);rate=renderer.duration/max(1.,args.duration-4.)
    # Default highlight is the observed closest encounter, selected post hoc.
    worst=min((float(row['pedestrian_clearance_m']),float(row['time_s'])) for run in (r,q) for row in run.rows)
    centre=worst[1]
    gif_start=max(0.,centre-3.);gif_end=min(renderer.duration,gif_start+10.)
    renderer.frame(centre,rate).save(out/'planning_preview.png')
    encode(out/'route_planning.mp4',(renderer.frame(min(renderer.duration,i/args.fps*rate),rate) for i in range(round(args.duration*args.fps))),args.ffmpeg,args.fps)
    gif_rate=(gif_end-gif_start)/args.gif_duration
    encode(out/'encounter_preview.mp4',(renderer.frame(gif_start+i/10*gif_rate,gif_rate) for i in range(round(args.gif_duration*10))),args.ffmpeg,10)
    filt='fps=10,scale=960:540:flags=lanczos,split[a][b];[a]palettegen=max_colors=128[p];[b][p]paletteuse=dither=bayer:bayer_scale=3'
    subprocess.run([args.ffmpeg,'-y','-hide_banner','-loglevel','warning','-i',str(out/'encounter_preview.mp4'),'-filter_complex',filt,'-loop','0',str(out/'encounter.gif')],check=True)
    manifest=dict(kind='Scientific 2D visualization of measured Webots logs; not a new simulation',
        scenarios=[r.summary,q.summary],input_folders=[str(r.trial),str(q.trial)],inputs=[r.hashes,q.hashes],
        simulated_duration_s=renderer.duration,video_duration_s=args.duration,playback_speed=rate,terminal_hold_s=4.,
        gif=dict(start_simulation_s=gif_start,end_simulation_s=gif_end,video_duration_s=args.gif_duration,
                 selection='Post hoc window around minimum measured clearance; illustrative, not representative'),
        same_realized_pedestrian_positions=renderer.same_people,
        display=dict(interpolation='None: latest measured sample at or before the synchronized simulation clock',
            planned_motion='Exact integration of stored chosen continuation; no rejected candidate paths invented',
            forecast='Predictive: logged estimator velocity times horizon. Reactive: current-position rings. Forecasts are not future ground truth.',
            pedestrian_state='Logged current behavior state if available; otherwise inferred from current/past motion; no future intent disclosed',
            global_route='Stored static_route.json with the measured initial position prepended',
            safety_envelope='Pedestrian radius + robot radius + 0.20 m monitoring margin; extra planning buffer is not drawn'))
    manifest['outputs']={f.name:hashlib.sha256(f.read_bytes()).hexdigest() for f in sorted(out.iterdir()) if f.is_file()}
    (out/'visualization_manifest.json').write_text(json.dumps(manifest,indent=2)+'\n',encoding='utf-8')
    print('VISUALIZATION_COMPLETE',out,flush=True)


if __name__=='__main__':main()
