"""Measured onboard RGB, lidar, planned continuation, and evaluator overlay."""
import argparse,bisect,csv,hashlib,json,math,subprocess
from pathlib import Path
from PIL import Image,ImageDraw,ImageFont
from animate_navigation import continuation

W,H=1440,840
BG='#101c30';WHITE='#edf4fc';BLUE='#6bb6ff';GREEN='#73d3a0';ORANGE='#ffbf65';TEAL='#44e5d4'

def font(n):return ImageFont.truetype('C:/Windows/Fonts/segoeui.ttf',n)
def text(d,xy,t,n=20,color=WHITE):d.text(xy,str(t),font=font(n),fill=color)
def lines(p):return [json.loads(x) for x in p.read_text().splitlines()]

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--run',required=True,type=Path)
    p.add_argument('--output',required=True,type=Path);p.add_argument('--ffmpeg',required=True)
    args=p.parse_args();base=args.run.resolve();trial=next(base.glob('00_*'));out=args.output.resolve();out.mkdir(parents=True,exist_ok=False)
    obs=lines(trial/'observations.jsonl');truth=lines(trial/'ground_truth.jsonl');scans=lines(trial/'sensors.jsonl');diag=lines(trial/'planner_diagnostics.jsonl')
    assert len(obs)==len(truth)==len(scans)==len(diag)
    summary=json.loads((trial/'summary.json').read_text());config=json.loads((base/'run_config.json').read_text())
    frames=sorted((int(f.stem),f) for f in (trial/'camera').glob('*.jpg'));frame_ids=[i for i,_ in frames]
    times=[o['time'] for o in obs];duration=30.;rate=times[-1]/(duration-2)
    trajectories=list(csv.DictReader((trial/'trajectory.csv').open()))
    poses=[(o['pose']['x'],o['pose']['y'],o['pose']['yaw']) for o in obs]
    plans=[continuation(q,d)[0] for q,d in zip(poses,diag)]
    def draw(t):
        i=max(0,min(len(times)-1,bisect.bisect_right(times,t)-1));o,g,s=obs[i],truth[i],scans[i]
        im=Image.new('RGB',(W,H),BG);d=ImageDraw.Draw(im)
        text(d,(20,10),f'ONBOARD SENSORS | {config["planner"].upper()} | t={times[i]:.2f}s | playback {rate:.2f}x',27)
        text(d,(20,50),'RGB CAMERA: latest recorded frame (1.024 s interval)',18)
        camera=frames[max(0,bisect.bisect_right(frame_ids,i)-1)][1]
        with Image.open(camera) as rgb:im.paste(rgb.resize((640,384)),(20,80))
        sensor=Image.new('RGB',(720,384),'#182a40');ld=ImageDraw.Draw(sensor)
        text(d,(710,50),f'PLANNER INPUT: lidar + {config.get("localization","wheel")}; no truth objects',18)
        scale=66.;origin=(160,192)
        def xy(p):return origin[0]+p[0]*scale,origin[1]-p[1]*scale
        for x in range(0,9):
            a,b=xy((x,-2.8)),xy((x,2.8));ld.line((a,b),fill='#30435b')
        for y in range(-2,3):ld.line((xy((0,y)),xy((8,y))),fill='#30435b')
        for point in s['local_points_m']:
            if point is None:continue
            x,y=xy(point)
            if 0<x<720 and 0<y<384:ld.ellipse((x-1,y-1,x+1,y+1),fill=GREEN)
        pose=o['pose'];c,si=math.cos(pose['yaw']),math.sin(pose['yaw'])
        def body(x,y):
            dx,dy=x-pose['x'],y-pose['y'];return c*dx+si*dy,-si*dx+c*dy
        def circle(p,r,color):
            x,y=xy(p);rr=r*scale;ld.ellipse((x-rr,y-rr,x+rr,y+rr),outline=color,width=2)
        circle((0,0),config['parameters']['robot_radius'],ORANGE)
        ld.line((xy((0,0)),xy((.55,0))),fill=ORANGE,width=3)
        for v in s['perception']['tracks']:
            q=body(v['x'],v['y']);circle(q,v['radius'],BLUE)
            x,y=xy(q)
            if 0<x<650 and 20<y<355:text(ld,(x,y-26),v['id']+('' if v['observed'] else ' ?'),14,BLUE)
        path=[xy(body(q[0],q[1])) for q in plans[i]]
        if len(path)>1:ld.line(path,fill=TEAL,width=2)
        im.paste(sensor,(700,80))
        # Map below is explicitly evaluator-only and may use truth.
        text(d,(20,478),'EVALUATION ONLY: white = true trajectory; orange = encoder estimate; blue = perceived obstacle tracks',19)
        text(d,(20,508),f'Person gap {float(trajectories[i]["pedestrian_clearance_m"]):.3f} m | wall/static {float(trajectories[i]["obstacle_clearance_m"]):.3f} m | pose error {math.hypot(pose["x"]-g["pose"]["x"],pose["y"]-g["pose"]["y"]):.3f} m | tracks {len(o["pedestrians"])}',20)
        def world(x,y):return 720+72*x,665-72*y
        d.rectangle((120,550,1320,780),fill='#182a40')
        for wall in (-1.6,1.6):d.line((world(-4.8,wall),world(4.8,wall)),fill='#8895a7',width=2)
        for c0 in g['obstacles']:
            x,y=world(c0['x'],c0['y']);r0=c0['radius']*72;d.ellipse((x-r0,y-r0,x+r0,y+r0),outline='#b9976d')
        for sequence,color in ((truth,WHITE),(obs,ORANGE)):
            trail=[world(v['pose']['x'],v['pose']['y']) for v in sequence[:i+1:2]]
            if len(trail)>1:d.line(trail,fill=color,width=2)
            q=sequence[i]['pose'];x,y=world(q['x'],q['y']);rr=config['parameters']['robot_radius']*72
            d.ellipse((x-rr,y-rr,x+rr,y+rr),outline=color,width=2)
        for obj in g['pedestrians']:
            x,y=world(obj['x'],obj['y']);rr=obj['radius']*72;d.ellipse((x-rr,y-rr,x+rr,y+rr),outline='#9aabbd',width=2)
        text(d,(20,800),f'{summary["outcome"].upper()} at {summary["elapsed_s"]:.3f}s | RGB is recorded only; detection/tracking uses lidar | known map; no SLAM',18)
        return im
    # Create the common-scale map using equal x/y units in every draw call.
    movie=out/'sensor_navigation.mp4';log=(out/'encoding.log').open('wb')
    proc=subprocess.Popen([args.ffmpeg,'-y','-v','error','-f','rawvideo','-pix_fmt','rgb24','-s',f'{W}x{H}','-r','10','-i','-','-an','-c:v','libx264','-preset','fast','-crf','23','-pix_fmt','yuv420p',str(movie)],stdin=subprocess.PIPE,stderr=log)
    for n in range(300):proc.stdin.write(draw(min(times[-1],n/10*rate)).tobytes())
    proc.stdin.close();assert proc.wait()==0;log.close()
    closest=min(range(len(trajectories)),key=lambda i:min(float(trajectories[i]['pedestrian_clearance_m']),float(trajectories[i]['obstacle_clearance_m'])))
    draw(times[closest]).save(out/'preview.png')
    clip=max(0.,min(18.,times[closest]/max(rate,1e-9)-6))
    subprocess.run([args.ffmpeg,'-y','-v','error','-ss',str(clip),'-i',str(movie),'-t','12','-vf','fps=8,scale=960:-1:flags=lanczos,split[a][b];[a]palettegen[p];[b][p]paletteuse','-loop','0',str(out/'encounter.gif')],check=True)
    inputs=[trial/f for f in ('observations.jsonl','ground_truth.jsonl','sensors.jsonl','planner_diagnostics.jsonl','trajectory.csv','summary.json')]+[f for _,f in frames]
    manifest=dict(kind='Measured sensor-data visualization; evaluator truth panel is not controller input',source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        input_folder=str(base),inputs={f.relative_to(trial).as_posix():hashlib.sha256(f.read_bytes()).hexdigest() for f in inputs},
        playback_rate=rate,gif_selection='Post-hoc illustration around measured closest encounter, not a representative performance claim')
    manifest['outputs']={f.name:hashlib.sha256(f.read_bytes()).hexdigest() for f in out.iterdir() if f.is_file() and f.suffix!='.log'}
    (out/'manifest.json').write_text(json.dumps(manifest,indent=2));print(out)

if __name__=='__main__':main()
