"""Render audited Webots logs, without rerunning or modifying either planner.

This controller belongs to demo/worlds/comparison.wbt. All motion is a replay
of archived measured poses; the two cameras and playback clock are identical.
"""
import bisect
import csv
import hashlib
import io
import json
import math
import os
from pathlib import Path
import subprocess
import traceback
import zipfile

from controller import Supervisor
from PIL import Image, ImageDraw, ImageFont

REPO = Path(__file__).resolve().parents[3]
EXPERIMENT = REPO / 'experiments/webots_paired_2026-11-24'
OUTPUT = Path(os.environ['NAV_DEMO_OUTPUT'])
FPS = 25
SPEED = 1.25
CASES = [('crossing', 6000), ('oncoming', 6008), ('stop_turn', 6000)]
NAMES = {'crossing': 'Crossing', 'oncoming': 'Oncoming', 'stop_turn': 'Stop & turn'}
COLORS = {'reactive': '#4da9e8', 'predictive': '#f6a34a'}


def font(size, bold=False):
    base = Path('C:/Windows/Fonts')
    path = base / ('segoeuib.ttf' if bold else 'segoeui.ttf')
    if path.exists():
        return ImageFont.truetype(str(path), size)
    return ImageFont.truetype('DejaVuSans.ttf', size)


def text(draw, xy, value, size=24, fill='#eaf1fc', bold=False):
    draw.text(xy, value, font=font(size, bold), fill=fill)


def load_case(archive, family, seed, mode):
    prefix = f'raw/{family}/seed_{seed:06d}/{mode}/'
    trial = prefix + f'00_{family}_seed{seed}/'
    def read(name):
        return archive.read(name)
    rows = list(csv.DictReader(io.StringIO(read(trial+'trajectory.csv').decode('utf-8'))))
    observations = [json.loads(line) for line in read(trial+'observations.jsonl').splitlines()]
    assert len(rows) == len(observations)
    return dict(rows=rows, observations=observations,
                times=[float(r['time_s']) for r in rows],
                initial=json.loads(read(trial+'initial_state.json')),
                summary=json.loads(read(trial+'summary.json')),
                scenario=json.loads(read(trial+'scenario.json')),
                hashes={name: hashlib.sha256(read(trial+name)).hexdigest()
                        for name in ('trajectory.csv', 'observations.jsonl', 'summary.json')})


def sample(case, t):
    """Interpolate only for rendering; reported metrics always come from raw logs."""
    times = case['times']
    t = min(t, times[-1])
    i = min(max(bisect.bisect_right(times, t)-1, 0), len(times)-2)
    a, b = case['observations'][i:i+2]
    w = (t-times[i]) / (times[i+1]-times[i])
    def mix(x, y):
        return x+(y-x)*w
    pa, pb = a['pose'], b['pose']
    yaw_delta = math.atan2(math.sin(pb['yaw']-pa['yaw']), math.cos(pb['yaw']-pa['yaw']))
    pose = (mix(pa['x'], pb['x']), mix(pa['y'], pb['y']), pa['yaw']+w*yaw_delta)
    peds = [(mix(x['x'], y['x']), mix(x['y'], y['y']))
            for x,y in zip(a['pedestrians'], b['pedestrians'])]
    return pose, peds, case['rows'][i], t >= times[-1]-1e-8


def card(title, lines, tag='ME4670J  |  WEBOTS R2025b'):
    im = Image.new('RGB', (1280,720), '#14213a')
    d = ImageDraw.Draw(im)
    d.rectangle((70,110,75,590), fill='#4da9e8')
    text(d,(110,105),tag,20,fill='#aabed9',bold=True)
    text(d,(110,170),title,42,bold=True)
    for i,line in enumerate(lines):
        text(d,(110,270+55*i),line,25)
    text(d,(110,660),'Anastasiia Ianke  |  Sophia Olsson  |  3 December 2026',19,fill='#aabed9')
    return im


def cylinder(x, y, name):
    return f'''DEF {name} Pose {{ translation {x} {y} 0.45 children [ Shape {{
    appearance PBRAppearance {{ baseColor 0.20 0.65 0.95 metalness 0 roughness 1 }}
    geometry Cylinder {{ radius 0.25 height 0.9 subdivision 24 }} }} ] }}'''


def main(s):
    OUTPUT.mkdir(parents=True,exist_ok=True)
    test_only = os.environ.get('NAV_DEMO_TEST') == '1'
    ffmpeg = os.environ['NAV_FFMPEG']
    step = int(s.getBasicTimeStep())
    assert step == 40
    cameras = [s.getDevice(f'camera_{mode}') for mode in COLORS]
    for cam in cameras:
        cam.enable(step)
    robots = [s.getFromDef(f'ROBOT_{mode.upper()}') for mode in COLORS]
    children = s.getRoot().getField('children')
    archive_path = EXPERIMENT/'raw_logs.zip'
    manifest = json.loads((EXPERIMENT/'artifact_manifest.json').read_text())['files']
    actual_hash = hashlib.sha256(archive_path.read_bytes()).hexdigest()
    assert actual_hash == manifest['raw_logs.zip'], 'Raw archive checksum mismatch'
    with zipfile.ZipFile(archive_path) as archive:
        cases = {(f,seed): {m:load_case(archive,f,seed,m) for m in COLORS} for f,seed in CASES}
    for c in cases.values():
        assert c['reactive']['scenario'] == c['predictive']['scenario']
        assert c['reactive']['initial'] == c['predictive']['initial']
    output = OUTPUT/('preview.mp4' if test_only else 'pedestrian_navigation_demo.mp4')
    cmd = [ffmpeg,'-hide_banner','-loglevel','warning','-y','-f','rawvideo','-pixel_format','rgb24',
           '-video_size','1280x720','-framerate',str(FPS),'-i','pipe:0','-an','-c:v','libx264',
           '-preset','fast','-crf','20','-pix_fmt','yuv420p','-movflags','+faststart',str(output)]
    process = subprocess.Popen(cmd, stdin=subprocess.PIPE, stderr=(OUTPUT/'encoding.log').open('wb'))
    frame_count = 0
    def emit(im, duration=None):
        nonlocal frame_count
        for _ in range(round((duration or 1/FPS)*FPS)):
            process.stdin.write(im.tobytes())
            frame_count += 1
    chapters = []
    emit(card('Pedestrian-aware navigation',[
        'Reactive and predictive planning in the same Webots world.',
        'A 6 m journey, one pedestrian, identical limits and seeds.',
        'Recorded measured trajectories replayed in Webots at 1.25x.',
        'Live planning is verified separately; this video replays the experiment.']),7 if not test_only else 1)
    for family,seed in CASES:
        if test_only and family != 'oncoming':
            continue
        group = cases[(family,seed)]
        explanation = {
            'crossing':['The pedestrian crosses the walkway.', 'Both planners slow down and pass.'],
            'oncoming':['Post hoc illustration: seed 6008, selected for a close pass.',
                        'Earlier stopping does not guarantee a larger clearance.'],
            'stop_turn':['The pedestrian stops, waits two seconds, then turns.',
                         'Both robots reach the goal in this recorded case.']}[family]
        chapters.append(dict(family=family,seed=seed,start_s=frame_count/FPS))
        emit(card(NAMES[family],explanation,tag=f'PAIRED WEBOTS CASE  |  SEED {seed}'),3 if not test_only else .5)
        nodes=[]
        for i,mode in enumerate(COLORS):
            offset=-10+20*i
            name='PED_'+mode.upper()
            children.importMFNodeFromString(-1,cylinder(offset,0,name))
            nodes.append(s.getFromDef(name))
        duration=max(c['times'][-1] for c in group.values())
        count=round(duration/SPEED*FPS)+1
        if test_only:
            count=75
        for frame in range(count):
            t=frame/FPS*SPEED if not test_only else 7.5+frame/FPS*SPEED
            statuses=[]
            for i,(mode,c) in enumerate(group.items()):
                pose,peds,row,done=sample(c,t)
                offset=-10+20*i
                robots[i].getField('translation').setSFVec3f([pose[0]+offset,pose[1],c['initial']['position'][2]])
                robots[i].getField('rotation').setSFRotation([0,0,1,pose[2]])
                robots[i].resetPhysics()
                nodes[i].getField('translation').setSFVec3f([peds[0][0]+offset,peds[0][1],.45])
                statuses.append((mode,row,done,c))
            if s.step(step) == -1:
                raise RuntimeError('Replay interrupted')
            im=Image.new('RGB',(1280,720),'#14213a')
            d=ImageDraw.Draw(im)
            text(d,(30,18),f'{NAMES[family]}  |  seed {seed}  |  t = {min(t,duration):05.2f} s',30,bold=True)
            text(d,(30,63),'RECORDED WEBOTS TRAJECTORIES  |  1.25x playback  |  identical clock and camera',20,fill='#aabed9')
            for i,(mode,row,done,c) in enumerate(statuses):
                x=i*640
                text(d,(x+30,109),mode.upper(),27,fill=COLORS[mode],bold=True)
                view=Image.frombytes('RGBA',(640,400),bytes(cameras[i].getImage()),'raw','BGRA').convert('RGB')
                im.paste(view,(x,153))
                d=ImageDraw.Draw(im)
                gap=float(row['pedestrian_clearance_m'])
                text(d,(x+30,573),f"Speed {float(row['speed_m_s']):.2f} m/s   |   gap {gap:.3f} m",23,
                     fill='#ffb0a6' if gap<.2 else '#eaf1fc')
                state='GOAL REACHED' if done else row['planner_mode'].upper()
                text(d,(x+30,614),state,22,fill=COLORS[mode],bold=True)
            d.line((640,101,640,657), fill='#526884', width=2)
            text(d,(30,677),'Blue cylinder: scripted pedestrian. Green disk: goal. Red gap text: below 0.20 m.',19,fill='#aabed9')
            emit(im)
            if frame==min(count-1,round(9/SPEED*FPS)) or (test_only and frame==30):
                im.save(OUTPUT/f'{family}_preview.png')
            if frame % 250 == 0:
                print(f'RENDER {family} {frame}/{count}',flush=True)
        # Briefly keep each measured outcome visible without advancing its clock.
        emit(im,2 if not test_only else .5)
        for node in nodes:
            node.remove()
    if not test_only:
        emit(card('120 runs: the result',[
            '60/60 goal arrivals per planner; no recorded collisions or timeouts.',
            'Oncoming clearance below 0.20 m: reactive 2/20; predictive 3/20.',
            'Prediction gave no median travel-time improvement in these tests.',
            'Shared caution may explain the similarity; an ablation is still needed.',
            'Full data, source hashes and paired plots are saved with the project.']),10)
    process.stdin.close()
    if process.wait(timeout=90):
        raise RuntimeError('FFmpeg failed; inspect encoding.log')
    info=dict(kind='Webots rendering of recorded measured poses; no live replanning',
              playback_speed=SPEED,fps=FPS,frame_count=frame_count,duration_s=frame_count/FPS,
              resolution=[1280,720],chapters=chapters,archive_sha256=actual_hash,
              selection='6000 crossing and stop_turn chosen as first reserved seed; oncoming 6008 chosen post hoc for adverse illustration',
              terminal_policy='Hold finished trajectory at final measured pose until both runs end',
              interpolation='Linear positions and shortest-angle yaw between recorded 64 ms samples; metrics not recomputed from rendered frames',
              cases={f'{f}/{seed}':{m:dict(summary=c['summary'],hashes=c['hashes']) for m,c in g.items()} for (f,seed),g in cases.items()},
              video_sha256=hashlib.sha256(output.read_bytes()).hexdigest())
    (OUTPUT/('preview_manifest.json' if test_only else 'demo_manifest.json')).write_text(json.dumps(info,indent=2)+'\n')
    print('DEMO_COMPLETE '+str(output),flush=True)
    s.simulationQuit(0)


if __name__ == '__main__':
    supervisor=Supervisor()
    try:
        main(supervisor)
    except Exception:
        traceback.print_exc()
        supervisor.simulationQuit(1)
