"""Export the reproducible comparison video in Webots (requires Pillow and FFmpeg)."""
import argparse
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parent
REPO = ROOT.parent
sys.path.insert(0,str(REPO/'pedestrian_navigation'))
from run import find_webots


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ffmpeg',default=shutil.which('ffmpeg'))
    parser.add_argument('--webots')
    parser.add_argument('--output',type=Path,default=REPO/'deliverables/video')
    parser.add_argument('--preview',action='store_true')
    args=parser.parse_args()
    if not args.ffmpeg or not Path(args.ffmpeg).is_file():
        parser.error('Provide --ffmpeg with a working FFmpeg executable (imageio-ffmpeg also supplies one).')
    args.output.mkdir(parents=True,exist_ok=True)
    env=os.environ.copy()
    env.update(NAV_DEMO_OUTPUT=str(args.output.resolve()),NAV_FFMPEG=str(Path(args.ffmpeg).resolve()),
               NAV_DEMO_TEST='1' if args.preview else '0')
    env['PATH']=str(Path(sys.executable).parent)+os.pathsep+env.get('PATH','')
    cmd=[find_webots(args.webots),'--batch','--mode=fast','--minimize','--no-rendering',
         '--stdout','--stderr','--port=12491',str(ROOT/'worlds/comparison.wbt')]
    with (args.output/'render.log').open('w',encoding='utf-8') as log:
        process=subprocess.Popen(cmd,env=env,cwd=ROOT,stdout=log,stderr=subprocess.STDOUT)
        try:
            status=process.wait(timeout=1800)
        except (KeyboardInterrupt,subprocess.TimeoutExpired):
            if os.name=='nt':
                subprocess.run(['taskkill','/PID',str(process.pid),'/T','/F'],capture_output=True)
            else:
                process.terminate()
            raise
    print((args.output/'render.log').read_text(encoding='utf-8',errors='replace'))
    if status:
        return status
    manifest=args.output/('preview_manifest.json' if args.preview else 'demo_manifest.json')
    if not manifest.exists():
        raise RuntimeError('Webots ended without completing the video')
    print(json.loads(manifest.read_text())['duration_s'],'seconds')
    return 0


if __name__=='__main__':
    raise SystemExit(main())
