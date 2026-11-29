"""Decode-check the final video and extract reproducible encounter stills."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ffmpeg',required=True)
    parser.add_argument('--video-dir',type=Path,default=Path(__file__).resolve().parents[1]/'deliverables/video')
    args=parser.parse_args()
    root=args.video_dir
    video=root/'pedestrian_navigation_demo.mp4'
    manifest=json.loads((root/'demo_manifest.json').read_text())
    digest=hashlib.sha256(video.read_bytes()).hexdigest()
    if digest != manifest['video_sha256']:
        raise ValueError('Video hash differs from the replay manifest')
    process=subprocess.run([args.ffmpeg,'-v','error','-i',str(video),'-progress','pipe:1',
                            '-nostats','-f','null','-'],capture_output=True,text=True,check=True)
    values={}
    for line in process.stdout.splitlines():
        if '=' in line:
            key,value=line.split('=',1)
            values[key]=value
    if int(values['frame']) != manifest['frame_count']:
        raise ValueError('Decoded frame count differs from the replay manifest')
    if process.stderr.strip():
        raise RuntimeError('Video decoder reported errors: '+process.stderr)
    stills=[]
    for chapter,t in zip(manifest['chapters'],(15.0,8.7,16.0)):
        # Each chapter has a three-second title card before the replay.
        video_time=chapter['start_s']+3+t/manifest['playback_speed']
        path=root/(chapter['family']+'_encounter.png')
        subprocess.run([args.ffmpeg,'-v','error','-y','-ss',str(video_time),'-i',str(video),
                        '-frames:v','1',str(path)],check=True)
        stills.append(dict(file=path.name,video_time_s=video_time,scenario_time_s=t))
    verification=dict(decoded_frames=int(values['frame']),expected_frames=manifest['frame_count'],
                      duration_s=manifest['duration_s'],video_sha256=digest,
                      complete_decode=True,decoder_stderr=process.stderr,stills=stills)
    (root/'video_verification.json').write_text(json.dumps(verification,indent=2)+'\n')
    print(json.dumps(verification,indent=2))


if __name__=='__main__':
    main()
