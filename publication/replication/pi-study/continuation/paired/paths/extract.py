"""Extract ten unmodified local HuNavSim tracks. No simulator, network or camera."""
from pathlib import Path
import argparse
import csv
import hashlib
import itertools
import json
import math
import zipfile

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[3]
SOURCE = REPO / 'output/mono'
ARCHIVE = REPO / 'output/Team19-Mono-HuNavSim.zip'
OLD = REPO / 'pi-study/dec16/webots'
NEW = ('cross514', 'diagonal711', 'diagonal712', 'diagonal713', 'diagonal714',
       'oncoming513', 'oncoming514', 'oncoming515', 'oncoming516', 'oncoming517')
PREVIOUS = ('cross511', 'cross512', 'oncoming511', 'oncoming512')
REASONS = {'cross513': 'previous numerical HIL', 'pilot913': 'engineering pilot',
           'oncoming518': 'original duration exceeds 20.16 s'}
STEP = .032


def sha(b):
    return hashlib.sha256(b).hexdigest()


def check(ok, label):
    if not ok:
        raise ValueError(label)


def write_table(name, rows):
    with (HERE/name).open('w', encoding='utf-8', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def main(backup=None):
    expected = {name: h for h, name in (s.split(None, 1) for s in
                (SOURCE/'SHA256SUMS').read_text(encoding='utf-8-sig').splitlines() if s.strip())}
    tracks = {}
    audit = []
    with zipfile.ZipFile(ARCHIVE) as ar:
        for path in sorted((SOURCE/'runs').glob('*/*/nav2/*/trace.jsonl')):
            relative = path.relative_to(SOURCE)
            _, family, width, _, seed, _ = relative.parts
            name = family + seed
            key = relative.as_posix()
            check(name not in tracks, name)
            raw = path.read_bytes()
            check(sha(raw) == expected[key], 'Source manifest mismatch '+key)
            check(ar.read('mono-hunav-webots-study/'+key) == raw, 'ZIP mismatch '+key)
            if backup is not None:
                check((backup/relative).read_bytes() == raw, 'Workspace mismatch '+key)
            records = [json.loads(line) for line in raw.splitlines()]
            points = [r['person'] for r in records]
            check(all(abs(r['t']-i*STEP) < 1e-8 for i, r in enumerate(records)), 'Time grid '+key)
            check(all(len(z) == 2 and all(math.isfinite(v) for v in z) for z in points), 'Points '+key)
            tracks[name] = points
            if name in PREVIOUS:
                check(json.loads((OLD/(name+'.json')).read_text()) == points, 'Original replay '+name)
            reason = 'selected' if name in NEW else 'earlier Pi replay' if name in PREVIOUS else REASONS[name]
            audit.append(dict(name=name, disposition=reason, source='output/mono/'+key,
                              sha256=sha(raw), zip_match=True,
                              workspace_match=True if backup is not None else 'not checked',
                              n=len(points), last_s=round((len(points)-1)*STEP, 3)))
    check(set(tracks) == set(NEW+PREVIOUS) | set(REASONS), 'Unexpected source inventory')
    check(len({tuple(map(tuple, p)) for p in tracks.values()}) == len(tracks), 'Duplicated source path')
    pairs = []
    for a,b in itertools.combinations(NEW+PREVIOUS, 2):
        if a not in NEW and b not in NEW:
            continue
        pa,pb = tracks[a],tracks[b]
        ds = [math.dist(x,y) for x,y in zip(pa,pb)]
        check(ds[12] > 0 and max(ds[:32]) > .01, 'Near-duplicate prefix '+a+' '+b)
        pairs.append(dict(a=a,b=b,same_start=ds[0]==0,
                          first_distinct_s=round(STEP*next(i for i,d in enumerate(ds) if d>0), 3),
                          first_over_1cm_s=round(STEP*next(i for i,d in enumerate(ds) if d>.01), 3),
                          d_0992_m=round(ds[31], 7),d_1984_m=round(ds[62], 7),
                          shared_horizon_s=round(STEP*(len(ds)-1),3),
                          max_distance_m=round(max(ds), 7)))
    manifest = []
    for name in NEW:
        row = next(r for r in audit if r['name']==name)
        points = tracks[name]
        p = REPO/row['source']
        cfg = json.loads(p.with_name('result.json').read_text())['hunav']
        check(cfg['dt_ms']==32 and cfg['start']==points[0], 'Source setup '+name)
        check(row['last_s'] < 20.16 and max(abs(y) for x,y in points) + .30 < 2.1, 'Bounds '+name)
        payload = json.dumps(points,allow_nan=False,separators=(',',':')).encode('ascii')
        (HERE/(name+'.json')).write_bytes(payload)
        check(json.loads(payload)==points, 'Extraction mismatch '+name)
        manifest.append(dict(name=name,scene=name[:-3],seed=int(name[-3:]),
            source=row['source'],source_sha256=row['sha256'],json_sha256=sha(payload),
            width_m=4.2 if p.parts[-4]=='open' else 2.4, dt_s=STEP,
            n=len(points),last_s=row['last_s'],hold_to_20160_ms_s=round(20.16-row['last_s'],3),
            delay_s=cfg['delay_s'],nominal_speed_m_s=cfg['speed_m_s'],
            source_radius_m=cfg['agent_radius_m'],x0=points[0][0],y0=points[0][1],
            end_x=points[-1][0],end_y=points[-1][1],
            max_speed_m_s=round(max(math.dist(a,b) for a,b in zip(points,points[1:]))/STEP,6)))
    write_table('manifest.csv',manifest)
    write_table('inventory.csv',audit)
    write_table('pairwise.csv',pairs)
    print(len(manifest),'selected from',len(audit),'sources,',len(pairs),'pairs checked')


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--backup',type=Path,help='Optional local mono-hunav-webots-study checkout')
    main(parser.parse_args().backup)
