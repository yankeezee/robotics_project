"""Rebuild aggregate tables from the local research archive. No media or external I/O.

Use Python 3.10+ and pass the private archive root as the optional first argument.
Output is restricted to this directory. Source files are read with a fixed allow-list.
Run chart.py separately with Pillow to redraw history.png from the released tables.
"""
from pathlib import Path
import csv
import hashlib
import io
import json
import math
from statistics import mean, median
import sys

OUT = Path(__file__).resolve().parent
BASE = Path(sys.argv[1]) if len(sys.argv) > 1 else OUT.parents[2]
PUB = 'publication_2026-12-02/'
UNO = 'platform-uno/field/'
PI = 'pi-study/'
D = PI + 'dec16/'
HALL = PI + 'vision/results/hall-01/'
sources, outcomes, tracker, timing, pixel, masking = [], [], [], [], [], []


def source(id_, path):
    raw = (BASE / path).read_bytes()
    text = raw.decode('utf-8-sig')
    if path.endswith('.csv'):
        data = list(csv.DictReader(io.StringIO(text)))
    elif path.endswith('.jsonl'):
        data = [json.loads(s) for s in text.splitlines() if s]
    elif path.endswith('.json'):
        data = json.loads(text)
    else:
        data = text
    sources.append(dict(id=id_, archive_relative_path=path, bytes=len(raw),
                        rows=len(data) if isinstance(data, list) else '',
                        sha256=hashlib.sha256(raw).hexdigest()))
    return data


def write(name, rows):
    fields = list(dict.fromkeys(k for row in rows for k in row))
    with (OUT / (name + '.csv')).open('w', encoding='utf-8', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields, lineterminator='\n')
        writer.writeheader()
        for row in rows:
            writer.writerow({k: round(v, 5) if isinstance(v, float) else v for k, v in row.items()})


def groups(rows, *keys):
    cells = {}
    for r in rows:
        k = tuple(r[key] for key in keys)
        cells.setdefault(k, []).append(r)
    yield from sorted(cells.items())


def total(rs, key):
    return sum(int(r[key]) for r in rs)


def avg(rs, key, scale=1):
    return mean(float(r[key]) for r in rs) * scale if rs and all(r[key] != '' for r in rs) else None


def cell(src, block, policy, n, goals, overlap=None, gap=None, **extra):
    outcomes.append(dict(source=src, block=block, policy=policy, n=n, goals=goals,
                         geometry_overlap=overlap, mean_min_gap_cm=gap, **extra))


def historic(src, rows, group, policy, gap, outcome='outcome'):
    for (b, p), g in groups(rows, group, policy):
        ok = [r for r in g if r[outcome] == 'success']
        t = sum(r[outcome] == 'timeout' for r in g)
        c = sum(r[outcome] in ('collision', 'pedestrian_collision') for r in g)
        assert len(ok) + t + c == len(g), (src, g[0])
        cell(src, b, p, len(g), len(ok), c, avg(g, gap, 100), timeout=t)


def quantile(xs, q):
    v = sorted(xs)
    x = q * (len(v) - 1)
    lo = int(x)
    return v[lo] + (x - lo) * (v[math.ceil(x)] - v[lo])


def measured(id_, component, samples, budget):
    timing.append(dict(source=id_, component=component, n=len(samples), p50_ms=median(samples),
                       p95_ms=quantile(samples, .95), budget_ms=budget,
                       over_budget=sum(x > budget for x in samples)))


source('P', 'output/project_proposal/Pedestrian_Aware_Robot_Navigation.tex')
source('L0', PUB + 'README.md')
source('L0a', PUB + 'paper/main.tex')
s = source('L1', PUB + 'study_reference/fixed-speed/reveal_main_results.csv')
historic('L1', s, 'reveal_condition', 'planner', 'min_pedestrian_clearance_m')
s = source('L2', PUB + 'study/analysis/episodes.csv')
for r in s:
    r['block'] = r['family'] + '-' + r['visibility']
    r['mode'] = ('forecast' if r['forecast'] == 'True' else 'reactive') + (
        '-slow' if r['slowing'] == 'True' else '')
historic('L2', s, 'block', 'mode', 'min_pedestrian_clearance_m')
s = source('L3', PUB + 'yielding/results/pairs.csv')
for policy in ('baseline', 'yielding'):
    for r in s:
        r['mode'] = policy
    historic('L3', s, 'phase', 'mode', policy + '_clearance_m', policy + '_outcome')
s = source('L4', PUB + 'passing/results/trials.csv')
for r in s:
    r['mode'] = 'adaptive'
historic('L4', s, 'phase', 'mode', 'clearance_m')
for code, sub in [('L5', 'results'), ('L6', 'ungrouped-results')]:
    s = source(code, PUB + 'passing/behavior_stress/' + sub + '/trials.csv')
    historic(code, s, 'profile', 'adaptive', 'minimum_clearance_m')
s = source('L7', PUB + 'passing/conflict_results/trials.csv')
for r in s:
    r['encounter'] = 'away' if r['profile'] == 'moving-away' else 'approach'
historic('L7', s, 'encounter', 'mode', 'clearance_m')
s = source('L8', PUB + 'passing/trajectory_results/trials.csv')
for r in s:
    r['set'] = 'speed-check' if r['mode'] == 'visibility-guard' else 'seven-scenes'
historic('L8', s, 'set', 'mode', 'minimum_clearance_m')
s = source('L9', PUB + 'passing/hunav_reveal_results/trials.csv')
source('L9r', PUB + 'passing/hunav_reveal_results/README.md')
historic('L9', s, 'hold_s', 'arm', 'minimum_gap_m')
s = source('L10', PUB + 'passing/reveal_passing_results/trials.csv')
source('L10r', PUB + 'passing/reveal_passing_results/README.md')
for r in s:
    r['arm'] = 'trajectory'
historic('L10', s, 'reveal_condition', 'arm', 'minimum_gap_m')

for phase, name in [('F', 'fusion-study'), ('D', 'moving-hunav'), ('K', 'kalman-hunav'),
                    ('S', 'speed-hunav'), ('H', 'hybrid-hunav'), ('M', 'mono')]:
    source(phase + 'r', 'output/' + name + '/REPORT.md')
    source(phase + 'p', 'output/' + name + '/protocol.md')
    source(phase + 'f', 'output/' + name + '/frozen.json')
f = 'output/fusion-study/'
s = source('F0', f + 'historical/drives.csv')
source('F0a', f + 'historical/paper-comparison.csv')
for (b, p), g in groups(s, 'scene', 'mode'):
    cell('F0', b, p, len(g), sum(r['result'] == 'succeeded' for r in g),
         timeout=sum(r['result'] == 'timeout' for r in g))
s = source('F1', f + 'results/controls.csv')
for r in s:
    r['kind'] += '-' + r['mode']
for (b, p), g in groups(s, 'scene', 'kind'):
    cell('F1', b, p, len(g), total(g, 'goal'))
source('F2', f + 'results/replay-overall.csv')
s = source('F3', f + 'results/drives.csv')
ex = source('F4', f + 'results/support-drives.csv')
key = lambda r: (r['scene'], r['target_x'], r['seed'], r['mode'])
lookup = {key(r): r for r in s}
assert len(lookup) == 160
assert all(lookup[key(r)]['min_gap_m'] == r['min_gap_m'] for r in ex if r['mode'] != 'support')
for src, g0 in [('F3', s), ('F4', [r for r in ex if r['mode'] == 'support'])]:
    for (b, p), g in groups(g0, 'scene', 'mode'):
        cell(src, b, p, len(g), total(g, 'clean'),
             sum(float(r['min_gap_m']) < 0 for r in g), avg(g, 'min_gap_m', 100),
             timeout=sum(r['result'] == 'timeout' for r in g),
             abort=sum(r['result'] == 'nav2_aborted' for r in g),
             marked_at_pass=total(g, 'mark_at_closest'))


def assess(src, rows):
    for (b, p), g in groups(rows, 'block', 'mode'):
        tracker.append(dict(source=src, block=b, method=p, n=len(g),
                            correct_at_pass=total(g, 'correct_at_pass'),
                            stale_any=sum(float(r['stale_s']) > 0 for r in g) if 'stale_s' in g[0] else None,
                            stale_at_least_1s=sum(float(r['stale_s']) >= 1 for r in g) if 'stale_s' in g[0] else None,
                            mean_correct_fraction=avg(g, 'correct_fraction') if 'correct_fraction' in g[0] else None))


for code, name, prefix in [('D1', 'moving', ''), ('K1', 'kalman', ''), ('S1', 'speed', ''),
                           ('S2', 'speed', 'sync_'), ('H1', 'hybrid', ''),
                           ('H2', 'hybrid', 'timed_'), ('H3', 'hybrid', 'diagonal_')]:
    s = source(code, 'output/' + name + '-hunav/results/' + prefix + 'drives.csv')
    if code in ('D1', 'K1'):
        assess(code, s)
    for (b, p), g in groups(s, 'block', 'mode'):
        goal = [r for r in g if r['result'] == 'succeeded']
        abort = sum(r['result'] == 'nav2_aborted' for r in g)
        timeout = sum(r['result'] == 'timeout' for r in g)
        assert len(goal) + timeout + abort == len(g)
        extra = {}
        if code.startswith('H'):
            extra = dict(person_contact=total(g, 'person_contact'), box_contact=total(g, 'box_contact'),
                         extra_steer=sum(float(r['steer_s']) > 0 for r in g),
                         mean_min_wall_cm=avg(g, 'wall_m', 100))
        cell(code, b, p, len(g), len(goal), sum(float(r['gap_m']) < 0 for r in g),
             avg(g, 'gap_m', 100), reused=sum(r.get('origin') == 'previous' for r in g),
             abort=abort, timeout=timeout, mean_arrival_s=avg(goal, 'time_s'), **extra)
for code, fn in [('K2', 'replay'), ('K3', 'sensitivity'), ('K4', 'stationary')]:
    rs = source(code, 'output/kalman-hunav/results/' + fn + '.csv')
    for r in rs:
        r.setdefault('block', 'stationary')
    assess(code, rs)

mono = 'output/mono/results/'
s = source('M1', mono + 'drives.csv')
source('M2', mono + 'visibility.csv')
for (b, p), g in groups(s, 'block', 'method'):
    cell('M1', b, p, len(g), total(g, 'goal'), sum(float(r['min_gap_m']) < 0 for r in g),
         avg(g, 'min_gap_m', 100), timeout=sum(r['result'] == 'timeout' for r in g),
         person_contact=total(g, 'contact'), clean=total(g, 'clean_goal'),
         marked_at_pass=total(g, 'track_at_min'), mean_arrival_s=avg([r for r in g if int(r['goal'])], 'time_s'))
for src, rows in [('M3', source('M3', mono + 'benchmark.json')['measurements']),
                  ('M4', [source('M4', mono + 'rgb4.json')])]:
    for r in rows:
        x = r['active'] or r['all']
        timing.append(dict(source=src, component=r['component'], n=x['n'], p50_ms=x['median_ms'],
                           p95_ms=x['p95_ms'], budget_ms=128, over_budget=x['above128']))
x = source('M5', mono + 'camera-check.json')['total']
timing.append(dict(source='M5', component='IMX708-decode-and-detect', n=x['n'], p50_ms=x['median_ms'],
                   p95_ms=x['p95_ms'], budget_ms=128, over_budget=x['over128']))

source('Ur', 'Team19-results-2026-12-15.md')
source('U9', UNO + 'replay-pi-02.txt')
source('U10', UNO + 'research/odometry.json')
for id_, fn in [('U1', 'turns'), ('U2', 'timing'), ('U3', 'camera-summary'), ('U4', 'cpu'),
                ('U5', 'model-summary'), ('U6', 'simulations'), ('U7', 'static-summary')]:
    rows = source(id_, UNO + 'research/' + fn + '.csv')
    if id_ in ('U1', 'U2'):
        for (p,), g in groups(rows, 'method'):
            key = 'decision_ms' if id_ == 'U1' else 'first_to_send_ms'
            timing.append(dict(source=id_, component=p + '-' + key, n=len(g),
                               p50_ms=median(float(r[key]) for r in g)))
    if id_ == 'U4':
        for r in rows:
            timing.append(dict(source=id_, component=r['mode'], n=r['n'],
                               p50_ms=float(r['median']), p95_ms=float(r['p95'])))
    if id_ == 'U5':
        for (b, p), g in groups(rows, 'view', 'method'):
            cell(id_, b, p, total(g, 'n'), total(g, 'arrived'), total(g, 'overlap'),
                 avg(g, 'mean_min_gap_cm'), clean=total(g, 'clean'))
    if id_ == 'U7':
        for (b, p), g in groups(rows, 'group', 'policy'):
            assert total(g, 'clean') == 0
            cell(id_, b, p, total(g, 'n'), 0, 0, clean=0)
for i, r in enumerate(source('U8', UNO + 'camera-summary.jsonl')):
    timing.append(dict(source='U8', component=f'person-result-age-{i+1}', n=r['frames'],
                       p50_ms=r['age_ms'][0], p95_ms=r['age_ms'][1]))

source('Br', PI + 'hil/README.md')
for code, sub in [('B1', 'local'), ('B2', 'stress'), ('B3', 'remote')]:
    rows = source(code, PI + 'hil/' + sub + '/trials.csv')
    for r in rows:
        r['arm'] = r['policy'] + ('-reset' if float(r['memory_s']) == 0 else '-predict')
        r['set'] = r['family'] + '-' + r['sensor']
    for (b, p), g in groups(rows, 'set', 'arm'):
        cell(code, b, p, len(g), total(g, 'arrived'), total(g, 'overlap'), avg(g, 'min_gap_m', 100),
             clean=total(g, 'clean'), solver_fail_steps=total(g, 'solver_fails'))
measured('B4', 'round-trip', [float(r['rtt_ms']) for r in source('B4', PI + 'hil/remote/steps.csv')], 200)
rows = source('B5', D + 'hil/comparison/outcomes.csv')
for (b, p), g in groups(rows, 'bound', 'loss'):
    cell('B5', 'bound-' + b, p, len(g), total(g, 'arrived'), total(g, 'overlap'), avg(g, 'min_gap_m', 100),
         clean=total(g, 'clean'), solver_fail_steps=total(g, 'solver_fails'), locked=total(g, 'locked'))

source('Wr', PI + 'README.md')
rows = source('W1', PI + 'webots/runs/primary/runs.csv')
for r in rows:
    r['arm'] = r['mode'] + ('-anchor' if r['memory'] == 'True' else '-visible')
for (p,), g in groups(rows, 'arm'):
    cell('W1', 'cylinder', p, len(g), sum(r['reason'] == 'controller_done' for r in g),
         sum(float(r['min_gap_m']) < 0 for r in g), avg(g, 'min_gap_m', 100),
         clean=total(g, 'clean'), timeout=sum(r['reason'] == 'timeout' for r in g),
         lost=sum(r['reason'] == 'lost' for r in g))
for r in source('W2', PI + 'webots/runs/primary/methods.csv'):
    timing.append(dict(source='W2', component=r['name'] + '-loop', n=r['frames'],
                       p50_ms=float(r['p50_loop_ms']), p95_ms=float(r['p95_loop_ms']),
                       budget_ms=192, over_budget=int(r['over_192ms'])))
source('Ar', D + 'README.md')
source('Ap', D + 'webots/controllers/drive/drive.py')
source('Ac', D + 'webots/vision_control.py')
for code, sub in [('A1', 'moving1'), ('A2', 'unloaded1')]:
    rows = source(code, D + sub + '-runs.csv')
    for (b, pace, p), g in groups(rows, 'scene', 'pace', 'mode'):
        cell(code, b + '-' + pace, p, len(g), sum(r['goal'] == 'True' for r in g),
             sum(float(r['gap']) <= 0 for r in g), avg(g, 'gap', 100),
             timeout=sum(float(r['gap']) > 0 and r['goal'] != 'True' for r in g))
    live = [r for r in rows if r['pace'] == 'live']
    for i, r in enumerate(live):
        logs = source(code + '-' + str(i+1), D + 'webots/runs/' + sub + '/' + r['key'] + '/responses.jsonl')
        m = [x for x in logs if x['mask']]
        q = [x for x in m if x['status'] == 'plan' and not x['late']]
        r.update(sent=len(m), applied=len(q), accepted=int(bool(q)),
                 old=sum(x['track']['age'] + .032*x['lag_steps'] > .40001 for x in q))
    for (b,), g in groups(live, 'mode'):
        masking.append(dict(source=code, method=b, drives=len(g), scheduled_mask=2 * len(g),
                            sent_mask=total(g, 'sent'), on_time_masked_plan=total(g, 'applied'),
                            drives_with_plan=total(g, 'accepted'), older_than_400ms=total(g, 'old'),
                            skipped_all_slots=total(g, 'skipped')))
    assert not any(all(r['accepted'] for r in g) for k, g in groups(live, 'scene', 'seed'))
for r in source('A3', D + 'latency.csv'):
    for part in ('onboard', 'roundtrip'):
        timing.append(dict(source='A3', component='-'.join([r['series'], r['pace'], r['phase'], part]),
                           n=r['n'], p50_ms=r[part + '_p50'], p95_ms=r[part + '_p95'],
                           budget_ms=192, over_budget=r['pi_over192' if part == 'onboard' else 'over192']))
for (n,), g in groups(source('A4', D + 'benchmark.jsonl')[1:], 'threads'):
    measured('A4', f'jpeg-yolo-{n}-threads', [r['e2e_ms'] for r in g], 192)
projection = []
for code, name in [('A5', 'fresh-summary'), ('A6', 'archive-summary')]:
    for r in source(code, D + name + '.csv'):
        projection.append(dict(source=code, **r))
source('A7', D + 'projection.py')
source('A8', D + 'replay-match.csv')

source('V0', HALL + 'summary.json')
sensitivity = source('V1', HALL + 'episode_sensitivity.json')
for r, e in zip(source('V2', HALL + 'isolated_summary.csv'), sensitivity):
    assert float(r['horizon_s']) == e['horizon']
    pixel.append(dict(source='V2+V1', sample='isolated-15min', resolution='640x480',
                      statistic='pooled median', h_s=r['horizon_s'], eligible=r['eligible'],
                      pairs=r['paired'], paths=r['episodes'], hold_px=float(r['median_hold_px']),
                      cv_px=float(r['median_cv_px']), better_paths=e['better']))
source('V3', D + 'field_score.py')
source('V4', D + 'late_check.py')
assert sum(int(r['frames']) for r in source('V5', D + 'segments.csv')) == 17999
source('V6', D + 'episodes.csv')
source('V7', D + 'drift.csv')
audit = source('V8', D + 'audit.csv')
assert total(audit, 'matched_box') == 176 and total(audit, 'confirmed') == 150
refs = source('V9', D + 'reference.json')['series']
points = {(r['name'], r['start'] + i*3) for r in refs for i, xy in enumerate(r['xy']) if xy}
assert len(points) == len(audit)
errors = source('V10', D + 'manual-errors.csv')
for r in errors:
    for m in ['hold', 'cv']:
        dt = float(r['dt']) if m == 'cv' else 0
        norm = math.hypot(*(float(r[k]) + dt*float(r['v' + k]) - float(r['target_' + k]) for k in 'xy'))
        assert abs(norm - float(r[m])) < 1e-6
origin = lambda r: (r['name'], int(r['frame']))
common = set.intersection(*[{origin(r) for r in g} for _, g in groups(errors, 'h')])
assert len(common) == 63
for code, name, rows, keyname in [
    ('V10', 'visible-reference', errors, 'name'),
    ('V10', 'common-origins', [r for r in errors if origin(r) in common], 'name'),
    ('V11', 'supplement', source('V11', D + 'later.csv'), 'k'),
    ('V12', 'same-detector', source('V12', D + 'detector-errors.csv'), 'name')]:
    for (h,), g in groups(rows, 'h'):
        means = [(avg(v, 'hold'), avg(v, 'cv')) for _, v in groups(g, keyname)]
        extra = {}
        if code == 'V10':
            steps = round(float(h)*5)
            if name == 'visible-reference':
                extra['eligible'] = sum((nm, i+3*steps) in points for nm, i in points)
            extra['unlabelled_interior'] = sum(any((nm,i+3*j) not in points for j in range(1,steps))
                                               for nm,i in map(origin, g))
        pixel.append(dict(source=code, sample=name, resolution='320x180', statistic='mean of path means',
                          h_s=h, pairs=len(g), paths=len(means), hold_px=mean(x for x,y in means),
                          cv_px=mean(y for x,y in means), better_paths=sum(x > y for x,y in means), **extra))
source('V13', D + 'centre.csv')
source('V14', D + 'pixel-paths.csv')
assert len(sources) == len(set(r['id'] for r in sources))
for name, data in [('outcomes', outcomes), ('tracking', tracker), ('timing', timing),
                   ('forecast', pixel), ('masking', masking), ('projection', projection),
                   ('sources', sources)]:
    write(name, data)
    print(f'{name}.csv: {len(data)} rows')
