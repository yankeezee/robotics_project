"""Independent, read-only audit of paired live-board delay replay.

No Webots, controller, transport, or ONNX model is executed. The verifier checks
the frozen design, every committed row and its corresponding physics log. Run
'python -B audit.py' after completion, or use '--partial' for a prefix snapshot.
The last stdout line is a machine-readable JSON summary. Fails closed on errors.
"""
from pathlib import Path
from collections import Counter, defaultdict
from itertools import combinations
import argparse, gzip, hashlib, json, math, sys

try:
    import numpy as np
    import cv2
except ImportError:
    cv2 = None

BASE = Path(__file__).resolve().parent
PROJECT = BASE.parent
REPO = PROJECT.parents[1]
sys.path.insert(0,str(PROJECT))
from public_archive import source_matches, model_digest
OUT = BASE / 'results'
LOCK = '1705eed44ce49db866004ec5b063edefb53fff985485a5f440b9e0a3c907a283'
DT = .032
TICKS = 630
MAX_AGE = .400001
MODES = {'strict', 'adaptive', 'original'}
STATE = 'setup'


class AuditError(ValueError):
    pass


def check(ok, message):
    if not ok:
        raise AuditError(f'{STATE}: {message}')


def near(a, b, label):
    if isinstance(b, (list, tuple)):
        check(isinstance(a, (list, tuple)) and len(a) == len(b), f'{label} shape')
        for i, (x, y) in enumerate(zip(a, b)):
            near(x, y, f'{label}[{i}]')
    elif type(b) is float:
        check(type(a) in (float, int) and abs(a - b) <= 1e-8, f'{label}: got {a}, expected {b}')
    else:
        check(type(a) is type(b) and a == b, f'{label}: got {a}, expected {b}')


def reject_bad_float(x):
    raise AuditError(f'{STATE}: non-finite numeric token {x}')


def finite_float(s):
    v = float(s)
    return v if math.isfinite(v) else reject_bad_float(s)


def parse(s):
    return json.loads(s, parse_constant=reject_bad_float, parse_float=finite_float)


def digest(blob):
    return hashlib.sha256(blob).hexdigest()


def fields(row, expected):
    for k, v in expected.items():
        check(k in row, f'missing {k}')
        near(row[k], v, k)


def path_for(name):
    if name in ('empty', 'prop'):
        return [[-5., 4.]] * (TICKS + 1)
    if name == 'leave_prop':
        return [[1.98, min(1.7, -.31 + .53 * max(0., j * DT - .5))] for j in range(TICKS + 1)]
    if name in ('side_left', 'side_right'):
        return [[1.35, .95 if name == 'side_left' else -.95]] * (TICKS + 1)
    folder = PROJECT.parent / 'dec16/webots' if name in (
        'cross511', 'cross512', 'oncoming511', 'oncoming512') else BASE / 'paths'
    pts = parse((folder / f'{name}.json').read_text())
    return (pts + [pts[-1]] * TICKS)[:TICKS + 1]


def frozen():
    cfg = parse((OUT / 'design.json').read_text())
    canonical = json.dumps(cfg, sort_keys=True, separators=(',', ':')).encode()
    check(digest(canonical) == LOCK, 'design lock changed')
    for f, h in cfg['hashes'].items():
        check(source_matches(f, h), f'source changed {f}')
    files = {'board.py': PROJECT / 'board.py', 'edge_board.py': PROJECT / 'edge/board.py',
             'policy.py': PROJECT / 'policy.py', 'service.py': BASE / 'service.py',
             'adaptive.py': BASE / 'adaptive.py', 'yolo.py': REPO / 'output/mono/pi/yolo.py'}
    info = dict(node='robotpi', machine='aarch64',
                files={k: digest(v.read_bytes()) for k, v in files.items()},
                model=model_digest())
    schedules = parse((BASE / 'schedules/schedules.json').read_text())
    check(len(schedules) == 10, 'unexpected schedule count')
    for key, delays in schedules.items():
        check(len(delays) == 105 and all(type(z) is int and z >= 1 for z in delays),
              f'invalid delays for {key}')
    design = cfg['conditions']
    check(len(design) == len({x['key'] for x in design}) == 125, 'expected 125 distinct trials')
    paths = {q['scene']: None for q in design}
    for name in paths:
        pts = path_for(name)
        check(digest(json.dumps(pts).encode()) == cfg['path_hashes'][name], 'path changed ' + name)
        paths[name] = pts
    blocks = defaultdict(set)
    for c in design:
        check(c['block'] == f"{c['scene']}-p{int(c['predictive'])}-{c['schedule']}", 'invalid block')
        check(c['key'] == f"{c['block']}-{c['mode']}", 'invalid key')
        check(c['schedule'] in schedules, 'unknown schedule')
        blocks[c['block']].add(c['mode'])
    check(len(blocks) == 37, '37 matched blocks required')
    check(Counter(tuple(sorted(m)) for m in blocks.values()) ==
          Counter({tuple(sorted(MODES)): 23, tuple(sorted(MODES | {'age'})): 14}), 'block composition')
    return design, blocks, paths, info, schedules


def clock(delays, length):
    """Independent arithmetic scheduler. Precompute delivery using request indexes only."""
    t = 0
    events = []
    for lag in delays:
        if t >= length:
            break
        arrival = t + lag
        events.append((t, lag, arrival, lag > 6))
        t = 6 * ((arrival + 5) // 6)
    return events


def rect_disk(q, centre, radius=.30):
    x, y, a = q
    dx = centre[0] - x
    dy = centre[1] - y
    u = dx * math.cos(a) + dy * math.sin(a)
    w = dy * math.cos(a) - dx * math.sin(a)
    return math.hypot(max(abs(u) - .24, 0), max(abs(w) - .21, 0)) - radius


def check_cmd(z):
    check(len(z) == 2, 'command arity')
    v, w = z
    check(0 <= v <= .340001 and abs(w) <= 1.12001 and v + .19 * abs(w) <= .60001,
          'wheel or command bounds exceeded')


def nonzero(cmd):
    return max(map(abs, cmd)) > 1e-6


class Cache:
    """IDs reset to 1 only at a trial handshake opening another worker session."""
    def __init__(self, identity):
        self.identity = identity
        self.last = 0
        self.seen = {}
        self.jpg = {}
        self.rgb = set()
        self.sessions = []
        self.aspect = Counter()
        if cv2 is not None:
            cv2.setNumThreads(1)
            y, x = np.ogrid[152:229, 35:285]
            self.roi = np.abs(x - 160) <= (.39 / .36) * (y - 120)

    def start(self, reply, case):
        fields(reply, self.identity)
        check(reply['pi_ms'] >= 0, 'bad board time')
        if reply['id'] == 1:
            self.seen = {}
            self.last = 0
            self.sessions.append(case['key'])
        near(reply['id'], self.last + 1, 'handshake id')
        self.last += 1

    def frame(self, r):
        near(r['id'], self.last + 1, 'Pi call id')
        self.last += 1
        # Adaptive returns only total Pi process time. Other workers expose a vision sub-timer.
        check(r['wall_ms'] >= 0 and r['pi_ms'] >= r.get('vision_ms', 0.) >= 0, 'bad timers')
        jpeg, rgb = r['jpeg'], r['rgb_sha256']
        for d in (jpeg, rgb):
            check(len(d) == 64 and all(c in '0123456789abcdef' for c in d), 'malformed digest')
        if jpeg not in self.jpg:
            data = (OUT / 'images' / f'{jpeg}.jpg').read_bytes()
            check(digest(data) == jpeg, 'JPEG SHA-256 mismatch')
            if cv2 is not None:
                im = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
                check(im is not None and im.shape == (240, 320, 3), 'JPEG decode')
                check(digest(im[:, :, ::-1].tobytes()) == rgb, 'decoded RGB SHA-256 mismatch')
                pix = im[152:229, 35:285][self.roi].astype(np.int16)
                occupied = int(np.sum(np.max(abs(pix - [140, 130, 121]), axis=1) > 28))
                near(r['floor'], occupied, 'floor count')
            self.jpg[jpeg] = (rgb, r['floor'])
        check(self.jpg[jpeg] == (rgb, r['floor']), 'inconsistent same JPEG')
        self.rgb.add(rgb)
        near(r['hit'], rgb in self.seen, 'RGB cache hit')
        if r['hit']:
            check(r['boxes'] == self.seen[rgb], 'cached boxes changed')
        else:
            self.seen[rgb] = r['boxes']


def measure(r, odom, mode):
    strong = []
    positions = []
    for b in r['boxes']:
        u, t, w, v, s = b
        check(0 <= u < w <= 320 and 0 <= t < v <= 240 and 0 <= s <= 1, 'box bounds')
        if s < .45:
            continue
        strong.append(b)
        if u <= 1 or w >= 319 or v >= 237 or v <= 127 or v-t < 30:
            continue
        z = 57.6 / (v - 120)
        if not .25 < z < 4.2:
            continue
        lateral = z * (1 - (u+w)/320)
        x, y, a = odom
        positions.append([x + (.24+z)*math.cos(a) - lateral*math.sin(a),
                          y + (.24+z)*math.sin(a) + lateral*math.cos(a)])
    point = positions[0] if len(positions) == 1 else None
    blocked = any(b[0] < 202 and b[2] > 118 for b in strong)
    visible = point is None and r['floor'] < 42 and not blocked and (
        len(strong) < 2 if mode == 'original' else not strong)
    peripheral = (point is None and len(strong) == 1 and r['floor'] < 42 and
                  ((strong[0][0] <= 1 and strong[0][2] < 108) or
                   (strong[0][2] >= 319 and strong[0][0] > 212)))
    near(r['point'], point, 'projected point')
    near(r['label'], 'projected' if point else 'open_strip' if visible else 'unknown', 'image label')
    return point, visible, peripheral


def support(c, calls, events, steps, initial, pts, cache):
    """Return observation ticks backing commands, independent of stored ages."""
    history = []
    confirmed, sides, prev = 0, 0, 0
    last_point = None
    odom = [0., 0., 0.]
    observed = {}
    for r, (t, lag, arrival, late) in zip(calls, events):
        cache.frame(r)
        fields(r, dict(step=t, lag=lag, arrival=arrival, late=late, person=pts[t],
                       truth=steps[t-1][1:4] if t else initial,
                       prior=steps[t-1][8:10] if t else [0.,0.]))
        check_cmd(r['cmd'])
        near(r['discard'], lag >= 12 if c['mode'] in ('age','adaptive') else late, 'deadline rule')
        check(len(r['encoders']) == t-prev, 'missing encoder updates')
        prev = t
        for left, right in r['encoders']:
            angle = .08 * (right-left)/.38
            length = .04 * (right+left)
            odom[0] += length * math.cos(odom[2]+angle/2)
            odom[1] += length * math.sin(odom[2]+angle/2)
            odom[2] += angle
        near(r['odom'], odom, 'encoder integration')
        p, visible, peripheral = measure(r, odom, c['mode'])
        confirmed = confirmed+1 if visible else 0
        sides = sides+1 if peripheral else 0
        clear = confirmed >= 2
        near(r['clear'], clear, 'two-frame clearance')
        if p is not None:
            last_point = t
            if history and (t - history[-1][0])*DT > .60:
                history.clear()
            history = (history + [(t,p)])[-4:]
        elif clear:
            history.clear()
        vel = [0., 0.]
        if len(history) > 1:
            m = sum(s for s,_ in history) / len(history)
            den = sum((s-m)**2 for s,_ in history)*DT
            vel = [sum((s-m)*q[i] for s,q in history)/den for i in range(2)]
            scale = max(1., math.hypot(*vel)/1.8)
            vel = [v/scale for v in vel]
        last = history[-1][0] if history else None
        age = (t-last)*DT if last is not None else None
        coast = p is None and not clear and age is not None and age <= MAX_AGE
        used = [q+v*age for q,v in zip(history[-1][1],vel)] if coast else p
        fields(r, dict(age=age, last_seen=last*DT if last is not None else None,
                       coast=coast, velocity=vel, rollout_velocity=vel if c['predictive'] else [0.,0.],
                       used=used))
        creep = r.get('creep', False)
        if creep:
            check(c['mode']=='adaptive' and sides >= 2 and last_point is None and
                  abs(odom[2]) < .27 and abs(odom[1]) < .21 and odom[0] < 2.9
                  and r['guard']=='edge_creep', 'invalid peripheral support')
        observed[r['id']] = t if clear or creep else last
    return observed


def validate(row, case, pts, delays, cache, totals):
    global STATE
    name = case['key']
    STATE = name
    fields(row, case)
    log = parse(gzip.decompress((OUT/'logs'/(name+'.json.gz')).read_bytes()))
    check(log['condition'] == case, 'condition mismatch')
    calls, steps, identity = log['calls'], log['steps'], log['identity']
    cache.start(identity, case)
    n = len(steps)
    check(1 <= n <= TICKS, 'invalid trial duration')
    ev = clock(delays, n)
    check(len(calls)==len(ev), 'number of requests mismatched')
    initial = [row['init_x'], row['init_y'], row['init_yaw']]
    check(math.hypot(*initial[:2])<.002 and abs(initial[2])<.002, 'initial pose mismatch')
    observed = support(case, calls, ev, steps, initial, pts, cache)
    accepted = {event[2]: (None if r['discard'] else r) for event,r in zip(ev,calls)}
    counts = Counter()
    active = None
    peak_age = None
    expired = 0
    vulnerable = case['scene'] in ('prop','leave_prop')
    prop = None
    min_wall = min_gap = math.inf
    peak = wait = length = travel = 0.
    previous = initial
    for j,z in enumerate(steps):
        STATE = f'{name} end tick {j+1}'
        check(len(z)==12 and z[0]==j+1, 'physics schema or tick')
        if j in accepted:
            active = accepted[j]
        actual_id = active['id'] if active else None
        near(z[10], actual_id, 'active request')
        age = None
        cmd = [0.,0.]
        if active:
            base = observed[actual_id]
            age = None if base is None else (j+1-base)*DT
            valid = age is not None and 0 <= age <= MAX_AGE and j-active['step'] < 12
            if valid:
                cmd = active['cmd']
                counts[actual_id] += 1
            elif nonzero(active['cmd']):
                expired += 1
        near(z[11], age, 'age at end of tick')
        check_cmd(z[8:10])
        near(z[8:10], cmd, 'applied command')
        if z[8] != 0 or z[9] != 0:
            check(active is not None and age is not None and 0 <= age <= .4 and
                  j >= active['arrival'] and not active['discard'] and j-active['step'] < 12,
                  'unsupported nonzero action')
            check(active['point'] is not None or active['clear'] or active['coast'] or active.get('creep'),
                  'missing evidence for action')
            totals['nonzero_steps'] += 1
            if nonzero(cmd):
                peak_age = max(peak_age or 0., age)
        q = z[1:4]
        near(z[4:6], pts[j+1], 'pedestrian path')
        g = rect_disk(q, pts[j+1])
        wall = 2.1-abs(q[1])-.24*abs(math.sin(q[2]))-.21*abs(math.cos(q[2]))
        near(z[6], g, 'person gap')
        near(z[7], wall, 'wall gap')
        min_gap = min(min_gap, g)
        min_wall = min(min_wall, wall)
        if vulnerable:
            d = rect_disk(q, (1.34,0), .18)
            prop = d if prop is None else min(prop,d)
        segment = math.dist(q[:2], previous[:2])
        previous = q
        length += segment
        travel += segment
        peak = max(peak, abs(q[1]))
        remaining = math.hypot(q[0]-3.2,q[1])
        reason = ('person' if g <= 0 else 'prop' if prop is not None and prop <= 0 else
                  'wall' if wall <= 0 else 'goal' if remaining < .18 else
                  'timeout' if j+1==TICKS else None)
        check((reason is None) == (j+1<n), 'premature or missing termination')
        if reason or (j+1)%6 == 0:
            duration = (j%6+1)*DT
            if travel < .01*duration:
                wait += duration
            travel = 0.
    STATE = name
    for r in calls:
        near(r['applied'], counts[r['id']], 'command-use count')
    recovered = sum(r['late'] and counts[r['id']] > 0 and nonzero(r['cmd']) for r in calls)
    summary = dict(sent=len(ev),late=sum(z[3] for z in ev),skipped=(n+5)//6-len(ev),
                   recovered=recovered,expired=expired,fresh=sum(not r['hit'] for r in calls),
                   temp=identity['cpu_millideg']/1000,peak_used_age=peak_age,last_x=q[0],
                   reason=reason,end_s=n*DT,wait_s=wait,goal_error_m=remaining,
                   clean=reason=='goal' and min_gap>0 and min_wall>0 and (prop is None or prop>0),
                   goal=reason=='goal',overlap=min_gap<=0,length_m=length,peak_y_m=peak,
                   min_gap_m=min_gap,min_wall_m=min_wall,min_prop_m=prop,masked_sent=0,masked_applied=0)
    fields(row, summary)
    check(row['wall_s']>0, 'wall duration')
    totals.update({k:summary[k] for k in ('sent','late','skipped','recovered','expired','fresh')})
    totals[reason] += 1
    totals['steps'] += n
    return [(r['step'],r['lag'],r['arrival'],r['late']) for r in calls]


def audit(partial=False):
    global STATE
    STATE = 'lock and progress'
    design, blocks, paths, info, schedules = frozen()
    log = OUT / 'progress.jsonl'
    text = log.read_bytes() if log.exists() else b''
    if partial and text and not text.endswith(b'\n'):
        text = text[:text.rfind(b'\n')+1]
    progress = [parse(line) for line in text.splitlines()]
    n = len(progress)
    check(n <= len(design), 'too many progress records')
    if not partial:
        check(n==125, f'only {n}/125 complete, use --partial to audit a snapshot')
        check(parse((OUT/'complete.json').read_text())=={'n':125}, 'missing completion marker')
        expected = {c['key']+'.json.gz' for c in design}
        check(expected=={p.name for p in (OUT/'logs').glob('*.json.gz')}, 'missing or unexpected logs')
    cache = Cache(info)
    done = defaultdict(dict)
    totals = Counter()
    for c,r in zip(design, progress):
        key = c['block']
        done[key][c['mode']] = validate(r,c,paths[c['scene']],schedules[c['schedule']],cache,totals)
    STATE = 'paired prefixes'
    complete = pairs = 0
    for block, modes in done.items():
        check(set(modes) <= blocks[block], 'mode outside design')
        complete += set(modes)==blocks[block]
        for (u,left),(v,right) in combinations(modes.items(),2):
            end = min(len(left),len(right))
            check(end>0 and left[:end]==right[:end], f'schedule prefix mismatch in {block} {u} vs {v}')
            pairs += 1
    if n==125:
        check(complete==37 and pairs==153, 'incomplete paired comparison')
    check(totals['fresh']>=len(cache.rgb), 'cache accounting')
    if len(cache.sessions)==1:
        check(totals['fresh']==len(cache.rgb), 'fresh count differs from unique decoded images')
    result = dict(status='partial' if partial else 'complete',trials=n,complete_blocks=complete,
                  matched_prefixes=pairs,unique_jpegs=len(cache.jpg),unique_rgb=len(cache.rgb),
                  sessions=len(cache.sessions),session_starts=cache.sessions,
                  verified_rgb=cv2 is not None,peak_age_s=max((r['peak_used_age'] or 0. for r in progress),default=0.),
                  **totals)
    if cv2 is None:
        print('WARNING: OpenCV or NumPy unavailable. The board-reported RGB keys and JPEG hashes '
              'were checked, RGB bytes and pixel counts could not be recomputed.', file=sys.stderr)
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--partial',action='store_true',help='allow a committed prefix of the 125-run design')
    opts=parser.parse_args()
    try:
        print(json.dumps(audit(opts.partial),sort_keys=True,allow_nan=False))
    except (AuditError,ValueError,TypeError,KeyError,IndexError,OSError) as exc:
        print('FAIL', str(exc) if isinstance(exc,AuditError) else f'{STATE}: {exc}',file=sys.stderr)
        sys.exit(1)
