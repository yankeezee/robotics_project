"""Recompute the original unmatched live comparison from local logs only.

Python 3.10+ standard library. Run with python -B diagnose.py.
The output consists of four CSVs in this directory. No model or simulator is run.
"""
import csv
import json
import math
import statistics
from collections import Counter
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1] / 'runs'
STEP = .032
LIMIT = .192
SERIES = ('rgb-live', 'rgb-edge-live')
CATEGORIES = ('moving', 'startup', 'rejected', 'expired', 'unknown', 'planned_stop')


def load(file):
    return [json.loads(line) for line in file.read_text(encoding='utf-8').splitlines()]


def write(name, rows):
    with (HERE/name).open('w', encoding='utf-8', newline='') as f:
        w = csv.DictWriter(f, fieldnames=rows[0])
        w.writeheader()
        for r in rows:
            w.writerow({k: round(v, 6) if isinstance(v, float) else v for k, v in r.items()})


def nonzero(cmd):
    return max(map(abs, cmd)) > 1e-6


def classify(step, lookup):
    # physics.jsonl logs the state at the END of each 32 ms interval.
    command = step[8:10]
    request = step[10]
    if request is None:
        assert not nonzero(command)
        # No prior reply is available during the first 192 ms.
        return 'startup' if step[0] <= 6 else 'rejected'
    active = lookup[request]
    assert not active['late']
    if nonzero(command):
        assert command == active['cmd'] and step[11] <= .400001
        return 'moving'
    if nonzero(active['cmd']):
        assert step[11] is None or step[11] > .400001 or step[0]-1-active['step'] >= 12
        return 'expired'
    return 'unknown' if active['state'] == 'unknown' else 'planned_stop'


def visible_edge(r):
    # Instantaneous open-strip rule disagrees with strict rule on THIS input.
    # This is not a counterfactual trajectory or a verified clear command.
    strong = [b for b in r['boxes'] if b[4] >= .45]
    return (r['point'] is None and r['floor'] < 42 and len(strong) == 1
            and not (strong[0][0] < 202 and strong[0][2] > 118))


def trial(series, summary, requests):
    key = summary['key']
    where = ROOT/series/key
    r = load(where/'responses.jsonl')
    s = load(where/'physics.jsonl')
    by_id = {q['id']: q for q in r}
    assert len(by_id) == len(r) == summary['sent']
    assert len(s)*STEP == summary['end_s']
    assert [row[0] for row in s] == list(range(1, len(s)+1))
    assert sum(q['late'] for q in r) == summary['late']
    assert all(q['late'] == (q['rtt'] > LIMIT or q['lag_steps'] > 6) for q in r)
    assert all(q['applied'] == 0 for q in r if q['late'])
    assert abs(min(row[6] for row in s)-summary['min_gap_m']) < 1e-7
    assert abs(math.hypot(s[-1][1]-3.2, s[-1][2])-summary['goal_error_m']) < 1e-7
    labels = [classify(row, by_id) for row in s]
    counts = Counter(labels)
    assert counts['expired'] == summary['expired']
    applied = Counter(row[10] for row in s if nonzero(row[8:10]))
    for q in r:
        if nonzero(q['cmd']):
            assert applied[q['id']] == q['applied']
        requests.append(dict(series=series, key=key, id=q['id'], capture_s=q['step']*STEP,
            receipt_step_s=(q['step']+q['lag_steps'])*STEP, label=q['label'],
            edge_disagrees=int(visible_edge(q)), clear=int(q['clear']), state=q['state'],
            guard=q.get('guard', 'none'), v=q['cmd'][0], w=q['cmd'][1],
            altered=int(q['cmd'] != q.get('unmodified', q['cmd'])),
            pi_ms=q['pi_ms'], rtt_ms=q['rtt']*1000,
            other_ms=q['rtt']*1000-q['pi_ms'], rejected=int(q['late']),
            applied_steps=q['applied'], robot_x=q['truth'][0], robot_y=q['truth'][1]))
    # Reconstruct the original waiting metric from consecutive windows of six steps.
    wait = 0.
    prev = [summary['init_x'], summary['init_y']]
    for idx in range(0, len(s), 6):
        group = s[idx:idx+6]
        distance = 0.
        for st in group:
            distance += math.dist(prev, st[1:3])
            prev = st[1:3]
        if distance < .01 * len(group)*STEP:
            wait += len(group)*STEP
    assert abs(wait-summary['wait_s']) < 1e-7
    stats = dict(series=series, key=key, reason=summary['reason'], clean=int(summary['clean']),
        end_s=summary['end_s'], goal_distance_m=summary['goal_error_m'],
        missed_radius_m=max(0., summary['goal_error_m']-.18) if summary['reason']=='timeout' else None,
        min_gap_m=summary['min_gap_m'], peak_y_m=summary['peak_y_m'],
        length_m=summary['length_m'], first_forward_s=next((x[0]-1)*STEP for x in s if x[8]>1e-6),
        physical_wait_s=wait, zero_cmd_s=(len(s)-counts['moving'])*STEP,
        void_or_expired_s=(counts['rejected']+counts['expired'])*STEP,
        **{k+'_s': counts[k]*STEP for k in CATEGORIES},
        sent=len(r), late=summary['late'], skipped=summary['skipped'],
        pi_median_ms=statistics.median(q['pi_ms'] for q in r),
        max_pi_ms=max(q['pi_ms'] for q in r), pi_over_192=sum(q['pi_ms']>192 for q in r),
        rtt_over_192=sum(q['rtt']>.192 for q in r),
        n_edge_disagreements=sum(visible_edge(q) for q in r),
        applied_guard_changes=sum(q['applied']>0 and q.get('unmodified', q['cmd'])!=q['cmd'] for q in r),
        late_avoid=sum(q['late'] and q['state']=='avoid' for q in r),
        late_by_4p352=sum(q['late'] and q['step']<136 for q in r),
        x_at_4p352=s[135][1], y_at_4p352=s[135][2], gap_at_4p352=s[135][6])
    return stats, s, labels


def main():
    results = {}
    requests, pairs, history = [], [], []
    for series in SERIES:
        runs = [r for r in load(ROOT/series/'progress.jsonl') if '-p' in r['key']]
        assert len({r['key'] for r in runs}) == len(runs) == 8
        results[series] = {r['key']: trial(series, r, requests) for r in runs}
    a, b = [results[name] for name in SERIES]
    assert a.keys() == b.keys()
    for key in sorted(a):
        base, left, lab1 = a[key]
        edge, right, lab2 = b[key]
        length = min(len(left), len(right))
        # The pedestrian replay is exogenous, even though robot states differ.
        assert all(p[4:6] == q[4:6] for p, q in zip(left, right))
        common = {}
        for name, steps, labs in [('base', left, lab1), ('edge', right, lab2)]:
            h = Counter(labs[:length])
            common[name+'_x_m'] = steps[length-1][1]
            common[name+'_delay_stop_s'] = (h['rejected']+h['expired'])*STEP
            common[name+'_unknown_s'] = h['unknown']*STEP
        pairs.append(dict(key=key, original=base['reason'], strict=edge['reason'],
            delta_clean=edge['clean']-base['clean'], common_end_s=length*STEP, **common,
            **{name+'_'+field: row[field] for name, row in [('base',base),('edge',edge)]
               for field in ('min_gap_m','late','sent','physical_wait_s','first_forward_s',
                             'void_or_expired_s','zero_cmd_s','peak_y_m','missed_radius_m')}))
        if key == 'oncoming512-p0':
            for i, (p, q) in enumerate(zip(left, right)):
                entry = dict(end_s=(i+1)*STEP, pedestrian_x=p[4], pedestrian_y=p[5])
                for name, step, label in [('base',p,lab1[i]),('edge',q,lab2[i])]:
                    entry.update({name+'_'+k: v for k,v in zip(
                        ('x','y','yaw','gap','v','w','request','age','category'),
                        [*step[1:4],step[6],*step[8:12],label])})
                history.append(entry)
    rows = [results[name][k][0] for k in sorted(a) for name in SERIES]
    write('pairs.csv', pairs)
    write('episodes.csv', rows)
    write('requests.csv', requests)
    write('turn.csv', history)
    print('Pair outcomes', Counter(p['delta_clean'] for p in pairs))
    for series in SERIES:
        z = [r for r in requests if r['series']==series]
        print(series, len(z), sum(r['rejected'] for r in z),
              'max Pi ms', max(r['pi_ms'] for r in z))


if __name__ == '__main__':
    main()
