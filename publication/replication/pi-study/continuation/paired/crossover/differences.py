"""Trace first policy divergence for each common clock; compare end points on joint support."""
from check import HERE,ARCH,KEYS,SCHEDULES,MODES,SERIES,read,save
import gzip,json,math


def summary(key,schedule):
    with gzip.open(HERE/'logs'/(key+'_'+schedule+'_original.json.gz'),'rt') as f:a=json.load(f)
    with gzip.open(HERE/'logs'/(key+'_'+schedule+'_strict.json.gz'),'rt') as f:b=json.load(f)
    calls=list(zip(a['calls'],b['calls']))
    assert all(x['step']==y['step'] and x['lag_steps']==y['lag_steps'] and x['late']==y['late']
               for x,y in calls)
    changed_label=next(((x,y) for x,y in calls if x['label']!=y['label']),None)
    changed_choice=next(((x,y) for x,y in calls if math.dist(x['cmd'],y['cmd'])>1e-5),None)
    applied=next(((x,y) for x,y in zip(a['steps'],b['steps']) if math.dist(x[8:10],y[8:10])>1e-5),None)
    first_release=[]
    for z in [a,b]:
        first_release.append(next((q['step']*.032 for q in z['calls'] if q['clear']),None))
    result=dict(historical=key,schedule=schedule,common_calls=len(calls),
        first_label_change_s=changed_label[0]['step']*.032 if changed_label else None,
        first_cmd_change_s=changed_choice[0]['step']*.032 if changed_choice else None,
        identical_jpeg_at_change=int(changed_choice[0]['jpeg']==changed_choice[1]['jpeg']) if changed_choice else None,
        original_choice=changed_choice[0]['state'] if changed_choice else None,
        strict_choice=changed_choice[1]['state'] if changed_choice else None,
        choice_rejected=int(changed_choice[0]['late']) if changed_choice else None,
        original_first_clear_s=first_release[0],strict_first_clear_s=first_release[1],
        first_actuation_change_s=(applied[0][0]-1)*.032 if applied else None,
        applied_guard_overrides=sum(q['cmd']!=q['unmodified'] and q['applied']>0 for q in b['calls']))
    matched_steps=min(len(a['steps']),len(b['steps']))
    if schedule!='local':
        old=ARCH/SERIES[schedule]/key
        measured=len(read(old/'physics.jsonl'))
        matched_steps=min(matched_steps,measured)
        result['historical_s']=measured*.032
    else:result['historical_s']=None
    result['joint_s']=matched_steps*.032
    for name,z in [('original',a),('strict',b)]:
        steps=z['steps'][:matched_steps]
        result[name+'_joint_end_x']=steps[-1][1]
        result[name+'_joint_end_y']=steps[-1][2]
        result[name+'_joint_min_gap']=min(s[6] for s in steps)
        result[name+'_joint_zero_s']=sum(max(map(abs,s[8:10]))<1e-6 for s in steps)*.032
    return result


if __name__=='__main__':
    save('divergence.csv',[summary(key,pace) for pace in SCHEDULES for key in KEYS])
