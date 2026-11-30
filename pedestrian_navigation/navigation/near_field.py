"""Shared short-horizon motion guard; causal position history only.

This changes the baseline to reactive navigation WITH a common velocity guard.
The long-horizon pedestrian models remain the experimental difference.
"""
import math
from .core import advance, segment_distance


def observed_velocities(previous, obs, speed_bound):
    if previous is None or not 0 < obs.time-previous.time <= .25:
        return tuple(None for _ in obs.pedestrians)
    old=dict(zip(previous.pedestrian_ids,previous.pedestrians))
    dt=obs.time-previous.time
    result=[]
    for key,c in zip(obs.pedestrian_ids,obs.pedestrians):
        a=old.get(key)
        v=None if a is None else ((c.x-a.x)/dt,(c.y-a.y)/dt)
        result.append(v if v is not None and math.hypot(*v)<=speed_bound+1e-6 else None)
    return tuple(result)


def interval_clear(obs, pose, command, time, duration, control_dt, velocities, p):
    """Bound person position error over a piecewise-velocity simulation interval."""
    if len(velocities)!=len(obs.pedestrians):
        raise ValueError("One current velocity estimate or unknown marker is required per person")
    duration=min(duration,p.near_field_horizon-time)
    if duration<=0:return True
    end=advance(pose,command,duration)
    arc_error=abs(command.v*command.omega)*duration*duration/8
    after=time+duration
    # People update v then x at 64 ms: the discrete acceleration envelope is
    # a*t*(t+dt)/2, rather than the continuous-time a*t*t/2.
    acceleration_error=.5*p.pedestrian_acceleration_bound*after*(after+control_dt)
    for c,v in zip(obs.pedestrians,velocities):
        if v is None:
            before_xy=after_xy=(c.x,c.y)
            uncertainty=p.pedestrian_speed_bound*after
        else:
            before_xy=(c.x+v[0]*time,c.y+v[1]*time)
            after_xy=(c.x+v[0]*after,c.y+v[1]*after)
            uncertainty=acceleration_error
        gap=segment_distance((pose.x-before_xy[0],pose.y-before_xy[1]),
            (end.x-after_xy[0],end.y-after_xy[1]))-p.robot_radius-c.radius-arc_error-uncertainty
        initial=math.hypot(obs.pose.x-c.x,obs.pose.y-c.y)-p.robot_radius-c.radius
        floor=min(p.safety_margin,initial) if p.recovery_restore_margin else p.safety_margin
        if initial<=0 or gap<floor-1e-6:return False
    return True
