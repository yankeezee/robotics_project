"""Seeded open-loop pedestrian behaviors for OPTIONAL multi-person development.

The Supervisor owns these paths; navigation receives positions only. People do
not react to the robot, so paired modes see identical pedestrian motion.
"""
import math
import random
from .core import Pose, segment_distance
from .scenarios import PedestrianScript, Scenario

KINDS = ('crossing', 'oncoming', 'stop_turn')
MULTI_FAMILIES = tuple(f'multi_{kind}_{count}' for kind in KINDS for count in range(1, 6))


def validate_scripts(scenario, min_pair_gap=0.05, half_length=4.0, initial_robot_radius=0.14):
    """Check complete piecewise paths, including between waypoint times.

    Relative motion is linear between the union of both people's waypoint
    times: segment-to-origin distance is the exact pair minimum. Convex wall
    containment needs endpoints only. Moving-robot avoidance is NOT checked.
    """
    if not 1 <= len(scenario.pedestrians) <= 5:
        raise ValueError('Multi-person cases require between one and five people')
    minimum_pair = minimum_wall = minimum_start = math.inf
    maximum_speed = 0.0
    for script in scenario.pedestrians:
        points = script.waypoints
        if not points or points[0][0] != 0:
            raise ValueError('Every pedestrian must have a position at time zero')
        if not all(math.isfinite(v) for point in points for v in point):
            raise ValueError('Waypoint values must be finite')
        if not math.isfinite(script.radius) or script.radius <= 0:
            raise ValueError('Pedestrian radius must be positive')
        for (t0,x0,y0),(t1,x1,y1) in zip(points,points[1:]):
            if t1 <= t0:
                raise ValueError('Waypoint times must increase strictly')
            maximum_speed=max(maximum_speed,math.hypot(x1-x0,y1-y0)/(t1-t0))
        for _,x,y in points:
            gap=min(half_length-abs(x)-script.radius,scenario.half_width-abs(y)-script.radius)
            minimum_wall=min(minimum_wall,gap)
            if gap < -1e-12:
                raise ValueError('Pedestrian crosses the walkway boundary')
        first=script.position(0)
        gap=math.hypot(first.x-scenario.start.x,first.y-scenario.start.y)-script.radius-initial_robot_radius
        minimum_start=min(minimum_start,gap)
        if gap <= 0:
            raise ValueError('Pedestrian overlaps the initial robot disk')
    for i,a in enumerate(scenario.pedestrians):
        for b in scenario.pedestrians[i+1:]:
            times=sorted({0.0,120.0,*[p[0] for p in a.waypoints+b.waypoints]})
            for t0,t1 in zip(times,times[1:]):
                a0,a1,b0,b1=a.position(t0),a.position(t1),b.position(t0),b.position(t1)
                gap=segment_distance((a0.x-b0.x,a0.y-b0.y),(a1.x-b1.x,a1.y-b1.y))-a.radius-b.radius
                minimum_pair=min(minimum_pair,gap)
                if gap < min_pair_gap-1e-12:
                    raise ValueError('Pedestrian paths overlap or violate their pair clearance')
    if maximum_speed > 0.8+1e-12:
        raise ValueError('Script exceeds the estimator speed-cap assumption')
    return dict(pedestrians=len(scenario.pedestrians),
                minimum_pedestrian_pair_gap_m=None if math.isinf(minimum_pair) else minimum_pair,
                minimum_pedestrian_wall_gap_m=minimum_wall,initial_robot_gap_m=minimum_start,
                maximum_script_speed_m_s=maximum_speed,
                collision_check='Exact relative linear segments between the union of waypoint times')


def make_pedestrian_scenario(kind, seed=30, count=2):
    """Construct deterministic 1--5 person development, without mode dependence.

    Crossing people occupy separated longitudinal stations. Stop/turn people
    pause near the centreline, turn along the walkway, then clear back to their
    starting side. Oncoming people form a caravan at a common seeded speed.
    Randomness affects timing, speed and small position offsets, never mode.
    """
    if kind not in KINDS or isinstance(count,bool) or not isinstance(count,int) or count not in range(1,6):
        raise ValueError('Use crossing/oncoming/stop_turn with an integer count from 1 to 5')
    rng=random.Random(seed)
    scripts=[]
    events=[]
    if kind == 'oncoming':
        speed=rng.uniform(0.35,0.50)
        y=rng.uniform(-0.12,0.12)
        front=2.8-0.9*(count-1)
        distance=front+3.5
        duration=distance/speed
        for i in range(count):
            x=front+0.9*i
            lane=y+rng.uniform(-0.025,0.025)
            scripts.append(PedestrianScript(.25,((0.0,x,lane),(duration,x-distance,lane))))
            events.append((f'pedestrian_{i}_finishes',duration))
    else:
        span=0.0 if count==1 else min(4.8,1.6*(count-1))
        stations=[0.0] if count==1 else [-span/2+span*i/(count-1) for i in range(count)]
        for i,station in enumerate(stations):
            x=station+rng.uniform(-0.05,0.05)
            side=-1 if i%2==0 else 1
            speed=rng.uniform(.45,.65)
            centre_time=13+rng.uniform(0,2)+i*6
            begin=centre_time-1/speed
            if kind=='crossing':
                end=centre_time+1/speed
                points=((0.0,x,float(side)),(begin,x,float(side)),(end,x,float(-side)))
                events.extend(((f'pedestrian_{i}_starts',begin),(f'pedestrian_{i}_finishes',end)))
            else:
                stop=centre_time-.1/speed
                turn=stop+2.0
                corner=turn+1.0
                clear=corner+.9/speed
                points=((0.0,x,float(side)),(begin,x,float(side)),(stop,x,side*.1),(turn,x,side*.1),
                        (corner,x+.4,side*.1),(clear,x+.4,float(side)))
                events.extend(((f'pedestrian_{i}_stops',stop),(f'pedestrian_{i}_turns',turn),
                               (f'pedestrian_{i}_clears',clear)))
            scripts.append(PedestrianScript(.25,points))
    scenario=Scenario(f'multi_{kind}_{count}',seed,Pose(-3.,0.,0.),(3.,0.),1.3,
                      tuple(scripts),(),tuple(events))
    validate_scripts(scenario)
    return scenario


def make_multi_scenario(family,seed=30):
    if family not in MULTI_FAMILIES:
        raise ValueError(f'Unknown multi-person family {family!r}')
    kind,count=family[len('multi_'):].rsplit('_',1)
    return make_pedestrian_scenario(kind,seed,int(count))
