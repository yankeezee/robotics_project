"""Optional deterministic interactive pedestrian population, not an ORCA model.

Intent streams are sampled by person ID/event index before simulation. Each
step observes the same current snapshot, selects bounded-acceleration velocity
candidates jointly, and applies positions simultaneously. Future robot plans,
planner identity and future scripted pedestrian positions are not inputs.
"""
from dataclasses import asdict,dataclass
import hashlib
import math

from .core import Circle,segment_distance

STATES=('WALK','WAIT','CROSS','YIELD','RESUME','PAUSE')


@dataclass(frozen=True)
class PedestrianSpec:
    id: str
    initial_position: tuple[float,float]
    waypoints: tuple[tuple[float,float],...]
    radius: float=.25
    preferred_speed: float=.8
    max_acceleration: float=1.2
    seed: int=0
    profile: str='cooperative'
    initial_velocity: tuple[float,float]=(0.,0.)
    initial_wait_s: float=0.
    repeat: bool=True
    waypoint_wait_s: float=.15
    pause_interval_s: tuple[float,float]=(8.,14.)
    pause_duration_s: tuple[float,float]=(.4,1.2)
    turn_interval_s: tuple[float,float]=(10.,18.)
    turn_probability: float=.25


@dataclass(frozen=True)
class RobotSnapshot:
    x: float
    y: float
    vx: float=0.
    vy: float=0.
    radius: float=.14


@dataclass(frozen=True)
class PedestrianState:
    id: str
    x: float
    y: float
    vx: float
    vy: float
    radius: float
    state: str
    goal: tuple[float,float]
    waypoint_index: int
    path_length_m: float=0.
    yield_time_s: float=0.
    pause_time_s: float=0.
    delay_s: float=0.
    constraint_violation: bool=False


def _norm(v):
    return math.hypot(*v)


def _unit(v):
    length=_norm(v)
    return (0.,0.) if length<1e-12 else (v[0]/length,v[1]/length)


def _finite(*values):
    return all(math.isfinite(v) for v in values)


class PedestrianPopulation:
    """Small-population goal following with current-state collision avoidance.

    `bounds` are physical x/y boundaries, not centre-coordinate limits. Circle
    margins are checked over each complete control interval. The hard buffer
    is a behavior-policy parameter, not a guarantee against an unresponsive
    robot or an already unavoidable contact. No teleport/clipping is applied.
    """
    def __init__(self,specs,bounds=(-3.75,3.75,-1.3,1.3),seed=0,intent_horizon_s=300.):
        self.bounds=tuple(bounds)
        self.seed=seed
        self.time_s=0.
        self.hard_buffer=.01
        self._specs={}
        self._states={}
        self._memory={}
        self._events={}
        self.transitions=[]
        self.intent_log=[]
        self.diagnostics={}
        if len(self.bounds)!=4 or not _finite(*self.bounds) or not(self.bounds[0]<self.bounds[1] and self.bounds[2]<self.bounds[3]):
            raise ValueError('Use finite ordered bounds (xmin,xmax,ymin,ymax)')
        if not math.isfinite(intent_horizon_s) or intent_horizon_s<=0:
            raise ValueError('Intent horizon must be positive and finite')
        for spec in specs:
            self._validate_spec(spec)
            if spec.id in self._specs:
                raise ValueError('Pedestrian IDs must be unique')
            self._specs[spec.id]=spec
        self.ids=tuple(sorted(self._specs))
        for key in self.ids:
            spec=self._specs[key]
            x,y=spec.initial_position
            vx,vy=spec.initial_velocity
            goal=spec.waypoints[0]
            state='WAIT' if spec.initial_wait_s>0 else self._walking_state((x,y),goal)
            self._states[key]=PedestrianState(key,x,y,vx,vy,spec.radius,state,goal,0)
            self._memory[key]=dict(goal_index=0,wait_until=spec.initial_wait_s,pause_until=0.,
                                   resume_until=0.,event_cursor=0,finished=False,passing_ids=set())
            self._events[key]=self._sample_events(spec,intent_horizon_s)
        for i,key in enumerate(self.ids):
            a=self._states[key]
            for other in self.ids[i+1:]:
                b=self._states[other]
                if math.hypot(a.x-b.x,a.y-b.y)<a.radius+b.radius+self.hard_buffer:
                    raise ValueError('Initial pedestrian disks overlap or lack the hard buffer')

    def _validate_spec(self,s):
        if not isinstance(s.id,str) or not s.id or s.id=='__robot__':
            raise ValueError('Each pedestrian needs a nonempty stable string ID')
        if s.profile not in ('cooperative','noncooperative'):
            raise ValueError('Use cooperative or noncooperative profile')
        if len(s.initial_position)!=2 or len(s.initial_velocity)!=2 or not s.waypoints:
            raise ValueError('Provide initial position/velocity and at least one waypoint')
        if not _finite(*s.initial_position,*s.initial_velocity,s.radius,s.preferred_speed,s.max_acceleration,
                       s.initial_wait_s,s.waypoint_wait_s,s.turn_probability):
            raise ValueError('Pedestrian values must be finite')
        if s.radius<=0 or not .6<=s.preferred_speed<=1.2 or s.max_acceleration<=0:
            raise ValueError('Use positive radius/acceleration and preferred speed in [0.6,1.2] m/s')
        if _norm(s.initial_velocity)>1.2+1e-12 or min(s.initial_wait_s,s.waypoint_wait_s)<0 or not 0<=s.turn_probability<=1:
            raise ValueError('Invalid initial velocity, wait or turn probability')
        for interval in (s.pause_interval_s,s.pause_duration_s,s.turn_interval_s):
            if len(interval)!=2 or not _finite(*interval) or not 0<=interval[0]<=interval[1]:
                raise ValueError('Event intervals must be finite ordered nonnegative pairs')
        for point in (s.initial_position,*s.waypoints):
            if len(point)!=2 or not _finite(*point) or self._wall_gap(*point,s.radius)<self.hard_buffer-1e-12:
                raise ValueError('Initial positions and route points must fit inside the walls')

    def _draw(self,spec,kind,index):
        token=f'{self.seed}|{spec.seed}|{spec.id}|{kind}|{index}'.encode()
        return int.from_bytes(hashlib.sha256(token).digest()[:8],'big')/2**64

    def _sample_events(self,spec,horizon):
        result=[]
        for kind,interval in (('pause',spec.pause_interval_s),('turn',spec.turn_interval_s)):
            if interval[1]<=0:
                continue
            if interval[0]<=0:
                raise ValueError('Enabled event intervals need a positive minimum')
            at=spec.initial_wait_s
            index=0
            while at<horizon:
                at+=interval[0]+(interval[1]-interval[0])*self._draw(spec,kind+'_interval',index)
                if at>horizon:
                    break
                if kind=='pause':
                    a,b=spec.pause_duration_s
                    result.append(dict(time_s=at,kind=kind,event_index=index,
                                       duration_s=a+(b-a)*self._draw(spec,'pause_duration',index)))
                elif self._draw(spec,'turn_enabled',index)<spec.turn_probability:
                    result.append(dict(time_s=at,kind=kind,event_index=index,
                                       waypoint_index=min(len(spec.waypoints)-1,int(self._draw(spec,'turn_target',index)*len(spec.waypoints)))))
                index+=1
        return tuple(sorted(result,key=lambda e:(e['time_s'],e['kind'],e['event_index'])))

    def _wall_gap(self,x,y,radius):
        xmin,xmax,ymin,ymax=self.bounds
        return min(x-xmin,xmax-x,y-ymin,ymax-y)-radius

    @staticmethod
    def _walking_state(position,goal):
        return 'CROSS' if abs(goal[1]-position[1])>abs(goal[0]-position[0]) else 'WALK'

    def _intent(self,key,t):
        s=self._states[key]
        spec=self._specs[key]
        m=self._memory[key]
        events=self._events[key]
        while m['event_cursor']<len(events) and events[m['event_cursor']]['time_s']<=t+1e-10:
            event=events[m['event_cursor']]
            m['event_cursor']+=1
            self.intent_log.append(dict(id=key,applied_at_s=t,**event))
            if event['kind']=='pause':
                m['pause_until']=max(m['pause_until'],event['time_s']+event['duration_s'])
            else:
                m['goal_index']=event['waypoint_index']
                m['finished']=False
        goal=spec.waypoints[m['goal_index']]
        if not m['finished'] and t>=m['wait_until'] and math.hypot(goal[0]-s.x,goal[1]-s.y)<.12:
            if m['goal_index']+1<len(spec.waypoints):
                m['goal_index']+=1
            elif spec.repeat:
                m['goal_index']=0
            else:
                m['finished']=True
            m['wait_until']=t+spec.waypoint_wait_s
            goal=spec.waypoints[m['goal_index']]
        if t<m['pause_until']:
            state='PAUSE'
        elif t<m['wait_until'] or m['finished']:
            state='WAIT'
        else:
            if s.state in ('PAUSE','YIELD'):
                m['resume_until']=max(m['resume_until'],t+.4)
            state='RESUME' if t<m['resume_until'] else self._walking_state((s.x,s.y),goal)
        u=_unit((goal[0]-s.x,goal[1]-s.y))
        preferred=(0.,0.) if state in ('WAIT','PAUSE') else (u[0]*spec.preferred_speed,u[1]*spec.preferred_speed)
        return dict(state=state,goal=goal,preferred=preferred,goal_index=m['goal_index'])

    @staticmethod
    def _relative_gap(a,v,other,other_v,duration):
        start=(a.x-other.x,a.y-other.y)
        end=(start[0]+duration*(v[0]-other_v[0]),start[1]+duration*(v[1]-other_v[1]))
        return segment_distance(start,end)-a.radius-other.radius

    def _project(self,state,desired,dt):
        spec=self._specs[state.id]
        delta=(desired[0]-state.vx,desired[1]-state.vy)
        length=_norm(delta)
        maximum=spec.max_acceleration*dt
        factor=1. if length<=maximum else maximum/length
        v=(state.vx+factor*delta[0],state.vy+factor*delta[1])
        speed=_norm(v)
        if speed>1.2:
            v=(v[0]*1.2/speed,v[1]*1.2/speed)
        return v

    def _candidates(self,key,intent,robot,snapshot,dt):
        state=snapshot[key]
        spec=self._specs[key]
        preferred=intent['preferred']
        desired=[preferred,(0.,0.),(state.vx,state.vy)]
        for i in range(20):
            angle=2*math.pi*i/20
            for speed in (spec.preferred_speed*.5,spec.preferred_speed,1.2):
                desired.append((speed*math.cos(angle),speed*math.sin(angle)))
        velocities={tuple(round(x,12) for x in self._project(state,v,dt)) for v in desired}
        robot_weight=24. if spec.profile=='cooperative' else 3.
        robot_comfort=.35 if spec.profile=='cooperative' else .10
        future=.9
        # Right-hand passing preference is relative to this person's own goal.
        forward=_unit(preferred)
        right=(forward[1],-forward[0])
        interactions={'__robot__':robot,**{k:s for k,s in snapshot.items() if k!=key}}
        passing=self._memory[key]['passing_ids']
        passing.intersection_update(k for k,o in interactions.items()
            if (o.x-state.x)*forward[0]+(o.y-state.y)*forward[1]>-.3
            and math.hypot(o.x-state.x,o.y-state.y)<2.4)
        for other_id,other in interactions.items():
            comfort=robot_comfort if other_id=='__robot__' else .22
            velocity=(other.vx,other.vy)
            ahead=(other.x-state.x)*forward[0]+(other.y-state.y)*forward[1]
            if preferred!=(0.,0.) and ahead>-.15 and self._relative_gap(state,preferred,other,velocity,future)<comfort:
                passing.add(other_id)
        nominal_conflict=bool(passing)
        social_preferred=preferred
        if passing and _norm(preferred)>.1:
            # Commit to passing on the right of the intended travel direction.
            # Keeping the conflict IDs until passed prevents symmetric stopping
            # and repeated changes of mind as the other person also sidesteps.
            side=1.
            probe=(state.x+future*(preferred[0]+.5*right[0]),
                   state.y+future*(preferred[1]+.5*right[1]))
            if self._wall_gap(*probe,state.radius)<self.hard_buffer:
                side=-1.
            unit=_unit((preferred[0]+side*.5*right[0],preferred[1]+side*.5*right[1]))
            social_preferred=(unit[0]*_norm(preferred),unit[1]*_norm(preferred))
        candidates=[]
        for v in velocities:
            x,y=state.x+v[0]*dt,state.y+v[1]*dt
            hard=min(self._wall_gap(state.x,state.y,state.radius),self._wall_gap(x,y,state.radius),
                     self._relative_gap(state,v,robot,(robot.vx,robot.vy),dt))
            cost=(v[0]-social_preferred[0])**2+(v[1]-social_preferred[1])**2
            cost+=.15*((v[0]-preferred[0])**2+(v[1]-preferred[1])**2)
            cost+=.06*((v[0]-state.vx)**2+(v[1]-state.vy)**2)
            gap=self._relative_gap(state,v,robot,(robot.vx,robot.vy),future)
            cost+=robot_weight*max(0.,robot_comfort-gap)**2
            for other_id,other in snapshot.items():
                if other_id==key:
                    continue
                gap=self._relative_gap(state,v,other,(other.vx,other.vy),future)
                cost+=12*max(0.,.18-gap)**2
            wall_future=self._wall_gap(state.x+v[0]*future,state.y+v[1]*future,state.radius)
            cost+=18*max(0.,.06-wall_future)**2
            if nominal_conflict:
                cost-=.08*(v[0]*right[0]+v[1]*right[1])
            candidates.append(dict(v=v,cost=cost,hard_gap=hard,valid=hard>=self.hard_buffer-1e-9))
        valid=sorted((c for c in candidates if c['valid']),key=lambda c:(c['cost'],c['v']))
        if valid:
            return valid[:18]
        # Keep physical limits even if contact is already unavoidable. The
        # least-bad action is logged as a violation, never repaired by teleport.
        return sorted(candidates,key=lambda c:(-c['hard_gap'],c['cost'],c['v']))[:18]

    def _select_joint(self,snapshot,candidates,dt):
        # The stable-ID order is independent of caller/container input order.
        # No positions/velocities are applied until this joint selection ends.
        order=self.ids
        assigned={}
        searched=0
        def choose(index):
            nonlocal searched
            if index==len(order):
                return True
            key=order[index]
            for candidate in candidates[key]:
                searched+=1
                if searched>4000:
                    return False
                if not candidate['valid']:
                    continue
                if any(self._relative_gap(snapshot[key],candidate['v'],snapshot[other],selected['v'],dt)
                       <self.hard_buffer-1e-9 for other,selected in assigned.items()):
                    continue
                assigned[key]=candidate
                if choose(index+1):
                    return True
                assigned.pop(key,None)
            return False
        feasible=choose(0)
        if not feasible:
            assigned={key:candidates[key][0] for key in order}
        return assigned,feasible,searched

    def step(self,t,dt,robot):
        if not _finite(t,dt,robot.x,robot.y,robot.vx,robot.vy,robot.radius) or dt<=0 or dt>.25 or robot.radius<=0:
            raise ValueError('Use finite robot state and a control step in (0,0.25] seconds')
        if abs(t-self.time_s)>1e-6:
            raise ValueError(f'Expected step start {self.time_s}, received {t}')
        snapshot=dict(self._states)
        intents={key:self._intent(key,t) for key in self.ids}
        candidates={key:self._candidates(key,intents[key],robot,snapshot,dt) for key in self.ids}
        chosen,joint_ok,searched=self._select_joint(snapshot,candidates,dt)
        next_states={}
        min_gap=math.inf
        for key in self.ids:
            old=snapshot[key]
            intent=intents[key]
            v=chosen[key]['v']
            hard=chosen[key]['hard_gap']
            for other in self.ids:
                if other!=key:
                    hard=min(hard,self._relative_gap(old,v,snapshot[other],chosen[other]['v'],dt))
            min_gap=min(min_gap,hard)
            preferred=intent['preferred']
            preferred_speed=_norm(preferred)
            progress=0. if preferred_speed==0 else (v[0]*preferred[0]+v[1]*preferred[1])/preferred_speed
            natural=self._project(old,preferred,dt)
            altered=_norm((v[0]-natural[0],v[1]-natural[1]))>.03
            near_robot=math.hypot(old.x-robot.x,old.y-robot.y)<1.8
            near_person=any(math.hypot(old.x-s.x,old.y-s.y)<1.8 for k,s in snapshot.items() if k!=key)
            state='YIELD' if altered and (near_robot or near_person) else intent['state']
            if old.state=='YIELD' and state not in ('YIELD','WAIT','PAUSE'):
                state='RESUME'
            violation=hard<self.hard_buffer-1e-8
            next_states[key]=PedestrianState(key,old.x+v[0]*dt,old.y+v[1]*dt,v[0],v[1],old.radius,
                state,intent['goal'],intent['goal_index'],old.path_length_m+_norm(v)*dt,
                old.yield_time_s+(dt if state=='YIELD' else 0.),
                old.pause_time_s+(dt if state=='PAUSE' else 0.),
                old.delay_s+(dt*max(0.,1-progress/preferred_speed) if state=='YIELD' and preferred_speed else 0.),violation)
            if state!=old.state:
                self.transitions.append(dict(time_s=t,id=key,from_state=old.state,to_state=state,
                                             x_m=old.x,y_m=old.y))
        self._states=next_states
        self.time_s=t+dt
        self.diagnostics=dict(time_s=self.time_s,joint_feasible=joint_ok,search_nodes=searched,
                              minimum_immediate_gap_m=None if math.isinf(min_gap) else min_gap,
                              constraint_violations=[k for k in self.ids if next_states[k].constraint_violation])
        return self.states

    @property
    def states(self):
        return tuple(self._states[key] for key in self.ids)

    @property
    def circles(self):
        return tuple(Circle(s.x,s.y,s.radius) for s in self.states)

    def snapshot(self):
        return [asdict(s) for s in self.states]

    def scene_definition(self):
        return dict(kind='interactive_current_state_heuristic',seed=self.seed,bounds=self.bounds,
                    hard_buffer_m=self.hard_buffer,
                    policy='Bounded-acceleration candidate velocities, current-state linear anticipation, simultaneous joint selection; not ORCA or a human-validated model.',
                    specs=[asdict(self._specs[k]) for k in self.ids],
                    intent_events={key:list(self._events[key]) for key in self.ids})
