"""Optional edge-yield guidance: shared current/past-position memory only.

People first seen beside a walkway may later cross into a stopped robot. This
conservative optional policy waits before their longitudinal station, including
a short retreat if the initial robot is already too close to the yield line.
Static people can block progress forever: no timer silently releases the gate.
Dynamic collision and control-limit checks remain the planner's responsibility.
"""
from dataclasses import dataclass
import math

from navigation.recovery_guidance import RecoveryGuidance, GuidanceDecision


@dataclass
class EdgePersonState:
    initial_x: float
    initial_side: int
    completed: bool = False


class RecoveryGuidanceV2:
    """Wrap all-person guidance with optional conservative edge-crossing gates.

    Contract for the caller: edge_yield_hold requests bounded braking, not
    ordinary target scoring. Retreat/approach targets still need the same full
    motion feasibility checks as every other candidate. No reverse-speed limit
    change is implied: the robot may turn then travel forward toward a retreat.
    """
    def __init__(self,parameters):
        self.p=parameters
        self.base=RecoveryGuidance(parameters)
        self.reset()

    def reset(self):
        self.base.reset()
        self.edge_states={}
        self.diagnostics={}

    @property
    def lane_y(self):
        return self.base.lane_y

    def choose(self,obs):
        if not getattr(self.p,'recovery_yield_edges',False):
            answer=self.base.choose(obs)
            self.diagnostics=dict(self.base.diagnostics)
            return answer
        p=self.p
        if len(obs.pedestrian_ids)!=len(obs.pedestrians) or len(set(obs.pedestrian_ids))!=len(obs.pedestrian_ids):
            raise ValueError('Edge-yield guidance needs one unique stable ID per pedestrian')
        people=dict(zip(obs.pedestrian_ids,obs.pedestrians))
        direction=1 if obs.goal[0]>=obs.pose.x else -1
        for key,person in people.items():
            if key not in self.edge_states:
                # Classification happens ONCE, at first appearance. A person
                # initially in the middle never becomes an edge crosser later.
                side=0 if abs(person.y)<.75 else (1 if person.y>0 else -1)
                self.edge_states[key]=EdgePersonState(person.x,side)
            state=self.edge_states[key]
            if state.initial_side and not state.completed:
                crossed=state.initial_side*person.y<=-.75
                turned=abs(person.x-state.initial_x)>.30
                if crossed or turned:
                    state.completed=True
        pending=[]
        for key,person in people.items():
            state=self.edge_states[key]
            forward=direction*(person.x-obs.pose.x)
            if state.initial_side and not state.completed and -.8<=forward<=p.pedestrian_detour_distance:
                offset=p.robot_radius+person.radius+p.safety_margin+p.pedestrian_model_buffer+.10
                line=person.x-direction*offset
                pending.append((direction*(line-obs.pose.x),key,line))
        if not pending:
            answer=self.base.choose(obs)
            self.diagnostics=dict(self.base.diagnostics,
                                  completed_edge_ids=tuple(sorted(k for k,v in self.edge_states.items() if v.completed)))
            return answer
        # Select the first not-yet-cleared station, independently of list order.
        distance,key,line=min(pending,key=lambda item:(item[0],item[1]))
        wall=obs.half_width-p.robot_radius-p.safety_margin-p.route_buffer
        nominal=obs.waypoint or obs.goal
        lane=max(-wall,min(wall,nominal[1]))
        if distance<-.04:
            target=(line,obs.pose.y)
            reason='edge_yield_retreat'
            escape=True
        elif distance>.05:
            target=(line,lane)
            reason='edge_yield_approach'
            escape=False
        else:
            target=(obs.pose.x,obs.pose.y)
            reason='edge_yield_hold'
            escape=False
        gap=self.base._clearance(obs,((obs.pose.x,obs.pose.y),target))
        ids=tuple(sorted(item[1] for item in pending))
        answer=GuidanceDecision(target,True,escape,target[1],gap,reason,ids)
        self.diagnostics=dict(active=True,escape=escape,lane_y=target[1],
            corridor_clearance_m=gap,reason=reason,pedestrian_ids=ids,
            yield_person_id=key,yield_line_x_m=line,
            completed_edge_ids=tuple(sorted(k for k,v in self.edge_states.items() if v.completed)))
        return answer

    def target(self,obs):
        return self.choose(obs).target
