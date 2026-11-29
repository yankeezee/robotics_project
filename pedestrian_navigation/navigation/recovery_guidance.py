"""Optional all-person local guidance, based on current geometry only.

This does not replace the planner's dynamic rollout, braking-tail tests or
motion limits. A clear geometric corridor is guidance, not a safety proof.
"""
from dataclasses import dataclass
import math

from .core import segment_distance


@dataclass(frozen=True)
class GuidanceDecision:
    target: tuple[float, float]
    active: bool
    escape: bool
    lane_y: float | None
    corridor_clearance_m: float
    reason: str
    pedestrian_ids: tuple[str, ...]


class RecoveryGuidance:
    """Persistent lane choices and forward escape from close rear pedestrians.

    Only observed disks, map geometry, goal and stable IDs are used. There is
    no pedestrian velocity estimator, script time or planner-mode input.
    """
    def __init__(self, parameters):
        self.p = parameters
        self.reset()

    def reset(self):
        self.lane_y = None
        self._side = 0
        self._ids = set()
        self.diagnostics = {}

    def _clearance(self, obs, points):
        """Physical boundary gap over the complete piecewise straight corridor."""
        p = self.p
        gap = obs.half_width - max(abs(y) for _,y in points) - p.robot_radius
        for a,b in zip(points,points[1:]):
            for c in (*obs.pedestrians,*obs.obstacles):
                gap = min(gap,segment_distance((a[0]-c.x,a[1]-c.y),
                                               (b[0]-c.x,b[1]-c.y))-p.robot_radius-c.radius)
        return gap

    def _decision(self, target, active, escape, lane_y, gap, reason, ids):
        answer=GuidanceDecision(target,active,escape,lane_y,gap,reason,tuple(sorted(ids)))
        self.diagnostics=dict(active=active,escape=escape,lane_y=lane_y,
                              corridor_clearance_m=gap,reason=reason,
                              pedestrian_ids=answer.pedestrian_ids)
        return answer

    def choose(self, obs):
        p = self.p
        nominal = obs.waypoint or obs.goal
        here = (obs.pose.x,obs.pose.y)
        direction = 1 if obs.goal[0] >= obs.pose.x else -1
        if len(obs.pedestrian_ids)!=len(obs.pedestrians) or len(set(obs.pedestrian_ids))!=len(obs.pedestrian_ids):
            raise ValueError('Recovery guidance needs one unique stable ID per pedestrian')
        people=dict(zip(obs.pedestrian_ids,obs.pedestrians))
        rear_window=.8
        relevant={key:c for key,c in people.items()
                  if -rear_window <= direction*(c.x-obs.pose.x) <= p.pedestrian_detour_distance}
        blocking={key:c for key,c in relevant.items()
                  if direction*(c.x-obs.pose.x)>=0 and
                  abs(c.y-nominal[1]) <= c.radius+p.robot_radius+p.pedestrian_pass_clearance+.03}
        rear={key:c for key,c in relevant.items()
              if direction*(c.x-obs.pose.x)<0 and
              math.hypot(c.x-obs.pose.x,c.y-obs.pose.y)-c.radius-p.robot_radius
              < p.safety_margin+p.pedestrian_model_buffer+.45}
        # IDs, not order, keep a passing lane until the relevant caravan/group
        # is passed. A vanished person drops out rather than changing identity.
        self._ids.intersection_update(relevant)
        if not blocking and not self._ids and not rear:
            self.reset()
            gap=self._clearance(obs,(here,nominal))
            return self._decision(nominal,False,False,None,gap,'nominal',())
        self._ids.update(blocking)
        self._ids.update(rear)
        wall = obs.half_width-p.robot_radius-p.safety_margin-p.route_buffer
        if wall <= 0:
            raise ValueError('Walkway is too narrow for the configured planning margins')
        clamp=lambda value:max(-wall,min(wall,value))
        # A near-behind person can intrude into a stopped robot. Continue
        # straight away from it when the CURRENT forward corridor permits;
        # the caller still has to validate the complete dynamic trajectory.
        look=max(.25,p.passing_lookahead)
        if rear and not blocking:
            lane=clamp(obs.pose.y)
            target=(obs.pose.x+direction*look,lane)
            end=(obs.pose.x+direction*min(1.0,p.pedestrian_detour_distance),lane)
            gap=self._clearance(obs,(here,target,end))
            current=min((math.hypot(c.x-obs.pose.x,c.y-obs.pose.y)-p.robot_radius-c.radius
                         for c in obs.pedestrians),default=math.inf)
            # Do not direct an escape into a closer static/front obstacle.
            end_gap=self._clearance(obs,(target,end))
            if end_gap >= min(current,p.safety_margin+p.pedestrian_model_buffer)-1e-9:
                self.lane_y=lane
                return self._decision(target,True,True,lane,gap,'forward_escape',self._ids)
        # Candidate lanes include both sides of every nearby observed person,
        # the nominal lane, wall-safe lanes, and the previous commitment.
        lanes={clamp(nominal[1]),clamp(obs.pose.y),-wall,wall,0.0}
        lanes.update(-wall+2*wall*i/12 for i in range(13))
        if self.lane_y is not None:
            lanes.add(clamp(self.lane_y))
        for c in relevant.values():
            offset=c.radius+p.robot_radius+p.pedestrian_pass_clearance
            lanes.update((clamp(c.y-offset),clamp(c.y+offset)))
        reserve=p.safety_margin+p.pedestrian_model_buffer
        scored=[]
        for lane in sorted(lanes):
            # A steep initial target starts the sidestep before an oncoming
            # group arrives; after reaching the lane, look farther forward.
            lateral=abs(lane-obs.pose.y)
            lead=p.recovery_sidestep_lead if lateral>.25 else look
            target=(obs.pose.x+direction*lead,lane)
            end=(obs.pose.x+direction*p.pedestrian_detour_distance,lane)
            gap=self._clearance(obs,(here,target,end))
            endpoint_gap=self._clearance(obs,(target,end))
            side=0 if abs(lane-nominal[1])<.12 else (1 if lane>nominal[1] else -1)
            switch=bool(self._side and side and self._side!=side)
            score=(min(gap,1.0)-.035*abs(lane-nominal[1])-.035*lateral
                   -.20*switch-.025*abs(lane-(self.lane_y if self.lane_y is not None else lane)))
            # When already inside a margin, compare escape endpoints as well;
            # all corridors share the same unavoidable starting clearance.
            if gap < reserve:
                score += .35*min(endpoint_gap,1.0)
            scored.append((score,gap,endpoint_gap,lane,target,side))
        best=max(scored,key=lambda row:(row[0],-abs(row[3]),row[3]))
        _,gap,end_gap,lane,target,side=best
        if self.lane_y is not None:
            prior=min(scored,key=lambda row:abs(row[3]-self.lane_y))
            # Keep small observation noise from switching a valid lane; an
            # actually obstructed commitment may be replaced by a safer one.
            if prior[1]>=reserve and best[1]-prior[1]<.10:
                _,gap,end_gap,lane,target,side=prior
        self.lane_y=lane
        if side:
            self._side=side
        escape=bool(rear) or abs(lane-obs.pose.y)>.12
        reason='lane_escape' if escape else 'committed_lane'
        if end_gap<reserve:
            reason='corridor_obstructed'
        return self._decision(target,True,escape,lane,gap,reason,self._ids)

    def target(self, obs):
        return self.choose(obs).target
