"""Checked escape from an existing pedestrian-margin intrusion.

This permits temporary, explicitly reported margin violations; it is not a
collision-avoidance guarantee. Static geometry keeps the full margin.
"""
import math
from .core import segment_distance


class MarginRecoveryGuard:
    tolerance = 1e-6

    def __init__(self, obs, p):
        self.p = p
        self.target = p.safety_margin + (p.pedestrian_model_buffer if p.recovery_keep_model_reserve else 0.)
        gaps = [math.hypot(obs.pose.x-c.x, obs.pose.y-c.y)-p.robot_radius-c.radius
                for c in obs.pedestrians]
        self.floors = [min(self.target,g) for g in gaps]
        self.active = any(0 < g < self.target for g in gaps)
        self.valid_start = all(g > 0 for g in gaps)
        self.minimum = math.inf

    @property
    def restored(self):
        return all(g >= self.target-self.tolerance for g in self.floors)

    def check(self, obs, start, end, before, after, arc_error, command, duration):
        p = self.p
        if not self.valid_start or len(before)!=len(self.floors) or len(after)!=len(before):
            return False
        static = obs.half_width-max(abs(start.y),abs(end.y))-p.robot_radius-arc_error
        for c in obs.obstacles:
            static = min(static,segment_distance((start.x-c.x,start.y-c.y),
                (end.x-c.x,end.y-c.y))-p.robot_radius-c.radius-arc_error)
        if static < p.safety_margin:
            return False
        next_floors=[]
        self.minimum=min(self.minimum,static)
        for floor,a,b in zip(self.floors,before,after):
            swept = segment_distance((start.x-a.x,start.y-a.y),
                (end.x-b.x,end.y-b.y))-p.robot_radius-a.radius-arc_error
            endpoint = math.hypot(end.x-b.x,end.y-b.y)-p.robot_radius-b.radius
            if floor < self.target:
                # Certify nondecreasing distance over this constant-twist /
                # linear-person interval. d(r dot v_rel)/dt >= -|r| |v omega|.
                rx,ry=start.x-a.x,start.y-a.y
                ux,uy=(b.x-a.x)/duration,(b.y-a.y)/duration
                vx=command.v*math.cos(start.yaw)-ux
                vy=command.v*math.sin(start.yaw)-uy
                radius_bound=math.hypot(rx,ry)+(abs(command.v)+math.hypot(ux,uy))*duration
                derivative_lower=rx*vx+ry*vy-radius_bound*abs(command.v*command.omega)*duration
                if derivative_lower >= -1e-12:
                    swept=math.hypot(rx,ry)-p.robot_radius-a.radius
            if swept <= 0 or swept < floor-self.tolerance:
                return False
            self.minimum=min(self.minimum,swept)
            next_floors.append(max(floor,min(self.target,endpoint)))
        self.floors=next_floors
        return True
