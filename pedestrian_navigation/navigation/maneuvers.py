"""Current-geometry lane primitive, shared by both pedestrian models."""
import math
from .recovery_planning import reachable_command


def lane_command(pose,lane,goal,previous,dt,p,cap):
    direction=1 if goal[0]>=pose.x else -1
    base=0.0 if direction==1 else math.pi
    lateral=lane-pose.y
    if abs(lateral)>.15:
        # Turn slightly away from forward progress, so a person approaching
        # head-on does not lose lead time while the robot starts its sidestep.
        desired_heading=base+direction*math.copysign(1.8,lateral)
    else:
        desired_heading=base+direction*math.atan2(2*lateral,1.0)
    error=math.atan2(math.sin(desired_heading-pose.yaw),math.cos(desired_heading-pose.yaw))
    return reachable_command(previous,cap,6*error,dt,p,cap)
