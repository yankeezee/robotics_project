"""Sensor-only obstacle tracks and wheel odometry; no simulator scene access.

Unmapped scan clusters are obstacle hypotheses, NOT semantic human detections.
The known static map and calibrated initial robot pose remain explicit priors.
"""
from dataclasses import dataclass,asdict
import math
import numpy as np
from .core import Circle,Command,Pose,advance


@dataclass(frozen=True)
class SensorConfig:
    horizontal_resolution: int = 360
    field_of_view_rad: float = math.pi
    max_range_m: float = 5.
    lidar_height_m: float = .75
    range_noise_std_m: float = .01
    cluster_jump_m: float = .15
    minimum_cluster_points: int = 3
    static_filter_m: float = .05
    nominal_obstacle_radius_m: float = .25
    radius_reserve_m: float = .03
    association_gate_m: float = .45
    max_track_speed_m_s: float = 1.2
    lost_track_ttl_s: float = .512
    lost_radius_growth_m_s: float = .15


class WheelOdometry:
    def __init__(self,pose,left,right,wheel_radius,track_width):
        self.pose=pose
        self.left,self.right=left,right
        self.radius,self.width=wheel_radius,track_width
    def update(self,left,right,yaw_increment=None):
        dl,dr=self.radius*(left-self.left),self.radius*(right-self.right)
        turn=(dr-dl)/self.width if yaw_increment is None else yaw_increment
        self.pose=advance(self.pose,Command((dl+dr)/2,turn),1.)
        self.left,self.right=left,right
        return self.pose


def local_to_map(point,pose):
    c,s=math.cos(pose.yaw),math.sin(pose.yaw)
    return pose.x+c*point[0]-s*point[1],pose.y+s*point[0]+c*point[1]


def fit_cluster(points,sensor_origin,cfg):
    a=np.asarray(points,float);mean=a.mean(axis=0)
    # Centre the least-squares system to avoid poor conditioning in map coords.
    q=a-mean
    matrix=np.column_stack((2*q[:,0],2*q[:,1],np.ones(len(q))))
    solution,_,rank,_=np.linalg.lstsq(matrix,(q*q).sum(axis=1),rcond=None)
    radius2=solution[2]+solution[0]**2+solution[1]**2
    radius=math.sqrt(max(0.,radius2));centre=mean+solution[:2]
    residual=float(np.sqrt(np.mean((np.linalg.norm(a-centre,axis=1)-radius)**2)))
    if rank==3 and .12<=radius<=.45 and residual<=.035:
        return Circle(float(centre[0]),float(centre[1]),radius+cfg.radius_reserve_m),'circle_fit'
    span=float(np.linalg.norm(a.max(axis=0)-a.min(axis=0)))
    if span>.8:
        return Circle(float(mean[0]),float(mean[1]),max(np.linalg.norm(a-mean,axis=1))+cfg.radius_reserve_m),'merged_cluster'
    # Small partial arcs need a declared size prior, not a ground-truth radius.
    direction=mean-np.asarray(sensor_origin)
    direction/=max(float(np.linalg.norm(direction)),1e-9)
    centre=mean+cfg.nominal_obstacle_radius_m*direction
    return Circle(float(centre[0]),float(centre[1]),cfg.nominal_obstacle_radius_m+cfg.radius_reserve_m),'size_prior'


class LidarPerception:
    def __init__(self,cfg=SensorConfig()):
        self.cfg=cfg
        self.tracks={}
        self.next_id=0
        self.last_time=None
        self.diagnostics={}

    def update(self,time,pose,local_points,static_obstacles,half_width):
        if self.last_time is not None and time<=self.last_time:
            raise ValueError('Sensor timestamps must increase')
        cfg=self.cfg;clusters=[];current=[];last=None;map_points=[];filtered=0
        for point in local_points:
            valid=point is not None and all(math.isfinite(v) for v in point) and .05<math.hypot(*point)<cfg.max_range_m
            xy=local_to_map(point,pose) if valid else None
            mapped=valid and (abs(abs(xy[1])-half_width)<cfg.static_filter_m or
                any(abs(math.dist(xy,(c.x,c.y))-c.radius)<cfg.static_filter_m for c in static_obstacles))
            if mapped:filtered+=1
            if not valid or mapped or (last is not None and math.dist(last,xy)>cfg.cluster_jump_m):
                if len(current)>=cfg.minimum_cluster_points:clusters.append(current)
                current=[]
            if valid and not mapped:current.append(xy);map_points.append(xy)
            last=xy if valid and not mapped else None
        if len(current)>=cfg.minimum_cluster_points:clusters.append(current)
        detections=[];fit_modes=[]
        for cluster in clusters:
            circle,method=fit_cluster(cluster,(pose.x,pose.y),cfg)
            detections.append(circle);fit_modes.append(method)
        self.tracks={key:t for key,t in self.tracks.items() if time-t['seen']<=cfg.lost_track_ttl_s}
        pairs=[]
        for key,t in self.tracks.items():
            age=time-t['seen'];pred=(t['x']+age*t['vx'],t['y']+age*t['vy'])
            for j,c in enumerate(detections):
                dist=math.dist(pred,(c.x,c.y))
                if dist<=cfg.association_gate_m: pairs.append((dist,key,j))
        assigned={};used=set()
        for _,key,j in sorted(pairs):
            if key in assigned or j in used:continue
            assigned[key]=j;used.add(j)
        for key,j in assigned.items():
            old=self.tracks[key];c=detections[j];dt=time-old['seen']
            vx,vy=(c.x-old['x'])/dt,(c.y-old['y'])/dt
            speed=math.hypot(vx,vy);factor=min(1.,cfg.max_track_speed_m_s/max(speed,1e-9))
            self.tracks[key]=dict(x=c.x,y=c.y,radius=c.radius,vx=.65*vx*factor+.35*old['vx'],
                vy=.65*vy*factor+.35*old['vy'],seen=time,hits=old['hits']+1)
        for j,c in enumerate(detections):
            if j in used:continue
            key=f'track_{self.next_id:04d}';self.next_id+=1
            self.tracks[key]=dict(x=c.x,y=c.y,radius=c.radius,vx=0.,vy=0.,seen=time,hits=1)
        ids=tuple(sorted(self.tracks));circles=[];states=[]
        for key in ids:
            t=self.tracks[key];age=time-t['seen']
            c=Circle(t['x']+age*t['vx'],t['y']+age*t['vy'],t['radius']+age*cfg.lost_radius_growth_m_s)
            circles.append(c);states.append(dict(id=key,**asdict(c),age_s=age,observed=age<1e-8,hits=t['hits']))
        self.diagnostics=dict(time_s=time,detection_count=len(detections),track_count=len(ids),
            static_points_filtered=filtered,cluster_fit_modes=fit_modes,tracks=states,
            detections=[asdict(c) for c in detections])
        self.last_time=time
        return tuple(circles),ids
