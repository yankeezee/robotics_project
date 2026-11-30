import math
import pytest
from navigation.core import Circle,Pose
from navigation.lidar_perception import LidarPerception,SensorConfig,WheelOdometry

def scan(circles,cfg=SensorConfig()):
    points=[]
    for i in range(cfg.horizontal_resolution):
        theta=cfg.field_of_view_rad/2-i*cfg.field_of_view_rad/(cfg.horizontal_resolution-1)
        u=(math.cos(theta),math.sin(theta));hits=[]
        for c in circles:
            projected=c.x*u[0]+c.y*u[1]
            delta=c.radius**2-(c.x*c.x+c.y*c.y-projected**2)
            if delta>=0 and projected-math.sqrt(delta)>.05:hits.append(projected-math.sqrt(delta))
        r=min(hits) if hits else math.inf
        points.append((r*u[0],r*u[1]) if r<cfg.max_range_m else None)
    return points

def test_occluded_and_rear_objects_do_not_get_oracle_detections():
    p=LidarPerception();circles,ids=p.update(0,Pose(0,0,0),scan([Circle(2,0,.25),Circle(4,0,.25),Circle(-2,0,.25)]),(),1.6)
    assert len(circles)==1 and ids==('track_0000',)
    assert abs(circles[0].x-2)<.02
    assert .25<=circles[0].radius<=.30

def test_association_persists_without_simulator_ids_and_expires_after_occlusion():
    p=LidarPerception();pose=Pose(0,0,0)
    _,ids=p.update(0,pose,scan([Circle(2,0,.25)]),(),1.6)
    _,later=p.update(.064,pose,scan([Circle(1.97,.01,.25)]),(),1.6)
    assert ids==later
    ghosts,ids2=p.update(.256,pose,[None]*360,(),1.6)
    assert ids2==ids and len(ghosts)==1 and not p.diagnostics['tracks'][0]['observed']
    assert p.update(.8,pose,[None]*360,(),1.6)==((),())

def test_known_map_surfaces_are_filtered_without_dynamic_truth():
    p=LidarPerception();c=Circle(2,0,.3)
    assert p.update(0,Pose(0,0,0),scan([c]),(c,),1.6)==((),())
    assert p.diagnostics['static_points_filtered']>0

def test_map_transform_uses_provided_odometry_pose():
    p=LidarPerception();c,_=p.update(0,Pose(1,2,math.pi/2),scan([Circle(2,0,.25)]),(),8.)
    assert c[0].x==pytest.approx(1,abs=.02)
    assert c[0].y==pytest.approx(4,abs=.02)

def test_wheel_odometry_straight_and_in_place_turn():
    p=WheelOdometry(Pose(1,2,0),0,0,.08,.42)
    assert p.update(1,1).x==pytest.approx(1.08)
    q=p.update(0,2)
    assert q.x==pytest.approx(1.08) and q.y==pytest.approx(2.)
    assert q.yaw==pytest.approx(.16/.42)

def test_scan_replay_is_deterministic_and_rejects_time_reversal():
    a,b=LidarPerception(),LidarPerception()
    for i in range(5):
        points=scan([Circle(2-i*.03,.1,.25)])
        assert a.update(i*.064,Pose(0,0,0),points,(),1.6)==b.update(i*.064,Pose(0,0,0),points,(),1.6)
    with pytest.raises(ValueError):a.update(.1,Pose(0,0,0),[],(),1.6)


def test_gyro_yaw_can_replace_slipping_wheel_heading_without_true_pose():
    p=WheelOdometry(Pose(0,0,0),0,0,.08,.42)
    # Wheels disagree on rotation, but an independent gyro reports no yaw.
    q=p.update(0,2,yaw_increment=0.)
    assert q.yaw==pytest.approx(0.) and q.x==pytest.approx(.08)
    assert q.y==pytest.approx(0.)
