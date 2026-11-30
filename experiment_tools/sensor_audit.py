"""Offline evaluation only: raw scan replay and ground-truth error metrics."""
import csv,json,math,statistics,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'pedestrian_navigation'))
from navigation.core import Circle,Pose
from navigation.lidar_perception import SensorConfig,LidarPerception,WheelOdometry,local_to_map
from run_interactive import audit as audit_motion

def read_lines(p):return [json.loads(x) for x in p.read_text().splitlines()]

def audit_sensor_run(base):
    base=Path(base);t=next(base.glob('00_*'))
    result={'motion':audit_motion(base,'ground_truth.jsonl')}
    config=json.loads((base/'run_config.json').read_text())
    obs=read_lines(t/'observations.jsonl');truth=read_lines(t/'ground_truth.jsonl')
    assert len(obs)==len(truth)
    if config.get('perception')!='lidar':
        assert obs==truth,'Oracle observations differ from evaluator state'
        result['mode']='oracle';return result
    meta=json.loads((t/'sensor_metadata.json').read_text());cfg=SensorConfig(**meta['config'])
    settings=config['parameters'];odo=WheelOdometry(Pose(**meta['initial_pose']),*meta['initial_encoder_rad'],settings['wheel_radius'],settings['wheel_separation'])
    perception=LidarPerception(cfg);scans=read_lines(t/'sensors.jsonl')
    assert len(scans)==len(obs)
    position_errors=[];heading_errors=[];track_errors=[];visible=detected=unmatched=0
    observed_tracks=ghost_tracks=0
    previous_time=0.;previous_gyro=meta.get('initial_gyro_z_rad_s')
    for s,o,g in zip(scans,obs,truth):
        assert abs(s['time_s']-o['time'])<1e-8 and abs(g['time']-o['time'])<1e-8
        for point,body in zip(s['point_cloud_sensor_m'],s['local_points_m']):
            assert (point is None and body is None) or point[:2]==body
        current_gyro=s.get('gyro_z_rad_s')
        delta=.5*(previous_gyro+current_gyro)*(s['time_s']-previous_time) if current_gyro is not None else None
        pose=odo.update(*s['encoder_rad'],yaw_increment=delta)
        previous_time=s['time_s'];previous_gyro=current_gyro
        assert max(abs(a-b) for a,b in zip((pose.x,pose.y,pose.yaw),o['pose'].values()))<1e-8
        circles,ids=perception.update(s['time_s'],pose,s['local_points_m'],tuple(Circle(**c) for c in o['obstacles']),o['half_width'])
        assert ids==tuple(o['pedestrian_ids'])
        assert all(key.startswith('track_') for key in ids)
        for c,expected in zip(circles,o['pedestrians']):
            assert max(abs(a-expected[k]) for k,a in [('x',c.x),('y',c.y),('radius',c.radius)])<1e-8
        assert len(circles)==len(o['pedestrians'])
        gt_pose=Pose(**g['pose']);position_errors.append(math.hypot(pose.x-gt_pose.x,pose.y-gt_pose.y))
        heading_errors.append(abs(math.atan2(math.sin(pose.yaw-gt_pose.yaw),math.cos(pose.yaw-gt_pose.yaw))))
        # Visible references require >=3 actual scan hits on the true cylinder.
        world_points=[local_to_map(p,gt_pose) for p in s['local_points_m'] if p is not None]
        visible_ids={i for i,c in enumerate(g['pedestrians']) if sum(abs(math.dist(p,(c['x'],c['y']))-c['radius'])<.05 for p in world_points)>=3}
        visible+=len(visible_ids)
        detections=s['perception']['detections'];pairs=sorted((math.dist((d['x'],d['y']),(c['x'],c['y'])),j,i) for j,d in enumerate(detections) for i,c in enumerate(g['pedestrians']))
        used_d=set();used_g=set()
        for dist,j,i in pairs:
            if dist>.5 or j in used_d or i in used_g:continue
            used_d.add(j);used_g.add(i);track_errors.append(dist)
        detected+=len(used_g & visible_ids);unmatched+=len(detections)-len(used_d)
        observed_tracks+=sum(v['observed'] for v in s['perception']['tracks'])
        ghost_tracks+=sum(not v['observed'] for v in s['perception']['tracks'])
    result.update(mode='lidar',raw_to_observation_replay_verified=True,frames=len(scans),
        odometry_position_rmse_m=math.sqrt(statistics.mean(e*e for e in position_errors)),
        odometry_max_position_error_m=max(position_errors),heading_mean_abs_error_rad=statistics.mean(heading_errors),
        matched_detection_position_rmse_m=math.sqrt(statistics.mean(e*e for e in track_errors)) if track_errors else None,
        visible_person_frames=visible,detected_visible_person_frames=detected,
        visible_person_detection_coverage=detected/visible if visible else None,
        unmatched_cluster_detections=unmatched,observed_track_frames=observed_tracks,ghost_track_frames=ghost_tracks)
    return result
