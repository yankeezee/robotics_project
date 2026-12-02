"""Use the project's Webots rover, lidar tracker and planners with live HuNavSim actors."""
import json
import math
import os
from pathlib import Path
import sys
from dataclasses import replace

from controller import Supervisor
from geometry_msgs.msg import Point, Pose as RosPose
from hunav_msgs.msg import Agent, AgentBehavior
from hunav_msgs.srv import ComputeAgents
import rclpy

PROJECT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(PROJECT))
from navigation.core import Circle, Command, Observation, Parameters, Pose, brake, clearance, segment_distance, wheel_speeds
from navigation.lidar_perception import LidarPerception, SensorConfig, WheelOdometry, lidar_frame_error, local_to_map
from navigation.predictive import PredictivePlanner
from navigation.reactive import ReactivePlanner
from navigation.routing import static_route


def load_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def write_json(path, value):
    path.write_text(json.dumps(value, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def cylinder(definition, circle, color, height, collision_height):
    return f"""DEF {definition} Solid {{
      translation {circle.x} {circle.y} {collision_height / 2}
      children [ Transform {{ translation 0 0 {(height-collision_height)/2} children [
        Shape {{ appearance PBRAppearance {{ baseColor {color} roughness 1 }}
                 geometry Cylinder {{ radius {circle.radius} height {height} subdivision 32 }} }}
      ] }} ]
      boundingObject Cylinder {{ radius {circle.radius} height {collision_height} }}
    }}"""


class HumanMotion:
    def __init__(self, spec, radius, obstacles, dt_ns):
        rclpy.init()
        self.node = rclpy.create_node("pednav_study")
        self.client = self.node.create_client(ComputeAgents, "/compute_agents")
        if not self.client.wait_for_service(timeout_sec=15):
            raise RuntimeError("Missing HuNavSim compute service")
        self.dt_ns = dt_ns
        self.obstacles = obstacles
        self.starts_at = spec["starts_at"]
        self.wall_y = spec["half_width"] if spec["family"] == "oncoming" else None
        self.request = ComputeAgents.Request()
        self.request.current_agents.header.frame_id = "map"
        self.request.robot = Agent(id=0, type=Agent.ROBOT, name="rover", group_id=-1, radius=radius)
        self.people = []
        for item in spec["actors"]:
            person = Agent(id=item["id"], type=Agent.PERSON, name=f"pedestrian_{item['id']}",
                           group_id=item["group"], radius=item.get("behavior_radius",item["radius"]),
                           desired_velocity=spec["pedestrian_speed"], goal_radius=0.15)
            self.set_pose(person, *item["start"], item["heading"])
            person.velocity.linear.x = spec["pedestrian_speed"] * math.cos(item["heading"])
            person.velocity.linear.y = spec["pedestrian_speed"] * math.sin(item["heading"])
            person.linear_vel = spec["pedestrian_speed"]
            goals = []
            for waypoint in (*item.get("via", []), item["goal"]):
                goal = RosPose()
                goal.position.x, goal.position.y = map(float, waypoint)
                goal.orientation.w = 1.0
                goals.append(goal)
            person.goals = goals
            person.behavior = AgentBehavior(
                type=AgentBehavior.BEH_REGULAR, configuration=AgentBehavior.BEH_CONF_CUSTOM,
                social_force_factor=5.0, goal_force_factor=2.0, obstacle_force_factor=10.0,
                other_force_factor=20.0,
            )
            self.people.append(person)
        self.call_count = 0

    @staticmethod
    def set_pose(agent, x, y, yaw):
        agent.position.position.x = float(x)
        agent.position.position.y = float(y)
        agent.position.orientation.z = math.sin(yaw/2)
        agent.position.orientation.w = math.cos(yaw/2)
        agent.yaw = yaw

    def step(self, frame, time_s, pose, velocity):
        if time_s < self.starts_at:
            return
        robot = self.request.robot
        self.set_pose(robot, pose.x, pose.y, pose.yaw)
        robot.velocity.linear.x, robot.velocity.linear.y = velocity[0], velocity[1]
        robot.velocity.angular.z = velocity[5]
        robot.linear_vel = math.hypot(*velocity[:2])
        for person in self.people:
            x, y = person.position.position.x, person.position.position.y
            obstacle_points = []
            for obstacle in self.obstacles:
                dx, dy = x-obstacle.x, y-obstacle.y
                distance = math.hypot(dx, dy)
                if 0 < distance < 1.6:
                    obstacle_points.append(Point(x=obstacle.x+dx/distance*obstacle.radius,
                                                 y=obstacle.y+dy/distance*obstacle.radius))
            if self.wall_y is not None:
                obstacle_points.extend(Point(x=float(x),y=float(wall)) for wall in (-self.wall_y, self.wall_y)
                                       if abs(y-wall) < 1.6)
            person.closest_obs = obstacle_points
        stamp = self.request.current_agents.header.stamp
        stamp.sec, stamp.nanosec = divmod(1_000_000_000 + frame*self.dt_ns, 1_000_000_000)
        self.request.current_agents.agents = self.people
        future = self.client.call_async(self.request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=4.0)
        result = future.result()
        if result is None:
            raise RuntimeError(f"No HuNavSim reply at frame {frame}")
        updates = {person.id: person for person in result.updated_agents.agents}
        if set(updates) != {person.id for person in self.people}:
            raise RuntimeError("HuNavSim actor identity changed")
        for person in self.people:
            update = updates[person.id]
            x, y = update.position.position.x, update.position.position.y
            if not all(map(math.isfinite, (x, y, update.yaw))):
                raise RuntimeError("Non-finite HuNavSim output")
            self.set_pose(person, x, y, update.yaw)
            person.velocity = update.velocity
            person.linear_vel = update.linear_vel
            person.angular_vel = update.angular_vel
        self.call_count += 1


def run(supervisor):
    case = load_json(Path(os.environ["STUDY_CASE"]))
    output = Path(os.environ["STUDY_OUTPUT"])
    p = Parameters(**load_json(PROJECT/"config/visibility_pilot.json"))
    p = replace(p, timeout=case["timeout"])
    sensor = SensorConfig(**load_json(PROJECT/"config/lidar_perception.json"))
    step = int(supervisor.getBasicTimeStep())
    dt = step / 1000
    planner = PredictivePlanner(p) if case["forecast"] else ReactivePlanner(p)
    if case.get("capture"):
        label = f"{case['family'].title()} | {case['visibility']} | HuNavSim"
        supervisor.setLabel(0, label, 0.02, 0.02, 0.06, 0xFFFFFF)
    robot = supervisor.getSelf()
    start = Pose(*case["start"])
    robot.getField("translation").setSFVec3f([start.x, start.y, 0])
    robot.getField("rotation").setSFRotation([0, 0, 1, start.yaw])
    robot.resetPhysics()
    motors = [supervisor.getDevice(name) for name in ("left wheel motor", "right wheel motor")]
    for motor in motors:
        motor.setPosition(float("inf"))
        motor.setVelocity(0)
        motor.getPositionSensor().enable(step)
    lidar = supervisor.getDevice("navigation lidar")
    lidar.enable(step)
    lidar.enablePointCloud()
    gyro = supervisor.getDevice("odometry gyro")
    gyro.enable(step)
    camera = supervisor.getDevice("front camera")
    if case.get("capture"):
        camera.enable(step)
    if lidar.getHorizontalResolution() != sensor.horizontal_resolution:
        raise RuntimeError("Mismatched hardware and tracker resolution")
    root = supervisor.getRoot().getField("children")
    obstacles = tuple(Circle(*item[:3]) for item in case["obstacles"])
    for index, (circle, spec) in enumerate(zip(obstacles, case["obstacles"])):
        root.importMFNodeFromString(-1, cylinder(f"WALL_{index}", circle, "0.91 0.51 0.24", spec[3], 0.3))
    for actor in case["actors"]:
        circle = Circle(*actor["start"], actor["radius"])
        root.importMFNodeFromString(-1, cylinder(f"PERSON_{actor['id']}", circle, "0.29 0.73 0.96", 0.9, 0.9))
    actor_nodes = [supervisor.getFromDef(f"PERSON_{a['id']}") for a in case["actors"]]
    route = static_route((start.x, start.y), tuple(case["goal"]), obstacles, case["half_width"], p)
    for _ in range(8):
        if supervisor.step(step) == -1:
            raise RuntimeError("Simulation ended during settling")
    write_json(output/"initial_state.json", {
        "position": robot.getPosition(),
        "orientation": robot.getOrientation(),
        "velocity": robot.getVelocity(),
        "wheel_positions": [motor.getPositionSensor().getValue() for motor in motors],
    })
    if case.get("capture"):
        supervisor.exportImage(str(output/"scene.png"), 100)
    human = HumanMotion(case, p.robot_radius, obstacles, step * 1_000_000)
    perception = LidarPerception(sensor)
    wheels = [motor.getPositionSensor().getValue() for motor in motors]
    odometry = WheelOdometry(start, *wheels, p.wheel_radius, p.wheel_separation)
    gyro_z = gyro.getValues()[2]
    previous = Command()
    previous_truth = None
    waypoint = 0
    outcome = None
    min_gap = math.inf
    min_obstacle_gap = math.inf
    closest_time = first_raw = first_track = first_motion_track = first_motion_track_any = None
    invalid, frame, wall_conflict_intervals, boundary_conflict_intervals, cap_steps = 0, 0, 0, 0, 0
    pair_conflict_intervals = 0
    budget = p.max_speed if not case["slowing"] else case["slow_cap"]
    with (output/"trace.jsonl").open("w", encoding="utf-8") as trace:
        while outcome is None:
            t = frame * dt
            position, orientation, velocity = robot.getPosition(), robot.getOrientation(), robot.getVelocity()
            pose = Pose(*position[:2], math.atan2(orientation[3], orientation[0]))
            actual_actors = [Circle(*node.getPosition()[:2], a["radius"]) for node, a in zip(actor_nodes, case["actors"])]
            wheels = [motor.getPositionSensor().getValue() for motor in motors]
            measured_gyro = gyro.getValues()[2]
            estimated_pose = odometry.update(*wheels, yaw_increment=0 if not frame else (gyro_z+measured_gyro)*dt/2)
            gyro_z = measured_gyro
            cloud = lidar.getPointCloud()
            raw = [(float(point.x), float(point.y), float(point.z)) if all(math.isfinite(z) for z in (point.x, point.y, point.z)) else None for point in (cloud or [])]
            error = lidar_frame_error(raw, sensor.horizontal_resolution)
            valid = error is None
            invalid += not valid
            local_points = [point[:2] if point is not None else None for point in raw]
            if valid:
                tracks, ids = perception.update(t, estimated_pose, local_points, obstacles, case["half_width"])
            else:
                tracks, ids = (), ()
            # Truth association is logged after sensing and is not used by the planners.
            mapped = [local_to_map(point, pose) for point in local_points if point is not None]
            mapped = [
                (x,y) for x,y in mapped
                if all(abs(math.hypot(x-o[0],y-o[1])-o[2]) > 0.045
                       for o in case["obstacles"] if o[3] >= sensor.lidar_height_m)
            ]
            returns = [sum(abs(math.hypot(x-a.x,y-a.y)-a.radius) <= 0.055 for x,y in mapped) for a in actual_actors]
            actor_matched = [any(math.dist((person.x, person.y),(track.x, track.y)) <= 0.35 for track in tracks) for person in actual_actors]
            if returns[0] >= 3 and first_raw is None:
                first_raw = t
            if actor_matched[0] and returns[0] >= 3:
                if first_track is None:
                    first_track = t
                if t >= case["starts_at"] and first_motion_track is None:
                    first_motion_track = t
            if t >= case["starts_at"] and first_motion_track_any is None and any(m and n >= 3 for m,n in zip(actor_matched, returns)):
                first_motion_track_any = t
            while waypoint < len(route)-1 and (math.dist((estimated_pose.x, estimated_pose.y),route[waypoint]) < 0.08
                    or (estimated_pose.x >= route[waypoint][0] and abs(estimated_pose.y-route[waypoint][1]) <= 0.25)):
                waypoint += 1
            goal_distance = math.dist((pose.x,pose.y), case["goal"])
            gap = clearance(pose, actual_actors, p.robot_radius)
            obstacle_gap = min(clearance(pose, obstacles, p.robot_radius),
                               case["half_width"]-abs(pose.y)-p.robot_radius)
            if previous_truth is not None:
                old_pose, old_actors = previous_truth
                for a, old in zip(actual_actors, old_actors):
                    gap = min(gap, segment_distance((old_pose.x-old.x, old_pose.y-old.y),
                                                    (pose.x-a.x, pose.y-a.y))-p.robot_radius-a.radius)
                for o in obstacles:
                    obstacle_gap = min(obstacle_gap, segment_distance((old_pose.x-o.x, old_pose.y-o.y),
                                                                       (pose.x-o.x, pose.y-o.y))-p.robot_radius-o.radius)
            if gap < min_gap:
                closest_time = t
                min_gap = gap
            min_obstacle_gap = min(min_obstacle_gap, obstacle_gap)
            wall_conflict_intervals += int(any(
                math.dist((a.x,a.y),(o.x,o.y)) < a.radius+o.radius-0.01 for a in actual_actors for o in obstacles))
            boundary_conflict_intervals += int(any(abs(a.y)+a.radius > case["half_width"]+0.01 for a in actual_actors))
            if len(actual_actors) == 2:
                a,b = actual_actors
                pair_conflict_intervals += math.dist((a.x,a.y),(b.x,b.y)) < a.radius+b.radius-0.01
            if min(gap, obstacle_gap) <= 0:
                outcome = "pedestrian_collision" if gap <= 0 else "obstacle_collision"
            elif goal_distance <= p.goal_tolerance:
                outcome = "success"
            elif t >= p.timeout:
                outcome = "timeout"
            cap_active = case["slowing"] and case["slow_zone"][0] <= estimated_pose.x <= case["slow_zone"][1]
            cap_steps += cap_active
            if outcome:
                command = Command()
            elif not valid:
                command = brake(previous, dt, p)
            else:
                active = replace(p, max_speed=budget) if cap_active else p
                planner.p = planner.passing.p = active
                obs = Observation(t, estimated_pose, tuple(case["goal"]), tracks, obstacles,
                                  case["half_width"], route[waypoint], ids)
                command = planner.command(obs, previous, dt)
            estimated_v = planner.diagnostics.get("estimated_pedestrian_velocity_m_s", []) if valid and not outcome else []
            sample = {
                "t": t, "robot": [pose.x,pose.y,pose.yaw],
                "pedestrians": [[a["id"], circle.x,circle.y,circle.radius] for a,circle in zip(case["actors"],actual_actors)],
                "tracks": [[track_id, c.x,c.y,c.radius] for track_id,c in zip(ids,tracks)],
                "velocities": [[track_id, vx, vy] for track_id, (vx,vy) in zip(ids,estimated_v)],
                "scan_valid": valid, "scan_error": error, "pedestrian_returns": returns[0],
                "returns_by_actor": returns, "matched_by_actor": actor_matched,
                "ranges": [math.hypot(*point) if point is not None else None for point in raw],
                "command": [command.v,command.omega], "speed": math.hypot(*velocity[:2]),
                "gap": gap, "obstacle_gap": obstacle_gap, "waypoint": list(route[waypoint]),
                "cap_active": cap_active, "planner_mode": "terminated" if outcome else ("sensor_braking" if not valid else planner.diagnostics["mode"]),
            }
            trace.write(json.dumps(sample, separators=(",", ":"), allow_nan=False)+"\n")
            if case.get("capture") and frame % 12 == 0:
                camera.saveImage(str(output/f"camera-{frame:04d}.jpg"), 87)
            if case.get("capture") and frame in (round(case["starts_at"]/dt), round((case["starts_at"]+0.9)/dt), round((case["starts_at"]+2.3)/dt)):
                supervisor.exportImage(str(output/f"scene-{frame:04d}.png"), 94)
            if outcome:
                break
            for motor, target in zip(motors, wheel_speeds(command,p)):
                motor.setVelocity(target)
            human.step(frame, t, pose, velocity)
            for node, person in zip(actor_nodes, human.people):
                pxy = person.position.position
                node.getField("translation").setSFVec3f([pxy.x,pxy.y,0.45])
            previous_truth = (pose, actual_actors)
            previous = command
            frame += 1
            if supervisor.step(step) == -1:
                raise RuntimeError("Webots ended before trial outcome")
    metrics = {
        "case_id": case["case_id"], "family": case["family"], "block": case["block"],
        "visibility": case["visibility"], "forecast": case["forecast"], "slowing": case["slowing"],
        "outcome": outcome, "elapsed_s": t, "min_pedestrian_clearance_m": min_gap,
        "min_obstacle_clearance_m": min_obstacle_gap,
        "meets_margin": outcome == "success" and min_gap >= p.safety_margin,
        "frames": frame + 1, "invalid_lidar_frames": invalid, "hunav_calls": human.call_count,
        "first_return_s": first_raw, "first_track_s": first_track, "first_moving_track_s": first_motion_track,
        "first_moving_track_any_s":first_motion_track_any,
        "closest_time_s": closest_time,
        "observed_lead_s": closest_time-first_motion_track if first_motion_track is not None else None,
        "pedestrian_obstacle_overlap_frames": wall_conflict_intervals, "cap_steps": cap_steps,
        "pedestrian_boundary_overlap_frames": boundary_conflict_intervals,
        "pedestrian_pair_overlap_frames": pair_conflict_intervals,
        "route": route,
    }
    write_json(output/"summary.json", metrics)
    print("TRIAL_RESULT "+json.dumps(metrics, allow_nan=False), flush=True)
    human.node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    supervisor = Supervisor()
    try:
        run(supervisor)
    except Exception:
        import traceback
        traceback.print_exc()
        Path(os.environ["STUDY_OUTPUT"], "fault.txt").write_text(traceback.format_exc(), encoding="utf-8")
        supervisor.simulationQuit(1)
    else:
        supervisor.simulationQuit(0)
