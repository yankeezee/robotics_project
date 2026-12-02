"""Use tracked motion to trigger and rank timed lateral approaches."""

from collections import deque
import math

from navigation.conflict_passing import ConflictPassing, STEP, relevant_gap
from navigation.core import Command, advance, brake, segment_distance


MANEUVER_HORIZON = 6.0
TRACK_RANGE = 4.0


def bounded(value, desired, change):
    return min(value + change, max(value - change, desired))


class TrajectoryPassing(ConflictPassing):
    def __init__(self, start, goal, parameters):
        super().__init__(start, goal, parameters, conflict_trigger=True, local_release=True)
        self.track_history = {}

    def update_tracks(self, obs):
        current = {}
        people = []
        for key, person in zip(obs.pedestrian_ids, obs.pedestrians):
            history = self.track_history.get(key, deque())
            history.append((obs.time, person.x, person.y))
            while obs.time - history[0][0] > 0.64:
                history.popleft()
            stamp, x, y = history[0]
            duration = obs.time - stamp
            vx = vy = 0.0
            if duration >= 0.24:
                vx, vy = (person.x - x) / duration, (person.y - y) / duration
                scale = max(1.0, math.hypot(vx, vy))
                vx, vy = vx / scale, vy / scale
            current[key] = history
            people.append((person, vx, vy))
        self.track_history = current
        self.people = people
        return people

    def passing_traffic(self, obs, people):
        return [row for row in people
                if math.hypot(row[0].x - obs.pose.x, row[0].y - obs.pose.y) <= TRACK_RANGE]

    def rollout(self, pose, command, target):
        """Approximate a feasible turn and drive, retaining speed and yaw limits."""
        p = self.parameters
        path = [(pose.x, pose.y)]
        for _ in range(round(MANEUVER_HORIZON / STEP)):
            dx, dy = target[0] - pose.x, target[1] - pose.y
            error = math.remainder(math.atan2(dy, dx) - pose.yaw, 2 * math.pi)
            remaining = math.hypot(dx, dy)
            if remaining <= 0.09:
                command = brake(command, STEP, p)
            else:
                speed = min(p.max_speed, math.sqrt(2 * p.max_acceleration * max(0, remaining - 0.05)))
                desired_speed = speed * max(0.0, math.cos(error)) ** 4
                desired_turn = max(-p.max_turn_rate, min(p.max_turn_rate, 2.5 * error))
                v = bounded(command.v, desired_speed, p.max_acceleration * STEP)
                omega = bounded(command.omega, desired_turn, p.max_angular_acceleration * STEP)
                peak = abs(v) + abs(omega) * p.wheel_separation / 2
                scale = max(1.0, peak / (p.wheel_radius * p.max_wheel_speed))
                command = Command(v / scale, omega / scale)
            pose = advance(pose, command, STEP)
            path.append((pose.x, pose.y))
        return path

    def approaching_constriction(self, obs, traffic):
        # A tracked oncoming person can turn around the map screen, so reserve maneuver
        # time when longitudinal progress predicts a meeting at the shared passage.
        if not super().passing_traffic(obs, traffic):
            return False
        x = obs.pose.x
        return any(
            0 < self.direction * (person.x - x)
            <= MANEUVER_HORIZON * (self.parameters.max_speed - self.direction * vx)
            and self.direction * vx < -0.10
            for person, vx, _ in traffic
        )

    def select_target(self, obs, traffic, previous):
        p = self.parameters
        position = (obs.pose.x, obs.pose.y)
        nominal = self.rollout(obs.pose, previous, obs.waypoint or obs.goal)
        direct = relevant_gap(nominal, traffic, p.robot_radius)
        stop = self.brake_gap(obs.pose, traffic, previous, MANEUVER_HORIZON)
        nearest = min(math.hypot(person.x - position[0], person.y - position[1]) - person.radius - p.robot_radius
                      for person, _, _ in traffic)
        threshold = p.safety_margin + p.pedestrian_model_buffer
        approaching = self.approaching_constriction(obs, traffic)
        self.diagnostic.update(drive_gap_m=direct, brake_gap_m=stop, current_gap_m=nearest,
                               approaching_constriction=approaching)
        if direct >= threshold and nearest >= p.safety_margin and not approaching:
            return None
        if not approaching and stop >= threshold:
            self.wait_for_crossing = True
            return None
        target = self.trajectory_target(obs, traffic, previous, nearest)
        if target is None:
            self.wait_for_crossing = direct < threshold or nearest < p.safety_margin
        return target

    def trajectory_target(self, obs, traffic, previous, current_gap):
        p = self.parameters
        width = obs.half_width - p.robot_radius - p.safety_margin - p.route_buffer - 0.015
        if width <= 0:
            return None
        rows = []
        for side in (-1, 1):
            for offset in range(9):
                advance_m = 1.60 - 0.25 * offset
                target = (obs.pose.x + self.direction * advance_m, side * width)
                path = self.rollout(obs.pose, previous, target)
                map_gap = min((segment_distance((a[0]-o.x, a[1]-o.y), (b[0]-o.x, b[1]-o.y)) - o.radius
                               for o in obs.obstacles for a, b in zip(path, path[1:])), default=math.inf)
                wall_gap = obs.half_width - max(abs(y) for _, y in path)
                endpoint_gap = min((math.hypot(target[0] - o.x, target[1] - o.y) - o.radius
                                    for o in obs.obstacles), default=math.inf)
                map_gap = min(map_gap, wall_gap, endpoint_gap) - p.robot_radius
                row = {"target": target, "advance_m": advance_m, "map_gap_m": map_gap,
                       "status": "blocked_by_map", "score": None, "path": path[::5]}
                rows.append(row)
                if map_gap < p.safety_margin + p.route_buffer:
                    continue
                row["status"] = "not_reached"
                if math.dist(path[-1], target) > 0.12:
                    continue
                gap = relevant_gap(path, traffic, p.robot_radius)
                row.update(status="near_track", trajectory_gap_m=gap)
                if gap < max(0.0, min(p.safety_margin, current_gap) - 1e-8):
                    continue
                # Rank timed clearance more heavily than distance along the corridor.
                row.update(status="feasible", score=min(gap, 1.0) + 0.25 * advance_m)
        feasible = [row for row in rows if row["score"] is not None]
        best = max(feasible, key=lambda row: row["score"], default=None)
        self.diagnostic["trajectory_selection"] = {
            "pose": [obs.pose.x, obs.pose.y, obs.pose.yaw], "horizon_s": MANEUVER_HORIZON,
            "tracks": [[person.x, person.y, person.radius, vx, vy] for person, vx, vy in traffic],
            "selected": best["target"] if best else None, "candidates": rows,
        }
        return best["target"] if best else None
