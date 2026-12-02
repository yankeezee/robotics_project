"""Select a passable side of a constriction from the map and live LiDAR tracks."""

from dataclasses import replace
import math

from navigation.core import Command, brake, segment_distance
from navigation.routing import static_route


class TrackAwarePassing:
    def __init__(self, start, goal, parameters):
        self.direction = 1 if goal[0] >= start[0] else -1
        self.parameters = parameters
        self.state = "following_route"
        self.waypoint = goal
        self.target = None
        self.exit_route = None
        self.clear_since = None
        self.last_seen = {}

    def select_target(self, obs, traffic, previous):
        return self.choose_side(obs, traffic)

    def passing_traffic(self, obs, people):
        x = obs.pose.x
        traffic = [row for row in people if 0 < self.direction * (row[0].x - x) < 4.0]
        constriction = any(
            0 <= self.direction * (obstacle.x - x) <= 3.0
            and abs(obstacle.y) - obstacle.radius < obs.half_width - self.parameters.robot_radius
            for obstacle in obs.obstacles
        )
        return traffic if constriction else []

    def path_blocked(self, path, people, previous):
        p = self.parameters
        return any(
            segment_distance((ax - person.x - vx * t, ay - person.y - vy * t),
                             (bx - person.x - vx * t, by - person.y - vy * t))
            < p.robot_radius + person.radius + p.safety_margin + 0.10
            for person, vx, vy in people for t in (0, 0.8, 1.6)
            for (ax, ay), (bx, by) in zip(path, path[1:])
        )

    def update_tracks(self, obs):
        velocities = {}
        for key, person in zip(obs.pedestrian_ids, obs.pedestrians):
            last = self.last_seen.get(key)
            vx = vy = 0.0
            if last:
                stamp, x, y = last
                elapsed = obs.time - stamp
                if 0.3 <= elapsed <= 0.65:
                    vx, vy = (person.x - x) / elapsed, (person.y - y) / elapsed
                    speed = math.hypot(vx, vy)
                    if speed > 1:
                        vx, vy = vx / speed, vy / speed
            if not last or obs.time - last[0] > 0.65:
                self.last_seen[key] = (obs.time, person.x, person.y)
            velocities[key] = (vx, vy)
        return [
            (person, *velocities[key])
            for key, person in zip(obs.pedestrian_ids, obs.pedestrians)
        ]

    def choose_side(self, obs, traffic, *, audit=None):
        p = self.parameters
        pose = obs.pose
        width = obs.half_width - p.robot_radius - p.safety_margin - p.route_buffer - 0.015
        candidates = []
        if width <= 0:
            return None
        for side in (-1, 1):
            for step in range(9):
                advance = 1.6 - step * 0.25
                target = (pose.x + self.direction * advance, side * width)
                gap = min((segment_distance((pose.x - o.x, pose.y - o.y),
                                            (target[0] - o.x, target[1] - o.y)) - o.radius
                           for o in obs.obstacles), default=math.inf)
                if audit is not None:
                    row = {"target": target, "advance_m": advance,
                           "map_gap_m": gap if math.isfinite(gap) else None,
                           "track_gap_m": None, "status": "blocked_by_map", "score": None}
                    audit.append(row)
                if gap < p.robot_radius + p.safety_margin + p.route_buffer:
                    continue
                separation = min(math.hypot(target[0] - person.x - vx * t, target[1] - person.y - vy * t)
                                 - person.radius for person, vx, vy in traffic for t in (0, 1, 2, 3))
                if audit is not None:
                    row.update(track_gap_m=separation, status="near_track")
                if separation < p.robot_radius + p.safety_margin:
                    continue
                score = advance + 0.4 * min(separation, 2)
                if audit is not None:
                    row.update(status="feasible", score=score)
                candidates.append((target, score))
        # Favor forward progress once the projected pedestrian buffer is adequate.
        return max(candidates, key=lambda row: row[1])[0] if candidates else None

    def command(self, planner, obs, previous, dt):
        p = self.parameters
        pose = obs.pose
        position = (pose.x, pose.y)
        people = self.update_tracks(obs)
        if self.state == "following_route":
            traffic = self.passing_traffic(obs, people)
            target = self.select_target(obs, traffic, previous) if traffic else None
            if target:
                self.target = target
                self.exit_route = static_route(target, obs.goal, obs.obstacles, obs.half_width, p)
                self.state = "moving_aside"
            else:
                self.waypoint = obs.waypoint or obs.goal
                return planner.command(obs, previous, dt)
        if self.state == "moving_aside":
            if math.dist(position, self.target) > 0.09:
                self.waypoint = self.target
                planner.p = planner.passing.p = replace(planner.p, goal_tolerance=0.09)
                return planner.command(replace(obs, goal=self.target, waypoint=self.target), previous, dt)
            self.state = "checking_passage"
        if self.state == "checking_passage":
            heading = 0 if self.direction == 1 else math.pi
            error = math.atan2(math.sin(heading - pose.yaw), math.cos(heading - pose.yaw))
            parking = replace(obs, goal=self.target, waypoint=self.target)
            stopped = brake(previous, dt, p)
            if abs(error) > 0.23:
                planner.command(parking, previous, dt)
                self.clear_since = None
                target_rate = max(-0.75, min(0.75, 2 * error))
                delta = p.max_angular_acceleration * dt
                rate = max(previous.omega - delta, min(previous.omega + delta, target_rate))
                return Command(stopped.v, rate)
            path = [position, *self.exit_route]
            blocked = self.path_blocked(path, people, previous)
            if blocked:
                self.clear_since = None
            elif self.clear_since is None:
                self.clear_since = obs.time
            if self.clear_since is None or obs.time - self.clear_since < 1:
                planner.command(parking, previous, dt)
                return stopped
            self.state = "rejoining"
        if len(self.exit_route) > 1 and math.dist(position, self.exit_route[0]) < 0.18:
            self.exit_route.pop(0)
        self.waypoint = self.exit_route[0]
        return planner.command(replace(obs, waypoint=self.waypoint), previous, dt)

    def hold_on_invalid_scan(self):
        self.clear_since = None
