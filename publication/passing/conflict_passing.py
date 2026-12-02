"""Time-aligned conflict trigger and rolling departure check for the rover."""

import math

from navigation.core import advance, brake, segment_distance
from navigation.track_aware import TrackAwarePassing


HORIZON = 3.0
STEP = 0.10


def points_at_distances(path, distances):
    """Interpolate monotonically along a polyline, holding at its endpoint."""
    origin, *waypoints = path
    points = []
    length_so_far = 0.0
    for distance in distances:
        while waypoints:
            length = math.dist(origin, waypoints[0])
            if distance < length_so_far + length:
                ratio = (distance - length_so_far) / length
                points.append(tuple(a + ratio * (b - a) for a, b in zip(origin, waypoints[0])))
                break
            length_so_far += length
            origin = waypoints.pop(0)
        else:
            points.append(origin)
    return points


def relevant_gap(points, people, radius):
    """Minimum boundary gap over piecewise relative motion at matched times."""
    best = math.inf
    for person, vx, vy in people:
        relative = [(x - person.x - vx * i * STEP, y - person.y - vy * i * STEP)
                    for i, (x, y) in enumerate(points)]
        for start, end in zip(relative, relative[1:]):
            best = min(best, segment_distance(start, end) - person.radius - radius)
    return best


class ConflictPassing(TrackAwarePassing):
    def __init__(self, start, goal, parameters, conflict_trigger, local_release):
        super().__init__(start, goal, parameters)
        self.conflict_trigger = conflict_trigger
        self.local_release = local_release
        self.wait_for_crossing = False
        self.diagnostic = {}

    def route_gap(self, path, people, previous):
        p = self.parameters
        speed = min(p.max_speed, max(0.0, previous.v))
        distance = 0.0
        distances = [distance]
        for _ in range(round(HORIZON / STEP)):
            following = min(p.max_speed, speed + STEP * p.max_acceleration)
            distance += STEP * (speed + following) / 2
            distances.append(distance)
            speed = following
        return relevant_gap(points_at_distances(path, distances), people, p.robot_radius)

    def brake_gap(self, pose, people, previous, horizon=HORIZON):
        p = self.parameters
        points = [(pose.x, pose.y)]
        command = previous
        for _ in range(round(horizon / STEP)):
            pose = advance(pose, command, STEP)
            points.append((pose.x, pose.y))
            command = brake(command, STEP, p)
        return relevant_gap(points, people, p.robot_radius)

    def select_target(self, obs, traffic, previous):
        if not self.conflict_trigger:
            return super().select_target(obs, traffic, previous)
        p = self.parameters
        people = self.people
        position = (obs.pose.x, obs.pose.y)
        drive = self.route_gap([position, obs.waypoint or obs.goal], people, previous)
        stop = self.brake_gap(obs.pose, people, previous)
        threshold = p.safety_margin + p.pedestrian_model_buffer
        self.diagnostic.update(drive_gap_m=drive, brake_gap_m=stop)
        if drive >= threshold:
            return None
        if stop >= threshold:
            self.wait_for_crossing = True
            return None
        return super().select_target(obs, traffic, previous)

    def path_blocked(self, path, people, previous):
        if not self.local_release:
            return super().path_blocked(path, people, previous)
        gap = self.route_gap(path, people, previous)
        self.diagnostic["release_gap_m"] = gap if math.isfinite(gap) else None
        # Preserve the old extra 0.10 m reserve and one-second clear timer.
        return gap < self.parameters.safety_margin + 0.10

    def update_tracks(self, obs):
        self.people = super().update_tracks(obs)
        return self.people

    def command(self, planner, obs, previous, dt):
        self.wait_for_crossing = False
        self.diagnostic = {}
        command = super().command(planner, obs, previous, dt)
        if self.wait_for_crossing:
            self.diagnostic["decision"] = "brake_for_crossing"
            return brake(previous, dt, self.parameters)
        return command
