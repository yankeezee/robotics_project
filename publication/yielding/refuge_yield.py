"""Approach a mapped refuge, wait for detected traffic to pass, then resume."""

from dataclasses import replace
import math

from navigation.core import brake, segment_distance
from navigation.routing import static_route


class RefugeYield:
    def __init__(self, refuge, start, goal, obstacles, half_width, parameters):
        self.refuge = tuple(refuge)
        distance = math.dist(start, goal)
        self.direction = tuple((b - a) / distance for a, b in zip(start, goal))
        self.parameters = parameters
        alignment = tuple(anchor - 0.55 * direction
                          for anchor, direction in zip(self.refuge, self.direction))
        self.route = (static_route(start, alignment, obstacles, half_width, parameters)
                      + static_route(alignment, self.refuge, obstacles, half_width, parameters))
        # Check that the selected refuge has a statically admissible exit, too.
        self.departure = static_route(self.refuge, goal, obstacles, half_width, parameters)
        self.state = "approaching_refuge"
        self.observed_traffic = False
        self.clear_since = None
        self.waypoint = self.route[0]

    def command(self, planner, observation, previous, dt):
        pose = observation.pose
        position = (pose.x, pose.y)
        if self.state == "resumed":
            if len(self.departure) > 1 and math.dist(position, self.departure[0]) < 0.12:
                self.departure.pop(0)
            self.waypoint = self.departure[0]
            return planner.command(replace(observation, waypoint=self.waypoint), previous, dt)

        x_axis, y_axis = self.direction
        approaches = [
            (person.x - pose.x) * x_axis + (person.y - pose.y) * y_axis
            for person in observation.pedestrians
        ]
        self.observed_traffic |= any(-0.2 <= along <= 1.4 for along in approaches)
        if self.state == "approaching_refuge":
            if math.dist(position, self.refuge) > 0.10:
                if len(self.route) > 1 and math.dist(position, self.route[0]) < 0.12:
                    self.route.pop(0)
                active = replace(planner.p, goal_tolerance=0.10)
                planner.p = planner.passing.p = active
                self.waypoint = self.route[0]
                target = replace(observation, goal=self.refuge, waypoint=self.waypoint)
                return planner.command(target, previous, dt)
            self.state = "yielding_at_refuge"
            self.waypoint = self.refuge

        path = [position, *self.departure]
        traffic = any(
            segment_distance((ax - person.x, ay - person.y), (bx - person.x, by - person.y))
            < self.parameters.robot_radius + person.radius + self.parameters.safety_margin
            for person in observation.pedestrians
            for (ax, ay), (bx, by) in zip(path, path[1:])
        )
        if traffic or not self.observed_traffic:
            self.clear_since = None
        elif self.clear_since is None:
            self.clear_since = observation.time
        elif observation.time - self.clear_since >= 1.5:
            self.state = "resumed"
            return self.command(planner, observation, previous, dt)
        # Keep the predictor's track histories current with the same observations.
        planner.command(replace(observation, goal=self.refuge, waypoint=self.refuge), previous, dt)
        return brake(previous, dt, self.parameters)

    def hold_on_invalid_scan(self):
        self.clear_since = None
