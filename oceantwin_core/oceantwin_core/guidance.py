"""Path following for vehicles that move forward: AUVs and USVs."""
from math import atan, atan2, cos, exp, hypot, pi, sin, sqrt, tan

import numpy as np

from .frames import wrap


def distance_to_path(points, positions, axes=2):
    """Distance of every position from the lines between the points.

    axes=2 gives the horizontal distance and axes=3 the distance in space.
    """
    points, positions = np.asarray(points, float)[:, :axes], np.atleast_2d(positions)[:, :axes]
    a, d = points[:-1], np.diff(points, axis=0)
    length2 = np.maximum(np.sum(d * d, axis=1), 1e-12)
    s = np.einsum('pij,ij->pi', positions[:, None] - a, d) / length2
    nearest = a + np.clip(s, 0.0, 1.0)[..., None] * d
    return np.linalg.norm(positions[:, None] - nearest, axis=2).min(axis=1)


class LineOfSight:
    """Adaptive line-of-sight guidance (ALOS) along straight lines between waypoints.

    Same law as ALOSpsi.m of MSS (Fossen 2023). The adaptive term removes the steady
    cross-track error that a current causes. The depth is interpolated along the line.
    The turn to the next line starts early enough for a vehicle with the given turning
    radius, a number in m or a function of the courses before and after the turn. After the last waypoint finished is True and the line continues.
    """

    def __init__(self, waypoints, lookahead, radius, gamma=0.001, turning_radius=0.0):
        self.points = [np.asarray(w, float)[:3] for w in waypoints]
        if len(self.points) < 2:
            raise ValueError('a path needs at least two waypoints')
        legs = [hypot(*(b - a)[:2]) for a, b in zip(self.points, self.points[1:])]
        if min(legs) <= radius:
            raise ValueError(f'waypoints must be farther apart than the acceptance radius of {radius} m')
        self.lookahead, self.radius, self.gamma = lookahead, radius, gamma
        self.switch = []
        for i in range(len(legs)):
            distance = radius
            if i + 1 < len(legs):
                a, b, c = self.points[i:i + 3]
                before, after = atan2(b[1] - a[1], b[0] - a[0]), atan2(c[1] - b[1], c[0] - b[0])
                r = turning_radius(before, after) if callable(turning_radius) else turning_radius
                early = r * tan(min(abs(wrap(after - before)), 0.75 * pi) / 2)
                distance = max(radius, min(early, 0.5 * legs[i], 0.5 * legs[i + 1]))
            self.switch.append(distance)
        self.index, self.beta, self.finished = 0, 0.0, False
        self.cross_track, self.along_track = 0.0, 0.0

    def update(self, north, east, dt):
        """Desired course in rad and desired depth in m."""
        i = min(self.index, len(self.points) - 2)
        a, b = self.points[i], self.points[i + 1]
        course = atan2(b[1] - a[1], b[0] - a[0])
        length = hypot(b[0] - a[0], b[1] - a[1])
        x = (north - a[0]) * cos(course) + (east - a[1]) * sin(course)
        y = -(north - a[0]) * sin(course) + (east - a[1]) * cos(course)
        self.along_track, self.cross_track = x, y
        if length - x < self.switch[i]:
            if i < len(self.points) - 2:
                self.index = i + 1
            else:
                self.finished = True
        depth = a[2] + (b[2] - a[2]) * min(1.0, max(0.0, x / length))
        heading = course - self.beta - atan(y / self.lookahead)
        self.beta += dt * self.gamma * self.lookahead * y / sqrt(self.lookahead ** 2 + y * y)
        return wrap(heading), depth

    @property
    def ahead(self):
        """The rest of the path as points (north, east): the nearest place on the present line and the next waypoints."""
        i = min(self.index, len(self.points) - 2)
        a, b = self.points[i][:2], self.points[i + 1][:2]
        length = hypot(*(b - a))
        return np.vstack([a + (b - a) * min(max(self.along_track / length, 0.0), 0.999), *[p[:2] for p in self.points[i + 1:]]])

    @property
    def distance_to_go(self):
        i = min(self.index, len(self.points) - 2)
        rest = sum(hypot(*(b - a)[:2]) for a, b in zip(self.points[i:], self.points[i + 1:]))
        return max(0.0, rest - self.along_track)


class Loiter:
    """Course that brings the vehicle onto a circle and keeps it there (clockwise)."""

    def __init__(self, center, radius):
        self.center, self.radius = np.asarray(center, float), radius
        self.cross_track = 0.0

    def update(self, north, east):
        n, e = north - self.center[0], east - self.center[1]
        d = hypot(n, e)
        self.cross_track = d - self.radius
        return wrap(atan2(e, n) + pi / 2 + atan(2.0 * (d - self.radius) / self.radius))


class CourseFilter:
    """Smooth heading reference with a limited turn rate."""

    def __init__(self, heading, gain=0.5, max_rate=0.5, lag=0.3):
        """lag: s that the turn rate needs. A large ship needs more, and then a smaller gain."""
        self.heading, self.rate, self.gain, self.max_rate, self.lag = heading, 0.0, gain, max_rate, lag

    def update(self, command, dt, rate=0.0):
        """rate is the known turn rate of the command, for example on a circle."""
        want = np.clip(rate + self.gain * wrap(command - self.heading), -self.max_rate, self.max_rate)
        self.rate += (1.0 - exp(-dt / self.lag)) * (want - self.rate)
        self.heading = wrap(self.heading + dt * self.rate)
        return self.heading, self.rate
