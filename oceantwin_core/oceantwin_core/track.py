"""Vehicles whose way is known before: other ships on a straight course, or ships from a recording.

    vehicles:
      - name: ferry
        model: supply_vessel
        track: {start: [800, -300], course: 90, speed: 6}              # a straight line at the same speed
      - name: tanker
        model: container_ship
        track: {points: [[0, 0, 0], [300, 1500, 200], [600, 2500, 900]]}   # time in s, north and east in m

Such a vehicle is moved along its track. Forces do not change its way and it lies level on the water. For everybody else
it is a vehicle like all others: radar, AIS, lidar and cameras see it, it makes waves and it shelters from the wind.
"""
from math import atan2, cos, hypot, radians, sin

import numpy as np

from .frames import quaternion_from_euler, wrap
from .simulator import Simulator


class Track:
    """Smooth way through points with times: cubic pieces that pass every point with the mean speed around it."""

    def __init__(self, points):
        p = np.asarray(points, float)
        if p.ndim != 2 or p.shape[1] != 3 or len(p) < 2 or np.any(np.diff(p[:, 0]) <= 0.0):
            raise ValueError('a track needs at least two points [time, north, east] with rising times')
        self.t, self.p = p[:, 0], p[:, 1:]
        h, d = np.diff(self.t), np.diff(self.p, axis=0) / np.diff(self.t)[:, None]
        v = np.vstack([d[:1], d[-1:]]) if len(d) == 1 else \
            np.vstack([d[:1], (d[:-1] * h[1:, None] + d[1:] * h[:-1, None]) / (h[1:] + h[:-1])[:, None], d[-1:]])
        self.v, self.last = v, 0.0

    @classmethod
    def of(cls, cfg):
        cfg = dict(cfg)
        if 'points' in cfg:
            points = cfg.pop('points')
        elif {'start', 'course', 'speed'} <= set(cfg):
            (n, e), a, u = cfg.pop('start')[:2], radians(cfg.pop('course')), float(cfg.pop('speed'))
            points = [[0.0, n, e], [1e4, n + 1e4 * u * cos(a), e + 1e4 * u * sin(a)]]
        else:
            raise ValueError('a track needs points, or start, course and speed')
        if cfg:
            raise ValueError(f'unknown entries {sorted(cfg)} in a track')
        return cls(points)

    def at(self, t):
        """Position and velocity (north, east). Before the first and after the last point the vehicle lies still."""
        if not self.t[0] <= t <= self.t[-1]:
            return self.p[0 if t < self.t[0] else -1].copy(), np.zeros(2)
        i = min(int(np.searchsorted(self.t, t, 'right')) - 1, len(self.t) - 2)
        h = self.t[i + 1] - self.t[i]
        s, a, b, u, v = (t - self.t[i]) / h, self.p[i], self.p[i + 1], self.v[i] * h, self.v[i + 1] * h
        position = a + s * u + s * s * (3.0 * (b - a) - 2.0 * u - v) + s ** 3 * (2.0 * (a - b) + u + v)
        return position, (u + 2.0 * s * (3.0 * (b - a) - 2.0 * u - v) + 3.0 * s * s * (2.0 * (a - b) + u + v)) / h


class Moved(Simulator):
    """The same as a simulator for all others, but the place comes from a track."""

    def __init__(self, vehicle, ocean, dt, track):
        self.track = track
        p, v = track.at(track.t[0])
        yaw = atan2(v[1], v[0])
        super().__init__(vehicle, ocean, dt, (p[0], p[1], 0.0), (0.0, 0.0, yaw))
        self.yaw = yaw
        self._place(0.0)

    def _place(self, t):
        p, v = self.track.at(t)
        self.position = np.array([p[0], p[1], 0.0])
        if hypot(*v) > 0.05:
            before, self.yaw = self.yaw, atan2(v[1], v[0])
            self.turning = wrap(self.yaw - before) / self.dt
        else:
            self.turning = 0.0
        self.quaternion = quaternion_from_euler(0.0, 0.0, self.yaw)
        self.nu = np.array([hypot(*v), 0.0, 0.0, 0.0, 0.0, self.turning if self.steps else 0.0])

    def step(self, command=None):
        self.ocean.update(self.dt)
        near = self.ocean.neighbors
        if near is not None:  # its waves and its flow, without the forces on itself
            near.hull.update(self.position, self.velocity_ned, self.ocean.current.surface, self.yaw,
                             self.ocean.depth_at(self.position[0], self.position[1]), self.t)
        self.steps += 1
        self._place(self.t)
