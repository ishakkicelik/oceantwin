"""Smooth reference trajectories for vehicles that can hover.

Every reference gives position and Euler angles, and their first and second derivatives.
"""
from dataclasses import dataclass
from math import atan2, hypot, pi, sqrt

import numpy as np

from .frames import wrap


@dataclass
class Reference:
    eta: np.ndarray       # north, east, down, roll, pitch, yaw
    rate: np.ndarray
    acceleration: np.ndarray


def blend(s):
    """Quintic step from 0 to 1 with zero first and second derivatives at both ends."""
    s = min(1.0, max(0.0, s))
    return (s ** 3 * (10.0 - 15.0 * s + 6.0 * s * s),
            30.0 * s * s * (1.0 - s) ** 2,
            60.0 * s * (1.0 - s) * (1.0 - 2.0 * s))


def timed_blend(t, start, end):
    T = end - start
    b, db, ddb = blend((t - start) / T)
    return b, db / T, ddb / T ** 2


class Hold:
    """Constant pose."""

    duration = 0.0

    def __init__(self, eta):
        self.eta = np.asarray(eta, float)

    def __call__(self, t):
        return Reference(self.eta.copy(), np.zeros(6), np.zeros(6))


class WaypointTrajectory:
    """Straight legs that start and stop smoothly at every waypoint.

    waypoints is a list of (north, east, down) or (north, east, down, yaw). Without a yaw
    the vehicle turns towards the next waypoint before it moves.
    """

    def __init__(self, start, waypoints, speed=0.4, yaw_rate=0.4, pause=1.0):
        eta = np.asarray(start, float).copy()
        eta[3:5] = 0.0
        self.legs, t = [], 0.0

        def add(target, duration):
            nonlocal eta, t
            if duration > 0.0:
                self.legs.append((t, duration, eta.copy(), target - eta))
                t += duration
            eta = target

        for w in waypoints:
            w = np.asarray(w, float)
            step = w[:3] - eta[:3]
            distance = float(np.linalg.norm(step))
            if w.size > 3:
                final = eta[5] + wrap(w[3] - eta[5])
            elif hypot(step[0], step[1]) > 0.2:
                final = eta[5] + wrap(atan2(step[1], step[0]) - eta[5])
                turn = eta.copy()
                turn[5] = final
                add(turn, 15.0 / 8.0 * abs(final - eta[5]) / yaw_rate)
            else:
                final = eta[5]
            target = np.array([*w[:3], 0.0, 0.0, final])
            add(target, 15.0 / 8.0 * max(distance / speed, abs(final - eta[5]) / yaw_rate))
            t += pause
        self.duration, self.final = t, eta

    def __call__(self, t):
        for start, T, eta, step in self.legs:
            if t < start:
                return Reference(eta.copy(), np.zeros(6), np.zeros(6))
            if t < start + T:
                b, db, ddb = timed_blend(t, start, start + T)
                return Reference(eta + b * step, db * step, ddb * step)
        return Reference(self.final.copy(), np.zeros(6), np.zeros(6))


class Flight(WaypointTrajectory):
    """Straight legs for a drone: it gets faster with a limited acceleration, flies at the full speed and gets slower again."""

    def __init__(self, start, waypoints, speed=5.0, yaw_rate=1.0, pause=0.0, acceleration=2.0):
        self.top, self.most = float(speed), float(acceleration)
        super().__init__(start, waypoints, speed, yaw_rate, pause)
        t, legs = 0.0, []
        for _, _, eta, step in self.legs:
            distance = float(np.linalg.norm(step[:3]))
            top = min(self.top, sqrt(distance * self.most / 1.5)) if distance > 0.0 else 0.0
            rise = max(1.5 * top / self.most, 1e-9)  # s, to the full speed
            T = distance / top + rise if distance > 0.0 else 0.0
            T = max(T, 15.0 / 8.0 * abs(step[5]) / yaw_rate)
            legs.append((t, T, eta, step, rise if distance > 0.0 else 0.0))
            t += T + pause
        self.legs, self.duration = legs, t

    def __call__(self, t):
        for start, T, eta, step, rise in self.legs:
            if t < start:
                return Reference(eta.copy(), np.zeros(6), np.zeros(6))
            if t < start + T:
                b, db, ddb = timed_blend(t, start, start + T) if rise == 0.0 else self._part(t - start, T, rise)
                return Reference(eta + b * step, db * step, ddb * step)
        return Reference(self.final.copy(), np.zeros(6), np.zeros(6))

    @staticmethod
    def _part(t, T, rise):
        """Share of the way, and its derivatives. The speed follows 3 s^2 - 2 s^3 at both ends."""
        v = 1.0 / (T - rise)
        s = min(t, T - t) / rise
        if s >= 1.0:
            return v * (t - 0.5 * rise), v, 0.0
        way, sign = v * rise * (s ** 3 - 0.5 * s ** 4), 1.0 if 2.0 * t < T else -1.0
        return way if sign > 0.0 else 1.0 - way, v * s * s * (3.0 - 2.0 * s), sign * v / rise * 6.0 * s * (1.0 - s)


class ManeuverTest:
    """Separate heave, roll and pitch maneuvers (180 s) used in the MATLAB study."""

    duration = 180.0

    def __init__(self, angle_deg=8.0, step=0.5, depth=2.0):
        self.angle, self.step, self.depth = np.radians(angle_deg), step, depth

    def __call__(self, t):
        eta, rate, acc = np.zeros(6), np.zeros(6), np.zeros(6)
        eta[2] = self.depth
        for axis, scale, parts in (
                (2, self.step, ((5, 15, 1), (30, 40, -1))),
                (3, self.angle, ((40, 50, 1), (65, 75, -2), (90, 100, 1))),
                (4, -self.angle, ((100, 110, 1), (125, 135, -2), (150, 160, 1)))):
            for start, end, weight in parts:
                b, db, ddb = timed_blend(t, start, end)
                eta[axis] += scale * weight * b
                rate[axis] += scale * weight * db
                acc[axis] += scale * weight * ddb
        return Reference(eta, rate, acc)


def _pchip_slopes(x, y):
    """Slopes of the shape-preserving cubic Hermite interpolant (Fritsch and Carlson)."""
    h, d = np.diff(x), np.diff(y) / np.diff(x)
    out = np.zeros(x.size)
    w1, w2 = 2.0 * h[1:] + h[:-1], h[1:] + 2.0 * h[:-1]
    same = d[:-1] * d[1:] > 0
    out[1:-1][same] = ((w1 + w2)[same] / (w1[same] / d[:-1][same] + w2[same] / d[1:][same]))
    for i, j, k in ((0, 0, 1), (-1, -1, -2)):
        end = ((2.0 * h[j] + h[k]) * d[j] - h[j] * d[k]) / (h[j] + h[k])
        if end * d[j] <= 0:
            end = 0.0
        elif d[j] * d[k] <= 0 and abs(end) > 3.0 * abs(d[j]):
            end = 3.0 * d[j]
        out[i] = end
    return out


class SmoothPath:
    """A geometric path driven by one smooth speed law.

    The three paths of the MATLAB study: 'survey', 'figure_eight' and 'inspection_loop'.
    The vehicle waits 10 s, moves for 100 s and holds the end point.
    """

    duration = 120.0
    _T, _TA = 100.0, 8.0

    def __init__(self, path='survey'):
        self.kind = path
        self._geometry = {'survey': self._survey, 'figure_eight': self._eight,
                          'inspection_loop': self._loop}[path]
        # Arc length by the trapezoidal rule, and its inverse as a monotone cubic spline.
        p = np.linspace(0.0, 100.0, 10001)
        speed = np.array([np.linalg.norm(self._geometry(a)[1]) for a in p])
        arc = np.concatenate([[0.0], np.cumsum(0.5 * (speed[1:] + speed[:-1]) * np.diff(p))])
        self._s, self._p, self._d = arc, p, _pchip_slopes(arc, p)
        self.length = float(arc[-1])

    @staticmethod
    def _survey(p):
        breaks = (0.0, 25.0, 37.5, 62.5, 75.0, 100.0)
        points = np.array([[-2, 2, 2, -2, -2, 2], [-1.5, -1.5, 0, 0, 1.5, 1.5]], float)
        slope = np.array([[.16, .16, -.16, -.16, .16, .16], [0, 0, 0, 0, 0, 0]])
        k = max(i for i in range(5) if p >= breaks[i])
        h = breaks[k + 1] - breaks[k]
        s = (p - breaks[k]) / h
        a0, a1 = points[:, k], h * slope[:, k]
        b, c = points[:, k + 1] - a0 - a1, h * slope[:, k + 1] - a1
        a3, a4, a5 = 10 * b - 4 * c, -15 * b + 7 * c, 6 * b - 3 * c
        return (np.array([*(a0 + a1 * s + a3 * s ** 3 + a4 * s ** 4 + a5 * s ** 5), 2 + 0.005 * p]),
                np.array([*((a1 + 3 * a3 * s ** 2 + 4 * a4 * s ** 3 + 5 * a5 * s ** 4) / h), 0.005]),
                np.array([*((6 * a3 * s + 12 * a4 * s ** 2 + 20 * a5 * s ** 3) / h ** 2), 0.0]),
                np.array([*((6 * a3 + 24 * a4 * s + 60 * a5 * s ** 2) / h ** 3), 0.0]))

    @staticmethod
    def _eight(p):
        k = 2 * pi / 100
        a = k * p + pi / 4
        s, c, s2, c2 = np.sin(a), np.cos(a), np.sin(2 * a), np.cos(2 * a)
        return (np.array([2 * s, 1.5 * s2, 2 + 0.5 * s]), k * np.array([2 * c, 3 * c2, 0.5 * c]),
                k ** 2 * np.array([-2 * s, -6 * s2, -0.5 * s]), k ** 3 * np.array([-2 * c, -12 * c2, -0.5 * c]))

    @staticmethod
    def _loop(p):
        k = 2 * pi / 100
        a = k * p + pi / 4
        s, c = np.sin(a), np.cos(a)
        return (np.array([2 * c, 1.5 * s, 2 + 0.5 * s]), k * np.array([-2 * s, 1.5 * c, 0.5 * c]),
                k ** 2 * np.array([-2 * c, -1.5 * s, -0.5 * s]), k ** 3 * np.array([2 * s, -1.5 * c, -0.5 * c]))

    def _parameter(self, s):
        """Path parameter for an arc length."""
        i = min(max(int(np.searchsorted(self._s, s, side='right')) - 1, 0), self._s.size - 2)
        h = self._s[i + 1] - self._s[i]
        x = s - self._s[i]
        slope = (self._p[i + 1] - self._p[i]) / h
        c = (3.0 * slope - 2.0 * self._d[i] - self._d[i + 1]) / h
        b = (self._d[i] - 2.0 * slope + self._d[i + 1]) / h ** 2
        return ((b * x + c) * x + self._d[i]) * x + self._p[i]

    def _speed_law(self, u):
        T, Ta = self._T, self._TA
        V = self.length / (T - Ta)

        def area(h):
            return 2.5 * h ** 4 - 3 * h ** 5 + h ** 6
        if u <= 0:
            return 0.0, 0.0, 0.0
        if u < Ta:
            b, db, _ = blend(u / Ta)
            return V * Ta * area(u / Ta), V * b, V * db / Ta
        if u <= T - Ta:
            return V * (u - Ta / 2), V, 0.0
        if u < T:
            b, db, _ = blend((T - u) / Ta)
            return self.length - V * Ta * area((T - u) / Ta), V * b, -V * db / Ta
        return self.length, 0.0, 0.0

    def __call__(self, t):
        s, v, a = self._speed_law(min(self._T, max(0.0, t - 10.0)))
        pos, d1, d2, d3 = self._geometry(self._parameter(s))
        size = float(np.linalg.norm(d1))
        pd = v / size
        pdd = a / size - (d1 @ d2) / size ** 2 * pd ** 2
        eta, rate, acc = np.zeros(6), np.zeros(6), np.zeros(6)
        eta[:3], rate[:3], acc[:3] = pos, d1 * pd, d2 * pd ** 2 + d1 * pdd
        if self.kind == 'survey':
            sp = d1[0] ** 2 + d1[1] ** 2
            num = d1[0] * d2[1] - d1[1] * d2[0]
            y1 = num / sp
            y2 = ((d1[0] * d3[1] - d1[1] * d3[0]) * sp - 2 * num * (d1[0] * d2[0] + d1[1] * d2[1])) / sp ** 2
            eta[5], rate[5], acc[5] = atan2(max(0.0, d1[1]), d1[0]), y1 * pd, y2 * pd ** 2 + y1 * pdd
        for start, end, sign in ((0, 10, -1), (110, 120, 1)):  # camera pitch of 8 degrees
            b, db, ddb = timed_blend(t, start, end)
            k = sign * np.radians(8.0)
            eta[4] += k * b
            rate[4] += k * db
            acc[4] += k * ddb
        return Reference(eta, rate, acc)


TESTS = {'survey': lambda: SmoothPath('survey'), 'figure_eight': lambda: SmoothPath('figure_eight'),
         'inspection_loop': lambda: SmoothPath('inspection_loop'), 'maneuvers': ManeuverTest}


class FixedPath:
    """One of the test paths, moved so that it begins at the place of the vehicle."""

    def __init__(self, name, start):
        self.path = TESTS[name]()
        self.duration = self.path.duration
        self.shift = np.zeros(6)
        self.shift[:3] = np.asarray(start, float) - self.path(0.0).eta[:3]
        self.final = self(self.duration).eta

    def __call__(self, t):
        r = self.path(t)
        return Reference(r.eta + self.shift, r.rate, r.acceleration)


def lawnmower(corner, length, width, spacing, depth, heading=0.0):
    """Waypoints of a survey of parallel lines, starting at corner (north, east).

    The lines have the given length along heading (rad) and cover the width to its right.
    """
    if spacing <= 0 or length <= 0 or width < 0:
        raise ValueError('length and spacing must be positive')
    c, s = np.cos(heading), np.sin(heading)
    points = []
    for i in range(int(np.floor(width / spacing + 1e-9)) + 1):
        ends = (0.0, length) if i % 2 == 0 else (length, 0.0)
        points += [(x, i * spacing) for x in ends]
    return [(corner[0] + c * x - s * y, corner[1] + s * x + c * y, depth) for x, y in points]
