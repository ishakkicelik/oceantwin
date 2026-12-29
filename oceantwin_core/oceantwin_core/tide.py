"""Tides and tidal currents from harmonic constants, the method of the tide tables.

The tide is a sum of cosines, one for each constituent:

    h(t) = sum f H cos(V + u - g)

H and g are the amplitude and the phase of a place, measured by a tide gauge. V follows from the positions of the
sun and the moon, f and u from the 18.6-year cycle of the orbit of the moon. The arguments and the factors are those of
Schureman (1958), Manual of Harmonic Analysis and Prediction of Tides, U.S. Coast and Geodetic Survey SP 98, which NOAA
uses too. The mean longitudes of the sun and the moon are those of Meeus (1998), Astronomical Algorithms.
test/test_climate.py compares the results with the predictions that NOAA publishes.
"""
from datetime import datetime, timedelta, timezone

import numpy as np

# Multiples of T (hour angle of the mean sun), s, h, p, p1 and the constant in degrees, with the key of the lunar factor
WAVES = {
    'M2': ((2, -2, 2, 0, 0), 0, 'M2'), 'S2': ((2, 0, 0, 0, 0), 0, None), 'N2': ((2, -3, 2, 1, 0), 0, 'M2'),
    'K1': ((1, 0, 1, 0, 0), -90, 'K1'), 'O1': ((1, -2, 1, 0, 0), 90, 'O1'), 'P1': ((1, 0, -1, 0, 0), 90, None),
    'Q1': ((1, -3, 1, 1, 0), 90, 'O1'), 'K2': ((2, 0, 2, 0, 0), 0, 'K2'), 'L2': ((2, -1, 2, -1, 0), 180, 'L2'),
    'NU2': ((2, -3, 4, -1, 0), 0, 'M2'), 'MU2': ((2, -4, 4, 0, 0), 0, 'M2'), '2N2': ((2, -4, 2, 2, 0), 0, 'M2'),
    'LAM2': ((2, -1, 0, 1, 0), 180, 'M2'), 'T2': ((2, 0, -1, 0, 1), 0, None), 'R2': ((2, 0, 1, 0, -1), 180, None),
    'OO1': ((1, 2, 1, 0, 0), -90, 'OO1'), 'J1': ((1, 1, 1, -1, 0), -90, 'J1'), 'M1': ((1, -1, 1, 1, 0), -90, 'M1'),
    'RHO': ((1, -3, 3, -1, 0), 90, 'O1'), '2Q1': ((1, -4, 1, 2, 0), 90, 'O1'), 'S1': ((1, 0, 0, 0, 0), 0, None),
    'MM': ((0, 1, 0, -1, 0), 0, 'MM'), 'SSA': ((0, 0, 2, 0, 0), 0, None), 'SA': ((0, 0, 1, 0, 0), 0, None),
    'MSF': ((0, 2, -2, 0, 0), 0, 'MSF'), 'MF': ((0, 2, 0, 0, 0), 0, 'MF'), 'M3': ((3, -3, 3, 0, 0), 0, 'M3')}
# Waves of shallow water: sums of the ones above
SUMS = {'M4': {'M2': 2}, 'M6': {'M2': 3}, 'M8': {'M2': 4}, 'S4': {'S2': 2}, 'S6': {'S2': 3}, 'MN4': {'M2': 1, 'N2': 1},
        'MS4': {'M2': 1, 'S2': 1}, 'MK3': {'M2': 1, 'K1': 1}, '2MK3': {'M2': 2, 'K1': -1}, '2SM2': {'S2': 2, 'M2': -1}}


def utc(t):
    """A time in UTC from a datetime or a text such as '2027-07-15 14:00'."""
    if not isinstance(t, datetime):
        t = datetime.fromisoformat(str(t).replace('Z', '+00:00'))
    return t.replace(tzinfo=timezone.utc) if t.tzinfo is None else t.astimezone(timezone.utc)


def astronomy(t):
    """Mean longitudes in degrees at a time: T, s (moon), h (sun), p (perigee of the moon), p1 (perigee of the sun), N (node)."""
    t = utc(t)
    c = (t - datetime(2000, 1, 1, 12, tzinfo=timezone.utc)) / timedelta(days=36525)
    hours = t.hour + t.minute / 60 + (t.second + t.microsecond * 1e-6) / 3600
    return np.array([180.0 + 15.0 * hours,
                     218.3164477 + 481267.88123421 * c - 0.0015786 * c * c,
                     280.46646 + 36000.76983 * c + 0.0003032 * c * c,
                     83.3532465 + 4069.0137287 * c - 0.0103200 * c * c,
                     282.93735 + 1.71946 * c,
                     125.0445479 - 1934.1362891 * c + 0.0020754 * c * c])


def node_factors(p, node):
    """Factor f and angle u in degrees of the lunar constituents for the longitudes of the perigee and of the node."""
    w, i, n = np.radians(23.452), np.radians(5.145), np.radians(node)
    tilt = np.arccos(np.cos(i) * np.cos(w) - np.sin(i) * np.sin(w) * np.cos(n))  # I: the orbit against the equator
    a = np.arctan2(np.cos(0.5 * (w - i)) * np.sin(0.5 * n), np.cos(0.5 * (w + i)) * np.cos(0.5 * n))
    b = np.arctan2(np.sin(0.5 * (w - i)) * np.sin(0.5 * n), np.sin(0.5 * (w + i)) * np.cos(0.5 * n))
    nu, xi = a - b, n - a - b
    xi = (xi + np.pi) % (2.0 * np.pi) - np.pi
    s, c = np.sin(tilt), np.cos(0.5 * tilt)
    f = {'M2': (c ** 4 / 0.9154, 2 * xi - 2 * nu), 'O1': (s * c ** 2 / 0.3800, 2 * xi - nu),
         'K1': (np.sqrt(0.8965 * np.sin(2 * tilt) ** 2 + 0.6001 * np.sin(2 * tilt) * np.cos(nu) + 0.1006),
                -np.arctan2(np.sin(2 * tilt) * np.sin(nu), np.sin(2 * tilt) * np.cos(nu) + 0.3347)),
         'K2': (np.sqrt(19.0444 * s ** 4 + 2.7702 * s ** 2 * np.cos(2 * nu) + 0.0981),
                -np.arctan2(s ** 2 * np.sin(2 * nu), s ** 2 * np.cos(2 * nu) + 0.0727)),
         'J1': (np.sin(2 * tilt) / 0.7214, -nu), 'OO1': (s * np.sin(0.5 * tilt) ** 2 / 0.0164, -2 * xi - nu),
         'MF': (s ** 2 / 0.1578, -2 * xi), 'MM': ((2.0 / 3.0 - s ** 2) / 0.5021, 0.0), 'M3': (c ** 6 / 0.8758, 3 * xi - 3 * nu)}
    f['MSF'] = f['M2'][0], -f['M2'][1]
    q, t = np.radians(p) - xi, np.tan(0.5 * tilt) ** 2
    f['L2'] = (f['M2'][0] * np.sqrt(1.0 - 12.0 * t * np.cos(2 * q) + 36.0 * t * t),
               f['M2'][1] - np.arctan2(np.sin(2 * q), 1.0 / (6.0 * t) - np.cos(2 * q)))
    k = np.cos(tilt) / c ** 2
    # M1 follows the perigee. The angle is given against the mean argument with p.
    f['M1'] = (f['O1'][0] * np.sqrt(0.25 + 1.5 * k * np.cos(2 * q) + 2.25 * k * k),
               xi - nu + np.arctan2((5.0 * np.cos(tilt) - 1.0) * np.sin(q), (7.0 * np.cos(tilt) + 1.0) * np.cos(q)) - np.radians(p) % (2 * np.pi))
    return {n: (float(a), float(np.degrees(b))) for n, (a, b) in f.items()}


def speed(name):
    """Speed of a constituent in degrees per hour."""
    if name in SUMS:
        return sum(m * speed(n) for n, m in SUMS[name].items())
    rate = np.array([15.0, *(np.array([481267.88123421, 36000.76983, 4069.0137287, 1.71946]) / 876600.0)])
    return float(rate @ WAVES[name][0])


class Tide:
    """The tide or one component of a tidal current from harmonic constants.

    constants maps names of constituents to (amplitude, phase in degrees against Greenwich). mean is added. The factors
    f and u change so slowly that those of the start are used for the whole run.
    """

    def __init__(self, constants, start, mean=0.0):
        unknown = set(constants) - set(WAVES) - set(SUMS)
        if unknown:
            raise ValueError(f'unknown tidal constituents {sorted(unknown)}')
        a = astronomy(start)
        factors = {None: (1.0, 0.0), **node_factors(a[3], a[5])}

        def argument(name):
            if name in SUMS:
                parts = [(m, argument(n)) for n, m in SUMS[name].items()]
                return float(np.prod([f ** abs(m) for m, (f, _) in parts])), sum(m * v for m, (_, v) in parts)
            n, constant, key = WAVES[name]
            f, u = factors[key]
            return f, float(np.dot(n, a[:5])) + constant + u
        args = {n: argument(n) for n in constants}
        self.mean = mean
        self.amplitude = np.array([args[n][0] * constants[n][0] for n in constants])
        self.phase = np.radians([args[n][1] - constants[n][1] for n in constants])
        self.rate = np.radians([speed(n) for n in constants]) / 3600.0

    def __call__(self, t=0.0):
        """Value t seconds after the start."""
        return self.mean + np.cos(np.multiply.outer(np.asarray(t, float), self.rate) + self.phase) @ self.amplitude
