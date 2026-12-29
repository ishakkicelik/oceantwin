"""Magnetic field of the earth and of magnetized bodies.

The field of the earth is the World Magnetic Model 2025 of NOAA and the British Geological Survey, valid from 2025.0 to 2030.0,
a sum of spherical harmonics up to degree 12. The coefficients (file config/WMM_2025.COF) are in the public domain. The sum is
the one of the WMM report, and test_water.py compares it with the 100 official test values. Fields are in nT in north, east,
down.

A body of steel far away acts like a dipole. Its moment in A m^2 has to come from a measurement or from a data sheet.
"""
from functools import lru_cache
from math import atan2, cos, degrees, hypot, radians, sin, sqrt
from pathlib import Path

import numpy as np

EPOCH, END = 2025.0, 2030.0
RADIUS = 6371200.0  # m, of the model


@lru_cache(maxsize=1)
def _coefficients():
    g, h, gd, hd = (np.zeros((13, 13)) for _ in range(4))
    for line in (Path(__file__).parent / 'config' / 'WMM_2025.COF').read_text().splitlines()[1:]:
        if line.startswith('9999'):
            break
        n, m, *values = line.split()
        g[int(n), int(m)], h[int(n), int(m)], gd[int(n), int(m)], hd[int(n), int(m)] = (float(v) for v in values)
    return g, h, gd, hd


def earth_field(latitude, longitude, height=0.0, year=2026.0):
    """North, east and down part in nT at a place in deg, for a height in m above the ellipsoid WGS 84."""
    if not EPOCH <= year <= END:
        raise ValueError(f'the magnetic model holds from {EPOCH:.0f} to {END:.0f}, not for {year}')
    g0, h0, gd, hd = _coefficients()
    g, h = g0 + (year - EPOCH) * gd, h0 + (year - EPOCH) * hd
    a, e2 = 6378137.0, 6.69437999014e-3
    phi, lam = radians(min(max(latitude, -89.9999), 89.9999)), radians(longitude)
    normal = a / sqrt(1.0 - e2 * sin(phi) ** 2)
    p, z = (normal + height) * cos(phi), (normal * (1.0 - e2) + height) * sin(phi)
    r, geocentric = hypot(p, z), atan2(z, p)
    x, c = sin(geocentric), cos(geocentric)  # sine and cosine of the geocentric latitude
    # Schmidt semi-normalized associated Legendre functions P(n, m) of x and their derivative with the latitude
    P, dP = np.zeros((14, 14)), np.zeros((14, 14))
    P[0, 0] = 1.0
    for n in range(1, 13):
        for m in range(n + 1):
            if n == m:
                k = sqrt((2 * n - 1) / (2 * n)) if n > 1 else 1.0
                P[n, n], dP[n, n] = k * c * P[n - 1, n - 1], k * (c * dP[n - 1, n - 1] - x * P[n - 1, n - 1])
            else:
                k, j = (2 * n - 1) / sqrt(n * n - m * m), sqrt(((n - 1) ** 2 - m * m) / (n * n - m * m)) if n > 1 else 0.0
                P[n, m] = k * x * P[n - 1, m] - (j * P[n - 2, m] if n > 1 else 0.0)
                dP[n, m] = k * (x * dP[n - 1, m] + c * P[n - 1, m]) - (j * dP[n - 2, m] if n > 1 else 0.0)
    north = east = down = 0.0
    for n in range(1, 13):
        scale = (RADIUS / r) ** (n + 2)
        for m in range(n + 1):
            wave = g[n, m] * cos(m * lam) + h[n, m] * sin(m * lam)
            north -= scale * wave * dP[n, m]
            east += scale * m * (g[n, m] * sin(m * lam) - h[n, m] * cos(m * lam)) * P[n, m] / c
            down -= scale * (n + 1) * wave * P[n, m]
    turn = geocentric - phi  # from the sphere to the ellipsoid
    return np.array([north * cos(turn) - down * sin(turn), east, north * sin(turn) + down * cos(turn)])


def declination(field):
    """Angle from true to magnetic north in deg, positive to the east."""
    return degrees(atan2(field[1], field[0]))


def inclination(field):
    """Angle of the field below the horizon in deg."""
    return degrees(atan2(field[2], hypot(field[0], field[1])))


def dipole(position, moment):
    """Field in nT at a position relative to a dipole in m, for its moment in A m^2."""
    d = np.asarray(position, float)
    r = max(float(np.linalg.norm(d)), 1e-6)
    m, u = np.asarray(moment, float), d / r
    return 100.0 * (3.0 * (m @ u) * u - m) / r ** 3  # mu0 / (4 pi) = 1e-7 T m/A = 100 nT m/A
