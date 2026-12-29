"""Sea water: density, sound speed, conductivity, pressure and sound absorption.

Density and pressure follow the equation of state EOS-80, conductivity the practical salinity scale PSS-78, and the sound
speed Chen and Millero, all as published in Fofonoff and Millard, Algorithms for computation of fundamental properties of
seawater, UNESCO Technical Papers in Marine Science 44, 1983. The coefficients were read from python-seawater (MIT licence)
and the check values of the UNESCO paper are in test_water.py. The absorption of sound follows Ainslie and McColm,
J. Acoust. Soc. Am. 103 (3), 1998. The freezing point is the formula of Millero in the same UNESCO paper. The viscosity follows Sharqawy,
Lienhard and Zubair, Desalination and Water Treatment 16, 354-380, 2010, which the ITTC uses for its tables of sea water (procedure
7.5-02-01-03, 2011). The formula is for 0 to 180 deg C, and for the last two degrees above the freezing point it is carried on.

The functions take the temperature in deg C on the old scale IPTS-68 of these formulas, which is 1.00024 times the present scale
ITS-90. The class Water takes the present scale. Salinity is on the practical scale, pressure in decibar above the atmosphere. One
decibar is close to one metre of water.
"""
from math import radians, sin

import numpy as np

T68 = 1.00024
C_35_15_0 = 4.2914  # S/m, conductivity of sea water with salinity 35 at 15 deg C (Culkin and Smith 1980)


def _poly(x, *a):
    """a[0] + a[1] x + a[2] x^2 ..."""
    y = 0.0
    for c in reversed(a):
        y = y * x + c
    return y


def density(salinity, temperature, pressure=0.0):
    """Density in kg/m^3."""
    s, t, p = (np.asarray(v, float) for v in (salinity, temperature, pressure))
    p, root = p / 10.0, np.sqrt(s)
    pure = _poly(t, 999.842594, 6.793952e-2, -9.095290e-3, 1.001685e-4, -1.120083e-6, 6.536332e-9)
    surface = pure + _poly(t, 8.24493e-1, -4.0899e-3, 7.6438e-5, -8.2467e-7, 5.3875e-9) * s \
        + _poly(t, -5.72466e-3, 1.0227e-4, -1.6546e-6) * s * root + 4.8314e-4 * s * s
    a = _poly(t, 3.239908, 1.43713e-3, 1.16092e-4, -5.77905e-7) + (_poly(t, 2.2838e-3, -1.0981e-5, -1.6078e-6) + 1.91075e-4 * root) * s
    b = _poly(t, 8.50935e-5, -6.12293e-6, 5.2787e-8) + _poly(t, -9.9348e-7, 2.0816e-8, 9.1697e-10) * s
    k = _poly(t, 19652.21, 148.4206, -2.327105, 1.360477e-2, -5.155288e-5) \
        + (_poly(t, 54.6746, -0.603459, 1.09987e-2, -6.1670e-5) + _poly(t, 7.944e-2, 1.6483e-2, -5.3009e-4) * root) * s
    return surface / (1.0 - p / (k + (a + b * p) * p))


def sound_speed(salinity, temperature, pressure=0.0):
    """Sound speed in m/s."""
    s, t, p = (np.asarray(v, float) for v in (salinity, temperature, pressure))
    p = p / 10.0
    pure = _poly(p, _poly(t, 1402.388, 5.03711, -5.80852e-2, 3.3420e-4, -1.47800e-6, 3.1464e-9),
                 _poly(t, 0.153563, 6.8982e-4, -8.1788e-6, 1.3621e-7, -6.1185e-10),
                 _poly(t, 3.1260e-5, -1.7107e-6, 2.5974e-8, -2.5335e-10, 1.0405e-12), _poly(t, -9.7729e-9, 3.8504e-10, -2.3643e-12))
    a = _poly(p, _poly(t, 1.389, -1.262e-2, 7.164e-5, 2.006e-6, -3.21e-8), _poly(t, 9.4742e-5, -1.2580e-5, -6.4885e-8, 1.0507e-8, -2.0122e-10),
              _poly(t, -3.9064e-7, 9.1041e-9, -1.6002e-10, 7.988e-12), _poly(t, 1.100e-10, 6.649e-12, -3.389e-13))
    b = -1.922e-2 - 4.42e-5 * t + (7.3637e-5 + 1.7945e-7 * t) * p
    return pure + a * s + b * s * np.sqrt(s) + (1.727e-3 - 7.9836e-6 * p) * s * s


_A = (0.0080, -0.1692, 25.3851, 14.0941, -7.0261, 2.7081)
_B = (0.0005, -0.0056, -0.0066, -0.0375, 0.0636, -0.0144)
_RT = (0.6766097, 2.00564e-2, 1.104259e-4, -6.9698e-7, 1.0031e-9)


def _salinity_of(root, t):
    d = t - 15.0
    return _poly(root, *_A) + d / (1.0 + 0.0162 * d) * _poly(root, *_B)


def salinity(ratio, temperature, pressure=0.0):
    """Practical salinity for a conductivity ratio C(S,T,p) / C(35,15,0)."""
    r, t, p = (np.asarray(v, float) for v in (ratio, temperature, pressure))
    rp = 1.0 + p * _poly(p, 2.070e-5, -6.370e-10, 3.989e-15) / (1.0 + 3.426e-2 * t + 4.464e-4 * t * t + (4.215e-1 - 3.107e-3 * t) * r)
    return _salinity_of(np.sqrt(r / (rp * _poly(t, *_RT))), t)


def conductivity_ratio(salt, temperature, pressure=0.0):
    """C(S,T,p) / C(35,15,0), the inverse of salinity."""
    s, t, p = (np.asarray(v, float) for v in (salt, temperature, pressure))
    x = np.sqrt(np.maximum(s, 0.0) / 35.0)
    for _ in range(20):  # Newton
        d = t - 15.0
        slope = _poly(x, *(i * c for i, c in enumerate(_A) if i)) + d / (1.0 + 0.0162 * d) * _poly(x, *(i * c for i, c in enumerate(_B) if i))
        x = np.maximum(x - (_salinity_of(x, t) - s) / slope, 0.0)
    rt = _poly(t, *_RT) * x * x
    a = 4.215e-1 - 3.107e-3 * t
    b = 1.0 + 3.426e-2 * t + 4.464e-4 * t * t
    c = p * _poly(p, 2.070e-5, -6.370e-10, 3.989e-15)
    d = b - a * rt
    return 0.5 * (np.sqrt(np.abs(d * d + 4.0 * rt * a * (b + c))) - d) / a


def conductivity(salt, temperature, pressure=0.0):
    """Conductivity in S/m."""
    return C_35_15_0 * conductivity_ratio(salt, temperature, pressure)


def pressure_at(depth, latitude=45.0):
    """Pressure in decibar at a depth in m for the standard ocean (Saunders 1981, as in python-seawater)."""
    c = 1.0 - (5.92e-3 + sin(abs(radians(latitude))) ** 2 * 5.25e-3)
    return (c - np.sqrt(c * c - 8.84e-6 * np.asarray(depth, float))) / 4.42e-6


def freezing_point(salt, pressure=0.0):
    """Temperature in deg C (IPTS-68) at which sea water freezes, for a salinity of 4 to 40."""
    s = np.asarray(salt, float)
    return (-0.0575 + 1.710523e-3 * np.sqrt(s) - 2.154996e-4 * s) * s - 7.53e-4 * np.asarray(pressure, float)


def viscosity(salt, temperature):
    """Dynamic viscosity in Pa s. The temperature is on the present scale, ITS-90."""
    t, s = np.asarray(temperature, float), np.asarray(salt, float) * 35.16504e-3 / 35.0  # kg of salt in 1 kg of water
    fresh = 4.2844e-5 + 1.0 / (0.157 * (t + 64.993) ** 2 - 91.296)
    return fresh * (1.0 + _poly(t, 1.541, 1.998e-2, -9.52e-5) * s + _poly(t, 7.974, -7.561e-2, 4.724e-4) * s * s)


def absorption(frequency, temperature=10.0, salt=35.0, depth=0.0, ph=8.0):
    """Absorption of sound in dB per km, for a frequency in kHz, 0.1 to 1000 kHz, and a depth in m."""
    f2, t, z = np.asarray(frequency, float) ** 2, temperature, np.asarray(depth, float) / 1000.0
    boron = 0.78 * np.sqrt(salt / 35.0) * np.exp(t / 26.0)
    magnesium = 42.0 * np.exp(t / 17.0)
    return 0.106 * boron * f2 / (boron ** 2 + f2) * np.exp((ph - 8.0) / 0.56) \
        + 0.52 * (1.0 + t / 43.0) * (salt / 35.0) * magnesium * f2 / (magnesium ** 2 + f2) * np.exp(-z / 6.0) \
        + 0.00049 * f2 * np.exp(-(t / 27.0 + z / 17.0))


class Water:
    """The water column of a scene: one temperature and salinity, or values at some depths.

    ocean: {water: {temperature: 15, salinity: 35}}
    ocean: {water: {depth: [0, 12, 18, 60], temperature: [21, 20.5, 14, 13], salinity: [36, 36, 37.5, 38]}}

    Between the depths the values are linear, below the last one they stay constant. The temperature 'freezing' is the freezing point of the
    water at each depth of the entry, for its salinity.
    """

    def __init__(self, temperature=15.0, salinity=35.0, depth=None):
        if isinstance(temperature, str):
            if temperature != 'freezing':
                raise ValueError(f"the temperature of the water is a number, a list of numbers or 'freezing', got '{temperature}'")
            temperature = freezing_point(salinity, 0.0 if depth is None else pressure_at(depth)) / T68
        self.depth = np.atleast_1d(np.asarray(0.0 if depth is None else depth, float))
        n = self.depth.size
        self.t, self.s = (np.asarray(v, float) for v in (temperature, salinity))
        if any(v.ndim and v.size != n for v in (self.t, self.s)):
            raise ValueError('the water needs one temperature and one salinity, or one of each for every entry of depth')
        self.t, self.s = np.broadcast_to(self.t, n), np.broadcast_to(self.s, n)
        if np.any(np.diff(self.depth) <= 0) or self.depth[0] < 0:
            raise ValueError('the depths of the water must start at 0 or below and grow')
        if np.any((self.t < -2.5) | (self.t > 40)) or np.any((self.s < 0) | (self.s > 42)):
            raise ValueError('the formulas for sea water hold for -2.5 to 40 deg C and a salinity of 0 to 42')
        # Pressure from the weight of the water above, in steps that are fine near the surface.
        z = np.unique(np.concatenate([self.depth, np.linspace(0.0, 1.0, 400) ** 2 * max(1000.0, 1.2 * self.depth[-1])]))
        db = z.copy()
        for _ in range(3):
            rho = density(self.salinity(z), T68 * self.temperature(z), db)
            db = np.concatenate([[0.0], np.cumsum(0.5 * (rho[1:] + rho[:-1]) * np.diff(z))]) * 9.81 / 1e4
        c = sound_speed(self.salinity(z), T68 * self.temperature(z), db)
        self._weight = density(self.salinity(z), T68 * self.temperature(z))
        slowness = np.concatenate([[0.0], np.cumsum(0.5 * (1.0 / c[1:] + 1.0 / c[:-1]) * np.diff(z))])
        self._z, self._db, self._rho, self._c, self._slowness = z, db, rho, c, slowness

    def temperature(self, depth):
        return np.interp(depth, self.depth, self.t)

    def salinity(self, depth):
        return np.interp(depth, self.depth, self.s)

    def pressure(self, depth):
        """Pressure of the water in decibar, without the atmosphere."""
        return np.interp(depth, self._z, self._db)

    def density(self, depth):
        return np.interp(depth, self._z, self._rho)

    def weight(self, depth):
        """Density without the effect of the pressure. A vehicle is pressed together about as much as the water, so this one counts for how it floats."""
        return np.interp(depth, self._z, self._weight)

    def viscosity(self, depth):
        """Kinematic viscosity in m^2/s."""
        return viscosity(self.salinity(depth), self.temperature(depth)) / self.weight(depth)

    def sound_speed(self, depth):
        return np.interp(depth, self._z, self._c)

    def conductivity(self, depth):
        return conductivity(self.salinity(depth), T68 * self.temperature(depth), self.pressure(depth))

    def mean_sound_speed(self, a, b):
        """Sound speed along a straight line between two depths: way over travel time."""
        if abs(a - b) < 1e-3:
            return float(self.sound_speed(a))
        return float((b - a) / (np.interp(b, self._z, self._slowness) - np.interp(a, self._z, self._slowness)))
