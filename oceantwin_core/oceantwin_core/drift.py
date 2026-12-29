"""Slow push of the waves on a floating hull.

A wave that is thrown back by a hull leaves some of its momentum there. The force grows with the square of the
wave height. It is small next to the force that rocks the hull, but it always points the same way, so it moves a
ship that keeps its station and slows a ship under way.

Mean force     Two sources, both given for a wave of the amplitude a:
               1. Tables for a container ship of 175 m and a supply vessel of 83 m. They were calculated with ShipX
                  and come with the Marine Systems Simulator (T. I. Fossen, MIT License), see tools/make_drift_table.py.
               2. All other hulls: 1/2 rho g a^2 times the integral of sin^2 of the angle between the wave and the
                  waterline (Faltinsen et al. 1980), times the part of the wave that a hull of this draft throws back,
                  alpha = (pi I1(x))^2 / ((pi I1(x))^2 + K1(x)^2), from Fujii and Takahashi (1975) as printed in
                  Tsujimoto, Shibata, Kuroda and Takagi (2008), doi 10.2534/jjasnaoe.8.177. There x = k T for a hull
                  that is held. A free hull also makes waves of its own. x = 2 k T fits the beam-sea force of the four
                  ships in MSS best (test_weather.py), so it is used here. The waterline is a parabola.
Slow change    Newman's approximation (1974): pairs of waves give the geometric mean of their two mean forces, so
               the force follows the groups of the waves. Forces of opposite sign are kept apart (Standing et al. 1987).
Short waves    The simulated field ends at four times the peak frequency. Shorter waves hold less than one percent of
               the energy, but a small boat throws all of them back. Their mean push is added as a steady force.

Not included: the effect of the speed for hulls without a table, and the turning moment. It is zero in the tables too.
"""
from math import cos, hypot, pi, sin, sqrt
from pathlib import Path

import numpy as np

TABLES = Path(__file__).parent / 'config' / 'wave_drift.npz'
FREE = 2.0  # factor on the draft for a hull that is free to move


def _bessel(x):
    """exp(-x) I1(x) and exp(x) K1(x), Abramowitz and Stegun 9.8.3, 9.8.4, 9.8.7 and 9.8.8."""
    x = np.maximum(np.asarray(x, float), 1e-9)
    t, u = (np.minimum(x, 3.75) / 3.75) ** 2, 3.75 / np.maximum(x, 3.75)
    low = np.exp(-x) * x * np.polyval([0.00032411, 0.00301532, 0.02658733, 0.15084934, 0.51498869, 0.87890594, 0.5], t)
    high = np.polyval([-0.00420059, 0.01787654, -0.02895312, 0.02282967, -0.01031555, 0.00163801, -0.00362018, -0.03988024,
                       0.39894228], u) / np.sqrt(x)
    small = np.minimum(x, 2.0)
    i1 = small * np.polyval([0.00032411, 0.00301532, 0.02658733, 0.15084934, 0.51498869, 0.87890594, 0.5], (small / 3.75) ** 2)
    s, v = (small / 2.0) ** 2, 2.0 / np.maximum(x, 2.0)
    k_low = np.exp(small) * (np.log(small / 2.0) * i1 + np.polyval(
        [-0.00004686, -0.00110404, -0.01919402, -0.18156897, -0.67278579, 0.15443144, 1.0], s) / small)
    k_high = np.polyval([-0.00068245, 0.00325614, -0.00780353, 0.01504268, -0.03655620, 0.23498619, 1.25331414], v) / np.sqrt(x)
    return np.where(x < 3.75, low, high), np.where(x < 2.0, k_low, k_high)


def thrown_back(kT):
    """Part of the energy of a wave that a wall of the draft T throws back, k is the wave number."""
    i, k = _bessel(kT)
    i, k = (pi * i) ** 2, k ** 2 * np.exp(-4.0 * np.maximum(kT, 1e-9))
    return i / (i + k)


def waterline(slenderness, angle, points=400):
    """Integral of the wave push over a parabolic waterline for waves that run at angle to the bow.

    Returns the part along the hull divided by the beam and the part across it divided by the length."""
    x = np.linspace(-0.5, 0.5, points + 1)
    y = 0.5 * slenderness * (1.0 - 4.0 * x ** 2)
    dx, dy = np.diff(x), np.diff(y)
    out = np.zeros(2)
    for side in (1.0, -1.0):
        n = np.array([-dy, side * dx])  # outward normal times the length of the piece
        length = np.hypot(*n)
        hit = np.minimum((cos(angle) * n[0] + sin(angle) * n[1]) / length, 0.0)
        out -= n @ hit ** 2
    return out / np.array([slenderness, 1.0])


class WaveDrift:
    """Drift force of one hull. name is a table (s175 or supply), without it the hull is taken from its size."""

    def __init__(self, length, beam, draft, name=None, hulls=1, rho=1025.0, gravity=9.81):
        self.length, self.gravity, self.hulls = float(length), gravity, hulls
        q = 0.5 * rho * gravity
        self.scale = q * np.array([beam * hulls, length, length ** 2])
        if name is not None:
            with np.load(TABLES) as f:
                if f'{name}_drift' not in f:
                    raise ValueError(f"unknown drift table '{name}', available: "
                                     + ', '.join(sorted(k[:-6] for k in f.files if k.endswith('_drift'))))
                self.root, self.froude, self.data = f[f'{name}_root'], f[f'{name}_froude'], f[f'{name}_drift'].astype(float)
        else:
            # The data has the axes: speed, root of k L, angle of the waves to the bow (0: from behind), force.
            self.root, self.froude = np.linspace(0.0, 14.0, 113), np.zeros(1)
            shape = np.array([[*waterline(beam / length, a), 0.0] for a in np.radians(np.arange(0.0, 181.0, 10.0))])
            back = thrown_back(FREE * self.root ** 2 / length * draft)
            self.data = back[None, :, None, None] * shape[None, None]
        self._key = None

    def mean(self, k, angle, froude=0.0):
        """Mean force along and across the hull in N and moment in N m, for waves of the amplitude 1 m."""
        root = np.sqrt(np.asarray(k, float) * self.length)
        i = np.clip(np.searchsorted(self.root, root) - 1, 0, len(self.root) - 2)
        f = np.clip((root - self.root[i]) / (self.root[i + 1] - self.root[i]), 0.0, 1.0)[..., None]
        a = (np.asarray(angle, float) + pi) % (2.0 * pi) - pi
        side = np.where(a < 0.0, -1.0, 1.0)[..., None] * np.array([0.0, 1.0, 1.0]) + np.array([1.0, 0.0, 0.0])
        b = np.degrees(np.abs(a)) / 10.0
        j = np.minimum(b.astype(int), 17)
        g = (b - j)[..., None]
        m = int(np.clip(np.searchsorted(self.froude, froude) - 1, 0, max(len(self.froude) - 2, 0)))
        h = 0.0 if len(self.froude) == 1 else float(np.clip((froude - self.froude[m]) / (self.froude[m + 1] - self.froude[m]), 0, 1))
        D = self.data[m] if h == 0.0 else (1.0 - h) * self.data[m] + h * self.data[m + 1]
        value = (1 - f) * ((1 - g) * D[i, j] + g * D[i, j + 1]) + f * ((1 - g) * D[i + 1, j] + g * D[i + 1, j + 1])
        return value * side * self.scale * np.where(root < self.root[0], 0.0, 1.0)[..., None]

    def force(self, waves, position, heading, speed, t):
        """Force and moment on the hull (6 values in the body frame) at the time t."""
        froude = max(speed, 0.0) / sqrt(self.gravity * self.length)
        moved = waves.bend is not None and self._key is not None and hypot(position[0] - self._key[3], position[1] - self._key[4]) > 3.0
        if self._key is None or moved or abs(sin(0.5 * (heading - self._key[0]))) > 0.01 or abs(froude - self._key[1]) > 0.004 \
                or self._key[2] is not waves:
            _, k, cn, ce, _, _ = waves.at(position[0], position[1], t)
            Q = self.mean(k, np.arctan2(ce, cn) - heading, froude).T
            self._plus, self._minus = np.sqrt(np.maximum(Q, 0.0)), np.sqrt(np.maximum(-Q, 0.0))
            k, square, beta = waves.tail
            self._short = square @ self.mean(k, beta - heading, froude) if len(k) else np.zeros(3)
            self._key = (heading, froude, waves, position[0], position[1])
        near = 1.0 if waves.local is None else waves.local(position[0], position[1])
        if waves.ice is not None:  # for waves shorter than all others
            i = np.argmax(waves.omega)
            near = near * float(np.max(waves.ice.factor(position[0], position[1], waves.omega[i], waves.cn[i], waves.ce[i])))
        a, _, _, _, angle, _ = waves.at(position[0], position[1], t)
        z = a * np.exp(1j * angle)
        x, y, n = np.abs(self._plus @ z) ** 2 - np.abs(self._minus @ z) ** 2 + near ** 2 * self._short
        return np.array([x, y, 0.0, 0.0, 0.0, n])


__all__ = ['WaveDrift', 'thrown_back', 'waterline']
