"""Waves near the coast: shelter behind land and breakwaters, shoaling and breaking in shallow water.

The result is a map with the local wave height relative to the open sea. The motion of the vehicles
and the picture both use it, so a harbor behind a breakwater is calm in both.

Shelter    Every direction of the sea is treated on its own and the energies are added, as for directional
           random waves (Goda, Takayama and Suzuki 1978; Coastal Engineering Manual, part II, chapter 7).
           At an edge the wave follows the direct term of the solution of Sommerfeld for a thin breakwater
           (Penney and Price 1952). It is one half on the line of the shadow.
Shoaling   Constant energy flux with the group velocity of linear theory.
Breaking   The height stays below Hrms = 0.42 h, the saturated surf zone of Thornton and Guza (1982).

The waves also turn in shallow water, see refraction.py. That changes their height, too. The limit for breaking counts for
the height with both. The shelter is found with straight rays, so behind an island the waves that turn around it are too low.

Not included: new waves that the wind makes behind the shelter. Waves that walls throw back are added in reflection.py.
"""
from concurrent.futures import ThreadPoolExecutor
from math import pi, sqrt

import numpy as np

from .refraction import Refraction

SATURATED = 0.42 * sqrt(2.0)  # Hs over depth in the surf zone
STEP = 4.0                    # degrees between the rays


def _edge_table():
    s = np.linspace(-12.0, 12.0, 48001)
    f = np.exp(-0.5j * pi * s ** 2)
    total = np.concatenate([[0.0], np.cumsum(0.5 * (f[1:] + f[:-1]))]) * (s[1] - s[0])
    start = 0.5 - 0.5j - total[s.size // 2]  # the integral from minus infinity to zero is (1 - i) / 2
    return s, np.abs(0.5 * (1.0 + 1.0j) * (total + start))


_S, _F = _edge_table()


def edge(sigma):
    """Wave height behind the edge of a thin breakwater. sigma is negative in the shadow."""
    sigma = np.asarray(sigma, float)
    far = 1.0 / (sqrt(2.0) * pi * np.maximum(np.abs(sigma), 1.0))
    return np.where(sigma < -12.0, far, np.where(sigma > 12.0, 1.0, np.interp(sigma, _S, _F)))


def _distances(blocked, angle, spacing):
    """Distance from every cell to the first blocked cell in one direction, inf when the view is free."""
    n, e = np.cos(angle), np.sin(angle)
    big = max(abs(n), abs(e))
    n, e = n / big, e / big
    out = np.where(blocked, np.float32(0.0), np.float32(np.inf))
    ni, ei = out.shape
    reach = 1
    while reach < ni + ei:  # the reach doubles in every round
        a, b = int(round(n * reach)), int(round(e * reach))
        if abs(a) >= ni or abs(b) >= ei:
            break
        ahead = out[max(0, a):ni + min(0, a), max(0, b):ei + min(0, b)] + np.float32(reach * spacing / big)
        # What was found before is always nearer than what the longer reach finds.
        here = out[max(0, -a):ni - max(0, a), max(0, -b):ei - max(0, b)]
        np.minimum(here, ahead, out=here)
        reach *= 2
    return out


def _directions(state, angles):
    """Share of the energy that comes from every direction."""
    mu = np.angle(np.exp(1j * (angles - np.radians(state.direction_from))))
    if not state.spreading:
        w = np.maximum(1.0 - np.abs(mu) / np.radians(STEP), 0.0)
    else:
        w = np.where(np.abs(mu) < pi / 2, np.maximum(np.cos(mu), 0.0) ** state.spreading, 0.0)
    return w / w.sum()


class WaveMap:
    """Local wave height relative to the open sea on a grid. Called with north and east."""

    def __init__(self, waves, world, states, most=140):
        t = world.ground
        stride = max(1, int(np.ceil(max(t.height.shape) / most)))
        ni, ei = t.height.shape
        n = t.origin[0] + t.spacing * np.arange(ni)
        e = t.origin[1] + t.spacing * np.arange(ei)
        blocked = t.height > -0.3
        N, E = np.meshgrid(n, e, indexing='ij')
        for area in world.flat_areas:
            site, length, width, _ = area
            dn, de = N - site.o[0], E - site.o[1]
            x, y = dn * site.d[0] + de * site.d[1], dn * site.s[0] + de * site.s[1]
            blocked |= (x > 0) & (x < length) & (y > 0) & (y < width)
        angles = np.radians(np.arange(0.0, 360.0, STEP))
        cut = (slice(None, None, stride),) * 2
        with ThreadPoolExecutor(8) as pool:
            far = np.array(list(pool.map(lambda a: _distances(blocked, a, t.spacing)[cut], angles)))
        free = np.isinf(far)
        dry, depth = blocked[cut], np.maximum(-t.height[cut], 0.05)
        energy, total = np.zeros(depth.shape), 0.0
        for s in states:
            if s.hs <= 0.0:
                continue
            weight = _directions(s, angles) * s.hs ** 2
            total += s.hs ** 2
            # A few wave lengths around the peak stand for the whole spectrum.
            omega = 2.0 * pi / s.tp * np.array([0.9, 1.05, 1.3, 1.7])
            share = np.array([0.3, 0.3, 0.25, 0.15])
            k = self._wave_number(omega, waves.depth)
            shoal = [self._group(w, waves.depth) / self._group(w, depth) for w in omega]
            for j in np.flatnonzero(weight > 1e-4 * s.hs ** 2):
                sides = [self._edge_beside(free, far, j, way) for way in (1, -1)]
                for q in range(omega.size):
                    a, b = [2.0 * np.sqrt(k[q] * r / pi) * np.sin(0.5 * gap) for gap, r in sides]
                    height = np.where(free[j], np.clip(edge(a) + edge(b) - 1.0, 0.0, 1.2),
                                      np.minimum(np.hypot(edge(-a), edge(-b)), 1.0))
                    energy += weight[j] * share[q] * height ** 2 * shoal[q]
        factor = np.sqrt(energy / total)
        hs, turned, self.bend = sqrt(total), 1.0, None
        if world.natural is not None and world.natural.height.shape == t.height.shape:
            bend = Refraction(waves, world.natural.height[cut], t.origin, t.spacing * stride)
            if bend.active:
                self.bend, turned = bend, bend.mean
        factor = factor / (1.0 + (factor * turned * hs / (SATURATED * depth)) ** 4) ** 0.25
        self.factor = np.where(dry, 0.0, factor)
        self.origin, self.spacing = np.asarray(t.origin, float), t.spacing * stride

    @staticmethod
    def _wave_number(omega, depth):
        from .ocean import wave_number
        return wave_number(np.asarray(omega, float), depth)

    @classmethod
    def _group(cls, omega, depth):
        """Group velocity of linear theory."""
        if depth is None:
            return 0.5 * 9.81 / omega
        depth = np.asarray(depth, float)
        k = cls._wave_number(np.full(depth.shape, omega), depth)
        kh = np.minimum(2.0 * k * depth, 300.0)
        return 0.5 * omega / k * (1.0 + kh / np.sinh(kh))

    @staticmethod
    def _edge_beside(free, far, j, way):
        """Angle to the next edge on one side of the direction j, and the distance to it."""
        count = free.shape[0]
        gap, r = np.full(free.shape[1:], pi), np.full(free.shape[1:], np.inf)
        open_ = np.ones(free.shape[1:], bool)
        for m in range(1, int(100.0 / STEP)):
            i = (j + way * m) % count
            found = open_ & (free[i] != free[j])
            blocked = np.where(free[i], far[(i - way) % count], far[i])  # the ray that meets the obstacle
            gap = np.where(found, np.radians((m - 0.5) * STEP), gap)
            r = np.where(found, blocked, r)
            open_ &= ~found
        return gap, r

    def __call__(self, north, east):
        f = self.factor
        x = np.clip((np.asarray(north, float) - self.origin[0]) / self.spacing, 0.0, f.shape[0] - 1.001)
        y = np.clip((np.asarray(east, float) - self.origin[1]) / self.spacing, 0.0, f.shape[1] - 1.001)
        i, j = np.floor(x).astype(int), np.floor(y).astype(int)
        a, b = x - i, y - j
        return (f[i, j] * (1 - a) + f[i + 1, j] * a) * (1 - b) + (f[i, j + 1] * (1 - a) + f[i + 1, j + 1] * a) * b
