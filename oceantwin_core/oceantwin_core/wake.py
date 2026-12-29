"""Waves and flow that the vehicles make, and what they do to other vehicles, near walls and in shallow water.

Everything follows from the length, beam, draft, displaced volume and speed of a hull, so it works for
every vehicle, also for new ones.

* Waves behind a hull: thin-ship theory (Michell 1898) for deep and shallow water with the method of
  stationary phase. The hull has a parabolic distribution of its section area. A submerged vehicle is a
  line of sources at its depth. The angle of the wake follows from the depth Froude number.
  This theory gives far too high waves for full and slow ships. The waves of a surface vehicle are therefore
  scaled down to the height that Kriebel and Seelig (2005) found in measurements, where that is lower.
* Flow around a hull: a line of sources, mirrored at the surface and at the seabed. It pushes and pulls
  vehicles nearby. Two hulls attract each other (Lagally's theorem), and so do a hull and a wall.
* Squat: the sinkage of Tuck (1966) with the coefficients of Ha and Gourlay (2017) and the critical speed
  in a channel of Delefortrie et al., "Bank interaction effects on ships in 6 DOF".
* Resistance in shallow water: the factor of Raven (2016) for the viscous resistance.
* Bow wave: height of Noblesse et al. (2008).
* Slamming: change of the added-mass momentum of a wedge with the wetted width of Wagner (1932).

These are estimates of ideal-fluid theory, not a flow computation. The flow under a keel that nearly
touches the ground, the lift of a hull that drifts, the moment that turns the bow away from a bank and
the waves of an accelerating ship are not modeled. The shortest waves close to the track are left out,
because the turbulent water behind a real hull damps them.
"""
from cmath import polar, rect
from copy import copy
from functools import lru_cache
from math import asin, atan2, cos, exp, hypot, log, pi, sin, sqrt, tan, tanh

import numpy as np

from .ocean import WaveField

GRAVITY = 9.81
POINTS = 65           # of a wave table
STEEPEST = 0.30       # the waves are kept below this product of wave number and amplitude, they break at 0.44
FARTHEST = 260.0      # end of the waves, as a phase of the transverse waves in rad
SLOWEST = 0.6         # m/s, below this speed the waves are shorter than 0.25 m and are left out
LIMIT = 0.02          # smallest square of the distance to the edge of the wake, see WaveTable

# Mean sinkage coefficients of the bow and the stern, Table 3 of Ha and Gourlay (2017):
# nine container ships, and five tankers and bulk carriers.
SLENDER, FULL = (1.562, 1.072), (1.969, 0.508)


def smoothstep(a, b, x):
    x = min(max((x - a) / (b - a), 0.0), 1.0)
    return x * x * (3.0 - 2.0 * x)


# ---------------------------------------------------------------- shallow and narrow water

def critical_froude(blockage=0.0):
    """Depth Froude number at which a channel limits the speed. 1 in open water."""
    return (2.0 * sin(asin(1.0 - min(max(blockage, 0.0), 1.0)) / 3.0)) ** 1.5


def sinkage(speed, depth, length, volume, block, blockage=0.0):
    """Sinkage in m of the bow and the stern of a ship at a speed in m/s, positive down.

    The formula has no limit at the critical speed. It is kept at the value for 90 % of that speed.
    """
    if not np.isfinite(depth) or depth <= 0.0:
        return 0.0, 0.0
    crit = critical_froude(blockage)
    f = min(abs(speed) / sqrt(GRAVITY * depth), 0.9 * crit)
    number = volume / length ** 2 * f * f / sqrt(crit * crit - f * f)
    bow, stern = SLENDER if block < 0.76 else FULL
    return bow * number, stern * number


def shallow_resistance(draft, depth):
    """Increase of the viscous resistance relative to deep water, after Raven (2016)."""
    return 0.57 * min(draft / depth, 1.0) ** 1.79 if depth > 0.0 else 0.57


def bow_wave(speed, draft, slope):
    """Height of the bow wave in m, its distance from the stem in m and whether it breaks unsteadily.

    slope is the tangent of half the entrance angle of the waterline.
    """
    head = speed * speed / GRAVITY
    if head < 1e-6:
        return 0.0, 0.0, False
    z = 2.2 / (1.0 + speed / sqrt(GRAVITY * draft)) * slope * sqrt(1.0 + slope * slope)
    unsteady = z >= 0.5
    z = min(z, 0.5)
    # A particle that rises to z and keeps its energy is this far behind the stem at the crest.
    return z * head, head * sqrt(2.0 * z * max(1.0 - 2.0 * z, 0.02)), unsteady


# ---------------------------------------------------------------- waves behind a hull

def measured_height(speed, length, draft, block, entrance, depth=np.inf):
    """Height in m, crest to trough, of the largest wave of a ship at one ship length from its track.

    The formula of Kriebel and Seelig (2005) for displacement hulls, as printed in ERDC/CHL CHETN-IX-46 (2017),
    equations 1 to 5. entrance is the length from the stem to the full width of the waterline.
    """
    froude = speed / sqrt(GRAVITY * length)
    if np.isfinite(depth):
        froude *= exp(min(2.5 * (1.0 - block) * draft / depth, 3.0))
    hull = 1.0 + 8.0 * tanh(0.45 * max(length / entrance - 2.0, 0.0)) ** 3
    return hull * max(froude - 0.1, 0.0) ** 2 * speed ** 2 / GRAVITY


def _hull_integral(e):
    e = np.maximum(np.abs(e), 0.03)
    return (np.sin(e) - e * np.cos(e)) / e ** 3


_X, _W = np.polynomial.legendre.leggauss(12)
_DEEP, _SHARE = 0.5 * (_X + 1.0), 0.75 * (1.0 - (0.5 * (_X + 1.0)) ** 2) * _W  # parabolic frames


def _airy(x):
    """Ai, Bi and their derivatives for -4.5 < x < 4.5, from the power series."""
    x = np.asarray(x, float)
    f, g, fd, gd = np.ones_like(x), x.copy(), np.zeros_like(x), np.ones_like(x)
    a, b = np.ones_like(x), x.copy()
    for n in range(1, 40):
        fd, gd = fd + a * x * x / (3 * n - 1), gd + b * x * x / (3 * n)
        a, b = a * x ** 3 / ((3 * n - 1) * (3 * n)), b * x ** 3 / ((3 * n) * (3 * n + 1))
        f, g = f + a, g + b
    c, d = 0.355028053887817, 0.258819403792807
    return c * f - d * g, sqrt(3.0) * (c * f + d * g), c * fd - d * gd, sqrt(3.0) * (c * fd + d * gd)


def _airy_table(step=0.125, last=4.0):
    """Rows for z = 0 to 4 inside the wake: size and angle of Ai - i Bi and of Bi' + i Ai' at -z, and Ai and Ai' at +z outside."""
    z = np.arange(0.0, last + 0.5 * step, step)
    ai, bi, aid, bid = _airy(-z)
    first, second = np.unwrap(np.angle(ai - 1j * bi)), np.unwrap(np.angle(bid + 1j * aid))
    out = _airy(z)
    return np.column_stack([np.hypot(ai, bi), first, np.hypot(aid, bid), second, out[0], out[2]])


AIRY = _airy_table()


def _limited(w, k):
    """Amplitude w of a wave with the number k, not steeper than a wave can be."""
    steep = np.square(w * k / STEEPEST)
    return w / np.sqrt(np.sqrt(1.0 + steep * steep))


class WaveTable:
    """Directions and amplitudes of the waves behind a hull, for one speed and one depth.

    A wave with the angle psi to the course is stationary for the ship if k cos(psi)^2 = g/U^2 tanh(k h). Its crests reach the
    ray y = a x behind its source where the phase k (x cos(psi) - y sin(psi)) is stationary. a has a maximum, the edge of the wake,
    where the transverse and the divergent wave become one. There the method of stationary phase fails, so the surface follows from
    the uniform expansion of Chester, Friedman and Ursell (1957), which Ursell (1960) used for ship waves:

        zeta = Im{(S x^(-1/3) Ai(-z) + i D x^(-2/3) Ai'(-z)) exp(i F)},   z = (3/4 (phase_d - phase_t))^(2/3)

    F is the mean of the two phases. Far inside the wake this is the same as two waves with stationary phase. Outside, z is negative
    and the waves fade.

    The bow and the stern make waves of their own (split). A hull with a parabolic section area has the wave amplitude
    (sin(e) - e cos(e)) / e^3 with e = k L cos(psi) / 2. That is a part with exp(i e), a source at the bow, and its conjugate, a source
    at the stern. Above the Froude number 0.7 both cancel each other nearly, there the waves come from the middle of the hull.

    rows: equally spaced in q = sqrt(1 - (a / edge)^2), with psi of the transverse and of the divergent wave, S (real, imaginary) and
    D (real, imaginary) of the bow. The stern has the conjugate. bend is z / (x^(2/3) q^2) at the edge. Above the critical speed of
    shallow water (fast) there are only divergent waves, with D for their amplitude times sqrt(x).
    highest: the waves are scaled down to this height in m at one ship length beside the track.
    """

    def __init__(self, speed, depth, length, area, draft=0.0, offset=0.0, submergence=None, highest=None):
        self.speed, self.depth = speed, depth
        self.length, self.area, self.draft, self.offset, self.submergence = length, area, draft, offset, submergence
        K, h = GRAVITY / speed ** 2, depth
        self.K = K
        froude = speed / sqrt(GRAVITY * h) if np.isfinite(h) else 0.0
        self.fast = froude > 1.0
        self.split = not self.fast and 0.5 * K * length > 1.0
        first = np.arccos(1.0 / froude) + 1e-3 if self.fast else 0.0
        psi = np.linspace(first, 1.32, 700 if self.fast else 4001)
        k = self.wave_number(psi)
        dk = np.gradient(k, psi, edge_order=2)
        c, s = np.cos(psi), np.sin(psi)
        D = dk * s + k * c
        a = (dk * c - k * s) / D
        m = 0 if self.fast else int(np.argmax(a))
        self.edge = float(a[m])
        slope = np.abs(np.gradient(a, psi, edge_order=2) * D)
        q = np.linspace(0.0, 1.0, POINTS)
        self.rows, self.bend = np.zeros((POINTS, 6)), 0.0
        if self.fast:
            target = self.edge * np.sqrt(1.0 - q * q)
            angle = np.interp(target, a[::-1], psi[::-1])
            curvature = np.interp(np.interp(np.minimum(target, self.edge * sqrt(1.0 - LIMIT)), a[::-1], psi[::-1]), psi, slope)
            self.rows[:, 0], self.rows[:, 1] = psi[0], angle
            self.rows[:, 4] = self.amplitude(angle) * np.sqrt(2.0 * pi / np.maximum(curvature, 1e-9)) * _long_enough(angle)
        else:
            u, v, w = a[m - 1:m + 2]  # the top of the parabola through three points
            top = 0.5 * (u - w) / (u - 2.0 * v + w)
            self.edge, crest = float(v - 0.25 * (u - w) * top), psi[m] + top * (psi[1] - psi[0])
            angles, waves = np.zeros((2, POINTS)), np.zeros((2, POINTS), complex)
            for column, part in ((0, slice(m, None, -1)), (1, slice(m, None))):
                # Near the edge a is a parabola of psi, so psi is nearly a straight line of q
                angle = np.interp(q, np.sqrt(np.maximum(1.0 - (a[part] / self.edge) ** 2, 0.0)), psi[part])
                angle[0] = crest
                angles[column] = angle
                waves[column] = self.amplitude(angle, self.split) * np.sqrt(2.0 * pi / np.maximum(np.interp(angle, psi, slope), 1e-9)) * _long_enough(angle)
            t, d = (self.wave_number(x) * (np.cos(x) - self.edge * np.sqrt(1.0 - q * q) * np.sin(x)) for x in angles)
            z = (0.75 * np.maximum(d - t, 1e-12)) ** (2.0 / 3.0)
            S, D = sqrt(pi) * (waves[0] + waves[1]) * z ** 0.25, sqrt(pi) * (waves[1] - waves[0]) / z ** 0.25
            use, near = (q > 0.12) & (q < 0.4), q <= 0.12  # one part of S and D is infinite at the edge, the product is smooth
            for x in (S, D):
                x[near] = np.polyval(np.polyfit(q[use], x[use], 3), q[near])
            self.bend = float(np.polyval(np.polyfit(q[use], z[use] / q[use] ** 2, 2), 0.0))
            self.rows[:] = np.column_stack([angles[0], angles[1], S.real, S.imag, D.real, D.imag])
        if highest is not None:
            line, scale = self._beside(length), 1.0
            for _ in range(3):  # the lower waves are farther from the limit of the steepness
                scale *= min(highest / max(self._largest(line, scale), 1e-9), 1.0 if _ == 0 else 2.0)
                if _ == 0 and self._largest(line, scale) < 0.98 * highest:
                    break
            self.rows[:, 2:] *= scale

    @property
    def sources(self):
        """Where the waves start: distance from the middle toward the bow, and 1 for the bow, -1 for the stern, 0 for the whole hull."""
        return ((0.5 * self.length, 1), (-0.5 * self.length, -1)) if self.split else ((0.0, 0),)

    def start(self, x):
        """The part of the waves of one source that is there x m behind it. Closer to it the formula does not hold."""
        a, b = (0.5 / self.K, 2.0 / self.K) if self.split else (0.3 * self.length, 0.6 * self.length)
        u = np.clip((x - a) / (b - a), 0.0, 1.0)
        return u * u * (3.0 - 2.0 * u)

    def height(self, y):
        """Height of the largest wave, crest to trough, along a line y m beside the track."""
        return self._largest(self._beside(y))

    def _beside(self, y):
        """The waves along this line before the limit of the steepness: the part that is there, size, wave number and sin(phase)."""
        wave = 2.0 * pi / self.K
        x = np.arange(y / (1.2 * self.edge) - 0.5 * self.length, y / self.edge + max(6.0 * y, 8.0 * wave), wave / 40.0)[:8000]
        return [(there, w, k, np.sin(phase)) for there, waves in self._from_sources(x, np.full(x.size, float(y))) for w, k, _, phase in waves]

    @staticmethod
    def _largest(line, scale=1.0):
        z = sum(there * _limited(scale * w, k) * s for there, w, k, s in line)
        turns = np.flatnonzero(np.diff(np.sign(np.diff(z)))) + 1
        return float(np.abs(np.diff(z[turns])).max(initial=0.0))

    def wave_number(self, psi):
        c2 = np.cos(psi) ** 2
        k = self.K / c2
        if np.isfinite(self.depth):
            for _ in range(60):
                th = np.tanh(k * self.depth)
                step = (k * c2 - self.K * th) / np.maximum(c2 - self.K * self.depth * (1.0 - th * th), 1e-9)
                k = np.maximum(k - step, 1e-6 * self.K)
                if np.max(np.abs(step) / k) < 1e-12:
                    break
        return k

    def amplitude(self, psi, bow=False):
        """Amplitude function A of the free waves: the surface is the integral of A sin(phase) over psi.

        bow: only the waves of the bow, a complex number. With the phase measured from there the surface is the imaginary part of
        the integral of A exp(i phase), and the stern has the conjugate."""
        k = self.wave_number(psi)
        alpha = k * np.cos(psi)
        h = self.depth
        level = np.array([self.submergence]) if self.submergence is not None else self.draft * _DEEP
        share = np.ones(1) if self.submergence is not None else _SHARE
        decay = np.exp(-np.multiply.outer(k, level))
        near = np.ones_like(k)
        if np.isfinite(h):
            kh = np.minimum(k * h, 300.0)
            decay = decay * (1.0 + np.exp(-2.0 * np.multiply.outer(k, np.maximum(h - level, 0.0)))) / (1.0 + np.exp(-2.0 * kh))[..., None]
            near = np.tanh(kh) - kh / np.cosh(kh) ** 2
        e = 0.5 * alpha * self.length
        body = self.area * 2.0 * self.length * (-0.5 * (e + 1j) / e ** 3 if bow else _hull_integral(e))
        if self.offset > 0.0:
            body = body * 2.0 * np.cos(k * np.sin(psi) * self.offset)
        return -self.speed ** 2 / (pi * GRAVITY) * k * k * np.cos(psi) * alpha * body * (decay @ share) / near

    def many(self, x, y):
        """at() for arrays: two waves from every source. Outside of the wake both are the same."""
        return [(_limited(w, k) * there, k, psi, phase) for there, waves in self._from_sources(x, y) for w, k, psi, phase in waves]

    def _from_sources(self, x, y):
        for shift, side in self.sources:
            xs = np.asarray(x, float) + shift
            yield self.start(xs), self._many(np.maximum(xs, 0.3 / self.K), np.abs(np.asarray(y, float)), side)

    def _many(self, x, y, side):
        a = y / x / self.edge
        q2 = 1.0 - a * a
        q = np.sqrt(np.maximum(q2, 0.0)) * (POINTS - 1)
        i = np.minimum(q.astype(int), POINTS - 2)
        row = self.rows[i] + (q - i)[:, None] * (self.rows[i + 1] - self.rows[i])
        k = [self.wave_number(row[:, c]) for c in (0, 1)]
        phase = [kk * (x * np.cos(row[:, c]) - y * np.sin(row[:, c])) for c, kk in enumerate(k)]
        if self.fast:
            u = np.clip((a - 0.947) / 0.156, 0.0, 1.0)
            wave = [np.zeros(x.size), row[:, 4] * (1.0 - u * u * (3.0 - 2.0 * u)) / np.sqrt(x) * np.exp(-0.25j * pi)]
        else:
            half = 0.5 * np.maximum(phase[1] - phase[0], 0.0)
            z = np.where(q2 > 0.0, (1.5 * half) ** (2.0 / 3.0), self.bend * x ** (2.0 / 3.0) * q2)
            j = -1j if side < 0 else 1j
            S, D = 0.5 * (row[:, 2] + j * row[:, 3]) / np.cbrt(x), 0.5 * (row[:, 4] + j * row[:, 5]) / np.cbrt(x) ** 2
            p, r = np.minimum(np.abs(z), 4.0) / 0.125, np.maximum(z, 4.0)
            i = np.minimum(p.astype(int), len(AIRY) - 2)
            t = AIRY[i] + (p - i)[:, None] * (AIRY[i + 1] - AIRY[i])
            far, xi = z > 4.0, r ** 1.5 / 1.5
            m, first = np.where(far, r ** -0.25 / sqrt(pi), t[:, 0]), np.where(far, xi - 0.25 * pi + 5.0 / (72.0 * xi), t[:, 1]) - half
            n, second = np.where(far, r ** 0.25 / sqrt(pi), t[:, 2]), np.where(far, xi - 0.25 * pi - 7.0 / (72.0 * xi), t[:, 3]) - half
            out = (S * t[:, 4] + 1j * D * t[:, 5]) * (z > -4.0)
            wave = [np.where(q2 > 0.0, S * m * np.exp(-1j * first) - D * n * np.exp(-1j * second), out),
                    np.where(q2 > 0.0, S * m * np.exp(1j * first) + D * n * np.exp(1j * second), out)]
        return [(np.abs(w), kk, row[:, c], f + np.angle(w)) for c, (w, kk, f) in enumerate(zip(wave, k, phase))]

    def at(self, x, y):
        """The waves at x m behind the middle of the ship and y m beside its track.

        Returns (amplitude, wave number, angle, phase) of each wave. The surface is amplitude times sin(phase).
        """
        out = []
        for shift, side in self.sources:
            there = float(self.start(x + shift))
            if there > 0.0:
                out += [(w * there, k, psi, phase) for w, k, psi, phase in self._at(x + shift, abs(y), side)]
        return out

    def _at(self, x, y, side):
        a = y / x / self.edge
        q2 = 1.0 - a * a
        third = x ** (1.0 / 3.0)
        z = 1.0 if self.fast else self.bend * third * third * q2
        if z <= -4.0 or self.fast and a >= 1.103:
            return ()
        q = sqrt(max(q2, 0.0)) * (POINTS - 1)
        i = min(int(q), POINTS - 2)
        row = (self.rows[i] + (q - i) * (self.rows[i + 1] - self.rows[i])).tolist()
        waves = []
        for psi in ((row[1],) if self.fast or q2 <= 0.0 else row[:2]):
            c2 = cos(psi) ** 2
            k = self.K / c2
            if k * self.depth < 12.0:
                for _ in range(8):
                    th = tanh(k * self.depth)
                    k = max(k - (k * c2 - self.K * th) / max(c2 - self.K * self.depth * (1.0 - th * th), 1e-9), 1e-6 * self.K)
            waves.append((k, psi, k * (x * cos(psi) - y * sin(psi))))
        if self.fast:
            size = [row[4] * (1.0 - smoothstep(0.947, 1.103, a)) / sqrt(x) * rect(1.0, -0.25 * pi)]
        else:
            j = -1j if side < 0 else 1j
            S, D = 0.5 * (row[2] + j * row[3]) / third, 0.5 * (row[4] + j * row[5]) / (third * third)
            half = 0.5 * max(waves[1][2] - waves[0][2], 0.0) if q2 > 0.0 else 0.0
            if q2 > 0.0:
                z = (1.5 * half) ** (2.0 / 3.0)
            if z > 4.0:
                xi = z ** 1.5 / 1.5
                m, n, first, second = z ** -0.25 / sqrt(pi), z ** 0.25 / sqrt(pi), xi - 0.25 * pi + 5.0 / (72.0 * xi), xi - 0.25 * pi - 7.0 / (72.0 * xi)
            else:
                p = abs(z) / 0.125
                i = min(int(p), len(AIRY) - 2)
                m, first, n, second, ai, aid = (AIRY[i] + (p - i) * (AIRY[i + 1] - AIRY[i])).tolist()
            if q2 > 0.0:  # each of the two waves gets its part of the Airy functions
                u, v = rect(m, first - half), rect(n, second - half)
                size = [S * u.conjugate() - D * v.conjugate(), S * u + D * v]
            else:
                size = [2.0 * (S * ai + 1j * D * aid)]
        return [(abs(w) / sqrt(sqrt(1.0 + (abs(w) * k / STEEPEST) ** 4)), k, psi, phase + polar(w)[1]) for w, (k, psi, phase) in zip(size, waves) if w != 0.0]


def _long_enough(psi):
    """The shortest divergent waves are left out."""
    return np.clip((14.0 - 1.0 / np.cos(psi) ** 2) / 4.0, 0.0, 1.0)


class Passing(WaveField):
    """A few plane waves that stand for the waves of a ship close to one point and time."""

    def __init__(self, a, k, omega, beta, angle, north, east, t, depth, current):
        self.a, self.k, self.omega = np.array(a), np.array(k), np.array(omega)
        self.cn, self.ce = np.cos(beta), np.sin(beta)
        self.omega_e = self.omega + self.k * (self.cn * current[0] + self.ce * current[1])
        self.angle, self.origin, self.depth, self.local = np.array(angle), (north, east, t), depth, None  # these waves do not turn
        self.ice = None

    def _angle(self, north, east, t):
        n, e, t0 = self.origin
        return self.angle + self.k * (self.cn * (north - n) + self.ce * (east - e)) - self.omega_e * (t - t0)

    def elevation(self, north, east, t):
        n, e, t0 = self.origin
        phase = self.k * (self.cn * (np.asarray(north, float)[..., None] - n) + self.ce * (np.asarray(east, float)[..., None] - e))
        return np.cos(phase + self.angle - self.omega_e * (t - t0)) @ self.a


# ---------------------------------------------------------------- hulls

@lru_cache(maxsize=2000)
def shared_table(*values):
    """The boats of a swarm have the same hull, so they use the same tables."""
    return WaveTable(*values)


class Hull:
    """What a vehicle does to the water: its size, its smoothed velocity and the waves and the flow it makes."""

    def __init__(self, vehicle):
        L, B, H = vehicle.size
        volume = vehicle.mass / vehicle.rho
        pontoon = vehicle.cfg.get('pontoon')
        self.length, self.volume = float(L), float(volume)
        self.offset = float(pontoon['offset']) if pontoon else 0.0
        self.beam = float(pontoon['beam']) if pontoon else float(B)
        self.on_surface = vehicle.on_surface
        self.draft = float(vehicle.draft) if vehicle.on_surface else 0.5 * float(H)
        self.width = 2.0 * self.offset + self.beam
        hulls = 2.0 if pontoon else 1.0
        self.block = volume / (hulls * L * self.beam * self.draft) if vehicle.on_surface else 1.0
        self.area = 1.5 * volume / L / hulls  # largest section of one hull with parabolic area
        self.slope = float(vehicle.cfg.get('entrance_slope', 2.0 * self.beam / L))
        self.entrance = float(vehicle.cfg.get('entrance_length', 0.5 * L))
        # Line of sources: position along the hull and the change of the section area there
        edges = np.linspace(-0.5, 0.5, 15) * L
        S = hulls * self.area * (1.0 - (2.0 * edges / L) ** 2)
        self.x, self.change = 0.5 * (edges[1:] + edges[:-1]), -np.diff(S)  # sources at the bow, sinks at the stern
        self.change *= volume / float(self.change @ self.x)  # the dipole moment is speed times volume
        self.table, self.tables = None, {}  # the present table, and all tables made so far
        sail = vehicle.windage or {}
        self.above = sail.get('lateral_area', 0.0) / float(L)  # mean height above the water, stops the wind
        self.reset()

    def reset(self):
        self.time, self.run = None, 0.0
        self.north = self.east = self.down = self.speed = self.heading = 0.0
        self.velocity, self.ground, self.depth = np.zeros(2), np.zeros(2), np.inf

    @property
    def lag(self):
        """Time in s over which the wake forgets an earlier speed and course."""
        return 1.0 + 1.5 * self.length / max(hypot(*self.velocity), 0.5)

    def update(self, position, velocity, current, heading, depth, t):
        """Position in NED, velocity over ground and current in north and east, water depth."""
        velocity = np.asarray(velocity[:2], float)
        through = velocity - np.asarray(current[:2], float)
        if self.time is None or t < self.time:
            self.velocity, self.run = through.copy(), 0.0
        else:
            dt = t - self.time
            self.velocity += (1.0 - exp(-dt / self.lag)) * (through - self.velocity)
            self.run += dt * hypot(*through)
        self.time, self.ground, self.heading = t, velocity, heading
        self.current = np.asarray(current[:2], float)
        self.north, self.east, self.down = float(position[0]), float(position[1]), float(position[2])
        self.speed, self.depth = hypot(*self.velocity), depth
        if self.speed > SLOWEST and depth > 0.1 and (self.on_surface or self.down < 0.6 * self.speed ** 2):
            self._tabulate()

    def _tabulate(self):
        """Table for this speed, between the two tables whose speeds are next to it, so that the pattern never jumps.

        The tables stand 1 % apart in the speed. The wave length follows the true speed. The phase is stationary in the
        angle, so a small error of the angle does not matter.
        """
        h = self.depth if self.depth * GRAVITY / self.speed ** 2 < 12.0 else np.inf  # deep for these waves
        below = 0.0 if self.on_surface else max(self.down, self.draft)
        place = log(self.speed) / 0.01
        first = int(place // 1.0)
        rest = (round(log(h) / 0.02) if np.isfinite(h) else None, round(log(1.0 + below / self.length) / 0.02) if below else None)
        if len(self.tables) > 200:
            self.tables.clear()
        pair = []
        for key in ((first, *rest), (first + 1, *rest)):
            if key not in self.tables:
                U = exp(0.01 * key[0])
                deep = np.inf if key[1] is None else exp(0.02 * key[1])
                under = None if key[2] is None else max(self.length * (exp(0.02 * key[2]) - 1.0), 0.5 * self.draft)
                highest = measured_height(U, self.length, self.draft, self.block, self.entrance, deep) if self.on_surface else None
                self.tables[key] = shared_table(U, deep, self.length, self.area, self.draft, self.offset, under, highest)
            pair.append(self.tables[key])
        a, b = pair
        self.table = copy(a)
        self.table.rows = a.rows + (place - first) * (b.rows - a.rows)
        self.table.edge = a.edge + (place - first) * (b.edge - a.edge)
        self.table.bend = a.bend + (place - first) * (b.bend - a.bend)
        self.table.speed, self.table.K, self.table.depth = self.speed, GRAVITY / self.speed ** 2, h

    @property
    def bow(self):
        """Height of the bow wave, its distance from the stem and whether it breaks, see bow_wave."""
        return bow_wave(self.speed, self.draft, self.slope) if self.on_surface and self.speed > 0.2 else (0.0, 0.0, False)

    @property
    def makes_waves(self):
        return self.table is not None and self.speed > SLOWEST and (self.on_surface or self.down < 0.6 * self.speed ** 2)

    @property
    def reach(self):
        """Distance in m behind the ship at which its waves end. They travel at half the speed of the ship."""
        return min(FARTHEST * self.speed ** 2 / GRAVITY, 0.6 * self.run)

    def _in_wake(self, x, y):
        """Which of the points have waves: x m behind the middle of the hull and y m beside the track."""
        table = self.table
        behind = x + table.sources[0][0]  # the first source
        wide = np.maximum(behind, 1e-3)
        limit = 1.21 if table.fast else 1.0 + 4.0 / (table.bend * wide ** (2.0 / 3.0))
        return (behind > (0.5 / table.K if table.split else 0.3 * self.length)) & (x < self.reach) & (y * y < limit * (table.edge * wide) ** 2)

    def waves(self, north, east, t):
        """Waves of this hull at a point: amplitude, wave number, frequency, direction and angle of each."""
        if not self.makes_waves:
            return ()
        ahead = t - self.time
        f = self.velocity / self.speed
        rn, re = north - self.north - ahead * self.ground[0], east - self.east - ahead * self.ground[1]
        x, y = -(rn * f[0] + re * f[1]), re * f[0] - rn * f[1]
        if not self._in_wake(x, abs(y)):
            return ()
        fade = 1.0 - smoothstep(0.7 * self.reach, self.reach, x)
        way, out = 1.0 if y >= 0.0 else -1.0, []
        course = atan2(f[1], f[0])
        for w, k, psi, phase in self.table.at(x, y):
            # sin(phase) = cos(k d.r - omega t + angle) for a wave that travels along the course, turned outwards
            out.append((w * fade, k, self.speed * k * cos(psi), course + way * psi, 0.5 * pi - phase))
        return out

    def surface(self, north, east, t):
        """Height of the waves of this hull at many points (arrays)."""
        out = np.zeros(np.size(north))
        if not self.makes_waves:
            return out
        f, ahead = self.velocity / self.speed, t - self.time
        rn, re = north - self.north - ahead * self.ground[0], east - self.east - ahead * self.ground[1]
        x, y = -(rn * f[0] + re * f[1]), np.abs(re * f[0] - rn * f[1])
        there = self._in_wake(x, y)
        if there.any():
            x, y = x[there], y[there]
            u = np.clip((x / self.reach - 0.7) / 0.3, 0.0, 1.0)
            out[there] = sum(w * np.sin(phase) for w, _, _, phase in self.table.many(x, y)) * (1.0 - u * u * (3.0 - 2.0 * u))
        return out

    def bow_surface(self, north, east, t):
        """Height of the water that the bow pushes up, at many points (arrays). The same as bowWave in common.glsl.

        Along the hull it rises as a parabola to the crest (Delhommeau et al.) with the height and the place of bow_wave(), and
        falls like a wave of the length 2 pi U^2/g. How fast it falls away from the hull is our estimate: over the draft, or over
        the height of the wave if that is more, so that the water is not steeper than 45 deg. Farther out only waves() is left.
        """
        z, crest, _ = self.bow
        out = np.zeros(np.size(north))
        if z < 0.004:
            return out
        ahead, c, s = t - self.time, cos(self.heading), sin(self.heading)
        rn, re = north - self.north - ahead * self.ground[0], east - self.east - ahead * self.ground[1]
        x, y = rn * c + re * s, np.abs(np.abs(re * c - rn * s) - self.offset)
        wave, wide = self.speed ** 2 / GRAVITY, max(self.draft, z)
        end, side = 0.55 * self.length + 3.0 * crest + 2.0 * wave, 0.5 * self.beam + 5.0 * wide
        there = (np.abs(x) < end) & (y < side)
        if not there.any():
            return out
        x, y = x[there], y[there]
        nose = np.clip(2.0 * x / self.length, 0.0, 1.0)
        d = np.maximum(y - 0.5 * self.beam * (1.0 - nose * nose), 0.0)
        behind = 0.5 * self.length - x - 2.1 * d
        r = behind / max(crest, 1e-3)
        shape = np.where(r < 0.0, 0.5 * np.exp(2.0 * np.minimum(r, 0.0)), np.where(r < 1.0, 0.5 + 0.5 * (2.0 - r) * r,
                         np.cos(np.clip((behind - crest) / wave, 0.0, 4.71)) * np.exp(-np.maximum(behind - crest, 0.0) / (2.5 * wave))))
        u, v = np.clip((np.abs(x) / end - 0.75) / 0.25, 0.0, 1.0), np.clip((y / side - 0.4) / 0.6, 0.0, 1.0)
        out[there] = z * shape * np.exp(-d / wide) * (1.0 - u * u * (3.0 - 2.0 * u)) * (1.0 - v * v * (3.0 - 2.0 * v))
        return out

    def sources(self, t, copies=2):
        """Positions in NED (surface level) and strengths in m^3/s of the double body with its seabed images."""
        ahead = t - self.time
        c, s = cos(self.heading), sin(self.heading)
        down = 0.0 if self.on_surface else self.down
        p = np.empty((self.x.size, 3))
        p[:, 0] = self.north + ahead * self.ground[0] + c * self.x
        p[:, 1] = self.east + ahead * self.ground[1] + s * self.x
        levels = [down] if self.on_surface else [down, -down]
        if np.isfinite(self.depth) and self.depth < 3.0 * self.length:
            levels += [sign * down + 2.0 * n * self.depth for n in range(-copies, copies + 1) if n
                       for sign in ((1.0,) if self.on_surface else (1.0, -1.0))]
        out = np.repeat(p[None], len(levels), 0)
        out[..., 2] = np.array(levels)[:, None]
        along = (self.velocity[0] * c + self.velocity[1] * s) * self.change
        return out.reshape(-1, 3), np.tile(along * (2.0 if self.on_surface else 1.0), len(levels))


def induced(points, sources, strengths, core, gradient=False):
    """Velocity at the points from the sources. core keeps it finite inside a hull."""
    d = points[:, None] - sources
    r2 = np.sum(d * d, 2) + core * core
    f = strengths / (4.0 * pi * r2 * np.sqrt(r2))
    v = np.einsum('ij,ijk->ik', f, d)
    if not gradient:
        return v
    g = np.einsum('ij,ijk,ijl->ikl', -3.0 * f / r2, d, d)
    g[:, [0, 1, 2], [0, 1, 2]] += f.sum(1)[:, None]
    return v, g


# ---------------------------------------------------------------- the effect on one vehicle

class Neighbors:
    """Everything that other vehicles, walls and the ground do to one vehicle through the water."""

    keys = {'waves': True, 'suction': True, 'shallow': True, 'slamming': True, 'deadrise': 20.0, 'wall_period': 0.5, 'suction_period': 0.1}

    def __init__(self, vehicle, settings=None):
        unknown = set(settings or {}) - set(self.keys)
        if unknown:
            raise ValueError(f'unknown entries {sorted(unknown)} in vehicle_effects. Allowed: {sorted(self.keys)}')
        self.s = {**self.keys, **(settings or {})}
        self.hull, self.others, self.rho = Hull(vehicle), [], vehicle.rho
        self.mirror = None           # walls that throw waves back, see reflection.Reflections
        self.ice = None              # see ice.Sheet
        self.reset()

    def reset(self):
        self.hull.reset()
        self.force = np.zeros(6)
        self.pose = np.zeros(3)      # heave, roll and pitch that the hull takes in shallow water and in bow waves
        self.squat = (0.0, 0.0)      # sinkage of the bow and the stern in m
        self.clearance = np.inf      # water below the keel in m
        self.pull = np.zeros(6)      # force of walls, seabed and other hulls
        self.hardest = 0.0           # highest slamming force since somebody set this to zero, in N
        self.walls = self.walls_at = self.immersion = self.pulled_at = None
        self.blockage = self.slam = 0.0
        self.entry = 0.0             # speed in m/s at which the water rises along the stem
        self.here = None             # place and time of the values below
        self.passing = self.stream = self.mean_stream = None

    # Waves and flow at any place. At the vehicle they are found once per step and then moved along.

    def _is_here(self, north, east, t):
        if self.here is None:
            return False
        n, e, t0, near = self.here
        if abs(t - t0) > 0.11:
            return False
        if np.ndim(north) == 0:
            return abs(north - n) < near and abs(east - e) < near
        return bool(np.abs(north - n).max() < near and np.abs(east - e).max() < near)

    def waves(self, north, east, t, depth, current):
        """The waves of all other vehicles and the waves that come back from walls at a point as plane waves, or None."""
        if not self.s['waves']:
            return None
        if self._is_here(north, east, t):
            return self.passing
        if self.ice is not None and self.ice.covers(north, east):
            return None
        found = self._found(north, east, t)
        if not len(found):
            return None
        a, k, omega, beta, angle = found.T
        return Passing(a, k, omega, beta, angle, north, east, t, depth if depth is not None and np.isfinite(depth) else None, current)

    def _found(self, north, east, t):
        """Rows with amplitude, wave number, frequency, direction and angle."""
        m = self.mirror
        hulls = [h for h in self.others if h.time is not None and h.makes_waves]
        if m is None:
            return np.array([w for h in hulls for w in h.waves(north, east, t)])
        rows = [w for h in hulls for w in m.of_a_hull(h, north, east, t)]
        if self.hull.time is not None and self.hull.makes_waves:
            rows += m.of_a_hull(self.hull, north, east, t, direct=False)
        sea = m.of_the_sea(north, east, t)
        return np.vstack([np.array(rows).reshape(-1, 5), *sea])

    def elevation(self, north, east, t, exact=False):
        """Height of the waves of the other vehicles and of the reflected waves. north and east may be arrays.

        At the vehicle itself the plane waves of the present step give it, and the bow waves of the others act through pose.
        exact: find it at every point instead.
        """
        if not self.s['waves']:
            return 0.0
        if self.ice is not None:  # no waves of ships in the ice
            covered = self.ice.covers(north, east)
            if np.all(covered):
                return np.zeros(np.shape(covered)) if np.ndim(covered) else 0.0
        here = self._is_here(north, east, t)
        if here and not exact:
            return 0.0 if self.passing is None else self.passing.elevation(north, east, t)
        n, e = (x.ravel() for x in np.broadcast_arrays(np.asarray(north, float), np.asarray(east, float)))
        out = np.zeros(n.size)
        for h in self.others:
            if h.time is not None and h.on_surface:
                out += h.bow_surface(n, e, t)
        if self.mirror is None:
            for h in self.others:
                if h.time is not None:
                    out += h.surface(n, e, t)
        elif here:
            out += 0.0 if self.passing is None else self.passing.elevation(n, e, t)
        else:
            for i in range(n.size):
                f = self._found(n[i], e[i], t)
                out[i] += f[:, 0] @ np.cos(f[:, 4])
        return float(out[0]) if np.ndim(north) == 0 and np.ndim(east) == 0 else out.reshape(np.broadcast_shapes(np.shape(north), np.shape(east)))

    def _bow_waves(self, p, c, s, t, mass):
        """A boat in the bow wave of another ship: the mean height and slope of the water lift, turn and push it."""
        h = self.hull
        x, y = np.meshgrid(np.linspace(-0.45, 0.45, 5) * h.length, np.linspace(-0.5, 0.5, 3) * h.width)
        x, y = x.ravel(), y.ravel()
        z = 0.0
        for o in self.others:
            if o.time is not None and o.on_surface and hypot(p[0] - o.north, p[1] - o.east) < 0.6 * o.length + 12.0 * o.draft + 6.0 * o.speed + h.length:
                z = z + o.bow_surface(p[0] + c * x - s * y, p[1] + s * x + c * y, t)
        if np.any(z):
            ahead, across = (x @ z) / (x @ x), (y @ z) / (y @ y)
            self.pose += -z.mean(), -across, ahead
            push = -mass * GRAVITY * np.array([ahead, across])
            self.force[:2] += push

    def _near(self, position, t, factor=2.5):
        L = self.hull.length
        for h in self.others:
            if h.time is not None and h.speed > 0.05 \
                    and hypot(position[0] - h.north, position[1] - h.east) < factor * h.length + L:
                yield h

    def flow(self, position, t):
        """Velocity, local rate and gradient (NED) of the flow around the hulls nearby, or None."""
        if not self.s['suction']:
            return None
        if self._is_here(position[0], position[1], t):
            if self.stream is None:
                return None
            v, local, g = self.stream
            return v + g @ (np.asarray(position, float) - self.stream_at[:3]) + local * (t - self.stream_at[3]), local, g
        out = None
        for h in self._near(position, t):
            p, q = h.sources(t)
            v, g = induced(np.asarray(position, float)[None], p, q, 0.5 * h.width, True)
            way = np.array([h.ground[0], h.ground[1], 0.0])
            part = np.array([*v, -(g[0] @ way), *g[0]])
            out = part if out is None else out + part
        return None if out is None else (out[0], out[1], out[2:])

    # Once per step

    def update(self, sim):
        """Loads on the vehicle that stay the same for one step."""
        v, h, t, p, R, ocean = sim.vehicle, self.hull, sim.t, sim.position, sim.R, sim.ocean
        depth = ocean.depth_at(p[0], p[1])
        heading = atan2(R[1, 0], R[0, 0])
        h.update(p, R @ sim.nu[:3], ocean.current.velocity(max(p[2], 0.0)), heading, depth, t)
        if ocean.wind.shelter is not None:
            ocean.wind.shelter.ships(t, lambda: [[o.north, o.east, o.heading, o.length, o.width, o.above]
                                                 for o in self.others if o.above > 1.5 and o.time is not None])
        self.force[:] = self.pose[:] = 0.0
        self.slam, self.here, self.mean_stream = 0.0, None, None
        at = p if not v.on_surface else np.array([p[0], p[1], 0.0])
        self.passing = self.waves(p[0], p[1], t, ocean.seabed_depth, ocean.current.surface)
        if v.kind == 'ship':
            self.mean_stream = self.drift(p, heading, R @ sim.nu[:3], t)
        else:
            self.stream, self.stream_at = self.flow(at, t), np.array([*at, t])
        self.here = p[0], p[1], t, h.length
        if self.s['suction']:
            if self.pulled_at is None or not 0.0 <= t - self.pulled_at < self.s['suction_period'] - 1e-9:
                self._suction(sim, heading, depth, t)
                self.pull, self.pulled_at = self.force.copy(), t
            self.force[:] = self.pull
        if v.on_surface and self.s['shallow']:
            self._shallow(v, depth)
        if v.on_surface and self.s['waves']:
            self._bow_waves(p, cos(heading), sin(heading), t, v.mass)
        if v.on_surface and self.s['slamming']:
            self._slam(sim)

    def _suction(self, sim, heading, depth, t):
        """Force from the flow of other hulls on a ship, and from the images of the own hull in walls and in the ground.

        A long ship feels the pressure of the other flow along its whole length. Smaller vehicles take the
        flow at their middle, see Ocean.flow. The images move with the hull, so their force follows from
        Lagally's theorem: a source q in a stream v feels -rho q v.
        """
        h, ocean, p = self.hull, sim.ocean, sim.position
        world = ocean.world
        if world is not None and not world.empty and (self.walls_at is None or t - self.walls_at >= self.s['wall_period']):
            self.walls, self.walls_at = self._find_walls(world, p, heading, depth), t
        c, s = cos(heading), sin(heading)
        if sim.vehicle.kind == 'ship':
            self._pressure(p, c, s, t)
        if h.speed < 0.05:
            return
        along = h.velocity[0] * c + h.velocity[1] * s
        own = np.column_stack([p[0] + c * h.x, p[1] + s * h.x, np.full(h.x.size, 0.0 if h.on_surface else p[2])])
        v = np.zeros((h.x.size, 3))
        if not h.on_surface and depth - p[2] < 2.0 * h.length:
            below = own * [1.0, 1.0, -1.0] + [0.0, 0.0, 2.0 * depth]
            v += induced(own, below, along * h.change, 0.1 * h.width)
        if self.walls is not None and np.isfinite(self.walls).any():
            q, strength = h.sources(t)
            for side, distance in zip((-1.0, 1.0), self.walls):
                hit = np.isfinite(distance)
                if not hit.any():
                    continue
                shift = np.where(hit, 2.0 * side * np.maximum(distance, 0.5 * h.width), 0.0)
                copies = len(q) // h.x.size
                image = q + np.tile(np.column_stack([-s * shift, c * shift, 0.0 * shift]), (copies, 1))
                v += induced(own, image, strength * np.tile(hit, copies), 0.1 * h.width)
        force = -self.rho * (along * h.change)[:, None] * v
        fx, fy = force[:, 0] * c + force[:, 1] * s, force[:, 1] * c - force[:, 0] * s
        self.force[[0, 1, 5]] += fx.sum(), fy.sum(), h.x @ fy
        if not h.on_surface:
            self.force[2] += force[:, 2].sum()

    def _pressure(self, p, c, s, t):
        """Pressure of the flow around the other hulls on every section of a ship."""
        h = self.hull
        own = np.column_stack([p[0] + c * h.x, p[1] + s * h.x, np.full(h.x.size, 0.3 * h.draft)])
        volume = h.area * (1.0 - (2.0 * h.x / h.length) ** 2)
        volume *= h.volume / volume.sum()
        for o in self._near(p, t):
            v, g = induced(own, *o.sources(t), 0.5 * o.width, True)
            rate = np.einsum('ijk,ik->ij', g, v - np.array([o.ground[0], o.ground[1], 0.0]))
            f = self.rho * volume[:, None] * rate
            fx, fy = f[:, 0] * c + f[:, 1] * s, f[:, 1] * c - f[:, 0] * s
            self.force[[0, 1, 5]] += fx.sum(), fy.sum(), h.x @ fy

    def drift(self, position, heading, velocity, t):
        """Mean flow along a ship from the other hulls, and its rate along the path of the ship (NED)."""
        if self.mean_stream is not None and self._is_here(position[0], position[1], t):
            return self.mean_stream
        v, rate = np.zeros(3), np.zeros(3)
        if self.s['suction']:
            c, s, x = cos(heading), sin(heading), self.hull.length * np.array([-0.3, 0.0, 0.3])
            for o in self._near(position, t):
                own = np.column_stack([position[0] + c * x, position[1] + s * x, np.full(3, 0.3 * self.hull.draft)])
                vo, g = induced(own, *o.sources(t), 0.5 * o.width, True)
                v += vo.mean(0)
                rate += np.einsum('ijk,k->j', g, velocity - np.array([o.ground[0], o.ground[1], 0.0])) / 3.0
        return v, rate

    def _find_walls(self, world, p, heading, depth):
        """Distance to a wall or a bank on the port and on the starboard side of every part of the hull.

        A sloping bank counts as a wall at the place where the water is half as deep as below the ship.
        """
        h = self.hull
        level = 0.5 * depth if np.isfinite(depth) else h.draft
        level = max(min(level, 1.5 * h.draft if h.on_surface else p[2] + h.draft), 0.05)
        c, s = cos(heading), sin(heading)
        reach, out = 2.0 * h.length + 4.0 * h.width, np.full((2, h.x.size), np.inf)
        stations = h.x[[0, h.x.size // 2, -1]]
        for i, side in enumerate((-1.0, 1.0)):
            d = np.array([world.cast(np.array([p[0] + c * x, p[1] + s * x, level]), np.array([[-s * side, c * side, 0.0]]), reach)[0]
                          for x in stations])
            seen = np.isfinite(d)
            if seen.any():
                nearest = np.abs(h.x[:, None] - stations).argmin(1)
                out[i] = np.where(seen[nearest], np.interp(h.x, stations[seen], d[seen]), np.inf)
        both = np.isfinite(out[:, h.x.size // 2]).all()
        self.blockage = 0.0
        if both and np.isfinite(depth) and h.on_surface:
            self.blockage = 0.98 * h.beam * h.draft * (2.0 if h.offset else 1.0) / (out[:, h.x.size // 2].sum() * depth)
        return out

    def _shallow(self, v, depth):
        h = self.hull
        self.squat, self.clearance = (0.0, 0.0), depth - h.draft
        if not np.isfinite(depth) or depth <= 0.0:
            return
        bow, stern = sinkage(h.speed, depth, h.length, h.volume, h.block, self.blockage)
        self.squat, self.clearance = (bow, stern), depth - h.draft - max(bow, stern)
        self.pose += 0.5 * (bow + stern), 0.0, -(bow - stern) / h.length
        self.force[0] -= shallow_resistance(h.draft, depth) * v.resistance(h.velocity[0] * cos(h.heading) + h.velocity[1] * sin(h.heading))

    def _slam(self, sim):
        """Force on the bottom of the fore body when it falls back into the water."""
        h, p, R, t = self.hull, sim.position, sim.R, sim.t
        x = h.length * np.array([0.47, 0.41, 0.35, 0.29, 0.23, 0.17])
        sides = (-h.offset, h.offset) if h.offset else (0.0,)
        body = np.array([[a, b, 0.0] for b in sides for a in x])
        q = p + body @ R.T
        immersion = h.draft + q[:, 2] + sim.ocean.elevation(q[:, 0], q[:, 1], t)
        last, self.immersion = self.immersion, immersion
        if last is None:
            return
        rate = (immersion - last) / sim.dt
        self.entry = float(max(rate[::x.size].max(), 0.0))
        half = 0.5 * h.beam * (1.0 - (2.0 * body[:, 0] / h.length) ** 2)
        slope = tan(np.radians(self.s['deadrise']))
        wet = 0.5 * pi * immersion / slope
        hits = (immersion > 0.0) & (rate > 0.0) & (wet < half)
        if not hits.any():
            return
        f = np.where(hits, 0.5 * self.rho * pi ** 2 * wet * rate ** 2 / slope, 0.0) * 0.06 * h.length
        self.slam = float(f.sum())
        self.hardest = max(self.hardest, self.slam)
        self.force[2] -= f.sum()
        self.force[3] -= body[:, 1] @ f
        self.force[4] += body[:, 0] @ f


__all__ = ['measured_height', 'Hull', 'Neighbors', 'WaveTable', 'Passing', 'bow_wave', 'critical_froude', 'sinkage', 'shallow_resistance', 'induced']
