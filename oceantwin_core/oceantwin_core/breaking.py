"""What breaking waves and the nearby surface do to a vehicle.

Switched on in a scenario file with

    ocean:
      surface_effects: true

1. Where waves break. For one linear wave the ratio of the water speed in the crest to the speed
   of the crest is the steepness a k. This ratio decides whether a crest breaks (Barthelemy et al.
   2018). For a sum of waves the same quantity is B = sum(a k cos). A crest breaks where B is above a
   limit. The limit is chosen so that the foam covers the part of the sea that is measured for the
   wind, W = 3.84e-6 U^3.41 (Monahan and O'Muircheartaigh 1980). The viewer draws the foam with
   the same B and the same limit, so a vehicle is hit where the foam is seen.
2. Push of the breaker. The water in front of a breaking crest moves with the crest. Its cross section
   is 0.9 H^2 (Svendsen 1984). A hull in its way takes over a part of its momentum.
3. Propellers near the surface lose thrust, after Minsaas et al. (1983), as given in equation
   (2.75) of Smogeli, Control of Marine Propellers, NTNU 2006.
4. Air bubbles block the sound of a DVL and of an altimeter while a breaker passes.
5. Wind makes noise in the water and reduces the range of acoustic links, with equations (3) and (6)
   of Lucani, Medard and Stojanovic (2008), arXiv:0801.0426.

The impact coefficient and the length of the roller are assumptions, see DEFAULTS. The model gives the
size and the direction of the push of a spilling breaker. It does not resolve the pressure peaks of a
plunging breaker or spray. Water on deck is in deck.py.
"""
from math import exp, log10, sqrt

import numpy as np

from .entries import dice

DEFAULTS = {
    'coefficient': 1.0,     # assumed. Part of the momentum of the roller: 1 for a flat side that lets the water pass
    'roller_length': 4.0,   # assumed, in wave heights. The roller lies on the front of the crest
    'foam_time': 3.0,       # s, assumed within the range of 0.2 to 10.4 s measured by Callaghan et al. (2012)
    'softness': 0.16,       # width of the transition above the limit, as part of the limit
}


def whitecap_coverage(wind):
    """Part of the sea surface that is white, for the wind in m/s at 10 m height."""
    return 3.84e-6 * max(wind, 0.0) ** 3.41


def immersion_factor(ratio):
    """Mean thrust of a propeller relative to deep water. ratio: shaft depth over propeller radius."""
    x = np.asarray(ratio, float)
    with np.errstate(invalid='ignore'):
        f = 1.0 - 0.675 * np.maximum(1.0 - 0.769 * x, 0.0) ** 1.258
    return np.where(x < -0.48, 0.0, np.where(x > 1.3, 1.0, np.maximum(f, 0.0)))


def absorption(frequency):
    """Absorption of sound in sea water in dB per km, for a frequency in kHz (Thorp)."""
    f2 = frequency ** 2
    return 0.11 * f2 / (1.0 + f2) + 44.0 * f2 / (4100.0 + f2) + 2.75e-4 * f2 + 0.003


def wind_noise(wind):
    """Part of the ambient noise level that depends on the wind, in dB."""
    return 7.5 * sqrt(max(wind, 0.0))


def acoustic_range(max_range, wind, frequency=25.0, reference_wind=5.0, spreading=1.5):
    """Range in m of an acoustic link in the given wind, if it reaches max_range at reference_wind."""
    a = absorption(frequency) / 1000.0

    def loss(r):
        return 10.0 * spreading * log10(r) + a * r
    budget = loss(max_range) - (wind_noise(wind) - wind_noise(reference_wind))
    lo, hi = 1.0, 20.0 * max_range
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if loss(mid) < budget else (lo, mid)
    return lo


class Breaking:
    """Finds the breaking crests of a wave field and their effect on the vehicles."""

    def __init__(self, waves, wind_speed, settings=None, seed=0):
        unknown = set(settings or {}) - set(DEFAULTS)
        if unknown:
            raise ValueError(f'unknown entries {sorted(unknown)} in surface_effects. Allowed: {sorted(DEFAULTS)}')
        self.s = {**DEFAULTS, **(settings or {})}
        self.waves, self.wind, self.rho = waves, wind_speed, 1025.0
        self.steep = self.limit = None
        if waves is not None:
            self.steep = waves.a * waves.k
            self.limit = self._find_limit(seed)

    def _find_limit(self, seed, points=1500, seconds=60.0, dt=0.5):
        """The limit for which foam that fades with foam_time covers the measured part of the sea."""
        w, rng = self.waves, dice(seed, 60)
        sigma = sqrt(0.5 * np.sum(self.steep ** 2))
        self.sigma, self.coverage = sigma, whitecap_coverage(self.wind)
        if self.coverage < 1e-6 or sigma < 1e-4:
            return np.inf
        p = rng.uniform(0.0, 5000.0, (points, 2))
        space = (p[:, :1] * w.cn + p[:, 1:] * w.ce) * w.k + w.phase
        times = np.arange(0.0, seconds, dt)
        B = np.array([np.cos(space - w.omega_e * t) @ self.steep for t in times])
        fade, lo, hi = exp(-dt / self.s['foam_time']), 0.5 * sigma, 6.0 * sigma
        for _ in range(18):
            limit = 0.5 * (lo + hi)
            foam, total = np.zeros(points), 0.0
            for k, b in enumerate(self._strength(B, limit)):
                foam = np.maximum(foam * fade, b)
                total += foam.mean() if k * dt > 12.0 else 0.0
            covered = total / np.sum(times > 12.0)
            lo, hi = (limit, hi) if covered > self.coverage else (lo, limit)
        # A gentle swell does not break, whatever the wind does.
        return max(limit, 0.15)

    def _strength(self, B, limit):
        x = np.clip((B - limit) / (self.s['softness'] * limit), 0.0, 1.0)
        return x * x * (3.0 - 2.0 * x)

    def at(self, north, east, t):
        """Strength of breaking from 0 to 1, crest velocity (north, east) and wave height there."""
        n, e = np.atleast_1d(north).astype(float), np.atleast_1d(east).astype(float)
        if self.limit is None or np.isinf(self.limit):
            return np.zeros(n.size), np.zeros((n.size, 2)), np.zeros(n.size)
        w, cn, ce, k, a = self.waves, self.waves.cn, self.waves.ce, self.waves.k, self.waves.a
        angle = (n[:, None] * cn + e[:, None] * ce) * k - w.omega_e * t + w.phase
        if w.bend is not None:
            more, factor, k, cn, ce = w.bend.at(n, e)
            angle, a = angle + more, a * factor
        if w.ice is not None:
            a = a * w.ice.factor(n, e, w.omega, cn, ce)
        c = np.cos(angle)
        steep = c * (a * k)
        B = steep.sum(1)
        speed = np.clip((c * (a * w.omega)).sum(1) / np.maximum(B, 1e-6), 0.5, float((w.omega / w.k).max()))
        if w.local is not None:
            B = B * w.local(n, e)
        strength = self._strength(B, self.limit)
        if w.ice is not None:
            strength = np.where(w.ice.covers(n, e), 0.0, strength)
        d = np.column_stack([(steep * cn).sum(1), (steep * ce).sum(1)])
        d /= np.maximum(np.linalg.norm(d, axis=1), 1e-9)[:, None]
        # One wave with this steepness and speed has the height 2 B C^2 / g.
        return strength, d * speed[:, None], 2.0 * np.maximum(B, 0.0) * speed ** 2 / 9.81

    def apply(self, sim):
        """Set the thrust factors and the push of the breaker on the vehicle for the next step."""
        v, p, R, t = sim.vehicle, sim.position, sim.R, sim.t
        ocean = sim.ocean
        if v.propellers is not None:
            q = p + v.propellers[:, :3] @ R.T
            depth = q[:, 2] + ocean.elevation(q[:, 0], q[:, 1], t)
            v.set_immersion(immersion_factor(depth / v.propellers[:, 3]))
        v.breaker, v.impact = 0.0, None
        L, B, H = v.size
        top = p[2] - 0.5 * H
        if self.limit is None or not v.on_surface and top > 3.0:
            return
        n = 3 if L < 10.0 else 9
        x = (np.arange(n) - 0.5 * (n - 1)) / n * L
        h = sqrt(R[0, 0] ** 2 + R[1, 0] ** 2) or 1.0
        c, s = R[0, 0] / h, R[1, 0] / h
        strength, crest, height = self.at(p[0] + c * x, p[1] + s * x, t)
        if not v.on_surface:
            cover = top + ocean.elevation(p[0], p[1], t)
            strength = strength * np.clip(1.0 - cover / np.maximum(0.3 * height, 1e-3), 0.0, 1.0)
        v.breaker = float(strength.max())
        if v.breaker < 1e-3:
            return
        speed = (R @ sim.nu[:3])[:2] + np.column_stack([-s * x, c * x]) * sim.nu[5]
        rel = crest - speed
        along, across = rel[:, 0] * c + rel[:, 1] * s, rel[:, 1] * c - rel[:, 0] * s
        size = np.hypot(along, across)
        ahead = np.sum(rel * crest, axis=1) > 0.0
        thick = np.minimum(0.9 * height / self.s['roller_length'], H)
        width = np.abs(across) / np.maximum(size, 1e-9) * L / n + np.abs(along) / np.maximum(size, 1e-9) * B / n
        q = 0.5 * self.rho * self.s['coefficient'] * strength * ahead * thick * width * size
        fx, fy = q * along, q * across
        v.impact = np.array([fx.sum(), fy.sum(), 0.0, (0.5 * thick * fy).sum(), -(0.5 * thick * fx).sum(), (x * fy).sum()])


__all__ = ['Breaking', 'whitecap_coverage', 'immersion_factor', 'absorption', 'wind_noise', 'acoustic_range', 'DEFAULTS']
