"""Ocean environment: waves, current, wind and seabed.

Waves are a sum of linear (Airy) components with random phases and directions, for
deep or finite water depth. The spectra are those of the MSS function waveSpectrum.m
(T. I. Fossen, MIT License), and the tests compare them with it.

Directions are compass directions in degrees, clockwise from north. Waves and wind are
given by where they come FROM. The current is given by where it flows TO. These are the
usual conventions in weather reports and current tables.

The sea can be given by its height and period, or by the wind that makes it (wind_sea). Sources:
  Growth with fetch   Hasselmann et al. (1973), JONSWAP, as given by Stewart, Introduction to Physical Oceanography, 16.4
  Full growth         Pierson and Moskowitz (1964), same page
  Duration, depth     US Army Corps of Engineers, Coastal Engineering Manual, part II, chapter 2, eq. II-2-38 and II-2-39
  Wind with height    NPD (1995), ISO 19901-1: U(z) = U10 (1 + 0.0573 sqrt(1 + 0.15 U10) ln(z / 10)), and the
                      spectrum of the gusts, as given in the documentation of OrcaFlex, "Wind spectra"
"""
import warnings
from dataclasses import dataclass, field
from math import cos, exp, gamma as gamma_function, log, pi, radians, sin, sqrt

import numpy as np

from .entries import arguments, check, dice, number
from .ice import Ice
from .reflection import Reflections, find_walls
from .shelter import Shelter, buildings
from .tide import Tide
from .water import T68, Water, freezing_point

GRAVITY = 9.81


# ---------------------------------------------------------------- wave spectra

def jonswap(omega, hs, tp, gamma=3.3):
    """JONSWAP spectrum in m^2 s. gamma = None uses the DNV rule for the peak factor."""
    omega = np.asarray(omega, float)
    w0 = 2.0 * pi / tp
    if gamma is None:
        k = 2.0 * pi / (w0 * sqrt(hs))
        gamma = 5.0 if k <= 3.6 else exp(5.75 - 1.15 * k) if k <= 5.0 else 1.0
    sigma = np.where(omega < w0, 0.07, 0.09)
    alpha = 5.0 / 16.0 * hs ** 2 * w0 ** 4 / GRAVITY ** 2
    base = alpha * GRAVITY ** 2 * omega ** -5.0 * np.exp(-1.25 * (w0 / omega) ** 4)
    peak = gamma ** np.exp(-(omega - w0) ** 2 / (2.0 * (sigma * w0) ** 2))
    return (1.0 - 0.287 * log(gamma)) * base * peak


def pierson_moskowitz(omega, hs, tp):
    """Modified Pierson-Moskowitz (ITTC) spectrum in m^2 s, with Tz = 0.710 Tp."""
    omega = np.asarray(omega, float)
    tz4 = (0.710 * tp) ** 4
    return 123.0 * hs ** 2 / tz4 * omega ** -5.0 * np.exp(-495.0 / tz4 / omega ** 4)


def torsethaugen(omega, hs, tp):
    """Two-peaked Torsethaugen (1996) spectrum for wind sea and swell, in m^2 s. The limit of eps is from Torsethaugen and Haver (2004)."""
    omega = np.asarray(omega, float)
    tf = 6.6 * hs ** (1.0 / 3.0)
    n = 0.5 * sqrt(hs) + 3.2

    def peak_factor(height, period):
        steepness = 2.0 * pi / GRAVITY * height / period ** 2
        return 35.0 * (1.0 + 3.5 * exp(-hs)) * steepness ** 0.857

    def g0(m):
        a = (n - 1.0) / m
        return 1.0 / (gamma_function(a) / m * (n / m) ** -a)

    if tp < tf:  # wind sea dominates
        eps = min((tf - tp) / (tf - 2.0 * sqrt(hs)), 1.0)
        r = 0.3 * exp(-(eps / 0.5) ** 2) + 0.7
        h_wind, h_swell = r * hs, sqrt(1.0 - r * r) * hs
        t_wind, t_swell = tp, tf + 2.0
        m_wind = m_swell = 4.0
        gamma_wind, gamma_swell = peak_factor(h_wind, tp), 1.0
    else:  # swell dominates
        eps = min((tp - tf) / (25.0 - tf), 1.0)
        r = 0.4 * exp(-(eps / 0.3) ** 2) + 0.6
        h_swell, h_wind = r * hs, sqrt(1.0 - r * r) * hs
        m_swell, m_wind = 4.0, 4.0 * (1.0 - 0.7 * exp(-hs / 3.0))
        s4 = 0.08 * (1.0 - exp(-hs / 3.0))
        t_swell = tp
        t_wind = (g0(m_wind) * h_wind ** 2 / (16.0 * s4 * 0.4 ** n)) ** (1.0 / (n - 1.0))
        gamma_wind, gamma_swell = 1.0, peak_factor(hs, tf) * (1.0 + 6.0 * eps)

    def part(height, period, m, g):
        x = omega * period / (2.0 * pi)
        b1, c1 = 2.0 * m ** 0.28 - 5.3, -1.45 * m ** 0.1 + 0.96
        a2, b2 = 2.2 / m ** 3.3 + 0.57, -0.58 * m ** 0.37 + 0.53
        c2 = -1.04 / m ** 1.9 + 0.94
        f1, f2 = 4.1 * (n - b1) ** c1, a2 * n ** b2 + c2
        a_gamma = (1.0 + f1 * log(g) ** f2) / g
        width = np.where(x < 1.0, 2.0 * 0.07 ** 2, 2.0 * 0.09 ** 2)
        shape = x ** -n * np.exp(-(n / m) * x ** -m) * g ** np.exp(-(x - 1.0) ** 2 / width)
        return g0(m) * a_gamma * shape * period * height ** 2 / 16.0 / (2.0 * pi)

    return part(h_wind, t_wind, m_wind, gamma_wind) + part(h_swell, t_swell, m_swell, gamma_swell)


def wind_sea(speed, fetch, duration=None, depth=None):
    """Significant height in m and peak period in s of the waves that a steady wind makes.

    speed is the wind in m/s at 10 m height, fetch the distance in m over open water, duration the time in s
    since the wind began, depth the water depth in m. Without a limit the waves stop growing with the fetch
    when they reach the height of the fully developed sea.
    """
    g = GRAVITY
    if speed <= 0.0 or fetch <= 0.0:
        return 0.0, 1.0
    if duration is not None:  # the fetch that gives the same waves
        friction = speed * sqrt(0.001 * (1.1 + 0.035 * speed))
        fetch = min(fetch, 5.23e-3 * (g * duration / friction) ** 1.5 * friction ** 2 / g)

    def period(x):
        return 2.0 * pi / (22.0 * (g * g / (speed * x)) ** (1.0 / 3.0))

    full_height, full_period = 0.22 * speed ** 2 / g, 2.0 * pi * 1.026 * speed / (0.877 * g)
    hs, tp = 4.0 * sqrt(1.67e-7 * speed ** 2 / g * fetch), period(fetch)
    if depth is not None and tp > 9.78 * sqrt(depth / g):
        tp = 9.78 * sqrt(depth / g)
        hs = 4.0 * sqrt(1.67e-7 * speed ** 2 / g * fetch * (tp / period(fetch)) ** 3)
    hs, tp = min(hs, full_height), min(tp, full_period)
    return (hs if depth is None else min(hs, 0.6 * depth)), tp


SPECTRA = {'jonswap': jonswap, 'pierson_moskowitz': pierson_moskowitz, 'torsethaugen': torsethaugen}


def wave_number(omega, depth=None):
    """Wave number from the linear dispersion relation omega^2 = g k tanh(k h)."""
    k0 = np.asarray(omega, float) ** 2 / GRAVITY
    if depth is None:
        return k0
    k = k0 / np.sqrt(np.tanh(np.maximum(k0 * depth, 1e-12)))
    for _ in range(30):
        th = np.tanh(k * depth)
        step = (k * th - k0) / (th + k * depth * (1.0 - th ** 2))
        k = k - step
        if np.max(np.abs(step) / k) < 1e-14:
            break
    return k


# ---------------------------------------------------------------- waves

@dataclass
class SeaState:
    """One wave system. Several can be combined, for example a wind sea and a swell."""

    hs: float
    tp: float
    direction_from: float = 0.0
    spectrum: str = 'jonswap'
    spreading: float = 2.0  # exponent s in cos^s(mu); 0 or None gives long-crested waves
    components: int = 60
    options: dict = field(default_factory=dict)


class WaveField:
    """Linear directional wave field with random phases.

    The current velocity shifts the encounter frequency of the waves (Doppler shift).
    """

    def __init__(self, sea_states, depth=None, current=(0.0, 0.0), seed=0):
        self.states, self.local = list(sea_states), None  # local: wave height near the coast, see coastal.WaveMap
        self.ice = None  # the ice that takes energy from the waves, see ice.Sheet
        rng = dice(seed)
        amplitude, omega, direction, tail = [], [], [], []
        for s in sea_states:
            if s.hs <= 0.0:
                continue
            steep = 2.0 * pi * s.hs / (GRAVITY * s.tp ** 2)
            if steep > 0.075:  # the largest wave of about 1.9 Hs would be steeper than 1/7, the limit of Michell
                warnings.warn(f'waves of {s.hs:g} m with a peak period of {s.tp:g} s are too steep to exist, '
                              f'use a period of at least {sqrt(2.0 * pi * s.hs / (GRAVITY * 0.075)):.1f} s')
            # Half of the components share the energy, half share the frequency. With equal steps of the frequency
            # only about ten components near the peak carry the sea, and its highest waves come out too low.
            w0 = 2.0 * pi / s.tp
            fine = np.linspace(0.45 * w0, 4.0 * w0, 4001)
            S = SPECTRA[s.spectrum](fine, s.hs, s.tp, **s.options)
            energy = np.concatenate([[0.0], np.cumsum(0.5 * (S[1:] + S[:-1]) * np.diff(fine))])
            share = 0.5 * energy / energy[-1] + 0.5 * np.linspace(0.0, 1.0, fine.size)
            edges = np.interp(np.linspace(0.0, 1.0, s.components + 1), share, fine)
            w = edges[:-1] + np.diff(edges) * rng.random(s.components)
            a = np.sqrt(2.0 * np.diff(np.interp(edges, fine, energy)))
            # The cut tail is small. Scale so that the field has exactly the height Hs.
            a *= s.hs / (4.0 * sqrt(np.sum(a ** 2) / 2.0))
            toward = radians(s.direction_from) + pi
            # Waves shorter than the last component are not part of the field. Their energy falls with the fifth
            # power of the frequency. It is kept here for the mean push on small hulls, see drift.py.
            ends = fine[-1] * np.geomspace(1.0, 8.0, 25)
            w5 = np.sqrt(ends[1:] * ends[:-1])
            tail.append([w5, 2.0 * S[-1] * (fine[-1] / w5) ** 5 * np.diff(ends), np.full(24, toward)])
            amplitude.append(a)
            omega.append(w)
            direction.append(toward + self._spread(rng, s.spreading, s.components))
        if not amplitude:
            amplitude, omega, direction = [np.zeros(1)], [np.ones(1)], [np.zeros(1)]
        self.a = np.concatenate(amplitude)
        self.omega = np.concatenate(omega)
        self.beta = np.concatenate(direction)
        self.depth = depth
        self.k = wave_number(self.omega, depth)
        w5, square, beta = np.concatenate(tail, 1) if tail else np.zeros((3, 0))
        self.tail = wave_number(w5, depth) if tail else w5, square, beta  # wave number, squared amplitude, direction
        self.cn, self.ce = np.cos(self.beta), np.sin(self.beta)
        self.phase = 2.0 * pi * rng.random(self.a.size)
        # current: one velocity (north, east), or an object that gives the one that every wave feels
        flow = np.asarray(current.under_waves(self.k) if hasattr(current, 'under_waves') else current, float)
        self.omega_e = self.omega + self.k * (self.cn * flow[..., 0] + self.ce * flow[..., 1])

    @staticmethod
    def _spread(rng, s, n):
        if not s:
            return np.zeros(n)
        mu = np.linspace(-pi / 2, pi / 2, 2001)
        cdf = np.cumsum(np.maximum(np.cos(mu), 0.0) ** s)
        # Steps of the golden ratio: neighbors in frequency get different directions, and any part of the
        # spectrum has the right mean direction.
        return np.interp((rng.random() + 0.6180339887498949 * np.arange(n)) % 1.0, cdf / cdf[-1], mu)

    @property
    def bend(self):
        """Refraction, or None where the waves do not turn."""
        return getattr(self.local, 'bend', None)

    def _angle(self, north, east, t):
        return self.k * (self.cn * north + self.ce * east) - self.omega_e * t + self.phase

    def at(self, north, east, t):
        """The waves at a point: amplitude, wave number, direction (north, east), angle and the water depth that they feel."""
        angle = self._angle(north, east, t)
        a = self.a if self.ice is None else self.a * self.ice.factor(north, east, self.omega, self.cn, self.ce)
        if self.local is None:
            return a, self.k, self.cn, self.ce, angle, self.depth
        a = a * self.local(north, east)
        if self.local.bend is None:
            return a, self.k, self.cn, self.ce, angle, self.depth
        more, factor, k, cn, ce = self.local.bend.at(north, east)
        return a * factor, k, cn, ce, angle + more, self.local.bend.depth(north, east)

    def elevation(self, north, east, t):
        """Surface elevation in m, positive up. north and east may be arrays."""
        near, bend = 1.0 if self.local is None else self.local(north, east), self.bend
        full = self.a if self.ice is None else self.a * self.ice.factor(north, east, self.omega, self.cn, self.ce)
        if np.ndim(north) == 0:
            angle, a = self._angle(north, east, t), full
            if bend is not None:
                more, factor = bend.phase(north, east)
                angle, a = angle + more, a * factor
            return float(near * (a @ np.cos(angle)))
        n, e = np.asarray(north, float), np.asarray(east, float)
        angle = (n[..., None] * self.cn + e[..., None] * self.ce) * self.k - self.omega_e * t + self.phase
        if bend is not None:
            more, factor = bend.phase(n, e)
            return near * np.sum(np.cos(angle + more) * factor * full, -1)
        return near * (np.cos(angle) @ full if self.ice is None else np.sum(np.cos(angle) * full, -1))

    def flow(self, position, t):
        """Orbital velocity, its local time derivative and its gradient, all in NED."""
        z = max(float(position[2]), 0.0)
        a, k, cn, ce, angle, depth = self.at(position[0], position[1], t)
        if depth is None:
            fh = fv = np.exp(-k * z)
        else:
            z = min(z, depth)
            decay = np.exp(-k * z) / (1.0 - np.exp(-2.0 * k * depth))
            image = np.exp(-2.0 * k * (depth - z))
            fh, fv = decay * (1.0 + image), decay * (1.0 - image)
        c, s = np.cos(angle), np.sin(angle)
        b = a * self.omega
        bh, bv = b * fh, b * fv
        hc, hs, vc, vs = bh * c, bh * s, bv * c, bv * s
        velocity = np.array([cn @ hc, ce @ hc, -vs.sum()])
        w = self.omega_e
        local = np.array([(cn * w) @ hs, (ce * w) @ hs, w @ vc])
        kn, ke = k * cn, k * ce
        nn, ne, ee = -(kn * cn) @ hs, -(kn * ce) @ hs, -(ke * ce) @ hs
        nz, ez = -(kn @ vc), -(ke @ vc)
        gradient = np.array([[nn, ne, nz], [ne, ee, ez], [nz, ez, k @ hs]])
        return velocity, local, gradient


    def hull(self, position, heading, velocity, size, t):
        """Wave action on a ship, averaged over a box with the length, beam and draft in size.

        Returns the water velocity, its rate along the path of the ship, its local rate (NED), the
        heave, roll and pitch of the wave surface that the hull feels, and the roll and pitch rate of
        the water with their rates along the path of the ship. Waves that are short compared with the
        hull cancel out. The factors are the ones of the closed-form ship motions of Jensen, Mansour
        and Olsen (2004), see waveresponse345.m in MSS.
        """
        L, B, T = size
        a, k, cn, ce, angle, _ = self.at(position[0], position[1], t)
        c, s = np.cos(angle), np.sin(angle)
        along = cn * cos(heading) + ce * sin(heading)
        across = ce * cos(heading) - cn * sin(heading)
        along, across = k * along, k * across
        mx, sx = _over_a_length(0.5 * L * along)
        my, sy = _over_a_length(0.5 * B * across)
        half = np.exp(-0.5 * T * k)
        keel = a * half * half
        # Sideways the hull feels the water at half the draft, up and down the water at the keel.
        b = a * self.omega * half * mx * my
        bc, bs = b * c, b * s
        uc, us = half * bc, half * bs
        v = np.array([cn @ bc, ce @ bc, -us.sum()])
        w = self.omega_e
        local = np.array([cn @ (w * bs), ce @ (w * bs), w @ uc])
        w = w - k * (cn * velocity[0] + ce * velocity[1])
        path = np.array([cn @ (w * bs), ce @ (w * bs), w @ uc])
        kc, ks = keel * c, keel * s
        roll, pitch = across * sy * mx, -along * sx * my
        pose = np.array([-(mx * my) @ kc, roll @ ks, pitch @ ks])
        rate = -keel * self.omega
        turn = np.array([[roll @ (rate * c), pitch @ (rate * c)], [roll @ (rate * w * s), pitch @ (rate * w * s)]])
        return v, path, local, pose, turn


def _over_a_length(x):
    """Mean of a wave over the length of a hull, and its mean slope, relative to the values at the middle.

    x is half the length times the wave number.
    """
    x = np.where(np.abs(x) < 1e-3, 1e-3, x)
    mean = np.sin(x) / x
    return mean, 3.0 * (mean - np.cos(x)) / (x * x)


# ---------------------------------------------------------------- current and wind

class GaussMarkov:
    """First-order Gauss-Markov process with standard deviation sigma and time constant tau."""

    def __init__(self, sigma, tau, rng, size=2):
        self.sigma, self.tau, self.rng = sigma, tau, rng
        self.value = sigma * rng.standard_normal(size) if sigma > 0 else np.zeros(size)

    def update(self, dt):
        if self.sigma > 0:
            a = exp(-dt / self.tau)
            self.value = a * self.value + sqrt(1.0 - a * a) * self.sigma * self.rng.standard_normal(self.value.size)


class Current:
    """Horizontal current with a depth profile and slow random variation.

    profile is 'uniform', 'power' (one-seventh power law over the water depth) or a list
    of [depth in m, factor] pairs.

    The wind drives a current of its own, see driven_by(). At the surface it has the speed k U with the hourly mean
    wind U at 10 m and k = 0.015 to 0.03. It falls linearly to zero at 50 m (DNV-RP-C205, 4.1.4). It is added to
    the other current. In water that is less deep it ends at the seabed, and it flows where the wind blows (both assumed):
    the turn by the rotation of the earth and the water that piles up in front of a coast are not included.

    tidal adds the current of the tide from harmonic constants, see tide.py: time (UTC) at the start, direction_to in degrees
    of the flood, constants {name: [m/s, phase in degrees against Greenwich]} and mean in m/s. It changes with the time. The
    waves keep the frequency shift by the current of the start.
    """

    DRIVEN, REACH = 0.02, 50.0

    def __init__(self, speed=0.0, direction_to=0.0, vertical=0.0, profile='uniform', depth=None,
                 sigma=0.0, tau=300.0, seed=0, tidal=None):
        self.mean = speed * np.array([cos(radians(direction_to)), sin(radians(direction_to))])
        self.vertical, self.depth = vertical, depth
        self.drift, self.reach = np.zeros(2), self.REACH if depth is None else min(self.REACH, depth)
        self.noise = GaussMarkov(sigma, tau, dice(seed, 1))
        self.tide = None
        if tidal:
            tidal = dict(tidal)
            a = radians(tidal.pop('direction_to'))
            self.tide, self.along = Tide(tidal.pop('constants'), tidal.pop('time'), tidal.pop('mean', 0.0)), np.array([cos(a), sin(a)])
            if tidal:
                raise ValueError(f'unknown entries {sorted(tidal)} in tidal')
            self.steady, self.time, self.next = self.mean, 0.0, 0.0
            self.update(0.0)
        if profile == 'power' and depth is None:
            raise ValueError('the power-law current profile needs the water depth')
        if not isinstance(profile, str):
            self.table = np.asarray(profile, float)
        elif profile == 'power':
            z = np.linspace(0.0, depth, 41)
            self.table = np.column_stack([z, np.maximum(1.0 - z / depth, 0.0) ** (1.0 / 7.0)])
        elif profile == 'uniform':
            self.table = None
        else:
            raise ValueError(f'unknown current profile: {profile}')

    def update(self, dt):
        self.noise.update(dt)
        if self.tide is not None:
            self.time += dt
            if self.time >= self.next:  # the tide changes slowly
                self.next += 5.0
                self.mean = self.steady + float(self.tide(self.time)) * self.along

    def _factor(self, z):
        return 1.0 if self.table is None else float(np.interp(z, self.table[:, 0], self.table[:, 1]))

    def driven_by(self, wind, factor=True):
        """Add the current that the mean wind makes. factor is k, or True for 0.02."""
        k = self.DRIVEN if factor is True else float(factor)
        if not 0.0 <= k <= 0.05:
            raise ValueError(f'wind_driven is the part of the wind speed that the surface takes over, 0.015 to 0.03, got {factor}')
        self.drift = k * np.asarray(wind.mean, float)

    @property
    def surface(self):
        """Mean current at the surface, north and east."""
        return self.mean + self.drift

    def velocity(self, z):
        h = (self.mean + self.noise.value) * self._factor(z) + self.drift * max(1.0 - max(z, 0.0) / self.reach, 0.0)
        return np.array([h[0], h[1], self.vertical])

    def under_waves(self, k):
        """The current that shifts the frequency of waves with the wave numbers k, one row (north, east) for each.

        Short waves feel the surface only, long waves feel the water below too. The weight of the depth z is
        2 k cosh(2 k (h - z)) / sinh(2 k h) (Stewart and Joy 1974, Kirby and Chen 1989).
        """
        k = np.asarray(k, float)
        h = np.inf if self.depth is None else self.depth
        part = np.ones(k.size)
        if self.table is not None:
            z = np.linspace(0.0, 1.0, 801) ** 2 * min(h, 1e4)
            m = 2.0 * k[:, None]
            weight = np.exp(-m * z) * (1.0 + np.exp(-2.0 * m * np.maximum(h - z, 0.0))) / (1.0 - np.exp(-2.0 * m * h))
            weight = weight * np.interp(z, self.table[:, 0], self.table[:, 1]) * m
            part = np.sum(0.5 * (weight[:, 1:] + weight[:, :-1]) * np.diff(z), 1)
        m, d = 2.0 * k, self.reach
        fall = (1.0 + np.exp(-2.0 * m * h) - np.exp(-m * d) - np.exp(-m * (2.0 * h - d))) / (1.0 - np.exp(-2.0 * m * h))
        return np.outer(part, self.mean) + np.outer(1.0 - fall / (m * d), self.drift)

    def shear(self, z):
        """Derivative of the velocity with depth."""
        h = self.drift * (-1.0 / self.reach if 0.0 <= z < self.reach else 0.0)
        if self.table is not None:
            h = h + (self.mean + self.noise.value) * (self._factor(z + 0.05) - self._factor(z - 0.05)) / 0.1
        return np.array([h[0], h[1], 0.0])


def gust_spectrum(frequency, speed, z=10.0):
    """Spectrum in m^2/s^2 per Hz of the wind along its mean direction (NPD 1995). speed is the hourly mean at 10 m."""
    n, f = 0.468, np.asarray(frequency, float)
    x = 172.0 * f * (z / 10.0) ** (2.0 / 3.0) * (speed / 10.0) ** -0.75
    return 3.2 * speed ** 2 * (z / 10.0) ** 0.45 * (1.0 + x ** n) ** (-5.0 / (3.0 * n))


class Wind:
    """Mean wind with gusts that travel over the water.

    speed is the wind at 10 m height. It is weaker near the water, see at(). gust is the standard deviation of
    the gusts in m/s, or 'natural' for the value of the spectrum at this speed. Gusts across the wind have 0.8 of
    the size (assumed). The gusts keep their shape while the mean wind carries them (Taylor), so a boat downwind
    feels the same gust later. They are as wide as the scene, and equally strong at all heights (both assumed).
    """

    band = (1.0 / 600.0, 0.5)  # Hz. Slower changes belong to the mean wind of the scenario.

    def __init__(self, speed=0.0, direction_from=0.0, gust=0.0, profile=True, seed=0, components=48):
        toward = radians(direction_from) + pi
        self.toward = np.array([cos(toward), sin(toward)])
        self.mean, self.profile, self.time = speed * self.toward, profile, 0.0
        self.a = None
        if gust == 'natural' or gust > 0.0:
            rng = dice(seed, 2)
            edges = np.geomspace(*self.band, components + 1)
            f = edges[:-1] * (edges[1:] / edges[:-1]) ** rng.random((2, components))
            a = np.sqrt(2.0 * gust_spectrum(np.sqrt(edges[1:] * edges[:-1]), max(speed, 1.0)) * np.diff(edges))
            if gust != 'natural':
                a *= gust / sqrt(0.5 * np.sum(a ** 2))
            self.a, self.omega = np.stack([a, 0.8 * a]), 2.0 * pi * f
            self.phase = 2.0 * pi * rng.random((2, components))
            self.slowness = 1.0 / speed if speed > 0.5 else 0.0
        self._last = None
        self.shelter = None  # buildings and ships that stand in the wind, see shelter.Shelter

    def update(self, dt):
        self.time += dt

    def _gust(self, north, east):
        if self.a is None:
            return np.zeros(2)
        key = (self.time, north, east)
        if self._last is None or self._last[0] != key:
            t = self.time - self.slowness * (north * self.toward[0] + east * self.toward[1])
            along, across = np.sum(self.a * np.cos(self.omega * t + self.phase), 1)
            self._last = key, np.array([along * self.toward[0] - across * self.toward[1],
                                        along * self.toward[1] + across * self.toward[0]])
        return self._last[1]

    def factor(self, z):
        """Mean wind at the height z in m, divided by the wind at 10 m."""
        if not self.profile:
            return 1.0
        slope = 0.0573 * sqrt(1.0 + 0.15 * float(np.hypot(*self.mean)))
        if np.ndim(z):
            return np.maximum(1.0 + slope * np.log(np.maximum(z, 0.05) / 10.0), 0.1)
        return max(1.0 + slope * log(max(z, 0.05) / 10.0), 0.1)

    @property
    def roughness(self):
        """Roughness length in m of a logarithmic profile that has the slope of factor() at 10 m."""
        return 10.0 * exp(-1.0 / (0.0573 * sqrt(1.0 + 0.15 * float(np.hypot(*self.mean)))))

    def at(self, north, east, z=10.0):
        """Wind velocity (north, east) at a place, pointing to where the air moves."""
        mean, gust = self.parts(north, east, z)
        return mean * self.shelter.part(north, east, max(z, 0.05)) + gust if self.shelter else mean + gust

    def parts(self, north, east, z):
        """The mean wind without shelter and the gust at a place."""
        return self.mean * self.factor(z), self._gust(north, east)

    @property
    def velocity(self):
        """Wind at the origin at 10 m height."""
        return self.at(0.0, 0.0)


# ---------------------------------------------------------------- the ocean

_BREAKING = {}
_WATER = {}
ENTRIES = ('seabed_depth', 'waves', 'wind', 'current', 'surface_effects', 'vehicle_effects', 'coast_effects', 'visibility', 'temperature', 'air_temperature', 'water', 'rho',
           'ndbc_file', 'ndbc_time', 'ice')  # vehicle_effects is read in agent.py


class Ocean:
    """Everything outside the vehicle. All vectors are in NED."""

    def __init__(self, waves=None, current=None, wind=None, seabed_depth=None, rho=1025.0):
        self.waves, self.rho, self.seabed_depth = waves, rho, seabed_depth
        self.given = True  # the density is not taken from the water
        self.current = current or Current()
        self.wind = wind or Wind()
        self.world = None  # coast and structures, see world.World
        self.breaking = None  # effects of breaking waves, see breaking.Breaking
        self.neighbors = None  # waves and flow of the other vehicles, walls and shallow water, see wake.Neighbors
        self.reflections = None  # waves that walls throw back, see reflection.Reflections
        self.coast_effects = True  # shelter, shoaling and breaking near the coast, see coastal.WaveMap
        self.visibility = 22.0  # m, for cameras and for the pictures
        self.temperature = None  # deg C, for sensors of the user, if the scenario has it
        self.air_temperature = None  # deg C. Without it the air has the density of the wind tunnel tests, 1.224 kg/m^3
        self.layers = None  # entry water of the scenario
        self.ice = None  # see ice.Ice. All vehicles of a scenario share it
        self._water = None

    @property
    def water(self):
        """Temperature, salinity and sound speed over the depth, see water.Water."""
        if self._water is None:
            cold = self.ice is not None and self.temperature is None
            entry = {'temperature': 'freezing' if cold else 15.0 if self.temperature is None else self.temperature,
                     **({'salinity': 32.0} if self.ice is not None else {}), **(self.layers or {})}
            key = repr(entry)
            if key not in _WATER:
                _WATER[key] = Water(**entry)
            self._water = _WATER[key]
        return self._water

    def air_density(self, usual=1.224):
        """Density of dry air in kg/m^3 at sea level and at the temperature of the air, or usual when the scenario does not give one."""
        return usual if self.air_temperature is None else 101325.0 / (287.05 * (self.air_temperature + 273.15))

    def freezing(self):
        """Freezing point of the water at the surface in deg C."""
        return float(freezing_point(self.water.salinity(0.0))) / T68

    def loading(self, depth=0.0):
        """The water that a vehicle is made for, as entries of its file. Without the entry water and without ice nothing changes.

        A vehicle is loaded so that it floats, or hangs in the water, as its file says. This holds at the depth where it starts. In layers
        with other densities a vehicle under water then becomes lighter or heavier, see Simulator."""
        if self.layers is None and self.ice is None:
            return {}
        if not self.given:
            self.rho = float(self.water.weight(max(depth, 0.0)))
        return {'rho': self.rho, 'viscosity': float(self.water.viscosity(max(depth, 0.0)))}

    def enter(self, world):
        """Put the coast and the structures into the sea."""
        self.world = world
        if world is not None and self.waves is not None and self.coast_effects:
            self.waves.local = world.wave_map(self.waves, self.waves.states)
        if world is not None and self.coast_effects:
            walls = find_walls(world)
            self.reflections = Reflections(walls, self.waves) if walls else None
        if self.coast_effects and np.any(self.wind.mean):
            self.wind.shelter = Shelter(self.wind, buildings(world) if world is not None else ())

    def update(self, dt):
        """Advance the slow random processes. Called once per simulation step."""
        self.current.update(dt)
        self.wind.update(dt)

    def flow(self, position, t):
        """Water velocity, local time derivative and velocity gradient at a point."""
        z = position[2]
        v = self.current.velocity(z)
        gradient = np.zeros((3, 3))
        gradient[:, 2] = self.current.shear(z)
        local = np.zeros(3)
        near = self.neighbors
        for w in (self.waves, near and near.waves(position[0], position[1], t, self.seabed_depth, self.current.surface),
                  near and near.flow(position, t)):
            if w is not None:
                vw, lw, gw = w if isinstance(w, tuple) else w.flow(position, t)
                v, local, gradient = v + vw, local + lw, gradient + gw
        return v, local, gradient

    def elevation(self, north, east, t, exact=False):
        """Height of the surface in m. exact: see Neighbors.elevation."""
        z = np.zeros(np.shape(north)) if np.ndim(north) else 0.0
        if self.waves is not None:
            z = self.waves.elevation(north, east, t)
        if self.neighbors is not None:
            z = z + self.neighbors.elevation(north, east, t, exact)
        return z

    def facet_slope(self):
        """Slope (rms, in each direction) of the small facets of the water surface, for sound and light: C. Cox and W. Munk, J. Opt. Soc.
        Am. 44, 1954, 0.003 + 0.00512 W for both directions together, or the slope of the waves when they are steeper."""
        wind = 0.003 + 0.00512 * float(np.hypot(*self.wind.mean)) if self.wind is not None else 0.003
        waves = 0.5 * float(np.sum((self.waves.a * self.waves.k) ** 2)) if self.waves is not None else 0.0
        return sqrt(0.5 * max(wind, waves))

    def depth_at(self, north, east):
        """Water depth in m at a point, inf without a seabed."""
        if self.world is not None and self.world.terrain is not None:
            return -float(self.world.terrain(north, east))
        return np.inf if self.seabed_depth is None else self.seabed_depth

    @staticmethod
    def _state(cfg, wind, depth):
        """A sea state from its entry. With fetch (in m) the wind makes the waves, hs and tp follow from it."""
        check(cfg, ('hs', 'tp', 'fetch', 'duration', 'direction_from', 'spectrum', 'spreading', 'components', 'options'), 'the waves')
        cfg = dict(cfg)
        if 'fetch' in cfg:
            if 'hs' in cfg or 'tp' in cfg:
                raise ValueError('give either hs and tp or fetch for the waves, not both')
            if not wind.get('speed'):
                raise ValueError('waves with a fetch need a wind with a speed')
            cfg['hs'], cfg['tp'] = wind_sea(wind['speed'], cfg.pop('fetch'), cfg.pop('duration', None), depth)
            cfg.setdefault('direction_from', wind.get('direction_from', 0.0))
        return SeaState(**arguments(SeaState, cfg, 'the waves'))

    @classmethod
    def from_config(cls, cfg, seed=0):
        """Build an ocean from a dictionary, for example one read from a YAML file."""
        cfg = dict(cfg or {})
        unknown = set(cfg) - set(ENTRIES)
        if unknown:
            raise ValueError(f'unknown entries {sorted(unknown)} in the ocean. Allowed: {sorted(ENTRIES)}. '
                             'Coast, relief and structures belong to the entry world')
        depth = cfg.get('seabed_depth')
        if 'ndbc_file' in cfg:
            measured = read_ndbc(cfg['ndbc_file'], cfg.get('ndbc_time'))
            for key in ('waves', 'wind'):
                cfg.setdefault(key, measured[key])
        check(cfg.get('current') or {}, ('speed', 'direction_to', 'vertical', 'profile', 'sigma', 'tau', 'tidal', 'wind_driven'), 'the current')
        flow = dict(cfg.get('current') or {})
        driven = flow.pop('wind_driven', False)
        current = Current(depth=depth, seed=seed, **arguments(Current, flow, 'the current', ('depth', 'seed')))
        wind = Wind(seed=seed, **arguments(Wind, cfg.get('wind') or {}, 'the wind', ('seed',), ('gust',)))
        if driven:
            current.driven_by(wind, driven)
        states = cfg.get('waves') or []
        states = [cls._state(s, cfg.get('wind') or {}, depth) for s in ([states] if isinstance(states, dict) else states)]
        waves = None
        if any(s.hs > 0 for s in states):
            waves = WaveField(states, depth, current, seed)
        ocean = cls(waves, current, wind, depth, cfg.get('rho', 1025.0))
        ocean.given = 'rho' in cfg
        ice = cfg.get('ice')
        if ice:
            ocean.ice = ice if isinstance(ice, Ice) else Ice.from_config(ice, ocean.rho)
            if waves is not None:
                waves.ice = ocean.ice.sheet
                stress = 0.0 if ocean.ice.broken else ocean.ice.bending(waves.a, waves.omega)
                if stress > ocean.ice.strength:
                    warnings.warn(f'these waves would break the whole ice. They bend it with {stress / 1e3:.0f} kPa, and it bears '
                                  f'{ocean.ice.strength / 1e3:.0f} kPa. Use lower or shorter waves, or broken: true for a field of floes')
        ocean.visibility = float(cfg.get('visibility', 22.0))
        ocean.temperature = cfg.get('temperature')
        if cfg.get('air_temperature') is not None:
            ocean.air_temperature = number(cfg['air_temperature'], 'air_temperature', 'the ocean')
            if not -90.0 <= ocean.air_temperature <= 60.0:
                raise ValueError(f'air_temperature is in deg C, got {ocean.air_temperature:g}')
        ocean.layers = cfg.get('water')
        ocean.coast_effects = bool(cfg.get('coast_effects', True))
        effects = cfg.get('surface_effects')
        if effects:
            from .breaking import Breaking
            key = (repr(cfg.get('waves')), repr(cfg.get('wind')), repr(cfg.get('current')), depth, repr(effects), repr(seed),
                   repr([a.tolist() for a in ocean.ice.areas]) if ocean.ice else None)
            if key not in _BREAKING:  # the vehicles of a scenario share the same sea
                _BREAKING[key] = Breaking(waves, float(np.hypot(*wind.mean)), effects if isinstance(effects, dict) else None,
                                          seed if isinstance(seed, int) else 0)
            ocean.breaking = _BREAKING[key]
        return ocean


def read_ndbc(path, time=None):
    """Sea state and wind from a standard meteorological file of an NDBC buoy.

    These text files are published at https://www.ndbc.noaa.gov (for example
    /data/realtime2/46042.txt). time is 'YYYY-MM-DD hh:mm'. Without it the most recent
    row that has wave data is used.
    """
    with open(path, encoding='utf-8') as f:
        lines = [line.split() for line in f if line.strip()]
    names = [n.lstrip('#') for n in lines[0]]
    rows = [r for r in lines[1:] if not r[0].startswith('#')]
    missing = {'MM', '99.0', '99.00', '999', '999.0', '9999.0'}

    def value(row, name):
        if name not in names or row[names.index(name)] in missing:
            return None
        return float(row[names.index(name)])

    def stamp(row):
        year = int(row[0]) + (1900 if len(row[0]) == 2 else 0)
        minute = int(row[4]) if names[4] == 'mm' else 0
        return f'{year:04d}-{int(row[1]):02d}-{int(row[2]):02d} {int(row[3]):02d}:{minute:02d}'

    rows = [r for r in rows if value(r, 'WVHT') and value(r, 'DPD')]
    if time is not None:
        rows = [r for r in rows if stamp(r) == time]
    if not rows:
        raise ValueError(f'no row with wave height and peak period in {path}')
    row = max(rows, key=stamp)
    direction = value(row, 'MWD')
    wind_from = value(row, 'WDIR')
    speed, gust = value(row, 'WSPD') or 0.0, value(row, 'GST')
    return {
        'time': stamp(row),
        'waves': {'hs': value(row, 'WVHT'), 'tp': value(row, 'DPD'),
                  'direction_from': direction if direction is not None else (wind_from or 0.0),
                  'options': {'gamma': None}},
        'wind': {'speed': speed, 'direction_from': wind_from or 0.0,
                 # A reported gust is a peak value. Take it as three standard deviations.
                 'gust': max((gust or speed) - speed, 0.0) / 3.0}}
