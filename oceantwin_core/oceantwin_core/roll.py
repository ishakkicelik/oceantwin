"""Roll of a boat: its damping, the test that finds it, and how far the boat is from a capsize.

    oceantwin roll survey_boat                                  # period, damping and the waves that become dangerous
    oceantwin roll survey_boat --height 0.8 --period 3 --map safe.png
    oceantwin roll survey_boat --decay test.csv --fit my_boat.yaml

One equation for the angle x between the deck and the surface of the wave, for a boat with its side to the waves:

    x'' + 2 a x' + b |x'| x' + c x'^3 + w^2 GZ(x) / GM = m + f cos(W t)

Vehicle file  roll_damping: {linear: a, quadratic: b, cubic: c}, each of them optional. Without linear the model keeps its own value
Damping       a in 1/s, b in 1/rad, c in s/rad^2: the model with a linear, a quadratic and a cubic part of ITTC 7.5-02-07-04.5 (2024).
              Falzarano, Somayajula and Seah (2015) give an overview of where roll damping comes from and how it is predicted
Decay test    The boat is heeled in calm water and released. fit_decay finds the period and the damping from the recorded angle, with
              the steps of Gauss and Newton
Capsize       The method of Falzarano, Shaw and Troesch (1992) and of Falzarano, Esparza and Taz Ul Mulk (1995). In calm water a closed
              curve in the plane of angle and rate surrounds all states from which the boat comes back. Waves make the edge of this safe
              region ragged. The function of Melnikov gives the wave at which this begins. The map of the safe region is computed by
              following every state of a grid

The wave of Melnikov is not the wave in which the boat capsizes. For this equation it is a lower limit, in theory for small damping and
small waves. In the simulator water on deck can turn the boat over in a lower wave.
Not included in this equation: sway, heave, speed, breaking waves, water on deck, and the change of GZ in the wave. The simulator has most
of them, so test a dangerous wave there as well.
"""
from dataclasses import dataclass
from functools import cached_property
from math import pi, radians, sqrt

import numpy as np

from .stability import HEEL

STEEPEST = 1.0 / 7.0  # height over length. A steeper regular wave breaks in deep water


def equivalent_damping(a, b, c, rate):
    """Linear damping in 1/s that takes the same energy from a regular roll. rate: amplitude of the roll times its frequency, rad/s."""
    return a + 4.0 / (3.0 * pi) * b * rate + 0.375 * c * rate ** 2


def equivalent_damping_irregular(a, b, c, sigma):
    """The same for irregular roll with a rate that has the standard deviation sigma and a normal distribution."""
    return a + sqrt(2.0 / pi) * b * sigma + 1.5 * c * sigma ** 2


class RollMotion:
    """The roll equation of one boat. arm: GZ / GM in rad at the angles heel in rad from zero up."""

    def __init__(self, frequency, damping, heel=None, arm=None, share=1.0, slope=None, g=9.81):
        """frequency: natural, rad/s. damping: (a, b, c). share: rigid part of the moment of inertia, 1 without added mass.
        slope: function of the wave number in rad/m, how much of the slope of a wave the hull feels."""
        self.w, (self.a, self.b, self.c) = float(frequency), damping
        heel, arm = (np.linspace(0.0, pi, 721), None) if heel is None else (np.asarray(heel, float), np.asarray(arm, float))
        arm = heel if arm is None else arm
        self.linear = bool(np.allclose(arm, heel))
        self.heel, self.arm = np.r_[-heel[:0:-1], heel], np.r_[-arm[:0:-1], arm]
        part = 0.5 * (self.arm[1:] + self.arm[:-1]) * np.diff(self.heel)
        self.work = np.r_[0.0, np.cumsum(part)]
        self.work -= np.interp(0.0, self.heel, self.work)
        self.share, self.slope, self.g = share, slope or (lambda k: 1.0), g

    @classmethod
    def of(cls, vehicle, speed=0.0):
        """The roll of a boat or ship of the program."""
        if not vehicle.on_surface:
            raise ValueError(f'{vehicle.name} has no roll stability of a boat, it works under water')
        righting = vehicle.righting
        heel, arm = (None, None) if righting is None else (righting.heel, righting.gz / vehicle.gm)
        return cls(sqrt(vehicle.weight * vehicle.gm * vehicle.lightness), vehicle.roll_damping(speed), heel, arm, vehicle.roll_share,
                   vehicle.wave_slope, vehicle.g)

    @property
    def period(self):
        return 2.0 * pi / self.w

    def restoring(self, x):
        return self.w ** 2 * np.interp(x, self.heel, self.arm)

    def push(self, height, period):
        """Amplitude f in rad/s^2 of a regular wave from the side in deep water. The rigid hull has to turn with the surface."""
        W = 2.0 * pi / period
        k = W * W / self.g
        return self.share * 0.5 * height * k * self.slope(k) * W * W

    def ratio(self, angle):
        """Damping ratio of a roll with the amplitude angle in rad at the natural frequency."""
        return equivalent_damping(self.a, self.b, self.c, angle * self.w) / self.w

    def rate(self, t, x, v, f, W, m=0.0, phase=0.0):
        return m + f * np.cos(W * t + phase) - (2.0 * self.a + self.b * np.abs(v) + self.c * v * v) * v - self.restoring(x)

    def follow(self, x, v, f, period, cycles, m=0.0, steps=80, limit=None, phase=0.0):
        """Go on for some periods of the wave. x, v: arrays of states. Returns their end, and with a limit the first cycle beyond it."""
        x, v = np.array(x, float), np.array(v, float)
        W, h, over = 2.0 * pi / period, period / steps, np.full(x.shape, np.inf)
        go = np.ones(x.shape, bool)
        for i in range(int(cycles * steps)):
            t, p, q, ff = i * h, x[go], v[go], f if np.ndim(f) == 0 else f[go]
            a1 = self.rate(t, p, q, ff, W, m, phase)
            a2 = self.rate(t + h / 2, p + h / 2 * q, q + h / 2 * a1, ff, W, m, phase)
            a3 = self.rate(t + h / 2, p + h / 2 * q + h * h / 4 * a1, q + h / 2 * a2, ff, W, m, phase)
            a4 = self.rate(t + h, p + h * q + h * h / 2 * a2, q + h * a3, ff, W, m, phase)
            x[go], v[go] = p + h * q + h * h / 6 * (a1 + a2 + a3), q + h / 6 * (a1 + 2 * a2 + 2 * a3 + a4)
            if limit is not None and i % 4 == 3:
                gone = go & (np.abs(x) > limit)
                over[gone] = i / steps
                go &= ~gone
                if not go.any():
                    break
        return (x, v) if limit is None else (x, v, over)

    def response(self, height, period, cycles=60, m=0.0):
        """Largest angle in rad against the surface of the wave in the last ten periods, from rest. inf when the boat turns over."""
        x, v = np.zeros(1), np.zeros(1)
        f, limit, big = self.push(height, period), self._lost(), 0.0
        x, v, over = self.follow(x, v, f, period, cycles - 10, m, limit=limit)
        if np.isfinite(over[0]):
            return np.inf
        for k in range(400):  # ten periods in parts of 1/40
            x, v = self.follow(x, v, f, period, 0.025, m, phase=2.0 * pi * ((k * 0.025) % 1.0))
            big = max(big, abs(float(x[0])))
        return big if big < limit else np.inf

    # -------------------------------------------------- the edge of the safe region

    @cached_property
    def vanishing(self):
        """Angle of vanishing stability in rad."""
        return self.edge(0.0)

    def edge(self, m=0.0):
        """The angle on the side of a steady moment m in rad/s^2 at which the boat no longer comes back. Of m only the size counts."""
        if self.linear:
            raise ValueError('with a righting arm that grows without end this boat never capsizes. The vehicle file needs the entry depth')
        up = self.heel > 0.0
        x, y = self.heel[up], self.w ** 2 * self.arm[up] - abs(m)
        top = int(np.argmax(y))
        down = np.flatnonzero(y[top:] <= 0.0)
        if y[top] <= 0.0 or not down.size:
            raise ValueError('the steady moment is larger than the largest righting moment. The boat turns over without waves')
        i = top + down[0]
        return float(x[i - 1] + (x[i] - x[i - 1]) * y[i - 1] / (y[i - 1] - y[i]))

    def _lost(self):
        """Beyond this angle no state comes back."""
        return np.inf if self.linear else min(self.vanishing + radians(30.0), pi)

    def potential(self, x, m=0.0):
        return self.w ** 2 * np.interp(x, self.heel, self.work) - m * x

    @cached_property
    def _curves(self):
        return {}

    def curve(self, m=0.0):
        """Time, angle and rate on the edge of the safe region in calm water without damping.

        Without a steady moment it leads from one angle of vanishing stability to the other. With a moment it leaves the angle on the lee
        side and comes back to it.
        """
        m = abs(m)
        if m in self._curves:
            return self._curves[m]
        end = self.edge(m)
        fine = np.linspace(-self.vanishing if m == 0.0 else -pi, end, 200001)
        # The potential between the points of the table, so that it fits to the straight pieces of the righting arm
        force = m - self.restoring(fine)
        energy = np.r_[0.0, np.cumsum(0.5 * (force[1:] + force[:-1]) * np.diff(fine))]
        energy -= energy[-1]  # half of the squared rate
        if m == 0.0:
            start = 0.0
        else:
            low = np.flatnonzero(energy <= 0.0)
            low = low[low < len(fine) - 2]
            start = fine[low[-1]] if low.size else -pi
        h, t, x, v = 0.004 / self.w, [0.0], [start], [0.0 if m else sqrt(2.0 * max(np.interp(0.0, fine, energy), 0.0))]
        speed = lambda y: sqrt(2.0 * max(float(np.interp(y, fine, energy)), 0.0))  # noqa: E731
        between = np.where(fine >= start, energy, -np.inf)
        turn, top = float(fine[np.argmax(between)]), sqrt(2.0 * float(between.max()))
        while v[-1] > 1e-7 * top or len(v) < 10:
            y, r = x[-1], v[-1]
            if m and y < turn:  # near the turning point the rate is a root of zero, so use the acceleration
                a1 = m - self.restoring(y)
                a2 = m - self.restoring(y + h / 2 * r)
                a3 = m - self.restoring(y + h / 2 * r + h * h / 4 * a1)
                a4 = m - self.restoring(y + h * r + h * h / 2 * a2)
                y, r = y + h * r + h * h / 6 * (a1 + a2 + a3), r + h / 6 * (a1 + 2 * a2 + 2 * a3 + a4)
            else:
                k1 = speed(y)
                k2 = speed(y + h / 2 * k1)
                k3 = speed(y + h / 2 * k2)
                k4 = speed(y + h * k3)
                y = y + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
                r = speed(y)
            t.append(t[-1] + h)
            x.append(float(y))
            v.append(float(r))
            if len(t) > 100000:
                break
        t, x, v = np.array(t), np.array(x), np.array(v)
        if m:  # the way out is the mirror image of the way back
            self._curves[m] = np.r_[-t[:0:-1], t], np.r_[x[:0:-1], x], np.r_[-v[:0:-1], v]
        else:
            self._curves[m] = np.r_[-t[:0:-1], t], np.r_[-x[:0:-1], x], np.r_[v[:0:-1], v]
        return self._curves[m]

    def melnikov(self, period, m=0.0):
        """Amplitude f in rad/s^2 of a wave push at which the edge of the safe region begins to break up."""
        t, _, v = self.curve(m)
        W, h = 2.0 * pi / period, t[1] - t[0]
        total = lambda y: h * float(np.sum(y))  # noqa: E731  both ends are zero
        lost = 2.0 * self.a * total(v * v) + self.b * total(np.abs(v) ** 3) + self.c * total(v ** 4)
        gain = np.hypot(total(v * np.cos(W * t)), total(v * np.sin(W * t)))
        return lost / gain if gain > 1e-12 * lost else np.inf

    def critical_height(self, period, m=0.0):
        """Height in m of this wave. It can be higher than a wave of this period can be."""
        unit = self.push(1.0, period)
        return self.melnikov(period, m) / unit if unit > 0.0 else np.inf

    def safe_map(self, height, period, m=0.0, points=121, cycles=16, phase=0.0):
        """Which states come back. Returns angles in rad, rates in rad/s and an array [rate, angle], True where the boat stays upright."""
        _, x, v = self.curve(m)
        x0, x1, top = 1.1 * min(x.min(), -x.max()), 1.1 * x.max(), 1.25 * np.abs(v).max()
        angles, rates = np.linspace(x0, x1, points), np.linspace(-top, top, points)
        X, V = np.meshgrid(angles, rates)
        *_, over = self.follow(X.ravel(), V.ravel(), self.push(height, period), period, cycles, abs(m), limit=self._lost(), phase=phase)
        return angles, rates, np.isinf(over).reshape(X.shape)

    def safe_share(self, heights, period, m=0.0, points=61, cycles=16, phases=4):
        """Share of the states inside the calm water curve that stay safe in a wave, for each height. Mean over the phase of the wave."""
        _, x, v = self.curve(m)
        angles, rates = np.linspace(x.min(), x.max(), points), np.linspace(-np.abs(v).max(), np.abs(v).max(), points)
        X, V = (y.ravel() for y in np.meshgrid(angles, rates))
        inside = 0.5 * V * V + self.potential(X, abs(m)) < self.potential(x.max(), abs(m))
        X, V, heights = X[inside], V[inside], np.atleast_1d(np.asarray(heights, float))
        f = np.repeat([self.push(h, period) for h in heights], X.size)
        out = np.zeros(len(heights))
        for j in range(phases):
            *_, over = self.follow(np.tile(X, len(heights)), np.tile(V, len(heights)), f, period, cycles, abs(m), steps=48, limit=self._lost(),
                                   phase=2.0 * pi * j / phases)
            out += np.isinf(over).reshape(len(heights), -1).mean(1) / phases
        return out


# ---------------------------------------------------------------- decay test


@dataclass
class Decay:
    """What a decay test says. values and sigma: frequency in rad/s, a, b, c. error: rms of the angle in rad."""
    values: np.ndarray
    sigma: np.ndarray
    error: float
    time: np.ndarray
    roll: np.ndarray
    model: np.ndarray

    @property
    def ratio(self):
        return self.values[1] / self.values[0]


def fit_decay(time, roll, heel=None, arm=None, cubic=False, steps=40):
    """Natural frequency and damping from the recorded angle of a boat that rolls freely in calm water.

    time in s, roll in rad. heel, arm: GZ / GM of the hull as in RollMotion, a straight line without them. The damping has a linear and a
    quadratic part, or with cubic a linear and a cubic one. A test cannot tell the two well apart. The start, and a constant error of the
    angle, are found as well.
    """
    time, roll = np.asarray(time, float), np.asarray(roll, float)
    good = np.isfinite(time) & np.isfinite(roll)
    time, roll = time[good] - time[good][0], roll[good]
    if len(time) < 20 or np.any(np.diff(time) <= 0.0):
        raise ValueError('a decay test needs at least 20 values and a time that grows')
    level = roll[len(roll) // 2:].mean()
    y = roll - level
    # A first value of the frequency: the highest peak of the spectrum
    even = np.linspace(0.0, time[-1], max(256, len(time)))
    lines = np.abs(np.fft.rfft(np.interp(even, time, y), 8 * even.size))
    w = 2.0 * pi * int(np.argmax(lines)) / (8 * even.size * even[1])
    if w * time[-1] < 4.0 * pi:
        raise ValueError('a decay test needs at least two full rolls')
    shape = RollMotion(1.0, (0.0, 0.0, 0.0), heel, arm)
    n = max(1, int(np.ceil(np.max(np.diff(time)) * w / 0.12)))  # parts of each interval
    gaps = np.diff(time) / n

    def motion(P):
        """One column for each set of parameters: start angle, start rate, level, frequency, a, b or c."""
        x, v = P[0].copy(), P[1].copy()
        ww, a, b, c = P[3] ** 2, P[4], P[5] * (not cubic), P[5] * cubic
        rate = lambda x, v: -(2.0 * a + b * np.abs(v) + c * v * v) * v - ww * np.interp(x, shape.heel, shape.arm)  # noqa: E731
        out = np.empty((len(time), P.shape[1]))
        out[0] = x
        for i, h in enumerate(gaps):
            for _ in range(n):
                a1 = rate(x, v)
                a2 = rate(x + h / 2 * v, v + h / 2 * a1)
                a3 = rate(x + h / 2 * v + h * h / 4 * a1, v + h / 2 * a2)
                a4 = rate(x + h * v + h * h / 2 * a2, v + h * a3)
                x, v = x + h * v + h * h / 6 * (a1 + a2 + a3), v + h / 6 * (a1 + 2 * a2 + 2 * a3 + a4)
            out[i + 1] = x
        return out + P[2]

    few = max(4, int(np.sum(time < 0.3 / w)))
    rate, start = np.polyfit(time[:few], roll[:few], 1)
    guess = np.array([[start - level, rate, level, x * w, z * x * w, 0.0] for x in np.linspace(0.85, 1.3, 19) for z in (0.02, 0.05, 0.1, 0.2)])
    p = guess[int(np.argmin(np.sum((motion(guess.T) - roll[:, None]) ** 2, 0)))]
    small = np.array([1e-5, 1e-5 * w, 1e-5, 1e-5 * w, 1e-5 * w, 1e-4 if not cubic else 1e-4 / w])
    unit = np.array([0.1, 0.1 * w, 0.1, w, 0.1 * w, 1.0 if not cubic else 1.0 / w])
    damp = 1e-3
    for _ in range(steps):
        out = motion(np.column_stack([p, p[:, None] + np.diag(small)]))
        r, J = roll - out[:, 0], (out[:, 1:] - out[:, :1]) / small * unit
        A, b = J.T @ J, J.T @ r
        while damp < 1e9:
            d = np.linalg.solve(A + damp * np.diag(np.diag(A)), b)
            new = p + unit * d
            with np.errstate(over='ignore', invalid='ignore'):
                e = roll - motion(new[:, None])[:, 0] if new[3] > 0.0 else np.array([np.inf])
            if np.all(np.isfinite(e)) and e @ e <= r @ r:
                damp *= 0.2
                break
            damp *= 5.0
        else:
            break
        p = new
        if np.abs(d).max() < 1e-7:
            break
    out = motion(np.column_stack([p, p[:, None] + np.diag(small)]))
    r, J = roll - out[:, 0], (out[:, 1:] - out[:, :1]) / small
    free = max(len(r) - 6, 1)
    # Neighboring values of a recording have similar errors, so not every value counts as a new one
    c = np.correlate(r, r, 'full')[len(r) - 1:] if len(r) < 20000 else np.array([1.0, 0.0])
    c = c / c[0] if c[0] > 0.0 else c
    stop = np.flatnonzero(c <= 0.0)
    more = 1.0 + 2.0 * float(np.sum(c[1:stop[0] if stop.size else len(c)]))
    sigma = np.sqrt(np.diag(np.linalg.pinv(J.T @ J)) * (r @ r) / free * more)
    pick = lambda q: np.array([q[3], q[4], q[5] * (not cubic), q[5] * cubic])  # noqa: E731
    return Decay(pick(p), pick(sigma), float(np.sqrt(r @ r / len(r))), time, roll, out[:, 0])


def decay_test(vehicle, angle, seconds, dt=0.02):
    """A decay test in the simulator with all six directions of motion. angle in deg. Returns time in s and roll in rad."""
    from .ocean import Ocean
    from .simulator import Simulator
    sim = Simulator(vehicle, Ocean(rho=vehicle.rho), dt=dt, attitude=(radians(angle), 0.0, 0.0))
    time, roll = [0.0], [sim.euler[0]]
    for _ in range(round(seconds / dt)):
        sim.step()
        time.append(sim.t)
        roll.append(sim.euler[0])
    return np.array(time), np.array(roll)


# ---------------------------------------------------------------- report


def wind_moment(vehicle, speed):
    """Heeling moment of a steady wind from the side over the moment of inertia, rad/s^2. speed in m/s."""
    return abs(float(vehicle._wind_on(np.array([0.0, speed]), 0.0, np.zeros(6), np.eye(3))[3])) * vehicle.lightness if vehicle.windage else 0.0


def write_damping(model, path, decay, source):
    """A new vehicle file: the one of the model, with the damping of a decay test."""
    from pathlib import Path

    import yaml

    from .vehicles import load_config
    cfg, out = load_config(model), Path(path)
    cfg['name'] = out.stem
    a, b, c = (round(max(float(x), 0.0), 5) for x in decay.values[1:])
    cfg['roll_damping'] = {'linear': a, 'quadratic': b, 'cubic': c}
    text = yaml.safe_dump(cfg, sort_keys=False, default_flow_style=None, width=140)
    out.write_text(f'# {model} with the roll damping from {Path(source).name}, found by `oceantwin roll`.\n' + text, encoding='utf-8')


def report(vehicle, wind=0.0, periods=None, speed=0.0):
    """Numbers about the roll of a boat as a dictionary."""
    r = RollMotion.of(vehicle, speed)
    m = wind_moment(vehicle, wind) if wind else 0.0
    out = {'model': vehicle.name, 'metacentric_height_m': float(vehicle.gm), 'roll_period_s': r.period, 'wind_m_s': wind,
           'damping': {'linear_1_s': r.a, 'quadratic_1_rad': r.b, 'cubic_s_rad2': r.c},
           'damping_ratio': {str(d): float(r.ratio(radians(d))) for d in (5, 10, 20, 30)}}
    if r.linear:
        return out
    out.update(vanishing_deg=float(np.degrees(r.vanishing)), largest_arm_m=float(vehicle.righting.largest),
               largest_arm_deg=float(np.degrees(vehicle.righting.heel[np.argmax(vehicle.righting.gz)])))
    if m:
        over = np.flatnonzero((r.heel > 0.0) & (r.restoring(r.heel) >= m))
        if not over.size:
            raise ValueError(f'a wind of {wind:g} m/s turns this boat over without waves')
        i = over[0]
        below, above = r.restoring(r.heel[i - 1:i + 1])
        out['heel_in_wind_deg'] = float(np.degrees(r.heel[i - 1] + (r.heel[i] - r.heel[i - 1]) * (m - below) / (above - below)))
    out['waves'] = []
    for T in periods or np.round(r.period * np.array([0.7, 0.85, 1.0, 1.2, 1.5, 2.0, 3.0]), 2):
        length = r.g * T * T / (2.0 * pi)
        out['waves'].append({'period_s': float(T), 'length_m': length, 'steepest_m': STEEPEST * length, 'height_m': float(r.critical_height(T, m))})
    return out


def draw(vehicle, height, period, path, wind=0.0):
    """Pictures of the safe region: calm water, this wave, and how it shrinks when the wave grows."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap
    r, m = RollMotion.of(vehicle), wind_moment(vehicle, wind) if wind else 0.0
    fig, axes = plt.subplots(1, 3, figsize=(13.0, 4.2), layout='constrained')
    colors = ListedColormap(['#e6e2da', '#2f7f93'])
    _, x, v = r.curve(m)
    for ax, h in zip(axes, (0.0, height)):
        angles, rates, safe = r.safe_map(h, period, m, points=241)
        ax.imshow(safe, origin='lower', aspect='auto', cmap=colors, vmin=0, vmax=1, interpolation='nearest',
                  extent=[*np.degrees(angles[[0, -1]]), *np.degrees(rates[[0, -1]])])
        ax.plot(np.degrees(x), np.degrees(v), color='#1b1b1b', lw=1.0)
        if not m:
            ax.plot(np.degrees(x), -np.degrees(v), color='#1b1b1b', lw=1.0)
        ax.set(xlabel='roll angle (deg)', ylabel='roll rate (deg/s)', title='Calm water' if h == 0.0 else f'Wave of {h:g} m, {period:g} s')
    top = max(1.6 * height, 1.5 * min(r.critical_height(period, m), 1e3))
    top = max(min(top, STEEPEST * r.g * period ** 2 / (2.0 * pi)), height)
    heights = np.linspace(0.0, top, 17)
    axes[2].plot(heights, 100.0 * r.safe_share(heights, period, m), color='#2f7f93', lw=2.0)
    critical = r.critical_height(period, m)
    if critical < top:
        right = critical > 0.7 * top
        axes[2].axvline(critical, color='#c4572e', lw=1.2, ls='--')
        axes[2].annotate(f'the edge breaks up\nfrom {critical:.2g} m', (critical, 8.0), (-6 if right else 6, 0), textcoords='offset points',
                         ha='right' if right else 'left', color='#8f3a1b')
    axes[2].set(xlabel='wave height (m)', ylabel='safe states (%)', ylim=(0, 105), xlim=(0, top), title='What is left of the safe region')
    for ax in axes:
        ax.spines[['top', 'right']].set_visible(False)
    fig.savefig(path, dpi=150)
    plt.close(fig)
