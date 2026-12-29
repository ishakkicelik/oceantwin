"""Thruster map and first-order actuator lag."""
from math import exp

import numpy as np


class ThrusterCurve:
    """Measured thruster table: PWM, force, current, power and rpm for one supply voltage."""

    def __init__(self, table, neutral=1500.0):
        table = np.asarray(table, float)
        if table[0, 1] >= 0 or table[-1, 1] <= 0:
            raise ValueError('the table must go from full reverse to full forward')
        self.pwm, self.force, self.power = table[:, 0], table[:, 1], table[:, 3]
        self.neutral = neutral
        self.min_force, self.max_force = self.force[0], self.force[-1]
        # Invert the curve outwards from the neutral point. Knots that do not increase the
        # thrust are left out, so the inverse returns the first PWM that reaches the force.
        mid = int(np.argmin(np.abs(self.pwm - neutral)))
        up = self._increasing(self.force[mid:], self.pwm[mid:])
        down = self._increasing(-self.force[mid::-1], -self.pwm[mid::-1])
        self._up, self._down = up, down

    @staticmethod
    def _increasing(force, pwm):
        """Segments (f0, f1, p0, p1) on which the force first reaches new values."""
        segments, best = [], 0.0
        for i in range(len(force) - 1):
            if force[i + 1] > force[i] and force[i + 1] > best:
                segments.append((force[i], force[i + 1], pwm[i], pwm[i + 1]))
                best = force[i + 1]
        return np.array(segments)

    def pwm_for(self, force):
        """Integer PWM in microseconds that gives the force. The force is limited first."""
        f = np.clip(force, self.min_force, self.max_force)
        out = np.full(f.shape, self.neutral)
        for i, value in enumerate(f):
            if value == 0.0:
                continue
            seg, sign = (self._up, 1.0) if value > 0 else (self._down, -1.0)
            f0, f1, p0, p1 = seg[np.searchsorted(seg[:, 1], abs(value))]
            out[i] = sign * (p0 + (p1 - p0) * (abs(value) - f0) / (f1 - f0))
        return np.floor(out + 0.5)

    def force_at(self, pwm):
        return np.interp(pwm, self.pwm, self.force)

    def power_at(self, pwm):
        return np.interp(pwm, self.pwm, self.power)


class Lag:
    """First-order lag, exact for an input that is constant over one step.

    The output of step k uses the commands up to step k-1, as in a sampled actuator loop.
    """

    def __init__(self, time_constant, size):
        self.tau, self.state = np.broadcast_to(np.asarray(time_constant, float), (size,)), np.zeros(size)
        self._dt, self._a = None, None

    def step(self, target, dt):
        if dt != self._dt:
            self._dt, self._a = dt, np.array([exp(-dt / t) if t > 0 else 0.0 for t in self.tau])
        output = self.state
        self.state = self._a * output + (1.0 - self._a) * target
        return output
