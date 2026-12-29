"""Fixed-wing aircraft, so that aircraft and boats can work in the same place and in the same wind.

The equations are those of skywalkerX8.m (Marine Systems Simulator, T. I. Fossen, December 2026, MIT License): forces of the wing with
coefficients that are linear in the angles, a propeller behind the wing and its electric motor. The coefficients come from flight tests:
B. Low-Hansen, R. Hann, K. Gryte, T. A. Johansen and C. Deiler, CEAS Aeronautical Journal 16, 2025, 501-523,
doi:10.1007/s13272-025-00816-3, Tables 1 and 6 to 8, CC BY 4.0.

The wind is that of the scenario at the height of the aircraft, with its gusts and with the shelter of buildings. The model describes
flight near the tests, so not a stall, a landing or a start: a run begins in the air, and it ends for the aircraft when it touches the
water or the ground.
"""
from math import atan2, hypot, pi, radians, sqrt

import numpy as np

from .actuators import Lag
from .frames import cross, rotation_from_euler
from .vehicles import Vehicle, _matrix


class Plane(Vehicle):
    """Flying wing with two elevons and one propeller.

    The commands are the angles of the right and the left elevon in rad, trailing edge down is positive, and the throttle from 0 to 1.
    inner holds the speed of the propeller in rad/s, air what the last evaluation found about the flow.
    """

    kind = 'plane'
    airborne = True
    command_names = ('right_elevon_rad', 'left_elevon_rad', 'throttle')

    def __init__(self, cfg):
        super().__init__(cfg)
        self.mass, self.inertia = float(cfg['mass']), _matrix(cfg['inertia'])
        self.weight = self.mass * self.g
        self.MRB, self.MA = np.zeros((6, 6)), np.zeros((6, 6))
        self.MRB[:3, :3], self.MRB[3:, 3:] = self.mass * np.eye(3), self.inertia
        self._finish()
        self.air_density = float(cfg['air_density'])
        self.area, self.span, self.chord = (float(cfg[k]) for k in ('wing_area', 'span', 'chord'))
        self.scale = np.array([self.span, self.chord, self.span])
        self.c = {k: np.asarray(v, float) for k, v in cfg['aerodynamics'].items()}
        p = cfg['propeller']
        self.prop = {k: np.asarray(v, float) if k in ('thrust', 'torque') else float(v) for k, v in p.items()}
        self.max_angle = radians(cfg['elevons']['max_angle_deg'])
        self.lag = Lag([*[cfg['elevons'].get('time_constant', 0.0)] * 2, 0.0], 3)
        self.actuator, self.inner = np.zeros(3), np.zeros(1)
        self.air = {}
        self._trims = {}

    def limit(self, command):
        return np.array([min(max(command[0], -self.max_angle), self.max_angle), min(max(command[1], -self.max_angle), self.max_angle),
                         min(max(command[2], 0.0), 1.0)])

    def actuate(self, step, dt):
        self.actuator = self.lag.step(self.limit(self.command), dt) * self.efficiency

    def motion(self, nu, wind, R, turning, actuator):
        """Acceleration of the body, of the propeller, and the flow. wind in body axes in m/s, turning: speed of the propeller in rad/s."""
        rho, p, c = self.air_density, self.prop, self.c
        u, v, w = nu[:3] - wind
        speed = sqrt(u * u + v * v + w * w)
        alpha, beta = atan2(w, u), atan2(v, hypot(u, w))
        omega = max(0.0, turning)
        n, d = omega / (2.0 * pi), p['diameter']
        advance = min(p['max_advance_ratio'], speed / max(d * n, 1e-15))
        ct = max(0.0, float(np.polyval(p['thrust'], advance)))
        thrust = rho * d ** 4 * n * n * ct
        torque = rho * d ** 5 * n * n * float(np.polyval(p['torque'], advance))
        motor = p['motor_constant'] * (p['voltage'] * actuator[2] - p['motor_constant'] * turning) / p['resistance']
        faster = (motor - torque) / p['inertia']
        elevator, aileron = 0.5 * (actuator[0] + actuator[1]), 0.5 * (actuator[1] - actuator[0])
        rates = self.scale * nu[3:] / (2.0 * max(speed, 0.1))
        along = np.array([1.0, alpha, rates[1], elevator])
        across = np.array([1.0, beta, rates[0], rates[2], aileron])
        lift = float(c['lift'] @ along)
        drag = float(c['drag'] @ [1.0, rates[1], ct, lift, lift * lift])
        q = 0.5 * rho * speed * speed * self.area
        ca, sa = np.cos(alpha), np.sin(alpha)
        force = q * np.array([-ca * drag + sa * lift, float(c['side'] @ across), -sa * drag - ca * lift])
        force[0] += thrust
        moment = q * self.scale * [float(c['roll'] @ across), float(c['pitch'] @ along), float(c['yaw'] @ across)]
        spin = p['inertia'] * omega
        moment -= [torque + p['inertia'] * faster, spin * nu[5], -spin * nu[4]]
        out = np.empty(6)
        out[:3] = force / self.mass + self.g * R[2] - cross(nu[3:], nu[:3])
        out[3:] = self.Minv[3:, 3:] @ (moment - cross(nu[3:], self.inertia @ nu[3:]))
        return out, faster, {'speed': speed, 'alpha': alpha, 'beta': beta, 'thrust': thrust, 'torque': torque}

    def acceleration(self, t, nu, position, R, ocean):
        wind = R.T @ [*ocean.wind.at(position[0], position[1], max(-position[2], 0.0)), 0.0]
        out, self._faster, self.air = self.motion(nu, wind, R, self.inner[0], self.actuator)
        return out

    def inner_rate(self, nu, a):
        return np.array([self._faster])

    def settle(self, inner):
        return inner

    def shaft_power(self):
        return self.air.get('torque', 0.0) * max(0.0, float(self.inner[0]))

    def trim(self, speed):
        """Straight and level flight at an airspeed in m/s: roll and pitch in rad, nu without wind, propeller in rad/s and the command."""
        key = round(float(speed), 2)
        if key not in self._trims:
            def state(z):
                R = rotation_from_euler(z[0], z[1], 0.0)
                nu = np.array([*(R.T @ [key * np.cos(z[2]), key * np.sin(z[2]), 0.0]), 0.0, 0.0, 0.0])
                return R, nu, 1000.0 * z[6], np.array([z[3] - z[4], z[3] + z[4], z[5]])

            def rest(z):
                R, nu, omega, actuator = state(z)
                a, faster, _ = self.motion(nu, np.zeros(3), R, omega, actuator)
                return np.array([*a, faster / 1000.0])

            z = np.array([-0.01, 0.16, 0.02, -0.06, -0.04, 0.44, 0.40])
            for _ in range(60):
                r = rest(z)
                J = np.array([(rest(z + e) - r) / 1e-6 for e in 1e-6 * np.eye(7)]).T
                step = np.linalg.solve(J, r)
                z = z - step * min(1.0, 0.2 / max(np.abs(step).max(), 1e-12))
                if np.abs(step).max() < 1e-11:
                    break
            R, nu, omega, command = state(z)
            if not np.allclose(rest(z), 0.0, atol=1e-7) or np.any(np.abs(command[:2]) > self.max_angle) or not 0.0 <= command[2] <= 1.0:
                raise ValueError(f'{self.name} cannot fly level at {speed:g} m/s')
            self._trims[key] = z[0], z[1], nu, omega, command
        return self._trims[key]
