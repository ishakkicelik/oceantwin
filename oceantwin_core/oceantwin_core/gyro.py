"""Gyrostabilizer: a fast rotor in a gimbal that takes the roll out of a boat.

The rotor spins about a vertical axis with the angular momentum K. The gimbal can lean forward and backward by the angle a at the rate w.
When it leans, the rotor pushes back with a moment about the roll axis of the boat, and when the boat rolls at the rate p, the rotor
wants to lean:

    moment on the hull      -K w cos(a)
    motion of the gimbal    I dw/dt = K p cos(a) + T - G sin(a) - (B + D |w|) w

I is the inertia of the gimbal, G sin(a) its weight that brings it back to the middle, B and D the friction. A motor gives the torque T.
Its controller lets the gimbal follow the rate w_d = (k / K) p cos(a) - l a. The first part makes the moment -k p cos(a)^2 on the hull,
which is a damper with the strength k. The second part brings the gimbal back to the middle:

    T = I d(w_d)/dt + (B + D |w|) w_d + G sin(a) - K_v (w - w_d),    limited to the largest torque of the motor

These are the equations and the controller of surveyUSV.m and SIMsurveyUSV.m (Marine Systems Simulator, T. I. Fossen, December 2026,
MIT License). k follows from the wanted damping ratio of the roll, and K_v is the entry margin times the smallest value that keeps the
roll damped in the linear model, K^2 (b + k) / (4 b k) with b the roll damping of the hull.

At the end of its travel the gimbal stops at once. The moment of this stop on the hull is not modeled. The entry gyro of a vehicle file
or of a vehicle in a scenario puts it into any boat or ship:

    gyro: {rotor_mass: 60, rotor_radii: [0.12, 0.24], rpm: 8000}
"""
from math import cos, pi, radians, sin, sqrt

import numpy as np

from .entries import arguments
from .hydrodynamics import transform


class Gyro:
    def __init__(self, vehicle, rotor_mass: float, rotor_radii: tuple, rpm: float, inertia: float = 5.0, gravity: float = 80.0,
                 friction: tuple = (16.0, 4.0), travel_deg: float = 60.0, max_torque: float = 300.0, damping_ratio: float = 0.25,
                 centering: float = 0.6, margin: float = 1.5):
        """rotor_mass in kg, rotor_radii: inner and outer radius in m, inertia of the gimbal in kg m^2, gravity in N m, friction: linear
        part in N m s and quadratic part in N m s^2, max_torque of the motor in N m, damping_ratio of the roll with the gyro, centering in 1/s."""
        if not vehicle.on_surface:
            raise ValueError(f'{vehicle.name}: a gyro is for boats and ships')
        inner, outer = (float(x) for x in rotor_radii)
        if min(rotor_mass, rpm, inertia, max_torque, travel_deg, margin) <= 0.0 or not 0.0 <= inner < outer:
            raise ValueError(f'{vehicle.name}: the gyro needs rotor_mass, rpm, inertia, travel_deg, max_torque and margin above zero, '
                             'and rotor_radii with the inner radius first')
        self.K = 0.5 * rotor_mass * (inner ** 2 + outer ** 2) * rpm * 2.0 * pi / 60.0
        self.inertia, self.gravity, (self.linear, self.quadratic) = inertia, gravity, friction
        self.travel, self.max_torque, self.centering = radians(travel_deg), max_torque, centering
        mass, damping, stiffness = self._roll(vehicle)
        self.k = 2.0 * damping_ratio * sqrt(mass * stiffness) - damping
        if self.k <= 0.0:
            raise ValueError(f'{vehicle.name}: the roll has already the damping ratio {0.5 * damping / sqrt(mass * stiffness):.2f} without '
                             'the gyro. Choose a larger damping_ratio')
        self.gain = margin * self.K ** 2 * (damping + self.k) / (4.0 * max(damping, 1e-6 * self.k) * self.k)
        self.torque, self.wanted = 0.0, 0.0

    @classmethod
    def from_config(cls, cfg, vehicle):
        return cls(vehicle, **arguments(cls, cfg, f'the gyro of {vehicle.name}', hidden=('vehicle',)))

    @staticmethod
    def _roll(v):
        """Inertia, linear damping and stiffness of the roll about the center of gravity."""
        back = np.linalg.inv(transform(v.r_g)) if hasattr(v, 'r_g') else np.eye(6)
        D = np.diag(v.dl) + (v.coupling if getattr(v, 'coupling', None) is not None else 0.0) if hasattr(v, 'dl') else None
        mass = (back.T @ v.mass_matrix @ back)[3, 3]
        stiffness = (back.T @ v.G @ back)[3, 3] if hasattr(v, 'G') else v.mass * v.g * v.gm
        damping = (back.T @ D @ back)[3, 3] if D is not None else 2.0 * v.roll_damping()[0] * mass
        return mass, damping, stiffness

    def largest_step(self):
        """The longest time step in s for which the motion of the gimbal stays stable, for the Runge-Kutta method."""
        return 2.6 * self.inertia / (self.gain + self.linear)

    def moment(self, x):
        """Roll moment on the hull in N m. x: angle of the gimbal in rad and its rate in rad/s."""
        return -self.K * x[1] * cos(x[0])

    def rate(self, x, p, p_dot):
        """Time derivative of x for the roll rate p and the roll acceleration of the hull."""
        a, w = x
        c, s = cos(a), sin(a)
        share = self.k / self.K
        goal = share * c * p - self.centering * a
        goal_dot = share * (c * p_dot - p * w * s) - self.centering * w
        friction, weight = self.linear + self.quadratic * abs(w), self.gravity * s
        self.wanted = self.inertia * goal_dot + friction * goal + weight - self.gain * (w - goal)
        self.torque = min(max(self.wanted, -self.max_torque), self.max_torque)
        return np.array([w, (self.K * c * p + self.torque - weight - friction * w) / self.inertia])

    def settle(self, x):
        """The gimbal stops at the end of its travel."""
        if abs(x[0]) > self.travel:
            return np.array([self.travel if x[0] > 0.0 else -self.travel, 0.0])
        return x
