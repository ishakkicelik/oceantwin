"""Drone with several rotors, so that a drone and a boat can work together in the same wind.

Every rotor i turns at the speed n_i in rad/s and gives, along and around its axis,

    thrust          k n^2
    torque          c k n^2, against its sense of rotation
    drag            -d n v, for the velocity v of the hub through the air across the axis
    rolling moment  -m n v

This is the rotor model of RotorS (F. Furrer, M. Burri, M. Achtelik and R. Siegwart, RotorS - A modular Gazebo MAV simulator framework,
2016), which Gazebo and PX4 also use. The speed follows its command with one time constant for faster and one for slower. We added

inertia of the rotors   A rotor that gets faster turns the drone the other way, and a fast rotor resists when its axis turns.
drag of the body        q A for each axis of the body. The areas are an assumption in both vehicle files.
ground effect           Near the ground, the water or a deck a rotor gives more thrust for the same speed.

The ground effect of four rotors follows P. J. Sanchez-Cuevas, G. Heredia and A. Ollero, Characterization of the aerodynamic ground
effect and its influence in multirotor control, International Journal of Aerospace Engineering, 2017, in the form in which X. Kan, J. Thomas,
H. Teng, H. G. Tanner, V. Kumar and K. Karydis, Analysis of ground effect for small-scale UAVs in forward flight, IEEE Robotics and
Automation Letters, 2019, print it as equation 7. For other numbers of rotors it is the formula of Cheeseman and Bennett for one rotor, 1955,
equation 4 there. That formula also lets the effect fade with the speed over the ground, and we use this factor for four rotors too.

Not included: a thrust that changes with the climb or the speed, the turbulence behind the house of a ship, and what a rotor does when it
hits something. A drone that comes to rest on its feet stays whole, and one that touches the water or lies on its side is lost.
"""
from math import pi, sqrt

import numpy as np

from .frames import cross
from .vehicles import Vehicle, _matrix


class Multirotor(Vehicle):
    """Drone with rotors that all blow down. The commands are the speeds of the rotors in rad/s."""

    kind = 'drone'
    airborne = True

    def __init__(self, cfg):
        r = cfg['rotors']
        self.places = np.asarray(r['positions'], float)
        self.count = len(self.places)
        self.command_names = tuple(f'rotor_{i + 1}_rad_s' for i in range(self.count))
        super().__init__(cfg)
        self.turn = np.asarray(r['directions'], float)  # 1 for counterclockwise from above, -1 for clockwise
        if self.places.shape != (self.count, 3) or self.turn.shape != (self.count,) or not np.all(np.abs(self.turn) == 1.0):
            raise ValueError(f'{self.name}: every rotor needs a position with three numbers and a direction, 1 or -1')
        self.mass, self.inertia = float(cfg['mass']), _matrix(cfg['inertia'])
        self.weight = self.mass * self.g
        self.MRB, self.MA = np.zeros((6, 6)), np.zeros((6, 6))
        self.MRB[:3, :3], self.MRB[3:, 3:] = self.mass * np.eye(3), self.inertia
        self._finish()
        self.air_density = float(cfg.get('air_density', 1.225))
        self.k, self.lever = float(r['thrust_constant']) * self.air_density / 1.225, float(r['torque_ratio'])  # the constant is for air of 15 deg C
        self.drag, self.rolling = float(r.get('drag', 0.0)), float(r.get('rolling_moment', 0.0))
        self.radius, self.rotor_inertia = float(r['radius']), float(r.get('inertia', 0.0))
        self.faster, self.slower = float(r['time_constant_up']), float(r['time_constant_down'])
        self.max_speed = float(r['max_speed'])
        self.area = np.asarray(cfg.get('drag_area', (0.0, 0.0, 0.0)), float)  # m^2, drag coefficient times area of each axis
        self.feet = np.asarray(cfg['feet'], float)  # points that touch the ground first
        self.legs = float(self.feet[:, 2].max())  # m, from the center of gravity down to the feet
        self.plane = float(self.places[:, 2].mean())
        # Force along z and moments about the axes for the thrusts
        x, y = self.places[:, 0], self.places[:, 1]
        self.mix = np.array([-np.ones(self.count), -y, x, self.turn * self.lever])
        self.hover = sqrt(self.weight / (self.count * self.k))
        self.speed, self.change = np.zeros(self.count), np.zeros(self.count)  # of the rotors, and its rate
        self.held = None  # the speeds of this step, their mean and mean square in it
        self.cushion = 1.0  # thrust relative to that far from the ground
        gaps = np.linalg.norm(self.places[:, None, :2] - self.places[None, :, :2], axis=-1)
        self.side, self.diagonal = float(gaps[gaps > 0.0].min()), float(gaps.max())

    def limit(self, command):
        return np.minimum(np.maximum(command, 0.0), self.max_speed)

    def actuate(self, step, dt):
        goal = self.limit(self.command)
        rate = np.where(goal > self.speed, self.faster, self.slower)
        old, fade = self.speed - goal, np.exp(-dt / rate)
        new, part = goal + old * fade, rate / dt * (1.0 - fade)
        mean = goal + old * part
        self.change, self.speed = (new - self.speed) / dt, new
        self.held = new, mean, goal * (goal + 2.0 * old * part) + old * old * 0.5 * part * (1.0 + fade)

    def _turning(self):
        """Mean and mean square of the speeds in this step. They are the speeds themselves when somebody has set these."""
        if self.held is not None and self.held[0] is self.speed:
            return self.held[1:]
        return self.speed, self.speed ** 2

    def ground_effect(self, height, speed=0.0, share=1.0):
        """Thrust near a surface relative to the thrust far away. height of the rotors above it in m, speed over it in m/s.
        share of the rotors that are above it, for a small deck."""
        R, z = self.radius, max(height, 0.5 * self.radius)
        if z > 8.0 * R or share <= 0.0:
            return 1.0
        part = (R / (4.0 * z)) ** 2
        if self.count == 4:
            d, b = self.side ** 2 + 4.0 * z * z, self.diagonal ** 2 + 4.0 * z * z
            part += R * R * z * (1.0 / d ** 1.5 + 0.5 / (2.0 * self.side ** 2 + 4.0 * z * z) ** 1.5 + 2.0 * 2.0 / b ** 1.5)
        induced = sqrt(self.weight / (2.0 * self.air_density * self.count * pi * R * R))
        return 1.0 + share * (1.0 / (1.0 - part / (1.0 + (speed / induced) ** 2)) - 1.0)

    def thrusts(self):
        return self.k * self.gain * self._turning()[1] * self.cushion

    def acceleration(self, t, nu, position, R, ocean):
        wind = R.T @ [*ocean.wind.at(position[0], position[1], max(-position[2], 0.0)), 0.0]
        return self.motion(nu, wind, R)

    def motion(self, nu, wind, R):
        """Acceleration for the present speeds of the rotors. wind in body axes in m/s."""
        v, w, n = nu[:3] - wind, nu[3:], self._turning()[0]
        T = self.thrusts()
        load = self.mix @ T
        air = -0.5 * self.air_density * sqrt(v @ v) * self.area * v
        force = np.array([air[0], air[1], air[2] + load[0]]) + self.mass * self.g * R[2]
        moment = load[1:].copy()
        p, (a, b, c) = self.places, w
        across = np.stack([v[0] + b * p[:, 2] - c * p[:, 1], v[1] + c * p[:, 0] - a * p[:, 2]])
        fx, fy = -self.drag * n * across
        force[0] += fx.sum()
        force[1] += fy.sum()
        moment += [-(p[:, 2] @ fy), p[:, 2] @ fx, p[:, 0] @ fy - p[:, 1] @ fx]
        moment[:2] -= self.rolling * (across @ n)
        spin = -self.rotor_inertia * float(self.turn @ n)  # counterclockwise from above is negative about the axis z, which points down
        moment -= [b * spin, -a * spin, -self.rotor_inertia * float(self.turn @ self.change)]
        out = np.empty(6)
        out[:3] = force / self.mass - cross(w, nu[:3])
        out[3:] = self.Minv[3:, 3:] @ (moment - cross(w, self.inertia @ w))
        return out

    def allocate(self, thrust, moment, efficiency=None):
        """Speeds of the rotors in rad/s for a thrust in N and moments in N m. When a rotor cannot do it, the yaw has to wait first, then the
        thrust, because the drone must not fall over."""
        mix = self.mix if efficiency is None else self.mix * np.asarray(efficiency, float)
        inverse, top = np.linalg.pinv(mix), self.k * self.max_speed ** 2
        base, lean, yaw = inverse[:, 0] * -thrust, inverse[:, 1:3] @ moment[:2], inverse[:, 3] * moment[2]
        room = np.where(yaw > 0.0, top - base - lean, base + lean) / np.maximum(np.abs(yaw), 1e-12)
        T = base + lean + yaw * min(max(float(room.min()), 0.0), 1.0)
        T = T + min(top - T.max(), 0.0)
        T = T + max(-T.min(), 0.0)
        return np.sqrt(np.clip(T, 0.0, top) / self.k)

    def shaft_power(self):
        return float(self.lever * self.k * (self.speed ** 3).sum())

    def tilt(self, speed):
        """Angle in rad that holds a speed through the air in m/s."""
        pull = self.drag * self.hover * self.count * speed + 0.5 * self.air_density * self.area[0] * speed * speed
        return np.arctan(pull / self.weight)
