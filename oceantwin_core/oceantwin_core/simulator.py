"""Fixed-step simulation of one vehicle in the ocean."""
from math import atan2, copysign, cos, exp, pi, radians

import numpy as np

from .frames import (euler_from_rotation, quaternion_from_euler, quaternion_rate, rotation_from_quaternion)
from .deck import Deck
from .ice import HullInIce
from .icing import Icing
from .ocean import Ocean
from .pad import surface_below


OVER = cos(radians(75.0))  # beyond this angle a surface vehicle counts as capsized


class Simulator:
    """Integrates the vehicle with the classical Runge-Kutta method.

    The attitude is a quaternion, so there is no singularity at a pitch of 90 degrees.
    The same seed and the same commands give the same result on every run.

    A boat with the entry depth has the righting arm of its hull at every angle, see stability.py. When it leans beyond the angle of
    vanishing stability, the water turns it over. At 75 degrees it counts as capsized. capsized is then the time, and from there
    the boat has no thrust, turns over and drifts with the water. That last part is only a picture and not a model of the motion.
    """

    def __init__(self, vehicle, ocean=None, dt=0.01, position=(0.0, 0.0, 0.0), attitude=(0.0, 0.0, 0.0),
                 velocity=(0.0,) * 6, icing=None):
        self.vehicle, self.ocean, self.dt = vehicle, ocean or Ocean(rho=vehicle.rho), dt
        self.deck = Deck(vehicle)  # water on deck
        self.pad, self.pads = None, ()  # a deck for drones on this boat, and for a drone all such decks, see pad.py
        self.ice = HullInIce(self.ocean.ice, vehicle) if self.ocean.ice is not None and vehicle.on_surface and vehicle.kind != 'platform' else None
        self.icing = Icing.of(vehicle, self.ocean, icing)  # ice from spray
        # Layers of different density make a vehicle under water lighter or heavier than where it was loaded
        self.layered = self.ocean.water if self.ocean.layers is not None and self.ocean.layers.get('depth') is not None \
            and hasattr(vehicle, 'buoyancy') and not vehicle.on_surface and not vehicle.airborne else None
        self.mooring = None  # lines to the seabed, see mooring.py. An agent sets it
        self.contact = None  # stops the vehicle at the ground and at structures, see contact.py. Scenarios set it
        self.initial = (np.array(position, float), np.array(attitude, float), np.array(velocity, float))
        self.inner = None if vehicle.inner is None else vehicle.inner.copy()  # at the start
        if vehicle.gyro is not None and dt > vehicle.gyro.largest_step():
            raise ValueError(f'{vehicle.name}: the gimbal of the gyro moves too fast for the time step of {dt:g} s. '
                             f'Use {vehicle.gyro.largest_step():.3f} s or less, or a smaller margin in the entry gyro')
        self.reset()

    def reset(self):
        position, attitude, velocity = self.initial
        self.steps, self.capsized = 0, None
        self.position, self.nu = position.copy(), velocity.copy()
        self.quaternion = quaternion_from_euler(*attitude)
        self.nu_dot, self._push, self._load = np.zeros(6), np.zeros(6), None
        self.pulls = {}  # forces and moments in body axes from outside, for example of a tether
        self.deck.reset()
        if self.ocean.ice is not None:
            self.ocean.ice.reset()
        if self.ice is not None:
            self.ice.reset()
        if self.icing is not None:
            self.icing.reset()
            deeper, trim = self.icing.start(self.position, self.R)
            self.position[2] += deeper
            self.quaternion = quaternion_from_euler(attitude[0], attitude[1] + trim, attitude[2])
        if self.contact is not None:
            self.contact.reset()
        if self.ocean.neighbors is not None:
            self.ocean.neighbors.reset()
        self.vehicle.set_command(np.zeros(self.vehicle.command.size))
        if self.vehicle.inner is not None:
            self.vehicle.inner = self.inner.copy()
        if getattr(self.vehicle, 'turbine', None) is not None:
            self.vehicle.turbine.restart()
        if self.mooring is not None:
            self.mooring.reset()

    @property
    def t(self):
        return self.steps * self.dt

    @property
    def R(self):
        return rotation_from_quaternion(self.quaternion)

    @property
    def euler(self):
        return euler_from_rotation(self.R)

    @property
    def velocity_ned(self):
        return self.R @ self.nu[:3]

    def _rate(self, t, nu, p, q):
        R = rotation_from_quaternion(q)
        a = self.vehicle.acceleration(t, nu, p, R, self.ocean) + self._push
        if self.vehicle.gyro is not None:
            a = a + self.vehicle.Minv[:, 3] * self.vehicle.gyro.moment(self.vehicle.inner)
        if self._load is not None:
            a = self._load @ a
        return a, R @ nu[:3], quaternion_rate(q, nu[3:])

    def step(self, command=None):
        """Advance the simulation by one time step."""
        if command is not None:
            self.vehicle.set_command(command)
        h, t = self.dt, self.t
        self.ocean.update(h)
        if self.capsized is not None:
            self._drift_away(h)
            return
        if self.ocean.breaking is not None and not self.vehicle.airborne and self.vehicle.kind != 'platform':
            self.ocean.breaking.apply(self)
        push, near = np.zeros(6), self.ocean.neighbors
        if self.vehicle.impact is not None:
            push = push + self.vehicle.impact
        for pull in self.pulls.values():
            push = push + pull
        if near is not None:
            near.update(self)
            push = push + near.force
        push = push + self.vehicle.drift_force(self.nu, self.position, self.R, self.ocean, t)
        if self.layered is not None:
            up = self.vehicle.buoyancy * (float(self.layered.weight(max(self.position[2], 0.0))) / self.vehicle.rho - 1.0)
            force = -up * self.R[2]
            push = push + np.concatenate([force, np.cross(self.vehicle.r_b, force)])
        if self.deck.wells:
            push = push + self.deck.apply(self)
        if self.ice is not None:
            push = push + self.ice.push(self)
        inertia = self.deck.inertia
        if self.icing is not None:
            push = push + self.icing.apply(self)
            if self.icing.mass > 0.0:
                inertia = self.icing.matrix if inertia is None else inertia + self.icing.matrix
        self._push, self._load = self.vehicle.Minv @ push, None
        if self.deck.inertia is not None:
            # The force holds for the last acceleration. With the inertia of the water it holds for the one of this step
            self._push = self._push + self.vehicle.Minv @ (self.deck.inertia @ self.nu_dot)
        if inertia is not None:
            self._load = np.linalg.inv(np.eye(6) + self.vehicle.Minv @ inertia)
        if self.vehicle.kind == 'drone':
            self.vehicle.cushion = self.vehicle.ground_effect(*surface_below(self, self.pads))
        self.vehicle.actuate(self.steps, h)
        nu, p, q = self.nu, self.position, self.quaternion
        if self.vehicle.inner is None:
            a1, b1, c1 = self._rate(t, nu, p, q)
            a2, b2, c2 = self._rate(t + h / 2, nu + h / 2 * a1, p + h / 2 * b1, q + h / 2 * c1)
            a3, b3, c3 = self._rate(t + h / 2, nu + h / 2 * a2, p + h / 2 * b2, q + h / 2 * c2)
            a4, b4, c4 = self._rate(t + h, nu + h * a3, p + h * b3, q + h * c3)
        else:
            v = self.vehicle
            x, rates, out = v.inner, [], []
            for part in (0.0, h / 2, h / 2, h):
                y = (nu, p, q) if not out else tuple(s + part * d for s, d in zip((nu, p, q), out[-1]))
                v.inner = x if not out else x + part * rates[-1]
                out.append(self._rate(t + part, *y))
                rates.append(v.inner_rate(y[0], out[-1][0]))
            (a1, b1, c1), (a2, b2, c2), (a3, b3, c3), (a4, b4, c4) = out
            v.inner = v.settle(x + h / 6 * (rates[0] + 2 * rates[1] + 2 * rates[2] + rates[3]))
        self.nu_dot = a1
        self.nu = nu + h / 6 * (a1 + 2 * a2 + 2 * a3 + a4)
        self.position = p + h / 6 * (b1 + 2 * b2 + 2 * b3 + b4)
        q = q + h / 6 * (c1 + 2 * c2 + 2 * c3 + c4)
        self.quaternion = q / np.sqrt(q @ q)
        self._limit_position()
        self.steps += 1
        if self.contact is not None:
            self.contact.apply(self, np.concatenate([nu, x[self.vehicle.joints:]]) if self.vehicle.joints else nu)
        if not np.all(np.isfinite(self.nu)):
            raise FloatingPointError(f'the simulation of {self.vehicle.name} diverged at t = {t:.2f} s')
        if self.vehicle.on_surface and self.R[2, 2] < OVER:
            self.capsized = self.t
            self.deck.reset()

    def _drift_away(self, h):
        """A boat that has capsized, or an aircraft that has come down."""
        self.vehicle.set_command(np.zeros(self.vehicle.command.size))
        self.vehicle.actuate(self.steps, h)
        if self.ocean.neighbors is not None:
            self.ocean.neighbors.update(self)
        roll, pitch, yaw = self.euler
        v, before, more = self.velocity_ned, self.nu, exp(-h)
        level, land, turned = self._floor(), False, copysign(pi, roll)
        if self.vehicle.airborne:
            land, turned = self.ocean.depth_at(self.position[0], self.position[1]) <= level, 0.0
        v += (1.0 - exp(-h / (0.3 if land else 2.0))) * ((0.0 if land else self.ocean.current.velocity(0.0)) - v)
        v[2] = (level - self.position[2]) / 0.3
        self.position = self.position + h * v
        self.quaternion = quaternion_from_euler(turned + more * (roll - turned), more * pitch, yaw)
        self.nu = np.array([*(self.R.T @ v), turned - roll, 0.0, 0.0])
        self.nu_dot = (self.nu - before) / h
        self.steps += 1

    def _floor(self):
        """Down coordinate of the water, or of the ground for an aircraft over land."""
        north, east, down = self.position
        ground = float(self.ocean.depth_at(north, east)) if self.vehicle.airborne else np.inf
        return min(ground, -float(self.ocean.elevation(north, east, self.t))) if down > -30.0 else ground

    def _limit_position(self):
        """Keep the vehicle between the seabed and the surface."""
        if self.vehicle.on_surface:
            return
        if self.vehicle.airborne:
            if self.vehicle.kind == 'drone':  # it can stand on the ground, but not on the water, and not on its side
                feet = self.position[2] + float((self.vehicle.feet @ self.R[2]).max())
                water = 0.0 if feet < -30.0 else -float(self.ocean.elevation(self.position[0], self.position[1], self.t))
                lies = self.contact is not None and self.contact.log and self.t - self.contact.log[-1]['end'] < 0.1 and self.R[2, 2] < OVER
                if lies or feet > water + 0.05 and self.ocean.depth_at(self.position[0], self.position[1]) > water:
                    self.capsized = self.t
            elif self.position[2] > self._floor() - 0.5 * self.vehicle.size[2]:
                self.capsized = self.t
            return
        top = -self.ocean.elevation(self.position[0], self.position[1], self.t) + 0.5 * self.vehicle.size[2]
        if self.ocean.ice is not None:
            top += self.ocean.ice.bottom(self.position[0], self.position[1])
        bottom = self.ocean.depth_at(self.position[0], self.position[1]) - (0.5 * self.vehicle.size[2] if self.contact is None else 0.0)
        for limit, sign in ((top, -1.0), (bottom, 1.0)):
            if sign * (self.position[2] - limit) > 0:
                self.position[2] = limit
                v = self.velocity_ned
                if sign * v[2] > 0:
                    v[2] = 0.0
                    self.nu[:3] = self.R.T @ v


def course(simulator):
    """Course over ground in rad."""
    v = simulator.velocity_ned
    return atan2(v[1], v[0])


__all__ = ['Simulator', 'course']
