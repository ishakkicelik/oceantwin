"""A deck on a boat from which a drone takes off and on which it lands.

    vehicles:
      - name: boat
        model: survey_usv
        pad: {at: [-3.0, 0, -1.9], size: [2.2, 2.2]}
      - name: drone
        model: x500
        deck: boat                  # it begins on the deck

The deck is a flat plate that is fixed to the boat. The feet of a drone touch it with friction, and boat and drone push each other. A drone
on the deck slides when the deck leans too much, and it can fall off. The deck has no weight and no wind load of its own, and
the air that flows around the boat does not change behind its house.
"""
from math import hypot

import numpy as np

from .entries import arguments, number
from .frames import cross


class Pad:
    def __init__(self, cfg, sim, at: tuple, size: tuple = (2.0, 2.0), posts: float = 0.0):
        """at: middle of the deck in body axes of the boat in m, down is positive. size: length and width in m. posts: length of the four posts
        under it in m, only for the picture."""
        self.posts = posts
        self.sim, self.at, self.size = sim, np.array([number(x, 'at', 'the pad') for x in at]), np.array([number(x, 'size', 'the pad') for x in size])
        if self.at.shape != (3,) or self.size.shape != (2,) or self.size.min() <= 0.0:
            raise ValueError('the pad needs at with three numbers and size with two numbers above zero')
        if not sim.vehicle.on_surface:
            raise ValueError(f'{sim.vehicle.name}: a pad is for boats and ships')

    @classmethod
    def from_config(cls, cfg, sim):
        return cls(cfg, sim, **arguments(cls, cfg, f'the pad of {sim.vehicle.name}', hidden=('cfg', 'sim')))

    def state(self, position=None, R=None, nu=None):
        """Place, velocity in NED and rotation matrix of the deck, for the true or another state of the boat."""
        s = self.sim
        position, R, nu = (s.position, s.R, s.nu) if position is None else (position, R, nu)
        return position + R @ self.at, R @ (nu[:3] + cross(nu[3:], self.at)), R

    def below(self, points):
        """Height of points above the plate in m, and whether they are over it."""
        place, _, R = self.state()
        q = (points - place) @ R
        return -q[:, 2], (np.abs(q[:, :2]) <= 0.5 * self.size).all(1)

    def meet(self, drone):
        """The gap between the feet of a drone and the plate, and the points where they touch, for contact.py. The normals point up."""
        place, _, R = self.state()
        feet = drone.position + drone.vehicle.feet @ drone.R.T
        q = (feet - place) @ R
        out, gap = [], np.inf
        for p, (x, y, z) in zip(feet, q):
            side = hypot(max(abs(x) - 0.5 * self.size[0], 0.0), max(abs(y) - 0.5 * self.size[1], 0.0))
            if side > 0.0 or z > 0.12:  # beside the plate, or under it
                gap = min(gap, hypot(side, max(-z, 0.0)) if z <= 0.12 else np.inf)
            elif z > 0.0:
                out.append((p, -R[:, 2], z, (0, 0)))
            else:
                gap = min(gap, -z)
        return 0.0 if out else gap, out


def surface_below(sim, pads=()):
    """Height of the rotors of a drone above what is below them, the speed over it, and the share of the rotors over it."""
    p = sim.position + sim.R @ [0.0, 0.0, sim.vehicle.plane]
    ground = float(sim.ocean.depth_at(p[0], p[1]))
    water = -float(sim.ocean.elevation(p[0], p[1], sim.t)) if p[2] > -30.0 else 0.0
    v = sim.velocity_ned
    best = min(ground, water) - p[2], hypot(v[0], v[1]), 1.0
    for pad in pads:
        d = pad.sim.position - p
        if d @ d > (pad.sim.contact.hull.reach if pad.sim.contact is not None else pad.sim.vehicle.size[0]) ** 2 + 100.0:
            continue
        height, over = pad.below(sim.position + sim.vehicle.places @ sim.R.T)
        if over.any() and 0.0 < height.mean() < best[0]:
            w = v - pad.state()[1]
            best = float(height.mean()), hypot(w[0], w[1]), float(over.mean())
    return best
