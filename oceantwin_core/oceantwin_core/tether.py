"""The cable between an ROV and a boat, a quay or a point on the seabed.

The cable is a chain of points with the mass of the cable and its added mass, the usual lumped-mass model (Walton and Polachek 1960, Hall and
Goupee 2015; for a BlueROV2 von Benzon et al. 2022). On every part act

weight      minus buoyancy. The cable of the BlueROV2 is neutral in fresh water and rises slightly in the sea
drag        of a cylinder, separately across and along the cable, with the current at the depth of the part
tension     A part can be pulled, but not pushed. It gets longer by tension / stiffness
seabed      The cable lies on the ground and does not slide there

A cable is so stiff that its tension cannot be integrated with normal time steps. Here all tensions of a step follow together from one
system of equations, so that every part has the right length at the end of the step. The ROV and the boat are part of this system with
their mass, so a cable that becomes tight stops the ROV and does not make the calculation unstable. This is the method of constraints with
compliance (Servin, Lacoursiere and Melin 2006, Macklin et al. 2016).

The entry of an ROV or AUV in the scenario file:

    tether: {to: [0, 0, 0], length: 60}                 to a fixed place, or
    tether: {to: boat, at: [-0.9, 0, 0], length: 60}    to a point of another vehicle

Not included: bending and twisting, the swinging of the cable by its own vortices (it raises the drag of a tight cable), the water motion
of the waves, and a winch. The cable does not get caught at structures.
"""
import numpy as np

from .frames import cross
from .hydrodynamics import skew

DEFAULTS = {
    'to': None,             # north, east, down of a fixed place, or the name of another vehicle
    'at': [0.0, 0.0, 0.0],  # place on that vehicle, forward, starboard, down in m
    'from': [0.0, 0.0, 0.0],  # place on the ROV, same axes
    'length': 50.0,         # m
    'diameter': 0.0076,     # m, Fathom ROV Tether, data sheet of Blue Robotics
    'mass': 0.043,          # kg/m, same source
    'stiffness': 2.9e6,     # N, modulus of von Benzon et al. (2022) times the area of the cable. Very stiff
    'strength': 1520.0,     # N, 155 kgf, data sheet. A larger tension breaks the cable
    'drag': 1.2,            # across the cable, von Benzon et al. (2022)
    'friction': 0.01,       # along the cable, same source
    'parts': 20}


class Tether:
    """positions: (n + 1, 3) in north, east, down. Point 0 is the far end, the last one is at the ROV. tension: (n,) in N."""

    def __init__(self, cfg, rho=1025.0, g=9.81):
        unknown = set(cfg) - set(DEFAULTS)
        if unknown or cfg.get('to') is None:
            raise ValueError(f'a tether needs the entry to, and can have {sorted(DEFAULTS)}, not {sorted(unknown)}')
        c = self.cfg = {**DEFAULTS, **cfg}
        self.length, self.parts, self.rho, self.g = float(c['length']), int(c['parts']), rho, g
        if self.length <= 0.0 or self.parts < 2:
            raise ValueError('a tether needs a length above zero and at least 2 parts')
        self.l0 = self.length / self.parts
        section = 0.25 * np.pi * c['diameter'] ** 2
        self.heavy, self.light = c['mass'] * g * self.l0, rho * section * g * self.l0  # N, weight of one part and of the water in its place
        self.mass, self.added = c['mass'] * self.l0, rho * section * self.l0  # added mass across the cable, that of a cylinder
        self.across, self.along = 0.5 * rho * c['drag'] * c['diameter'], 0.5 * rho * np.pi * c['friction'] * c['diameter']
        self.positions = self.velocity = self.own = self.other = None
        self.tension, self.broken = np.zeros(self.parts), None

    def lay(self, a, b, sag=np.array([0.0, 0.0, 1.0])):
        """First shape between the ends a and b: a bow of the right length, in the direction sag."""
        a, b = np.asarray(a, float), np.asarray(b, float)
        s, span = np.linspace(0.0, 1.0, self.parts + 1)[:, None], np.linalg.norm(b - a)
        if span > self.length * (1.0 + 1e-9):
            raise ValueError(f'the tether of {self.length:g} m is shorter than the way of {span:.1f} m between its ends')
        low, high = 0.0, self.length
        fine = np.linspace(0.0, 1.0, 400)[:, None]
        for _ in range(40):
            h = 0.5 * (low + high)
            p = a + (b - a) * fine + 4.0 * h * fine * (1.0 - fine) * sag
            low, high = (h, high) if np.linalg.norm(np.diff(p, axis=0), axis=1).sum() < self.length else (low, h)
        way = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))])
        t = np.interp(s[:, 0] * way[-1], way, fine[:, 0])[:, None]
        self.positions = a + (b - a) * t + 4.0 * h * t * (1.0 - t) * sag
        self.velocity = np.zeros_like(self.positions)

    def step(self, dt, a, va, b, vb, inverse=(0.0, 0.0), current=None, ground=None):
        """One step. a, b: places of the ends at the beginning of the step, va, vb: their velocities.

        inverse: 1/mass of the two bodies at the ends, or (3, 3) matrices. current: function of the depths. ground: function of north and
        east for the depth of the seabed. Returns the forces in N on the bodies at a and b.
        """
        x, v, n = self.positions, self.velocity, self.parts
        x[0], x[-1], v[0], v[-1] = a, b, va, vb
        r = np.diff(x, axis=0)
        long = np.maximum(np.linalg.norm(r, axis=1), 1e-9)
        e = r / long[:, None]
        # Mass and drag of the parts, half to each end. Both are different along and across the cable.
        deep = 0.5 * (x[1:, 2] + x[:-1, 2])
        wet = np.clip(0.5 + 10.0 * deep, 0.0, 1.0)  # above the still water the cable hangs in the air
        water = current(deep) if current is not None else np.zeros((n, 3))
        rel = water - 0.5 * (v[1:] + v[:-1])
        along = np.sum(rel * e, 1)
        side = rel - along[:, None] * e
        c_side, c_along = wet * self.across * self.l0 * np.linalg.norm(side, axis=1), wet * self.along * self.l0 * np.abs(along)
        P = e[:, :, None] * e[:, None, :]
        eye = np.eye(3)
        M = self.mass * eye + (wet * self.added)[:, None, None] * (eye - P)
        C = c_side[:, None, None] * (eye - P) + c_along[:, None, None] * P
        load = np.einsum('ijk,ik->ij', C, water)
        load[:, 2] += self.heavy - wet * self.light
        half = lambda q: np.concatenate([0.5 * q[:1], 0.5 * (q[1:] + q[:-1]), 0.5 * q[-1:]])
        Mn, Cn, Fn = half(M), half(C), half(load)
        # The drag at the end of the step (implicit), so that light cables stay stable
        W = np.zeros((n + 1, 3, 3))
        W[1:-1] = np.linalg.inv(Mn[1:-1] + dt * Cn[1:-1])
        free = v.copy()
        free[1:-1] = np.einsum('ijk,ik->ij', W[1:-1], np.einsum('ijk,ik->ij', Mn[1:-1], v[1:-1]) + dt * Fn[1:-1])
        on = np.zeros(n + 1, bool)
        if ground is not None:
            on[1:-1] = x[1:-1, 2] + dt * free[1:-1, 2] >= ground(x[1:-1, 0], x[1:-1, 1]) - 1e-6
            W[on], free[on] = 0.0, 0.0
            x[on, 2] = np.minimum(x[on, 2], ground(x[on, 0], x[on, 1]))
        for i, w in ((0, inverse[0]), (-1, inverse[1])):
            W[i] = w if np.ndim(w) == 2 else w * eye
        # Tensions T >= 0 with: length after the step = l0 (1 + T / stiffness)
        We0, We1 = np.einsum('ijk,ik->ij', W[:-1], e), np.einsum('ijk,ik->ij', W[1:], e)
        A = np.zeros((n, n))
        i = np.arange(n)
        A[i, i] = dt * dt * np.sum(e * (We0 + We1), 1) + self.l0 / self.cfg['stiffness']
        off = -dt * dt * np.sum(e[1:] * We1[:-1], 1)
        A[i[1:], i[:-1]] = A[i[:-1], i[1:]] = off
        gap = np.linalg.norm(np.diff(x + dt * free, axis=0), axis=1) - self.l0
        T, tight = np.zeros(n), np.ones(n, bool)
        for _ in range(12):
            T[:] = 0.0
            if tight.any():
                T[tight] = np.linalg.solve(A[np.ix_(tight, tight)], gap[tight])
            wrong = np.where(tight, T < 0.0, gap - A @ T > 1e-12)
            if not wrong.any():
                break
            tight ^= wrong
        T = np.maximum(T, 0.0)
        pull = T[:, None] * e
        force = np.zeros((n + 1, 3))
        force[:-1] += pull
        force[1:] -= pull
        new = free + dt * np.einsum('ijk,ik->ij', W, force)
        new[on] = 0.0
        x[1:-1] += dt * new[1:-1]
        v[1:-1] = new[1:-1]
        self.tension = T
        ends = force[[0, -1]] + Fn[[0, -1]] - np.einsum('ijk,ik->ij', Cn[[0, -1]], v[[0, -1]])
        return ends[0], ends[1]

    # In a scenario

    def join(self, own, other=None):
        """own: Simulator of the ROV. other: Simulator of the vehicle at the far end, None for a fixed place."""
        self.own, self.other = own, other
        a, b = self._end(other, self.cfg['at'])[0] if other else np.asarray(self.cfg['to'], float), self._end(own, self.cfg['from'])[0]
        flow = own.ocean.current.velocity(0.5 * (a[2] + b[2]))
        speed = np.linalg.norm(flow[:2])
        self.lay(a, b, np.array([*flow[:2], 0.0]) / speed if speed > 0.02 else np.array([0.0, 0.0, 1.0]))
        self.tension[:], self.broken = 0.0, None

    @staticmethod
    def _end(sim, r):
        """Place and velocity of a point of a vehicle, and how it answers to a force there (3 x 3, in 1/kg)."""
        r, R = np.asarray(r, float), sim.R
        J = np.hstack([np.eye(3), -skew(r)])
        free = hasattr(sim, 'pulls') and sim.capsized is None
        return sim.position + R @ r, R @ (sim.nu[:3] + cross(sim.nu[3:], r)), R @ J @ sim.vehicle.Minv @ J.T @ R.T if free else 0.0

    def _ground(self, north, east):
        sea = self.own.ocean
        if sea.world is not None and sea.world.terrain is not None:
            return -sea.world.terrain(north, east)
        return np.full(np.shape(north), np.inf if sea.seabed_depth is None else sea.seabed_depth)

    def _current(self, depth):
        z = np.linspace(depth.min(), depth.max(), 5)
        v = np.array([self.own.ocean.current.velocity(k) for k in z])
        return v[:1].repeat(depth.size, 0) if z[-1] - z[0] < 1e-6 else np.column_stack([np.interp(depth, z, q) for q in v.T])

    def update(self):
        """One time step. The forces go into the entry pulls of both vehicles and act during their next step."""
        own, other, c = self.own, self.other, self.cfg
        if self.broken is not None:
            return
        a, va, wa = self._end(other, c['at']) if other else (np.asarray(c['to'], float), np.zeros(3), 0.0)
        b, vb, wb = self._end(own, c['from'])
        ends = self.step(own.dt, a, va, b, vb, (wa, wb), self._current, self._ground)
        if self.tension.max() > c['strength']:
            self.broken = own.t
            self.tension[:] = 0.0
            ends = np.zeros((2, 3))
        for sim, r, force in ((other, c['at'], ends[0]), (own, c['from'], ends[1])):
            if sim is not None and hasattr(sim, 'pulls'):
                f = sim.R.T @ force
                sim.pulls[id(self)] = np.concatenate([f, cross(np.asarray(r, float), f)])
