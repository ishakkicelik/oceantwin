"""Water on deck.

When a wave rises above the edge of a deck, water runs over it, flows to and fro with the motion of the ship and leaves over
the edges and through the freeing ports. Its weight and its push act on the ship.

On deck       The shallow water equations in the axes of the ship, on a grid that follows the outline of the deck. This is the
              method of Dillingham (1981) and of Dillingham and Falzarano (1986) for water on deck. They solve the equations
              with the method of Glimm, here it is a finite volume scheme with the flux of Harten, Lax and van Leer and the
              hydrostatic reconstruction of Audusse et al. (2004). It keeps the mass exactly, and water at rest stays at rest.
Over the edge The speed at each height of an opening follows from the law of Bernoulli, u = sqrt(2 g dh + v^2), with the
              difference dh of the water levels and the speed v of the sea toward the deck. The flow is 0.6 times its integral
              over the height, as in the calculation of the flooding of ships (Dankowski and Krueger 2015, report D4.1 of FLARE 2020).
Forces        Everything that the water gains or loses, it takes from the ship. The vertical part is the weight of the water in
              the accelerated ship. The horizontal part is the change of its momentum. A flooded deck can carry more water than
              the boat weighs, so the water takes part in the acceleration of the boat within the same step.

The sea outside is the sum of all waves at the edge of the deck. Not included: the water that piles up at the side of the hull,
the bow wave of the ship itself, water that falls onto the deck from above, and friction on the deck. The equations hold for
water that is shallow compared with the width of the deck.

Water that can run from side to side makes a ship less stable. Its share of the metacentric height is i / V, with the second
moment of area i of the water surface and the displacement V. The wide open deck of a supply vessel can lose all its stability
in this way. Together with the righting arm of the hull at large angles (stability.py) this can turn a ship over.
"""

import numpy as np

from .frames import cross

DISCHARGE = 0.6   # openings and edges, usual value for the flooding of ships
DRY = 1e-4        # m
RESERVE = 0.8     # largest Courant number


def through(outside, inside, speed, top, g, below=0.0):
    """Flow per meter of an opening in m^2/s, positive onto the deck.

    outside, inside: water levels above the deck in m. speed: speeds of the sea toward the deck and of the water on deck
    toward the edge. The opening reaches from the height below to top.
    """
    a, b = np.maximum(outside - below, 0.0), np.maximum(inside - below, 0.0)
    v = np.maximum(np.where(a > b, *speed), 0.0)
    high, low, top = np.maximum(a, b), np.minimum(a, b), np.maximum(top - below, 0.0)
    dh = high - low
    full = np.sqrt(2.0 * g * dh + v * v) * np.minimum(low, top)
    end = np.maximum(high - np.maximum(top, low), 0.0)
    part = ((2.0 * g * dh + v * v) ** 1.5 - (2.0 * g * end + v * v) ** 1.5) / (3.0 * g)
    return np.where(a > b, 1.0, -1.0) * DISCHARGE * (full + np.maximum(part, 0.0))


class Well:
    """A part of the deck with its own water.

    stations   rows of x, half width and height of the deck above the design waterline in m, from the stern to the bow
    bulwark    height of the wall along the sides in m
    ports      area of the freeing ports in m^2 for each side, their height is port_height
    stern, bow height of the wall at the two ends in m, a large number for the front of a deckhouse
    house      from, to, half width of a part in the middle that stays dry
    """

    keys = {'stations': None, 'bulwark': 0.0, 'ports': 0.0, 'port_height': 0.3, 'stern': 0.0, 'bow': 0.0, 'house': None, 'cells': None}

    def __init__(self, cfg):
        unknown = set(cfg) - set(self.keys)
        if unknown or 'stations' not in cfg:
            raise ValueError(f'a deck needs stations and can have {sorted(self.keys)}, not {sorted(unknown)}')
        c = {**self.keys, **cfg}
        s = np.asarray(c['stations'], float)
        length, widest = s[-1, 0] - s[0, 0], 2.0 * s[:, 1].max()
        nx, ny = c['cells'] or (int(np.clip(round(4.0 * length / widest), 10, 30)), 8)
        xe = np.linspace(s[0, 0], s[-1, 0], nx + 1)
        self.dx = xe[1] - xe[0]
        half = np.maximum(np.interp(xe, s[:, 0], s[:, 1]), 0.02)
        inner = c['house'][2] if c['house'] else None
        if inner:
            side = max(1, round((s[:, 1].max() - inner) / (widest / ny)))
            mid = max(2, ny - 2 * side)
            inner = np.minimum(inner, 0.6 * half)
            lines = np.array([np.concatenate([np.linspace(-b, -i, side + 1), np.linspace(-i, i, mid + 1)[1:-1], np.linspace(i, b, side + 1)])
                              for b, i in zip(half, inner)])
        else:
            lines = np.array([np.linspace(-b, b, ny + 1) for b in half])
        ny = lines.shape[1] - 1
        self.shape = nx, ny
        self.wide = np.diff(lines, axis=1)                             # faces across the ship, (nx + 1, ny)
        self.area = 0.5 * self.dx * (self.wide[1:] + self.wide[:-1])
        self.x = np.repeat(0.5 * (xe[1:] + xe[:-1])[:, None], ny, 1)
        self.y = 0.25 * (lines[1:, 1:] + lines[1:, :-1] + lines[:-1, 1:] + lines[:-1, :-1])
        floor = np.interp(xe, s[:, 0], s[:, 2])
        self.z = np.repeat(0.5 * (floor[1:] + floor[:-1])[:, None], ny, 1)
        self.open = np.ones((nx, ny), bool)
        if inner is not None:
            row = (self.x[:, 0] > c['house'][0]) & (self.x[:, 0] < c['house'][1])
            self.open[np.ix_(row, np.arange(side, side + mid))] = False
        self.dy = self.area / self.dx
        self.corners = np.dstack([np.repeat(xe[:, None], ny + 1, 1), lines, np.repeat(floor[:, None], ny + 1, 1)])  # x, y, height
        # Faces between two wet cells
        self.fx, self.fy = self.open[1:] & self.open[:-1], self.open[:, 1:] & self.open[:, :-1]
        # The four sides of every cell: axis, direction, length, closed or not
        row, column = np.zeros((1, ny), bool), np.zeros((nx, 1), bool)
        self.sides = [(axis, way, wide, ~closed & self.open) for axis, way, wide, closed in (
            (0, -1.0, self.wide[:-1], np.vstack([row, self.fx])), (0, 1.0, self.wide[1:], np.vstack([self.fx, row])),
            (1, -1.0, self.dx, np.hstack([column, self.fy])), (1, 1.0, self.dx, np.hstack([self.fy, column])))]
        # Edges to the sea: cell, place, direction to the outside, length, height of the wall, share of the ports
        middle = 0.5 * (half[1:] + half[:-1])
        rows = []
        for j, way in ((0, -1.0), (ny - 1, 1.0)):
            rows += [(i, j, self.x[i, 0], way * middle[i], 0.0, way, self.dx, c['bulwark'], c['ports'] / length / c['port_height'])
                     for i in range(nx)]
        for i, x, way, wall in ((0, xe[0], -1.0, c['stern']), (nx - 1, xe[-1], 1.0, c['bow'])):
            rows += [(i, j, x, self.y[i, j], way, 0.0, self.wide[0 if i == 0 else -1, j], wall, 0.0) for j in range(ny)]
        e = np.array(rows)
        e = e[(e[:, 7] < 50.0) & self.open[e[:, 0].astype(int), e[:, 1].astype(int)]]
        self.ei, self.ej = e[:, 0].astype(int), e[:, 1].astype(int)
        self.side = np.where(e[:, 4] < 0.0, 0, np.where(e[:, 4] > 0.0, 1, np.where(e[:, 5] < 0.0, 2, 3)))
        self.edge, self.out, self.long, self.wall, self.port = e[:, 2:4], e[:, 4:6], e[:, 6], e[:, 7], e[:, 8]
        self.edge_z = self.z[self.ei, self.ej]
        self.port_top = np.minimum(c['port_height'], np.maximum(self.wall, 1e-6))
        self.middle = np.array([self.x[self.open].mean(), self.y[self.open].mean(), -self.z[self.open].mean()])
        self.reset()

    def reset(self):
        self.h = np.zeros(self.shape)
        self.q = np.zeros((2, *self.shape))   # depth times velocity relative to the deck
        self.wet = False

    @property
    def volume(self):
        return float(np.sum(self.h * self.area))

    def step(self, dt, level, sea, force, turn=0.0):
        """Advance the water by dt.

        level   height of the sea above the deck at the edges in m
        sea     velocity of the sea relative to the edges in body axes, (edges, 2)
        force   acceleration of free water relative to the deck: arrays x, y, z (down) for the cells
        turn    yaw rate in rad/s
        Returns the horizontal force on the deck of every cell over the density, averaged over dt.
        """
        fx, fy, g = force
        g = np.maximum(g, 0.05 * 9.81)
        push, left, self.held = np.zeros((2, *self.shape)), dt, np.zeros(self.shape)
        for _ in range(40):
            depth = np.maximum(self.h, DRY)
            u, v = self.q / depth
            c = np.sqrt(g * self.h)
            fastest = max(np.max((np.abs(u) + c) / self.dx), np.max((np.abs(v) + c) / self.dy), 1e-6)
            h = min(left, RESERVE * 0.5 / fastest)
            self.held += h / dt * self.h
            push += h * self._part(h, u, v, level, sea, fx, fy, g, turn)
            left -= h
            if left < 1e-9:
                break
        return push / dt

    def _part(self, dt, u, v, level, sea, fx, fy, g, turn):
        h, area = self.h, self.area
        dh, dq = np.zeros(self.shape), np.zeros((2, *self.shape))
        # The slope of the deck and the horizontal acceleration act like a bed that is not level.
        for axis, face, wide, own, along in ((0, self.fx, self.wide[1:-1], u, v), (1, self.fy, self.dx, v, u)):
            a, b = (slice(None, -1), slice(None)), (slice(1, None), slice(None))
            if axis:
                a, b = a[::-1], b[::-1]
            gm = 0.5 * (g[a] + g[b])
            rise = self.z[b] - self.z[a] - 0.5 * ((fx[a] + fx[b]) * (self.x[b] - self.x[a]) + (fy[a] + fy[b]) * (self.y[b] - self.y[a])) / gm
            hl, hr = np.maximum(h[a] - np.maximum(rise, 0.0), 0.0) * face, np.maximum(h[b] - np.maximum(-rise, 0.0), 0.0) * face
            f0, f1, f2 = hll(hl, own[a], along[a], hr, own[b], along[b], gm)
            left, right = f1 + 0.5 * gm * (h[a] ** 2 - hl ** 2) * face, f1 + 0.5 * gm * (h[b] ** 2 - hr ** 2) * face
            dh[a] -= f0 * wide
            dh[b] += f0 * wide
            dq[axis][a] -= left * wide
            dq[axis][b] += right * wide
            dq[1 - axis][a] -= f2 * wide
            dq[1 - axis][b] += f2 * wide
        # A wall pushes back with the pressure of the water and of its velocity. Above the wall, or at an open edge, there is
        # only the pressure, and nothing on the ship that gives it.
        ei, ej = self.ei, self.ej
        solid, foreign, still = np.ones((4, *self.shape)), np.zeros_like(dq), 0.5 * g * h * h
        inside, ge, cell = h[ei, ej], g[ei, ej], area[ei, ej]
        solid[self.side, ei, ej] = np.clip(self.wall / np.maximum(inside, DRY), 0.0, 1.0)
        for (axis, way, wide, closed), part in zip(self.sides, solid):
            own = way * (v if axis else u)
            other = -way * (1.0 - part) * still * wide * closed
            foreign[axis] += other
            dq[axis] += other - way * part * hll(h, own, own, h, -own, own, g)[1] * wide * closed
        # The outline gets narrower toward the bow. The slanted sides push along the ship.
        dq[0] += still * (self.wide[1:] - self.wide[:-1]) * self.open
        # Exchange with the sea
        toward = -np.sum(sea * self.out, 1)
        mine = np.column_stack([u[ei, ej], v[ei, ej]])
        speed = toward, np.sum(mine * self.out, 1)
        flow = through(level, inside, speed, np.inf, ge, self.wall)
        if self.port.any():
            flow = flow + self.port * through(level, inside, (0.0, 0.0), self.port_top, ge)
        flow = np.clip(flow * self.long, -0.45 * inside * cell / dt, np.maximum(level - inside, 0.0) * cell / dt)
        # Water that comes in has the velocity of the sea along the edge, and across it at least the speed that brings it in.
        inward = np.maximum(toward, flow / self.long / (DISCHARGE * np.maximum(level - self.wall, 0.05)))
        come = sea - self.out * (inward - toward)[:, None]
        exchange = np.zeros_like(dq)
        np.add.at(dh, (ei, ej), flow)
        for k in (0, 1):
            np.add.at(exchange[k], (ei, ej), flow * np.where(flow > 0.0, come[:, k], mine[:, k]))
        spin = 2.0 * turn * np.stack([self.q[1], -self.q[0]]) * area
        old, pull = self.q, np.stack([fx, fy]) * h * area
        self.h = np.maximum(h + dt * dh / area, 0.0) * self.open
        self.q = np.where(self.h < DRY, 0.0, (old + dt * (dq + exchange + spin) / area) * self.open)
        # The deck takes everything that changes the momentum of the water, without what gravity and the sea give.
        return pull + foreign + exchange + spin - (self.q - old) * area / dt


def hll(hl, ul, vl, hr, ur, vr, g):
    """Flux of mass and of momentum across and along a face (Harten, Lax and van Leer) for two states of the water."""
    cl, cr = np.sqrt(g * hl), np.sqrt(g * hr)
    dry_l, dry_r = hl <= 0.0, hr <= 0.0
    sl = np.minimum(np.where(dry_l, ur - 2.0 * cr, np.minimum(ul - cl, ur - cr)), 0.0)
    sr = np.maximum(np.where(dry_r, ul + 2.0 * cl, np.maximum(ul + cl, ur + cr)), 0.0)
    span = np.maximum(sr - sl, 1e-9)
    ml, mr = hl * ul, hr * ur
    f0 = (sr * ml - sl * mr + sl * sr * (hr - hl)) / span
    f1 = (sr * (ml * ul + 0.5 * g * hl * hl) - sl * (mr * ur + 0.5 * g * hr * hr) + sl * sr * (mr - ml)) / span
    return f0, f1, np.where(f0 > 0.0, f0 * vl, f0 * vr)


class Deck:
    """All wells of a ship. apply() is called once in every step of the simulation."""

    def __init__(self, vehicle):
        cfg = vehicle.cfg.get('deck') or []
        self.wells = [Well(c) for c in (cfg if isinstance(cfg, list) else [cfg])]
        self.rho, self.g = vehicle.rho, vehicle.g
        self.linear = getattr(vehicle, 'righting', None) is None
        self.reset()

    def reset(self):
        for w in self.wells:
            w.reset()
        self.force, self.wait, self.most = np.zeros(6), 0, 0.0
        self.inertia = None  # of the water that goes up and down with the deck, 6 x 6

    @property
    def mass(self):
        """Water on deck in kg."""
        return self.rho * sum(w.volume for w in self.wells)

    def apply(self, sim):
        """Force and moment of the water on deck on the ship for the next step, for the acceleration of the last one."""
        self.force, self.inertia = np.zeros(6), None
        for w in self.wells:
            w.wet = bool(w.h.max() > DRY)
        wet = any(w.wet for w in self.wells)
        self.wait -= 1
        if not wet and self.wait > 0:
            return self.force
        self.wait = max(1, round(0.06 / sim.dt))
        R, p, nu, t, ocean = sim.R, sim.position, sim.nu, sim.t, sim.ocean
        for w in self.wells:
            place = np.column_stack([w.edge, -w.edge_z])
            q = p + place @ R.T
            level = q[:, 2] + ocean.elevation(q[:, 0], q[:, 1], t, exact=True)
            if not w.wet and not np.any(level > np.where(w.port > 0.0, 0.0, w.wall)):
                continue
            at = p + R @ w.middle
            water = R.T @ ocean.flow(np.array([at[0], at[1], 0.0]), t)[0]
            sea = water[:2] - nu[:2] - nu[5] * np.column_stack([-w.edge[:, 1], w.edge[:, 0]])
            # Acceleration of free water relative to the deck
            r = np.stack([w.x, w.y, -w.z])
            f = R[2] * self.g - sim.nu_dot[:3] - cross(nu[3:], nu[:3])
            om, al = nu[3:], sim.nu_dot[3:]
            spin = np.outer(om, om) - (om @ om) * np.eye(3)
            turn = np.array([[0.0, -al[2], al[1]], [al[2], 0.0, -al[0]], [-al[1], al[0], 0.0]])
            force = f[:, None, None] - np.tensordot(spin + turn, r, 1)
            side = w.step(sim.dt, level, sea, force, nu[5])
            X, Y = self.rho * side
            Z = self.rho * w.h * w.area * np.maximum(force[2], 0.0)
            m = self.rho * w.h * w.area * (force[2] > 0.0)
            x, y, xy = np.sum(m * w.x), np.sum(m * w.y), np.sum(m * w.x * w.y)
            self.inertia = np.zeros((6, 6)) if self.inertia is None else self.inertia
            self.inertia[2:5, 2:5] += [[m.sum(), y, -x], [y, np.sum(m * w.y ** 2), -xy], [-x, -xy, np.sum(m * w.x ** 2)]]
            depth = r[2] - 0.5 * w.h
            self.force[3:5] += [np.sum(w.y * Z - depth * Y), np.sum(depth * X - w.x * Z)]
            if self.linear:
                # The water sinks the ship. The buoyancy that this gives has the same part along the deck as the weight of the
                # water, and the linear models have neither. So this part stays out of the forces, but not of the moments.
                X, Y = (F - self.rho * self.g * R[2, k] * w.held * w.area for k, F in enumerate((X, Y)))
            self.force[[0, 1, 2, 5]] += [X.sum(), Y.sum(), Z.sum(), np.sum(w.x * Y - w.y * X)]
        self.most = max(self.most, self.mass)
        return self.force


__all__ = ['Deck', 'Well', 'through']
