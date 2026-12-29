"""Sea ice: level ice that a ship can break, the channel behind it, and what the ice does to waves and to vehicles below it.

The ice is a sheet that does not move. It lies on a grid of cells, and each cell knows when it was broken. All vehicles of a scenario share
it, so a boat can follow an icebreaker through its channel.

Level ice      G. Lindqvist, A straightforward method for calculation of ice resistance of ships, POAC 1989, 722-735: crushing at the
               stem, bending at the bow, and pushing the broken ice down and along the hull. We checked our code against the 12 calculated
               values of Fan, Yu and Jiang, Adv. Polar Sci. 30(4), 399-405, 2019, see test_ice.py. The factor 27/64 of the bending part
               is that of Hu and Zhou (2015) and Wang et al. (2019).
Old channel    The resistance in a channel of broken ice of the Finnish-Swedish ice class rules, K. Riska et al. 1997, printed as equation
               2 in Karulina, Karulin and Tarovik, POAC 2019, paper 10.
Waves          Between floes they lose amplitude with exp(-k x) over the way x in the ice, k = 1.06e-3 f^2 + 2.3e-2 f^4 with f in Hz. This
               is the fit of Meylan et al. (2014) to measurements between floes of 10 to 25 m, as in the manual of SWAN.
               A whole sheet is stiff for short waves. They end at its edge, within the length sqrt(2) l over which the edge of a floating
               plate bends, l = (D / (rho g))^(1/4), D = E h^3 / (12 (1 - nu^2)). Waves longer than 2 pi l bend the sheet and run through
               it with the same small loss as between floes. In between a part of each wave would be thrown back. The sharp limit
               is assumed. When long waves bend the sheet more than it can bear, the program gives a warning, see `Ice.bending`.
Snow           A third of its thickness counts as ice, as in Fan et al. (2019).

What is our own, and has not been compared with measurements of forces: Lindqvist knows only the way straight ahead. The breaking part acts
here along the waterline, at right angles to it, and only where the hull presses into whole ice. Steeper sides need more force, by the ratio
of the bending part of Lindqvist, but at most `side` times that of the bow. Straight ahead the sum is exactly that of Lindqvist. Where
the hull leans out, the ice breaks `margin` beyond it, so the channel is wider than the ship. These two numbers decide how a ship turns
in ice. They are chosen with the turning circles that Riska prints for two icebreakers in full scale (Encyclopedia of Life Support
Systems, E6-178-45). In ice of 0.7 m the circle of NIVALIS has 7.7 ship lengths and Healy needed 4 to 9. In 0.45 m it is wider, 6.6
against about 5. In thicker ice it is tighter, 8.7 against 11 to 12 in 0.95 m and 10.2 against 13 to 17 in 1.4 m.
The pushing down acts against the motion on the part of the hull that has broken ice below it.

Broken pieces  A fresh channel is full of pieces, and with broken: true the whole area is a field of floes. See floes.py for their forces.

Ships in the ice make no waves here.

Not included: moving ice, ridges, pressure in the ice, ice in the propellers, and forces up and down. A boat without the entry ice in its
file cannot break ice. The edge stops it like a wall.

    ocean:
      ice:
        areas: [[[200, -400], [2200, -400], [2200, 400], [200, 400]]]   # corners: north, east
        thickness: 0.8              # m
        snow: 0.2                   # m
        strength: 500.0e+3          # Pa, in bending
        channels: [{points: [[200, 0], [2200, 0]], width: 40, thickness: 1.0}]   # old channels with broken ice
        floes: {size: 3.0, cover: 0.6}   # the pieces: mean diameter in m, and the part of the water that they cover
        broken: false               # true for a field of floes instead of a whole sheet

The water of a scenario with ice is at its freezing point with a salinity of 32 (assumed), if the ocean has no entry water.
"""
from math import atan, atan2, cos, exp, hypot, pi, radians, sin, sqrt, tan

import numpy as np

from .entries import check, number
from .floes import Floes, HullInFloes, floe_resistance

CREEP = 2e-4  # m/s. Below this speed the ice holds the ship, and the force is as large as the push of the ship
ACROSS = [0, 1, 5]
MOST = 6_000_000  # cells


def lindqvist(thickness, speed, length, beam, draft, stem, entrance, strength=500e3, modulus=2e9, density=900.0, friction=0.1, poisson=0.3,
              rho=1025.0, g=9.81, bending_factor=27.0 / 64.0):
    """Resistance in level ice in N: the part for breaking and the part for pushing the ice down. stem, entrance: angles in deg."""
    h, L, B, T, mu = thickness, length, beam, draft, friction
    if h <= 0.0:
        return 0.0, 0.0
    phi, alpha = radians(stem), radians(entrance)
    psi = atan(tan(phi) / sin(alpha))
    crushing = 0.5 * strength * h * h * (tan(phi) + mu * cos(phi) / cos(psi)) / (1.0 - mu * sin(phi) / cos(psi))
    bending = bending_factor * strength * B * h ** 1.5 / sqrt(modulus / (12.0 * (1.0 - poisson ** 2) * g * rho)) \
        * (tan(psi) + mu * cos(phi) / (cos(psi) * sin(alpha))) * (1.0 + 1.0 / cos(psi))
    down = (rho - density) * g * h * B * (T * (B + T) / (B + 2.0 * T) + mu * (
        0.7 * L - T / tan(phi) - B / (4.0 * tan(alpha)) + T * cos(phi) * cos(psi) * sqrt(1.0 / sin(phi) ** 2 + 1.0 / tan(alpha) ** 2)))
    return (crushing + bending) * (1.0 + 1.4 * speed / sqrt(g * h)), down * (1.0 + 9.4 * speed / sqrt(g * L))


def channel(thickness, speed, length, beam, draft, stem, entrance, parallel, bow_waterplane, middle=None, g=9.81):
    """Resistance in a channel of broken ice in N. thickness: of the ice at the sides of the channel, middle: in its middle, both in m."""
    if thickness <= 0.0:
        return 0.0
    H, M, p, delta, slope = thickness, thickness if middle is None else middle, 0.2, 125.0, radians(22.6)
    passive, rest = tan(radians(45.0 + 23.5)) ** 2, 1.0 - sin(radians(47.0))  # Rankine for an angle of internal friction of 47 deg
    phi, alpha = radians(stem), radians(entrance)
    psi = atan(tan(phi) / sin(alpha))
    bow = 0.5 * (1.0 - p) * delta * g * H * H * passive * (0.5 + M / (2.0 * H)) ** 2 * (beam + 2.0 * H * (cos(slope) - 1.0 / tan(psi))) \
        * (0.15 * cos(phi) + sin(psi) * sin(alpha))
    side = (1.0 - p) * delta * g * H * H * rest * parallel * 0.15
    form = min(max((length * draft / beam ** 2) ** 3, 5.0), 20.0)
    return bow + side + delta * g * form * M * bow_waterplane * speed * speed / (g * length)


def inside(points, north, east):
    """True for every place inside a polygon."""
    p, out = np.asarray(points, float), np.zeros(np.broadcast_shapes(np.shape(north), np.shape(east)), bool)
    for (n1, e1), (n2, e2) in zip(p, np.roll(p, -1, 0)):
        if e1 != e2:
            out ^= ((e1 > east) != (e2 > east)) & (north < n1 + (n2 - n1) * (east - e1) / (e2 - e1))
    return out


class Sheet:
    """The outline of the ice and what it does to waves."""

    def __init__(self, areas, stiff=None):
        """stiff: for a whole sheet the length l in m, see above. None for a field of floes."""
        self.areas, self.stiff = areas, stiff
        self.edges = np.concatenate([np.stack([a, np.roll(a, -1, 0)], 1) for a in areas])

    def covers(self, north, east):
        out = np.zeros(np.shape(north), bool)
        for a in self.areas:
            out = out | inside(a, np.asarray(north), np.asarray(east))
        return out

    def way(self, north, east, cn, ce):
        """How far waves with the directions cn, ce have come through the ice to a place, in m."""
        n, e = np.asarray(north, float)[..., None, None], np.asarray(east, float)[..., None, None]
        a, b = self.edges[:, 0], self.edges[:, 1]
        cn, ce = np.asarray(cn, float)[..., None], np.asarray(ce, float)[..., None]
        # Where the way back from the place, p - t (cn, ce), crosses each edge
        dn, de, wn, we = b[:, 0] - a[:, 0], b[:, 1] - a[:, 1], a[:, 0] - n, a[:, 1] - e
        turn = ce * dn - cn * de
        turn = np.where(np.abs(turn) < 1e-12, 1e-12, turn)
        t, s = (wn * de - we * dn) / turn, (cn * we - ce * wn) / turn
        t = np.where((t > 0.0) & (s >= 0.0) & (s < 1.0), t, 0.0)
        # Every crossing is an edge between water and ice. The sum with changing signs is the length in the ice
        t = np.sort(t, -1)[..., ::-1]
        return np.maximum((t * np.where(np.arange(t.shape[-1]) % 2, -1.0, 1.0)).sum(-1), 0.0)

    @staticmethod
    def damping(omega):
        """Loss of amplitude in 1/m for waves with the frequencies omega in rad/s."""
        f = np.asarray(omega, float) / (2.0 * pi)
        return 1.06e-3 * f ** 2 + 2.3e-2 * f ** 4

    def factor(self, north, east, omega, cn, ce):
        """Amplitude of each wave at a place, divided by that in open water."""
        loss = self.damping(omega)
        if self.stiff is not None:
            loss = np.where(np.asarray(omega) ** 2 * self.stiff > 9.81, 1.0 / (sqrt(2.0) * self.stiff), loss)
        return np.exp(-loss * self.way(north, east, cn, ce))


class Ice:
    """The ice of a scenario. Built from the entry ice of the ocean."""

    KEYS = ('areas', 'thickness', 'snow', 'strength', 'modulus', 'density', 'poisson', 'friction', 'channels', 'cell', 'margin', 'side', 'floes', 'broken')

    def __init__(self, areas, thickness, snow=0.0, strength=500e3, modulus=2e9, density=900.0, poisson=0.3, friction=0.1, channels=(), cell=None,
                 margin=1.2, side=3.0, floes=None, broken=False, rho=1025.0):
        self.areas = [np.asarray(a, float) for a in areas]
        if not self.areas or any(a.ndim != 2 or a.shape[1] != 2 or len(a) < 3 for a in self.areas):
            raise ValueError('areas of the ice is a list of areas, and each area is a list of three or more corners [north, east]')
        if thickness <= 0.0 or snow < 0.0 or strength <= 0.0 or modulus <= 0.0 or not 0.0 < density < rho or friction < 0.0:
            raise ValueError('the ice needs a thickness, a strength and a modulus above zero, and a density below that of the water')
        self.level, self.snow, self.thickness = float(thickness), float(snow), thickness + snow / 3.0
        self.strength, self.modulus, self.density, self.poisson, self.friction = strength, modulus, density, poisson, friction
        self.margin, self.side, self.rho = float(margin), float(side), rho
        corners = np.concatenate(self.areas)
        low, high = corners.min(0), corners.max(0)
        self.cell = c = max(float(cell or 1.0), sqrt(np.prod(high - low) / MOST), float((high - low).max()) / 8000.0)
        self.origin, self.shape = low, tuple(np.maximum(np.ceil((high - low) / c).astype(int), 1))
        n, e = (low[i] + c * (np.arange(self.shape[i]) + 0.5) for i in (0, 1))
        self.covered = np.zeros(self.shape, bool)
        for a in self.areas:
            self.covered |= inside(a, n[:, None], e[None, :])
        self.rubble = np.where(self.covered, np.float32(self.thickness), np.float32(0.0))  # thickness of the ice once it is broken
        self.start = np.where(self.covered & (not broken), np.float32(np.inf), np.float32(-1.0))
        self.brash = np.zeros(self.shape, bool)  # old channels
        self.broken = bool(broken)
        for k in channels:
            check(k, ('points', 'width', 'thickness'), 'a channel of the ice', ('points', 'width'))
            p, half = np.asarray(k['points'], float), 0.5 * float(k['width'])
            for a, b in zip(p[:-1], p[1:]):
                i, j = (self._range(min(a[q], b[q]) - half, max(a[q], b[q]) + half, q) for q in (0, 1))
                dn, de = n[i][:, None] - a[0], e[j][None, :] - a[1]
                d = b - a
                s = np.clip((dn * d[0] + de * d[1]) / max(d @ d, 1e-12), 0.0, 1.0)
                hit = (np.hypot(dn - s * d[0], de - s * d[1]) <= half) & self.covered[i, j]
                self.start[i, j][hit] = -1.0
                self.rubble[i, j][hit] = k.get('thickness', self.thickness)
                self.brash[i, j][hit] = True
        self.time = self.start.copy()  # s at which a cell was broken, inf for whole ice, -1 for water and old channels
        self.plate = modulus * self.level ** 3 / (12.0 * (1.0 - poisson ** 2))  # N m, stiffness against bending
        self.stiff = (self.plate / (rho * 9.81)) ** 0.25  # m, the length l of the text above
        self.sheet = Sheet(self.areas, None if self.broken else self.stiff)
        self.floes = Floes.from_config(self, floes or {})

    @classmethod
    def from_config(cls, entry, rho=1025.0):
        check(entry, cls.KEYS, 'the ice', ('areas', 'thickness'))
        return cls(**{k: v if k in ('areas', 'channels', 'floes', 'broken') or v is None else number(v, k, 'the ice') for k, v in entry.items()}, rho=rho)

    def bending(self, amplitude, omega):
        """Stress in Pa at the surface of the whole sheet when these waves run through it, as twice its standard deviation.

        A plate that follows a wave with the amplitude a has the curvature k^2 a and the stress E h k^2 a / (2 (1 - nu^2)). Under the plate a
        wave is longer than in open water: (D k^4 + rho g) k = rho omega^2 in deep water, without the inertia of the ice."""
        a, w = (np.atleast_1d(np.asarray(x, float)) for x in (amplitude, omega))
        a, w = (x[w * w * self.stiff <= 9.81] for x in (a, w))
        low, high = np.zeros(w.size), w * w / 9.81
        for _ in range(60):
            k = 0.5 * (low + high)
            above = (self.plate * k ** 4 + self.rho * 9.81) * k > self.rho * w * w
            low, high = np.where(above, low, k), np.where(above, k, high)
        stress = self.modulus * self.level * high ** 2 * a / (2.0 * (1.0 - self.poisson ** 2))
        return 2.0 * sqrt(float(np.sum(stress ** 2)) / 2.0)

    def reset(self):
        self.time[:] = self.start
        self.floes.reset()

    def drawing(self):
        """The cells row by row for the viewer, as numbers and how often each one follows: 0 water, 1 an old channel, 65535 whole ice,
        and in between 2 + the tenths of a second at which the ice broke."""
        t = self.time
        code = np.where(np.isinf(t), 65535, np.where(t < 0.0, (self.rubble > 0.0) + 0, np.minimum(np.round(10.0 * np.maximum(t, 0.0)) + 2, 65534))).astype(np.uint16)
        code[~self.covered] = 0
        flat = code.ravel()
        at = np.concatenate([[0], np.flatnonzero(np.diff(flat)) + 1])
        return flat[at], np.diff(np.append(at, flat.size)).astype(np.uint32)

    def _range(self, low, high, axis):
        a, b = (int(np.floor((x - self.origin[axis]) / self.cell)) for x in (low, high))
        return slice(min(max(a, 0), self.shape[axis]), min(max(b + 1, 0), self.shape[axis]))

    def at(self, north, east):
        """Thickness of the whole ice and of the broken ice at some places in m."""
        i = np.floor((np.asarray(north) - self.origin[0]) / self.cell).astype(int)
        j = np.floor((np.asarray(east) - self.origin[1]) / self.cell).astype(int)
        on = (i >= 0) & (j >= 0) & (i < self.shape[0]) & (j < self.shape[1])
        i, j = np.where(on, i, 0), np.where(on, j, 0)
        h, whole = np.where(on, self.rubble[i, j], 0.0), on & np.isinf(self.time[i, j])
        return np.where(whole, h, 0.0), np.where(whole, 0.0, h)

    def old(self, north, east):
        """True in an old channel."""
        i = np.floor((np.asarray(north) - self.origin[0]) / self.cell).astype(int)
        j = np.floor((np.asarray(east) - self.origin[1]) / self.cell).astype(int)
        on = (i >= 0) & (j >= 0) & (i < self.shape[0]) & (j < self.shape[1])
        return on & self.brash[np.where(on, i, 0), np.where(on, j, 0)]

    def bottom(self, north, east):
        """Depth of the lower side of the whole ice in m, 0 in open water and in a channel."""
        return float(self.at(north, east)[0]) * self.density / self.rho


class HullInIce:
    """The forces of the ice on one vehicle, and what it breaks."""

    def __init__(self, ice, vehicle):
        self.ice, self.vehicle = ice, vehicle
        L, B = float(vehicle.size[0]), float(vehicle.size[1])
        self.data = d = vehicle.cfg.get('ice')
        if d is not None:
            check(d, ('stem_angle', 'entrance_angle', 'bow_length', 'parallel_length', 'bow_waterplane', 'outline'), f'the ice of {vehicle.name}',
                  ('stem_angle', 'entrance_angle', 'parallel_length', 'bow_waterplane', 'outline'))
            half = np.asarray(d['outline'], float)
            self.angles = d['stem_angle'], d['entrance_angle']
        else:
            self.angles = 58.0, 18.0  # of the container ship KCS (assumed)
            bow = 0.35 * L if vehicle.kind == 'ship' else 0.02 * L
            half = np.array([[-0.5 * L, 0.5 * B, 90.0], [0.5 * L - bow, 0.5 * B, 90.0], [0.5 * L, 0.0 if vehicle.kind == 'ship' else 0.48 * B, 90.0]])
        self.length = float(np.ptp(half[:, 0]))
        half = half[np.argsort(half[:, 0], kind='stable')]
        # Pieces that are large for the vehicle are bodies that it hits. Smaller ones give a mean resistance
        self.single = HullInFloes(ice.floes, vehicle, np.vstack([half[:, :2], half[::-1, :2] * [1.0, -1.0]])) if ice.floes.size > 0.5 * B else None
        half = np.vstack([[half[0, 0], 0.0, half[0, 2]], half, [half[-1, 0], 0.0, half[-1, 2]]])
        way = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(half[:, :2], axis=0).T))])
        keep = np.concatenate([[True], np.diff(way) > 1e-9])
        way, half = way[keep], half[keep]
        fine = np.linspace(0.0, way[-1], max(12, int(np.ceil(way[-1] / min(max(0.5 * ice.cell, L / 90.0), L / 20.0)))) + 1)
        p = np.column_stack([np.interp(fine, way, half[:, k]) for k in range(3)])
        step, middle = np.diff(p[:, :2], axis=0), 0.5 * (p[1:] + p[:-1])
        size = np.hypot(*step.T)
        normal = np.column_stack([-step[:, 1], step[:, 0]]) / size[:, None]  # outward on the side with y > 0
        both = np.array([1.0, -1.0])
        self.p = np.concatenate([middle[:, :2], middle[:, :2] * both])
        self.n = np.concatenate([normal, normal * both])
        self.ds = np.concatenate([size, size])
        lean = np.radians(np.minimum(np.concatenate([middle[:, 2], middle[:, 2]]), 89.9))
        c = ice.cell
        if d is None:
            self.beyond, self.share = np.zeros(self.ds.size), np.ones(self.ds.size)
        else:
            self.beyond = ice.margin * np.clip((90.0 - np.degrees(lean)) / 15.0, 0.0, 1.0)
            across = np.maximum(np.abs(self.n[:, 0]), 1e-3)  # sine of the angle between the waterline and the center line
            slope = np.arctan(np.tan(lean) * across)
            effort = (np.tan(lean) + ice.friction * np.cos(slope) / (np.cos(lean) * across)) * (1.0 + 1.0 / np.cos(lean))
            phi, alpha = radians(d['stem_angle']), radians(d['entrance_angle'])
            psi = atan(tan(phi) / sin(alpha))
            usual = (tan(psi) + ice.friction * cos(phi) / (cos(psi) * sin(alpha))) * (1.0 + 1.0 / cos(psi))
            self.share = np.clip(effort / usual, 1.0, ice.side)
            ahead = self.n[:, 0] > 0.0
            self.share /= (self.share * self.n[:, 0] * self.ds)[ahead].sum()  # straight ahead the sum is the one of Lindqvist
        self.probe = self.p + self.n * (self.beyond + 0.75 * c)[:, None]
        edge = middle[:, :2] + normal * self.beyond[:len(middle), None]
        self.xs = np.arange(edge[:, 0].min() - c, edge[:, 0].max() + c, 0.25 * c)
        self.wide = np.zeros(self.xs.size)
        for a, b in zip(edge[:-1], edge[1:]):
            lo, hi = min(a[0], b[0]) - 1e-9, max(a[0], b[0]) + 1e-9
            k = (self.xs >= lo) & (self.xs <= hi)
            y = a[1] + (b[1] - a[1]) * np.clip((self.xs[k] - a[0]) / ((b[0] - a[0]) or 1.0), 0.0, 1.0)
            self.wide[k] = np.maximum(self.wide[k], y)
        self.reach = float(np.hypot(*self.probe.T).max()) + c
        self.lever = self.p[:, 0] * self.n[:, 1] - self.p[:, 1] * self.n[:, 0]
        self.wall = 10.0 * getattr(vehicle, 'mass', 1000.0) * vehicle.g / L
        self.reset()

    def reset(self):
        self.under = self.loose = self.pieces = 0.0  # m, mean thickness below the hull: just broken, in old channels, and single pieces
        if self.single is not None:
            self.single.reset()
        self.force, self.broken, self.largest = np.zeros(6), 0.0, 0.0
        self.held = 0.0  # s in which the ice stopped the ship
        self.mean, self.sum, self.inside = np.zeros(2), 0.0, 0.0  # N over about 2 s, N s, and s with a force of the ice
        self.marked = None

    def _break(self, position, c, s, t):
        """Break the cells below the hull and up to the margin beyond it."""
        ice, last = self.ice, self.marked
        if last is not None and hypot(position[0] - last[0], position[1] - last[1]) + self.reach * abs(s * last[2] - c * last[3]) < 0.25 * ice.cell:
            return
        self.marked = (position[0], position[1], c, s)
        r = self.reach
        i, j = ice._range(position[0] - r, position[0] + r, 0), ice._range(position[1] - r, position[1] + r, 1)
        part = ice.time[i, j]
        whole = np.isinf(part)
        if not whole.any():
            return
        a, b = np.nonzero(whole)
        dn = ice.origin[0] + ice.cell * (i.start + a + 0.5) - position[0]
        de = ice.origin[1] + ice.cell * (j.start + b + 0.5) - position[1]
        x, y = c * dn + s * de, c * de - s * dn
        hit = np.abs(y) < np.interp(x, self.xs, self.wide, 0.0, 0.0)
        part[a[hit], b[hit]] = t
        self.broken += float(hit.sum()) * ice.cell ** 2

    def push(self, sim):
        """Force and moment of the ice in body axes for the next time step."""
        out = self._push(sim)
        self.mean += (1.0 - exp(-sim.dt / 2.0)) * (out[:2] - self.mean)
        if out.any() or self.pieces + self.loose > 0.0:
            self.sum += out[0] * sim.dt
            self.inside += sim.dt
        return out

    def _push(self, sim):
        ice, v, p, h = self.ice, self.vehicle, sim.position, sim.dt
        out = np.zeros(6)
        low, high = ice.origin - self.reach, ice.origin + ice.cell * np.array(ice.shape) + self.reach
        if not (low[0] < p[0] < high[0] and low[1] < p[1] < high[1]):
            self.under = self.loose = self.pieces = 0.0
            self.force = out
            return out
        R = sim.R
        size = hypot(R[0, 0], R[1, 0])
        c, s = R[0, 0] / size, R[1, 0] / size
        if self.data is not None:
            self._break(p, c, s, sim.t)
        x, y = self.probe.T
        north, east = p[0] + c * x - s * y, p[1] + s * x + c * y
        whole, loose = ice.at(north, east)
        nu = sim.nu[ACROSS]
        x, y = self.p.T
        speed = hypot(nu[0], nu[1])
        drag = 0.0
        press = whole > 0.0
        A = v.Minv[np.ix_(ACROSS, ACROSS)]
        change = (sim.nu_dot - v.Minv @ self.force)[ACROSS]  # acceleration without the ice
        hits = np.zeros(3) if self.single is None else self.single.push(p, atan2(s, c), nu, A, change, sim.t, h)
        L, B, d = float(v.size[0]), float(v.size[1]), self.data
        if d is not None or self.single is None:
            weight = np.maximum(nu[0] * self.n[:, 0] + nu[1] * self.n[:, 1] + nu[2] * self.lever, 0.0) * self.ds
            total = weight.sum()
            if total > 0.0:
                a, old = 1.0 - exp(-speed * h / L), ice.old(north, east)
                self.under += a * ((weight @ whole) / total - self.under)
                self.loose += a * ((weight @ (loose * old)) / total - self.loose)
                self.pieces += a * ((weight @ (loose * ~old)) / total - self.pieces)
            if self.single is None and self.pieces > 1e-4:
                drag += floe_resistance(self.pieces, ice.floes.size, ice.floes.cover, speed, L, B, *self.angles, ice.density, v.g)
        if d is None:
            line = self.wall * self.ds * press
        else:
            T = v.draft
            line = np.zeros(self.ds.size)
            if press.any():
                thick = float((weight @ whole) / max(weight @ press, 1e-12)) if weight @ press > 0.0 else float(whole.max())
                line = self.crush(thick, speed)[0] * self.share * self.ds * press
            if self.under > 1e-4:
                drag += self.crush(self.under, speed)[1]
            if self.loose > 1e-4:
                drag += channel(self.loose, speed, L, B, T, d['stem_angle'], d['entrance_angle'], d['parallel_length'], d['bow_waterplane'], g=v.g)
        if drag == 0.0 and not press.any():
            out[ACROSS] = hits
            self.force = out
            self.largest = max(self.largest, hypot(hits[0], hits[1]))
            return out
        # The force is that of friction: as large as it must be to stop the ship, but no larger than the ice can give. It is found for
        # the speed at the end of the step, so a small time step is not needed
        free = nu + h * (change + A @ hits)
        rub = drag * self.ds / self.ds.sum()
        J = np.column_stack([self.n, self.lever])
        w, f = free, np.zeros(3)
        for _ in range(12):
            vn = J @ w
            k = np.where(vn > 0.0, line / np.maximum(vn, CREEP), 0.0)
            C = J.T @ (k[:, None] * J)
            if drag > 0.0:
                vx, vy = w[0] - w[2] * y, w[1] + w[2] * x
                m = rub / np.maximum(np.hypot(vx, vy), CREEP)
                mx, my = m @ x, m @ y
                C += np.array([[m.sum(), 0.0, -my], [0.0, m.sum(), mx], [-my, mx, m @ (x * x + y * y)]])
            before, f = f, -np.linalg.solve(np.eye(3) + h * C @ A, C @ free)
            w = free + h * A @ f
            if np.abs(f - before).max() < 1e-4 * np.abs(f).max():
                break
        out[ACROSS] = f + hits
        self.force = out
        self.largest = max(self.largest, hypot(out[0], out[1]))
        if speed < 0.02 and press.any() and sim.t > 0.0:
            self.held += h
        return out

    def crush(self, thickness, speed):
        d, v, ice = self.data, self.vehicle, self.ice
        return lindqvist(thickness, speed, float(v.size[0]), float(v.size[1]), v.draft, d['stem_angle'], d['entrance_angle'], ice.strength, ice.modulus,
                         ice.density, ice.friction, ice.poisson, ice.rho, v.g)
