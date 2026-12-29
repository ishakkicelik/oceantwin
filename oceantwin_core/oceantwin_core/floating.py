"""Floating platforms: spars, semi-submersibles and tension-leg platforms, with or without a wind turbine.

A platform is a rigid body made of members: columns, pontoons and braces. A vehicle file describes it, and everybody can write one:

    name: my_platform
    type: platform
    members:                             # forward, starboard, down in m, from the middle of the platform at the water line
      - {from: [0, 0, -12], to: [0, 0, 20], diameter: 10}
      - {from: [30, 0, -12], to: [30, 0, 20], diameter: 12, repeat: 3}             # three of them, evenly around the middle
      - {from: [6, 0, 17], to: [24, 0, 17], width: 7, height: 5, repeat: 3}        # a pontoon with a rectangular section
    masses:
      - {mass: 9.0e+6, at: [0, 0, 11], inertia: [5.0e+9, 5.0e+9, 9.0e+9]}
    ballast: {at: [0, 0, 18]}            # the weight that is still missing for this draft. Without this entry the masses must fit
    turbine: {model: nrel_5mw}           # see turbine.py
    mooring: {...}                       # see mooring.py

Loads. Every member is cut into short pieces. The method is Morison's equation for a body that moves, as in the strip theory of the open-source
program OpenFAST (HydroDyn) and in Robertson et al. (2014, NREL/TP-5000-60601):

- buoyancy of the part of every piece that is under the wave surface of this moment, and the pressure of the waves around it: the mass of the
  water in its place times the acceleration of the water (Froude-Krylov),
- added mass across the member, against the acceleration of the water relative to the platform,
- drag across the member with the square of the speed of the water (waves and current) relative to the platform,
- the same along the member for plates at its lower end that damp the heave.

Members may touch but should not overlap: the water in the place of both would count twice. Let a pontoon end at the side of the column.

For round columns the inertia load is reduced when the waves are short, as in the solution of MacCamy and Fuchs (1954) for a vertical cylinder.

Not included: waves that the platform makes when it moves (radiation damping), waves between the columns, the slow drift force of the waves,
and bending. For large bodies in short waves a program with a panel method, such as WAMIT or HAMS, together with OpenFAST is the right tool.
"""
import warnings
from itertools import permutations
from math import atan2, ceil, cos, pi, sin, sqrt

import numpy as np

from . import hydrodynamics as hd
from .entries import check, number
from .frames import cross, rotation_from_euler
from .vehicles import Vehicle

MEMBER = ('from', 'to', 'diameter', 'width', 'height', 'added_mass', 'drag', 'plate', 'repeat', 'mirror', 'load', 'color', 'name')
KEYS = ('name', 'type', 'members', 'masses', 'ballast', 'damping', 'wind', 'turbine', 'mooring', 'size', 'rho', 'gravity', 'viscosity', 'strip', 'short_waves', 'depth',
        'pictures', 'model', 'boxes', 'control')
DRAG = 0.7        # assumed: smooth round members at high Reynolds numbers. Robertson et al. (2014) have 0.56 to 0.68
DRAG_BOX = 2.0    # assumed: members with sharp edges



def section_added_mass(across, along):
    """Added mass of a rectangle for a motion along its side `along`, divided by the mass of the water in its place.

    Exact for a flow without vortices far from the surface. The outside of a circle of radius C is mapped to the outside of the rectangle
    (Schwarz and Christoffel) with the corners at the angles +-q and pi +- q. With z = C (s + cos(2q) / s + ...) for a large s, added and
    displaced mass together are 2 pi rho C^2 (1 - cos(2q)). A square with the side 2a has 4.754 rho a^2."""
    def sides(q):
        t = (np.arange(4000) + 0.5) / 4000
        length = lambda lo, hi: (hi - lo) * np.mean(np.sqrt(2.0 * np.abs(np.cos(2.0 * (lo + (hi - lo) * t)) - np.cos(2.0 * q))))
        return length(-q, q), length(q, pi - q)
    lo, hi = 0.0, 0.5 * pi
    for _ in range(50):
        q = 0.5 * (lo + hi)
        a, b = sides(q)
        lo, hi = (q, hi) if a / b < across / along else (lo, q)
    return float(2.0 * pi * (1.0 - np.cos(2.0 * q)) / (a * b) - 1.0)


def _bessel_rate(x):
    """Derivatives of the Bessel functions J1 and Y1, from the integrals of Bessel (J. Watson, 1922), with a fixed number of steps."""
    x = np.atleast_1d(np.asarray(x, float))
    j = np.empty((4, x.size))
    t = (np.arange(400) + 0.5) * pi / 400
    for n in (0, 2):
        j[n // 2] = np.cos(n * t - x[:, None] * np.sin(t)).mean(1)
        a = np.sin(x[:, None] * np.sin(t) - n * t).mean(1)
        # The second integral has a slow end for small x, so the variable is stretched: s = x sinh(u)
        u = np.linspace(0.0, 1.0, 4001)[None] * np.arcsinh(40.0 / x)[:, None]
        f = 2.0 * np.cosh(n * u) * np.exp(-x[:, None] * np.sinh(u))
        j[2 + n // 2] = a - np.sum(0.5 * (f[:, 1:] + f[:, :-1]) * np.diff(u, axis=1), 1) / pi
    return 0.5 * (j[0] - j[1]), 0.5 * (j[2] - j[3])


def short_wave_factor(ka):
    """Load of a wave on a vertical round column relative to the one of a long wave, as a complex number: size, and lag as the angle.

    It multiplies exp(i (k x - omega t)). ka: wave number times radius. R. C. MacCamy and R. A. Fuchs, Wave forces on piles: a diffraction theory, Beach Erosion Board TM 69, 1954."""
    ka = np.maximum(np.atleast_1d(np.asarray(ka, float)), 1e-3)
    out = np.ones(ka.size, complex)
    big = ka > 0.02
    if big.any():
        j, y = _bessel_rate(ka[big])
        out[big] = 2.0 / (pi * ka[big] ** 2 * np.hypot(j, y)) * np.exp(1j * np.arctan2(j, y))
    return out


class Member:
    """One column, pontoon or brace in body axes."""

    def __init__(self, m, what):
        check(m, MEMBER, what, ('from', 'to'))
        self.a, self.b = (np.array([number(x, n, what) for x in m[n]], float) for n in ('from', 'to'))
        if self.a.shape != (3,) or self.b.shape != (3,):
            raise ValueError(f'{what}: from and to need three numbers: forward, starboard, down')
        d = self.b - self.a
        self.length = sqrt(d @ d)
        if self.length <= 0.0:
            raise ValueError(f'{what}: from and to are the same point')
        self.axis, self.load, self.color = d / self.length, m.get('load', True), m.get('color')
        self.name = m.get('name')
        self.round = m.get('diameter') is not None
        # side: level direction across the member. up: the other one
        flat = cross(np.array([0.0, 0.0, 1.0]), self.axis)
        n = sqrt(flat @ flat)
        self.side = flat / n if n > 1e-6 else np.array([0.0, 1.0, 0.0])
        self.up = cross(self.axis, self.side)
        if self.round:
            d = m['diameter']
            self.d = tuple(number(x, 'diameter', what) for x in (d if np.ndim(d) else (d, d)))
            self.wide = self.high = None
            standard, drag = (1.0, 1.0), (DRAG, DRAG)
        else:
            if m.get('width') is None or m.get('height') is None:
                raise ValueError(f'{what}: a member needs the entry diameter, or width and height')
            self.wide, self.high = number(m['width'], 'width', what), number(m['height'], 'height', what)
            self.d = (sqrt(4.0 * self.wide * self.high / pi),) * 2
            standard = section_added_mass(self.high, self.wide), section_added_mass(self.wide, self.high)
            drag = DRAG_BOX, DRAG_BOX
        pair = lambda key, other: other if m.get(key) is None else tuple(number(x, key, what) for x in (m[key] if np.ndim(m[key]) else (m[key],) * 2))
        self.ca, self.cd = pair('added_mass', standard), pair('drag', drag)
        self.plate = m.get('plate')
        if self.plate is not None:
            check(self.plate, ('volume', 'drag', 'diameter'), f'the entry plate of {what}')
            d = number(self.plate.get('diameter', max(self.d)), 'diameter', what)
            # One side of a disc moves the water 4/3 r^3 with it (H. Lamb, Hydrodynamics, 1932). The drag of 1.0 is assumed
            self.plate = {'volume': d ** 3 / 6.0, 'drag': 1.0, **self.plate, 'diameter': d}
        if min(*self.d, *self.ca, *self.cd) < 0.0 or max(self.d) <= 0.0:
            raise ValueError(f'{what}: diameter, added_mass and drag cannot be negative')

    def turned(self, angle=0.0, mirror=False):
        """The same member at another place around the middle."""
        out = object.__new__(Member)
        out.__dict__.update(self.__dict__)
        c, s = np.cos(angle), np.sin(angle)
        T = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]) @ np.diag([1.0, -1.0 if mirror else 1.0, 1.0])
        for n in ('a', 'b', 'axis', 'side', 'up'):
            setattr(out, n, T @ getattr(self, n))
        return out

    def half(self):
        """How far the member reaches beyond its middle line, forward, starboard and down."""
        if self.round:
            return 0.5 * max(self.d) * np.sqrt(np.maximum(1.0 - self.axis ** 2, 0.0))
        return 0.5 * (self.wide * np.abs(self.side) + self.high * np.abs(self.up))

    def area(self, s):
        """Section at the part s of the length."""
        return self.wide * self.high if not self.round else 0.25 * pi * (self.d[0] + s * (self.d[1] - self.d[0])) ** 2


def members(entries, name):
    """All members of a vehicle file, with the repeated and the mirrored ones."""
    out = []
    for k, m in enumerate(entries):
        one = Member(m, f'member {k + 1} of {name}')
        n = int(m.get('repeat', 1))
        for i in range(n):
            out.append(one.turned(2.0 * pi * i / n))
            if m.get('mirror'):
                out.append(one.turned(2.0 * pi * i / n, True))
    return out


class Strips:
    """The members cut into pieces. All arrays have one row for every piece, in body axes."""

    def __init__(self, parts, rho, strip=None):
        rows = {n: [] for n in ('c', 'axis', 'half', 'edge', 'volume', 'added', 'n1', 'n2', 'd1', 'd2', 'd3', 'radius', 'own', 'plate')}
        draft = max(max(m.a[2], m.b[2]) for m in parts)
        for m in parts:
            if not m.load:
                continue
            longest = strip or max(draft / 25.0 * (4.0 - 3.0 * abs(m.axis[2])), max(m.d) / 3.0)
            n = max(2, ceil(m.length / longest))
            # A border at each end of a cone is not needed: volume and middle of every piece are exact
            s = np.linspace(0.0, 1.0, n + 1)
            for a, b in zip(s[:-1], s[1:]):
                da, db = (m.d[0] + x * (m.d[1] - m.d[0]) for x in (a, b))
                h = (b - a) * m.length
                if m.round:
                    V = pi * h / 12.0 * (da * da + da * db + db * db)
                    middle = (da * da + 2.0 * da * db + 3.0 * db * db) / (4.0 * (da * da + da * db + db * db))
                else:
                    V, middle = m.wide * m.high * h, 0.5
                d = 0.5 * (da + db)
                w1, w2 = (d, d) if m.round else (m.high, m.wide)  # seen by a flow along side and along up
                side, up = np.outer(m.side, m.side), np.outer(m.up, m.up)
                rows['c'].append(m.a + (a + middle * (b - a)) * m.length * m.axis)
                rows['axis'].append(m.axis)
                rows['half'].append(0.5 * h)
                rows['edge'].append(0.5 * (d if m.round else m.high))
                rows['volume'].append(V)
                rows['added'].append(rho * V * (m.ca[0] * side + m.ca[1] * up))
                rows['n1'].append(m.side)
                rows['n2'].append(m.up)
                rows['d1'].append(0.5 * rho * m.cd[0] * w1 * h)
                rows['d2'].append(0.5 * rho * m.cd[1] * w2 * h)
                rows['d3'].append(0.0)
                rows['radius'].append(0.5 * d if m.round and abs(m.axis[2]) > 0.9 else 0.0)
                rows['own'].append(m.area(0.5 * (a + b)) ** 2 / (4.0 * pi) if abs(m.axis[2]) > 0.5 else 0.0)
                rows['plate'].append(False)
            if m.plate is not None:  # at the lower end
                low = m.b if m.b[2] >= m.a[2] else m.a
                area = 0.25 * pi * m.plate['diameter'] ** 2
                rows['c'].append(low)
                rows['axis'].append(m.axis)
                rows['half'].append(0.0)
                rows['edge'].append(0.5)
                rows['volume'].append(0.0)
                rows['added'].append(rho * float(m.plate['volume']) * np.outer(m.axis, m.axis))
                rows['n1'].append(m.side)
                rows['n2'].append(m.up)
                rows['d1'].append(0.0)
                rows['d2'].append(0.0)
                rows['d3'].append(0.5 * rho * float(m.plate['drag']) * area)
                rows['radius'].append(0.0)
                rows['own'].append(0.0)
                rows['plate'].append(True)
        for n, v in rows.items():
            setattr(self, n, np.array(v))

    def pick(self, keep):
        out = object.__new__(Strips)
        for n, v in self.__dict__.items():
            setattr(out, n, v[keep])
        return out


class Floater(Vehicle):
    """A platform that floats. It has no thrusters: its lines hold it, see mooring.py."""

    kind = 'platform'
    on_surface = True
    turbine = None

    def __init__(self, cfg):
        what = f"the vehicle file {cfg.get('name')}"
        check(cfg, KEYS, what, ('name', 'members', 'masses'))
        self.members = members(cfg['members'], cfg['name'])
        low = np.min([np.minimum(m.a, m.b) - m.half() for m in self.members], 0)
        high = np.max([np.maximum(m.a, m.b) + m.half() for m in self.members], 0)
        self.draft, self.freeboard = float(high[2]), float(-low[2])
        super().__init__({**cfg, 'size': cfg.get('size') or [2.0 * max(-low[0], high[0]), 2.0 * max(-low[1], high[1]), float(high[2] - low[2])]})
        self.strips = Strips(self.members, self.rho, cfg.get('strip'))
        self.short = bool(cfg.get('short_waves', True))
        # At rest
        s, wet = self.strips, self._wet(np.zeros(3), np.eye(3), 0.0)
        f, arm, _ = wet
        self.volume = float(f @ s.volume)
        self.center = (f * s.volume) @ arm / self.volume  # of buoyancy
        self.MA = np.zeros((6, 6))
        for k in np.flatnonzero(f > 0.0):
            H = hd.transform(s.c[k])
            block = np.zeros((6, 6))
            block[:3, :3] = f[k] * s.added[k]
            self.MA += H.T @ block @ H
        self.masses = [self._mass(m, f'an entry of masses in {what}') for m in cfg['masses']]
        if cfg.get('turbine'):
            from .turbine import Turbine
            self.turbine = Turbine.from_config(cfg['turbine'], self.g)
            self.masses += self.turbine.masses
        damping = cfg.get('damping') or {}
        check(damping, ('linear', 'quadratic'), f'the entry damping of {what}')
        self.dl, self.dq = (np.asarray(damping.get(n, np.zeros(6)), float) for n in ('linear', 'quadratic'))
        if self.dl.shape != (6,) or self.dq.shape != (6,):
            raise ValueError(f'{what}: linear and quadratic need six numbers')
        self.sails = []
        for w in cfg.get('wind') or ():
            check(w, ('area', 'at', 'drag'), f'an entry of wind in {what}', ('area', 'at'))
            self.sails.append((0.5 * number(w['area'], 'area', what) * number(w.get('drag', 1.0), 'drag', what), np.asarray(w['at'], float)))
        self.pull = 0.0  # vertical pull of the lines at rest
        self._shape, self._kinematics, self._fresh = None, None, True
        self._load_up(cfg.get('ballast'), what)

    # masses

    @staticmethod
    def _mass(m, what):
        check(m, ('mass', 'at', 'inertia', 'name'), what, ('mass', 'at'))
        I = np.asarray(m.get('inertia', np.zeros(3)), float)
        if I.shape not in ((3,), (3, 3)):
            raise ValueError(f'{what}: inertia needs three numbers, about the axes through its own middle')
        return number(m['mass'], 'mass', what), np.asarray(m['at'], float), np.diag(I) if I.ndim == 1 else I

    def _load_up(self, ballast, what='the platform'):
        parts, self.ballast = list(self.masses), 0.0
        if ballast is not None:
            check(ballast, ('at', 'inertia'), f'the entry ballast of {what}', ('at',))
            self.ballast = self.rho * self.volume - sum(m[0] for m in parts) - self.pull / self.g
            if self.ballast < 0.0:
                raise ValueError(f'{what}: the platform is {-self.ballast / 1e3:.0f} t too heavy for this draft. Its volume under water is {self.volume:.0f} m^3')
            I = np.asarray(ballast.get('inertia', np.zeros(3)), float)
            parts.append((self.ballast, np.asarray(ballast['at'], float), np.diag(I) if I.ndim == 1 else I))
        self.mass = sum(m[0] for m in parts)
        self.r_g = sum(m[0] * m[1] for m in parts) / self.mass
        self.MRB = sum(hd.rigid_body_mass(*(m[0], m[2], m[1])) for m in parts)
        self.weight = self.mass * self.g
        # Metacentric height without the lines
        self.waterplane, second = self._water_plane()
        self.gm = second[1] / self.volume + self.r_g[2] - self.center[2]
        self.gm_long = second[0] / self.volume + self.r_g[2] - self.center[2]
        self._finish()

    def hold(self, pull):
        """The lines pull with this force in N down on the platform at rest. The ballast becomes lighter by it."""
        self.pull = float(pull)
        self._load_up(self.cfg.get('ballast'), self.name)

    def _water_plane(self):
        """Area of the water plane at rest, and its second moments for pitch and roll."""
        area, second = 0.0, np.zeros(2)
        for m in self.members:
            if m.load and (m.a[2] < 0.0) != (m.b[2] < 0.0) and abs(m.axis[2]) > 0.05:
                s = -m.a[2] / (m.b[2] - m.a[2])
                A, p = m.area(s) / abs(m.axis[2]), m.a + s * (m.b - m.a)
                area += A
                second += A * p[:2] ** 2 + m.area(s) ** 2 / (4.0 * pi)
        return area, second

    # the water

    def _wet(self, position, R, surface):
        """The part of every piece under water, the middle of that part in body axes, and 1 for a piece through which the surface goes, otherwise 0.

        surface: height of the water at every piece."""
        s = self.strips
        down = R[2]
        depth = position[2] + s.c @ down + surface
        slope = s.axis @ down
        # A plane cuts from an upright column as much as one straight cut at the middle line, so its thickness must not count there. A level piece
        # leaves the water over its thickness. In between, from 17 to 30 degrees, the one goes over into the other
        level = np.clip((0.5 - np.abs(slope)) / 0.2, 0.0, 1.0)
        reach = s.half * np.abs(slope)
        tall = np.maximum(reach + level * s.edge * np.sqrt(np.maximum(1.0 - slope * slope, 0.0)) * (~s.plate) + 0.5 * s.plate, 1e-9)
        f = np.clip(0.5 + 0.5 * depth / tall, 0.0, 1.0)
        shift = np.where(f > 0.0, (1.0 - level) * (1.0 - f) * s.half * np.sign(slope), 0.0)  # the wet part of an upright piece is its lower part
        # The sum over the pieces of a column is 1, also when the surface is where two pieces meet
        cut = np.clip(0.5 + 500.0 * (depth + reach), 0.0, 1.0) - np.clip(0.5 + 500.0 * (depth - reach), 0.0, 1.0)
        return f, s.c + shift[:, None] * s.axis, cut

    def _water(self, position, R, ocean, t, calm=False):
        """Velocity and acceleration of the water at every piece in body axes, and the height of the surface over it. calm: without the waves."""
        s, waves = self.strips, None if calm else ocean.waves
        p = position + s.c @ R.T
        z = np.linspace(0.0, max(float(p[:, 2].max()), 1.0), 9)
        v = np.array([ocean.current.velocity(k) for k in z])
        u = np.column_stack([np.interp(p[:, 2], z, v[:, i]) for i in range(3)])
        if waves is None:
            return u @ R, np.zeros_like(u), np.zeros_like(u), np.zeros(len(u))
        a, k, cn, ce, angle, depth = waves.at(position[0], position[1], t)
        q = angle + (np.outer(p[:, 0] - position[0], cn) + np.outer(p[:, 1] - position[1], ce)) * k
        C, S = np.cos(q), np.sin(q)
        deep = np.maximum(p[:, 2], 0.0)[:, None]  # above the calm surface the waves have the values of the surface
        if depth is None:
            fh = fv = np.exp(-deep * k)
        else:
            deep = np.minimum(deep, depth)
            decay = np.exp(-deep * k) / (1.0 - np.exp(-2.0 * k * depth))
            image = np.exp(-2.0 * k * (depth - deep))
            fh, fv = decay * (1.0 + image), decay * (1.0 - image)
        b = a * waves.omega
        hc, hs, vc, vs = fh * C * b, fh * S * b, fv * C * b, fv * S * b
        u[:, 0] += hc @ cn
        u[:, 1] += hc @ ce
        u[:, 2] -= vs.sum(1)
        # The pressure in a moving stream goes with the acceleration along the way of the water, so with omega and not with the encounter frequency
        w = waves.omega
        level = np.column_stack([hs @ (cn * w), hs @ (ce * w), vc @ w])
        scatter = level
        if self.short:
            if self._factor is None or self._factor[0] is not k:
                table = {r: short_wave_factor(k * r) for r in set(s.radius[s.radius > 0.0])}
                self._factor = k, np.array([table[r] if r > 0.0 else np.ones(k.size, complex) for r in s.radius])
            x = self._factor[1]
            lag = hs * x.real + hc * x.imag
            scatter = np.column_stack([lag @ (cn * w), lag @ (ce * w), level[:, 2]])
        return u @ R, level @ R, scatter @ R, C @ a

    _factor = None

    def loads(self, nu, position, R, water):
        """Force and moment of the water in body axes, without the part of the added mass that goes with the acceleration of the platform."""
        s = self.strips
        u, a, scatter, surface = water
        f, at, cut = self._wet(position, R, surface)
        w = nu[3:]
        v = nu[:3] + np.column_stack([w[1] * s.c[:, 2] - w[2] * s.c[:, 1], w[2] * s.c[:, 0] - w[0] * s.c[:, 2], w[0] * s.c[:, 1] - w[1] * s.c[:, 0]])
        rel = u - v
        r1, r2, r3 = (rel * s.n1).sum(1), (rel * s.n2).sum(1), (rel * s.axis).sum(1)
        across = np.sqrt(r1 * r1 + r2 * r2) * f
        F = (across * s.d1 * r1)[:, None] * s.n1 + (across * s.d2 * r2)[:, None] * s.n2 + (f * s.d3 * np.abs(r3) * r3)[:, None] * s.axis
        turn = np.column_stack([w[1] * v[:, 2] - w[2] * v[:, 1], w[2] * v[:, 0] - w[0] * v[:, 2], w[0] * v[:, 1] - w[1] * v[:, 0]])
        # Across a round column, displaced water and added mass both feel the short waves
        extra = scatter - a
        extra = extra - (extra * s.axis).sum(1)[:, None] * s.axis
        F += f[:, None] * (np.einsum('kij,kj->ki', s.added, scatter - turn) + self.rho * s.volume[:, None] * (a + extra))
        up = -self.rho * self.g * (f * s.volume)[:, None] * R[2]
        out = np.empty(6)
        out[:3] = (F + up).sum(0)
        out[3:] = np.array([(s.c[:, 1] * F[:, 2] - s.c[:, 2] * F[:, 1]).sum(), (s.c[:, 2] * F[:, 0] - s.c[:, 0] * F[:, 2]).sum(),
                            (s.c[:, 0] * F[:, 1] - s.c[:, 1] * F[:, 0]).sum()])
        lever = (f * s.volume) @ at
        out[3:] -= self.rho * self.g * cross(lever, R[2])
        # Every column that stands in the surface rights itself a little: the edge of its water plane goes deeper on one side
        lean = (cut * s.own * np.sign(s.axis @ R[2])) @ s.axis
        out[3:] += self.rho * self.g * cross(lean, R[2])
        return out

    # the interface of a vehicle

    def actuate(self, step, dt):
        self._fresh, self._dt = True, dt

    def actuator_wrenches(self, nu):
        return np.zeros((6, 0))

    def drift_force(self, nu, position, R, ocean, t):
        return np.zeros(6)

    def wind_force(self, nu, R, ocean, position=None, mean=False):
        """Wind on the deck and the part of the columns above the water, from the entry wind. mean: without gusts and shelter."""
        out = np.zeros(6)
        for half_area, at in self.sails:
            p = R @ at if position is None else position + R @ at
            place = p[0], p[1], max(-p[2], 1.0)
            v = R.T @ np.array([*(ocean.wind.parts(*place)[0] if mean else ocean.wind.at(*place)), 0.0]) - nu[:3] - cross(nu[3:], at)
            F = half_area * ocean.air_density() * sqrt(v @ v) * v
            out[:3] += F
            out[3:] += cross(at, F)
        return out

    def outside(self, t, nu, position, R, ocean, water=None, mean=False):
        """All forces that do not depend on the acceleration, without the lines and the turbine."""
        out = self.loads(nu, position, R, self._water(position, R, ocean, t) if water is None else water)
        down = self.weight * R[2]
        out[:3] += down
        out[3:] += cross(self.r_g, down)
        out -= (self.dl + self.dq * np.abs(nu)) * nu
        if self.sails:
            out += self.wind_force(nu, R, ocean, position, mean)
        return out

    def rest(self, position, yaw, ocean, mooring=None):
        """Place and attitude (roll, pitch, yaw) at which the platform rests in the mean wind and the current, without waves.

        The lines are set for the platform at the given place, so first the ballast fits their pull there. Then the nacelle turns into the wind, the
        turbine finds its speed and its pitch, and Newton's method finds the place at which all forces are in balance."""
        position, still = np.array(position, float), np.zeros(6)
        yaw = float(yaw or 0.0)
        self.hold(0.0 if mooring is None else mooring.pull(position, (0.0, 0.0, yaw))[2])
        wind, turbine, air = lambda z: ocean.wind.parts(position[0], position[1], z)[0], self.turbine, ocean.air_density()
        if turbine is not None:
            mean = wind(turbine.height)
            U = sqrt(mean @ mean)
            if not turbine.given and U > 0.1:
                turbine.face(atan2(-mean[1], -mean[0]) - yaw)
                self.masses[-len(turbine.masses):] = turbine.masses
                self._load_up(self.cfg.get('ballast'), self.name)
            turbine.settle(U * cos(turbine.tilt) * (1.0 if not turbine.given else max(float(-mean @ [cos(turbine.yaw + yaw), sin(turbine.yaw + yaw)]) / max(U, 1e-9), 0.0)), air)
        free = np.arange(6) if mooring is not None else np.array([2, 3, 4])
        scale = 1.0 / np.array([self.weight] * 3 + [self.weight * 10.0] * 3)

        def balance(d):
            p, e = position + d[:3], d[3:] + [0.0, 0.0, yaw]
            R = rotation_from_euler(*e)
            f = self.outside(0.0, still, p, R, ocean, self._water(p, R, ocean, 0.0, calm=True), mean=True)
            if turbine is not None:
                f = f + turbine.push(turbine.thrust, still, R, wind, air)
            f = np.concatenate([R @ f[:3], R @ f[3:]])
            return (f if mooring is None else f + mooring.pull(p, e)) * scale
        d, steps, most = np.zeros(6), np.array([0.05] * 3 + [5e-4] * 3), np.array([5.0, 5.0, 1.0, 0.05, 0.05, 0.05])
        f = balance(d)
        for _ in range(80):
            if np.abs(f[free]).max() < 1e-8:
                break
            J = np.column_stack([(balance(d + steps[j] * np.eye(6)[j]) - balance(d - steps[j] * np.eye(6)[j]))[free] / (2.0 * steps[j]) for j in free])
            way = np.linalg.lstsq(J, -f[free], rcond=None)[0]
            way *= min(1.0, float((most[free] / np.maximum(np.abs(way), 1e-12)).min()))
            for _ in range(12):
                new = d.copy()
                new[free] += way
                g = balance(new)
                if np.abs(g[free]).max() < np.abs(f[free]).max():
                    break
                way *= 0.5
            else:
                break
            d, f = new, g
        if np.abs(f[free]).max() > 1e-4 or np.abs(d[3:5]).max() > 0.6:
            raise ValueError(f'{self.name} finds no place at rest in this wind and current. Look at the weight, the metacentric height of {self.gm_long:.1f} m '
                             'without lines, and the lines')
        return position + d[:3], d[3:] + [0.0, 0.0, yaw]

    def acceleration(self, t, nu, position, R, ocean):
        if self._fresh or self._kinematics is None:  # once in every step, for the middle of the step
            dt = getattr(self, '_dt', 0.0)
            self._kinematics, self._fresh = self._water(position + 0.5 * dt * (R @ nu[:3]), R, ocean, t + 0.5 * dt), False
            if self.turbine is not None:
                self._rotor = self.turbine.step(dt, nu, position, R, ocean)
        force = self.outside(t, nu, position, R, ocean, self._kinematics)
        if self.turbine is not None:
            force = force + self._rotor
        return self.Minv @ (force - hd.coriolis_force(self.MRB, nu))

    # for sensors and contacts

    def shape(self):
        """All members and the turbine at this moment in body axes: boxes (middle, half size, 3 x 3 matrix of the axes) and
        cylinders (from, to, radius). A cone becomes four cylinders."""
        if self._shape is None:
            boxes, tubes = [], []
            for m in self.members:
                if not m.round:
                    boxes.append((0.5 * (m.a + m.b), 0.5 * np.array([sqrt((m.b - m.a) @ (m.b - m.a)), m.wide, m.high]), np.column_stack([m.axis, m.side, m.up])))
                    continue
                n = 1 if m.d[0] == m.d[1] else 4
                for i in range(n):
                    tubes.append((m.a + i / n * (m.b - m.a), m.a + (i + 1) / n * (m.b - m.a), 0.5 * (m.d[0] + (i + 0.5) / n * (m.d[1] - m.d[0]))))
            self._shape = boxes, tubes
        boxes, tubes = self._shape
        if self.turbine is None:
            return boxes, tubes
        more, blades = self.turbine.parts()
        return boxes + blades, tubes + more

    def periods(self, lines=None):
        """Natural periods in s and the shapes of the six small motions, without damping, in the order surge, sway, heave, roll, pitch, yaw.

        lines: 6 x 6 matrix of the mooring in still water. Every motion has parts of the others. It gets the name of the direction that has most of
        its kinetic energy, seen from the height at which surge and pitch do not push each other."""
        K = self.stiffness() + (0.0 if lines is None else lines)
        M = self.MRB + self.MA
        w2, shape = np.linalg.eig(np.linalg.solve(M, K))
        w2, shape = w2.real, shape.real
        z = 0.5 * (M[0, 4] - M[1, 3]) / (0.5 * (M[0, 0] + M[1, 1]))
        T = np.eye(6)
        T[0, 4], T[1, 3] = z, -z
        moved = T @ shape
        back = np.linalg.inv(T)
        energy = np.abs(np.diag(back.T @ M @ back))[:, None] * moved ** 2
        energy = energy / energy.sum(0)
        best = max(permutations(range(6)), key=lambda p: sum(energy[k, i] for k, i in enumerate(p)))
        with np.errstate(divide='ignore', invalid='ignore'):
            return (2.0 * pi / np.sqrt(np.maximum(w2, 0.0)))[list(best)], shape[:, best]

    def upright(self, lines=None):
        """Warns when neither the water nor the lines would turn the platform back after a small lean. lines: as for periods."""
        K = np.diag(self.stiffness() + (0.0 if lines is None else lines))
        for k, name, gm in ((3, 'roll', self.gm), (4, 'pitch', self.gm_long)):
            if K[k] <= 0.0:
                warnings.warn(f'{self.name} would turn over: its metacentric height for {name} is {gm:.1f} m and its lines do not hold it upright. '
                              'Put the weight lower, or the columns further apart')
                return False
        return True

    def stiffness(self, step=1e-3):
        """6 x 6 matrix of buoyancy and weight for small motions about the place at rest."""
        still = tuple(np.zeros((len(self.strips.half), 3)) for _ in range(3)) + (np.zeros(len(self.strips.half)),)
        K = np.zeros((6, 6))
        for j in range(6):
            out = []
            for sign in (1.0, -1.0):
                d = np.zeros(6)
                d[j] = sign * step
                R = rotation_from_euler(*d[3:])
                F = self.loads(np.zeros(6), d[:3], R, still)
                F[:3] += self.weight * R[2]
                F[3:] += cross(self.r_g, self.weight * R[2])
                out.append(np.concatenate([R @ F[:3], R @ F[3:]]))
            K[:, j] = (out[1] - out[0]) / (2.0 * step)
        return K


__all__ = ['Floater', 'Member', 'members', 'section_added_mass', 'short_wave_factor']
