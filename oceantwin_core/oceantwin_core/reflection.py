"""Waves that walls throw back, and ship waves behind a wall.

A straight wall works like a mirror. The reflected wave at a point is the incoming wave at the mirror image of the
point, times the reflection coefficient of the wall. This holds for the sea and for the waves of ships.

Coefficient   Cr = a Ir^2 / (b + Ir^2) with Ir = tan(slope) / sqrt(H / L0), Seelig and Ahrens (1981) as given in the
              Coastal Engineering Manual, EM 1110-2-1100, part II, chapter 7. H is the wave height at the wall and L0 the
              length in deep water. a = 0.6, b = 6.6 for breakwaters of stones, a = 0.5, b = 5.5 for beaches. The manual
              recommends 0.9 for vertical walls of quays.
Ends          A wall of finite length throws back a beam. At its sides the height follows the same edge as the shelter
              behind a breakwater, see coastal.edge.

Again         A wave that comes back runs to the next wall and is thrown back again, with the same rules, until it is weaker
              than WEAKEST. So waves go back and forth in a channel or a dock. The waves of ships are followed over up to
              four walls. Other walls stop a wave on its way, as they stop the sea.
Corners       Where two walls meet there is no free end. In an inner corner the wave runs on to the other wall. The two waves
              that have seen both walls, in one order and in the other, share the corner. In a corner of 90 degrees they are
              one and the same wave, so this gives the exact solution there. In other corners it leaves out the small wave
              that the corner itself sends out.

The waves arrive at a wall with the direction that they have after refraction. When they have left the wall, they run straight.

Not included: the mean push of the reflected waves.
"""
from math import atan2, cos, hypot, pi, sin, sqrt

import numpy as np

QUAY = 0.9
STONES, BEACH = (0.6, 6.6), (0.5, 5.5)
WEAKEST = 0.03       # waves that come back with less than this part of the height are left out
SAMPLES = 97         # places along a wall where the height of the waves is kept
MOST_WAVES = 4000    # reflected waves of the sea, and the ways over walls that are followed
MOST_WAYS, WAYS_OF_SHIPS = 200, 4
GRAVITY = 9.81


def opening(sigma):
    """Wave height beside a sharp edge, 0.5 on the line of the shadow and 1 far in the light.

    The same as coastal.edge, but written with the auxiliary functions of the Fresnel integrals (Abramowitz and Stegun,
    7.3.32 and 7.3.33, error below 0.002), because the shaders use it too.
    """
    x = np.abs(np.asarray(sigma, float))
    f = (1.0 + 0.926 * x) / (2.0 + 1.792 * x + 3.104 * x * x)
    g = 1.0 / (2.0 + 4.142 * x + 3.492 * x * x + 6.670 * x ** 3)
    q = 0.5 * pi * x * x
    c, s = np.cos(q), np.sin(q)
    light = np.hypot(1.0 - 0.5 * ((g + f) * c + (g - f) * s), 0.5 * ((g - f) * c - (g + f) * s))
    return np.where(np.asarray(sigma) < 0.0, np.sqrt(0.5 * (f * f + g * g)), light)


def shared(sigma):
    """Like opening(), but the parts of two neighbors add up to 1."""
    a = opening(sigma)
    return a / (a + opening(-np.asarray(sigma, float)))


def coefficient(kind, slope, height, length):
    """Height of the reflected wave over the height of the incoming wave. kind: QUAY, STONES or BEACH."""
    if np.isscalar(kind):
        return kind
    square = slope ** 2 * length / np.maximum(height, 1e-6)
    return kind[0] * square / (kind[1] + square)


class Wall:
    """A straight wall from a to b (north, east) with the water on the left (side = -1) or on the right (side = 1)."""

    def __init__(self, a, b, side, kind, slope=None):
        a, b = np.asarray(a, float), np.asarray(b, float)
        self.a, self.length = a, float(np.hypot(*(b - a)))
        self.d = (b - a) / self.length
        self.n = side * np.array([-self.d[1], self.d[0]])  # toward the water
        self.kind, self.slope = kind, slope
        self.turn = 2.0 * atan2(self.d[1], self.d[0])      # a wave with the direction beta leaves with turn - beta


def find_walls(world):
    """All walls of a world that stand in the water: quays, ports, breakwaters and the coast line."""
    out = []

    def add(a, b, side, kind, slope=None):
        w = Wall(a, b, side, kind, slope)
        probe = w.a + np.outer(np.linspace(0.1, 0.9, 9) * w.length, w.d) + 4.0 * w.n
        if np.mean(world.height(probe[:, 0], probe[:, 1]) < -0.5) > 0.6:
            out.append(w)

    for site, length, width, _ in world.flat_areas:
        o, d, s = np.asarray(site.o[:2], float), np.asarray(site.d[:2], float), np.asarray(site.s[:2], float)
        corners = [o, o + length * d, o + length * d + width * s, o + width * s]
        middle = o + 0.5 * length * d + 0.5 * width * s
        for a, b in zip(corners, corners[1:] + corners[:1]):
            line = b - a
            outward = -1.0 if np.dot([-line[1], line[0]], middle - a) > 0.0 else 1.0
            add(a, b, outward, QUAY)
    for r in world.ridges:
        points, slope = np.asarray(r['points'], float), r.get('slope', 1.5)
        away = 0.5 * r.get('width', 5.0) + slope * r.get('height', 3.0)  # from the middle to the water line
        for a, b in zip(points[:-1], points[1:]):
            line = (b - a) / np.hypot(*(b - a))
            for side in (-1.0, 1.0):
                shift = side * away * np.array([-line[1], line[0]])
                add(a + shift, b + shift, side, STONES, 1.0 / slope)
    if world.coast:
        points, slope = np.asarray(world.coast['line'], float), world.coast.get('slope', 0.12)
        side = -1.0 if world.coast.get('land', 'right') == 'right' else 1.0
        for a, b in zip(points[:-1], points[1:]):
            add(a, b, side, BEACH, slope)
    return out


FREE = np.zeros(2, int)
JOINT = 2.0  # m, walls that come closer than this touch


def _split(walls):
    """Cut walls where another wall ends on them, such as a quay at the root of a pier."""
    out = []
    for w in walls:
        cuts = [0.0, w.length]
        for x in walls:
            if x is w or abs(x.d @ w.d) > 0.94:
                continue
            for end in (x.a, x.a + x.length * x.d):
                along, off = (end - w.a) @ w.d, (end - w.a) @ w.n
                if abs(off) < JOINT and 2.0 * JOINT < along < w.length - 2.0 * JOINT:
                    cuts.append(float(along))
        cuts = sorted(cuts)
        cuts = [c for i, c in enumerate(cuts) if i == 0 or c - cuts[i - 1] > 0.5]
        if len(cuts) == 2:
            out.append(w)
            continue
        side = 1.0 if w.n @ np.array([-w.d[1], w.d[0]]) > 0.0 else -1.0
        out += [Wall(w.a + p * w.d, w.a + q * w.d, side, w.kind, w.slope) for p, q in zip(cuts, cuts[1:])]
    return out


def _joints(walls):
    """For both ends of every wall: number of the wall that touches it or -1, and 1 for an inner corner, 2 for a nearly
    straight joint, 0 for everything else."""
    joined, near = np.full((len(walls), 2), -1), np.zeros((len(walls), 2), int)
    for i, w in enumerate(walls):
        for e, end in enumerate((w.a, w.a + w.length * w.d)):
            far = w.a + w.length * w.d if e == 0 else w.a
            for j, x in enumerate(walls):
                if j == i:
                    continue
                for tip, other in ((x.a, x.a + x.length * x.d), (x.a + x.length * x.d, x.a)):
                    if np.hypot(*(tip - end)) < JOINT and (far - end) @ (other - tip) < 0.9 * w.length * x.length:
                        inner = (other - end) @ w.n > 0.1 * x.length and (far - tip) @ x.n > 0.1 * w.length
                        if joined[i, e] < 0 or inner:
                            joined[i, e], near[i, e] = j, 1 if inner else 2 if w.n @ x.n > 0.86 else 0
    return joined, near


class Reflections:
    """The walls of a world, and the waves that they throw back again and again.

    A wave that comes from one or more walls is a plane wave. Its height is known along the last wall, on SAMPLES places, and
    from there it runs on as a beam. The arrays hold one row for every such wave:

    wall         number of the last wall
    cn, ce, k, omega, omega_e, shift    direction, wave number, frequencies, and the phase at the start of the last wall
    along        amplitude in m along the last wall, complex when the waves turn on their way to the wall (refraction)
    """

    def __init__(self, walls, waves):
        self.waves, self.walls, self.sea = waves, _split(walls), []
        self.joined, self.near = _joints(self.walls)
        walls = self.walls
        self.wall = np.zeros(0, int)
        self.ways = self._ways()
        if waves is None or not walls or not np.any(waves.a > 0.0):
            return
        state = max(waves.states, key=lambda s: s.hs)
        self.hs, self.length = sqrt(sum(s.hs ** 2 for s in waves.states)), GRAVITY * state.tp ** 2 / (2.0 * pi)
        groups, count = [], 0
        level = [g for w in range(len(walls)) if (g := self._first(w)) is not None]
        while level and count < MOST_WAVES and len(groups) < MOST_WAYS:
            groups += level
            count += sum(g[1].size for g in level)
            level = [g for before in level for w in range(len(walls)) if (g := self._next(before, w)) is not None]
        self.sea = [(way, share) for way, _, _, _, share in groups]
        if not groups:
            return
        i = np.concatenate([g[1] for g in groups])
        self.wall = np.concatenate([np.full(g[1].size, g[0][-1]) for g in groups])
        self.cn, self.ce, self.shift, self.k = np.concatenate([g[2] for g in groups], 1)
        self.along = np.concatenate([g[3] for g in groups]) * waves.a[i, None]
        self.omega, self.omega_e = waves.omega[i], waves.omega_e[i]
        self.beta = np.arctan2(self.ce, self.cn)
        order = np.argsort(self.wall, kind='stable')  # the shaders want the waves of a wall together
        for name in ('wall', 'cn', 'ce', 'along', 'shift', 'k', 'omega', 'omega_e', 'beta'):
            setattr(self, name, getattr(self, name)[order])
        self.a = np.array([w.a for w in walls])[self.wall]
        self.d = np.array([w.d for w in walls])[self.wall]
        self.n = np.array([w.n for w in walls])[self.wall]
        self.size = np.array([w.length for w in walls])[self.wall]
        self.ends = np.zeros((self.wall.size, 2), int)
        for m in np.unique(self.wall):
            on = self.wall == m
            self.ends[on] = self._ends(m, self.cn[on], self.ce[on])
        # Walls that can stop a wave on its way from its last wall
        self.stops = [(x, can, self._shut(m, self.cn, self.ce)) for m, x in enumerate(walls)
                      if (can := (self.wall != m) & (self.cn * x.n[0] + self.ce * x.n[1] < -1e-6)
                          & np.array([self._sees(x, w) for w in walls])[self.wall]).any()]

    @staticmethod
    def _sees(x, w):
        """True if a part of the wall w is in front of the wall x."""
        return max((w.a - x.a) @ x.n, (w.a + w.length * w.d - x.a) @ x.n) > 0.01

    # How a wave with the direction (c, s) behaves at the two ends of the wall m
    def _ends(self, m, c, s):
        """For a wave that leaves the wall. 0: free end, 1: it runs on to the next wall, 2: it shares the corner."""
        out = np.zeros((*np.shape(c), 2), int)
        for e in (0, 1):
            j = self.joined[m, e]
            if self.near[m, e]:
                n = self.walls[j].n
                out[..., e] = np.where((self.near[m, e] == 1) & (c * n[0] + s * n[1] < -0.02), 1, 2)
        return out

    def _shut(self, m, c, s):
        """For a wave that the wall stops: True where the next wall stops it, too."""
        out = np.zeros((*np.shape(c), 2), bool)
        for e in (0, 1):
            if (j := self.joined[m, e]) >= 0:
                out[..., e] = c * self.walls[j].n[0] + s * self.walls[j].n[1] < -1e-6
        return out

    def _ways(self):
        """Ways over up to WAYS_OF_SHIPS walls for the waves of ships, with the mirror image of a point: q = M p + b."""
        walls, out = self.walls, []
        mirror = [self._mirror(w) for w in walls]
        level = [((i,), *m) for i, m in enumerate(mirror)]
        face = [[i != j and self._sees(a, b) and self._sees(b, a) for j, b in enumerate(walls)] for i, a in enumerate(walls)]
        strong = [np.isscalar(w.kind) or w.slope > 0.4 for w in walls]
        while level and len(out) < MOST_WAYS:
            out += level
            if len(level[0][0]) == WAYS_OF_SHIPS:
                break
            following = []
            for way, M, b in level:  # the last wall of a way is the one that the point looks at
                if len(out) + len(following) >= MOST_WAYS:
                    break
                for j in range(len(walls)):
                    if face[way[-1]][j] and strong[j] and all(strong[i] for i in way):
                        N, c = mirror[j]
                        following.append(((*way, j), M @ N, M @ c + b))
            level = following
        return out[:MOST_WAYS]

    @staticmethod
    def _mirror(w):
        return np.eye(2) - 2.0 * np.outer(w.n, w.n), 2.0 * (w.a @ w.n) * w.n

    # A group of waves: way (numbers of the walls), component numbers, direction and phase, height along the wall, coefficient

    def _first(self, m):
        """The waves of the open sea that a wall throws back."""
        w, s = self.walls[m], self.waves
        k, cn, ce = s.k, s.cn, s.ce
        if s.bend is not None:  # the direction in the middle of the wall
            _, _, k, cn, ce = s.bend.at(*(w.a + 0.5 * w.length * w.d))
        into = cn * w.n[0] + ce * w.n[1]
        i = np.flatnonzero((into < -0.02) & (s.a > 0.0))
        near, k, cn, ce, into = np.ones(SAMPLES), k[i], cn[i], ce[i], into[i]
        if s.local is not None:
            edge = np.where(self.near[m] > 0, min(3.0, 0.25 * w.length), 0.0)
            at = w.a + np.outer(np.clip(np.linspace(0.0, w.length, SAMPLES), edge[0], w.length - edge[1]), w.d) + 3.0 * w.n
            near = s.local(at[:, 0], at[:, 1])
        middle = float(near[SAMPLES // 2])
        share = coefficient(w.kind, w.slope, self.hs * middle, self.length)
        if share <= WEAKEST or middle <= 0.02 or not i.size:
            return None
        shift = k * (cn * w.a[0] + ce * w.a[1]) + s.phase[i]
        along = np.broadcast_to(share * near, (i.size, SAMPLES))
        if s.bend is not None:  # height and phase along the wall
            x = np.linspace(0.0, w.length, SAMPLES)
            at = w.a + np.outer(x, w.d)
            more, factor = s.bend.phase(at[:, 0], at[:, 1])
            angle = np.outer(at[:, 0], s.k[i] * s.cn[i]) + np.outer(at[:, 1], s.k[i] * s.ce[i]) + more[:, i] + s.phase[i]
            own = np.outer(x, k * (cn * w.d[0] + ce * w.d[1]))
            shift = (angle - own)[SAMPLES // 2]
            along = along * (factor[:, i] * np.exp(1j * (angle - own - shift))).T
        return (m,), i, np.array([cn - 2.0 * into * w.n[0], ce - 2.0 * into * w.n[1], shift, k]), along, share

    def _next(self, group, m):
        """The part of a group that reaches the wall m and is thrown back there."""
        way, i, (cn, ce, shift, k), along, _ = group
        w, last, s = self.walls[m], self.walls[way[-1]], self.waves
        if m == way[-1] or not self._sees(last, w) or not self._sees(w, last):
            return None
        into = cn * w.n[0] + ce * w.n[1]
        keep = into < -0.02
        if not keep.any():
            return None
        i, cn, ce, shift, k, along, into = i[keep], cn[keep], ce[keep], shift[keep], k[keep], along[keep], into[keep]
        at = w.a + np.outer(np.linspace(0.0, w.length, SAMPLES), w.d)
        off = (at - last.a) @ last.n
        corner = (off < 0.01) & (off > -JOINT)
        at, off = at + np.where(corner, 0.01 - off, 0.0)[:, None] * last.n, np.where(corner, 0.01, off)
        place = at[:, 0], at[:, 1], cn[:, None], ce[:, None], k[:, None]
        height, foot = self.beam(last, *place, self._ends(way[-1], cn, ce)[:, None])
        come = np.where(off > 1e-6, height * self._read(along, foot / last.length), 0.0)
        start = last.a[0] + foot * last.d[0], last.a[1] + foot * last.d[1]
        for j, x in enumerate(self.walls):
            if j in (m, way[-1]):
                continue
            hit = ((at - x.a) @ x.n < 0.0) & ((start[0] - x.a[0]) * x.n[0] + (start[1] - x.a[1]) * x.n[1] > 0.0) \
                & ((cn * x.n[0] + ce * x.n[1] < 0.0)[:, None])
            if hit.any():
                come = np.where(hit, come * self.behind(x, *place, self._shut(j, cn, ce)[:, None]), come)
        weight = s.a[i] ** 2 / np.sum(s.a[s.a > 0.0] ** 2)
        height = self.hs * float(np.sqrt((weight @ np.abs(come) ** 2).max()))
        share = coefficient(w.kind, w.slope, max(height, 1e-3), self.length)
        keep = share * np.abs(come).max(1) > WEAKEST
        if not keep.any():
            return None
        i, cn, ce, shift, k, into = i[keep], cn[keep], ce[keep], shift[keep], k[keep], into[keep]
        shift = shift + k * (cn * (w.a[0] - last.a[0]) + ce * (w.a[1] - last.a[1]))
        way = (*way, m)
        return way, i, np.array([cn - 2.0 * into * w.n[0], ce - 2.0 * into * w.n[1], shift, k]), share * come[keep], share

    @staticmethod
    def _read(along, part):
        """Values of the rows of along at the places part, 0 at the start of the wall and 1 at its end."""
        x = np.clip(part, 0.0, 1.0) * (SAMPLES - 1)
        j = np.minimum(x.astype(int), SAMPLES - 2)
        f = x - j
        if j.ndim == 1:
            row = np.arange(len(along))
            return along[row, j] * (1.0 - f) + along[row, j + 1] * f
        return np.take_along_axis(along, j, 1) * (1.0 - f) + np.take_along_axis(along, j + 1, 1) * f

    @staticmethod
    def _edges(off, along, size, up, by, k):
        """See edges(). off, along: place of the point, up, by: direction of the wave, away from the wall and along it."""
        out = []
        for x, inward in ((along, 1.0), (along - size, -1.0)):
            # Angle between the ray back to the wall and the line to the end of the wall
            gap = np.arctan2(inward * (x * up - off * by), off * up + x * by)
            out.append(2.0 * np.sqrt(k * np.sqrt(off * off + x * x) / pi) * np.sin(0.5 * gap))
        return out[0], out[1], along - off * by / np.maximum(up, 1e-6)

    @classmethod
    def edges(cls, w, normal, north, east, cn, ce, k):
        """Where a point lies in the beam that a wall sends out in the direction (cn, ce).

        normal is the side of the wall on which the point lies. Returns the argument of opening() for both ends of the
        wall, positive inside the beam, and the foot: the place along the wall where the wave comes from.
        """
        rn, re = north - w.a[0], east - w.a[1]
        return cls._edges(rn * normal[0] + re * normal[1], rn * w.d[0] + re * w.d[1], w.length,
                          cn * normal[0] + ce * normal[1], cn * w.d[0] + ce * w.d[1], k)

    @staticmethod
    def _light(a, b, ends):
        """Height between the two ends of a wall, from the arguments of opening()."""
        out = -1.0
        for i, x in enumerate((a, b)):
            e = ends[..., i]
            h = opening(x)
            if e.any():
                h = np.where(e == 0, h, np.where(e == 1, 1.0, h / (h + opening(-x))))
            out = out + h
        return np.clip(out, 0.0, 1.2)

    @classmethod
    def beam(cls, w, *place, ends=FREE):
        """Height of a reflected wave relative to the one of an endless wall, and its foot."""
        *place, ends = place if len(place) == 6 else (*place, ends)
        a, b, foot = cls.edges(w, w.n, *place)
        return cls._light(a, b, ends), foot

    @classmethod
    def behind(cls, w, *place):
        """Height of a wave that has passed the ends of a wall. The last argument can be the result of _shut()."""
        *place, shut = place if len(place) == 6 else (*place, FREE)
        a, b, _ = cls.edges(w, -w.n, *place)
        p, q = (np.where(shut[..., i], x < 0.0, opening(-x)) for i, x in enumerate((a, b)))
        return np.minimum(np.hypot(p, q), 1.0)

    def of_the_sea(self, north, east, t):
        """The waves of the sea that come back from the walls to a point, as rows (amplitude, k, omega, direction, angle)."""
        if not self.wall.size:
            return []
        rn, re = north - self.a[:, 0], east - self.a[:, 1]
        off = rn * self.n[:, 0] + re * self.n[:, 1]
        i = np.flatnonzero(off > 0.0)
        if not i.size:
            return []
        rn, re, off, n, d, size, k = rn[i], re[i], off[i], self.n[i], self.d[i], self.size[i], self.k[i]
        cn, ce = self.cn[i], self.ce[i]
        a, b, foot = self._edges(off, rn * d[:, 0] + re * d[:, 1], size, cn * n[:, 0] + ce * n[:, 1], cn * d[:, 0] + ce * d[:, 1], k)
        height = self._light(a, b, self.ends[i]) * self._read(self.along[i], foot / size)
        for x, can, shut in self.stops:
            if (north - x.a[0]) * x.n[0] + (east - x.a[1]) * x.n[1] < 0.0:
                sn, se = self.a[i, 0] + foot * d[:, 0] - x.a[0], self.a[i, 1] + foot * d[:, 1] - x.a[1]
                hit = can[i] & (sn * x.n[0] + se * x.n[1] > 0.0)
                if hit.any():
                    height[hit] = height[hit] * self.behind(x, north, east, cn[hit], ce[hit], k[hit], shut[i[hit]])
        size = np.abs(height)
        keep = size > 0.01 * self.waves.a.max()
        if not keep.any():
            return []
        i = i[keep]
        angle = k[keep] * (cn[keep] * rn[keep] + ce[keep] * re[keep]) - self.omega_e[i] * t + self.shift[i]
        if np.iscomplexobj(height):
            angle = angle + np.angle(height[keep])
        return [np.column_stack([size[keep], self.k[i], self.omega[i], self.beta[i], angle])]

    def of_a_hull(self, hull, north, east, t, direct=True):
        """The waves of a ship at a point: the direct ones, weaker behind a wall, and the ones that come back."""
        out, walls = [list(x) for x in hull.waves(north, east, t)] if direct else [], self.walls
        for x in out:
            x[0] *= self._passed(None, hull.north, hull.east, north, east, cos(x[3]), sin(x[3]), x[1])
        for way, M, b in self.ways:
            last, first = walls[way[0]], walls[way[-1]]  # seen from the point
            if (hull.north - first.a[0]) * first.n[0] + (hull.east - first.a[1]) * first.n[1] <= 0.0 \
                    or (north - last.a[0]) * last.n[0] + (east - last.a[1]) * last.n[1] <= 0.0:
                continue
            # The mirror image of the point, over the last wall first
            image = M.T @ (np.array([north, east]) - b) if len(way) > 1 else M @ (north, east) + b
            for a, k, omega, beta, angle in hull.waves(image[0], image[1], t):
                height, back = self._way_back(way, a, k, omega, beta, north, east, hull)
                if height > 0.01:
                    out.append([a * height, k, omega, back, angle])
        return out

    def _way_back(self, way, a, k, omega, beta, north, east, hull):
        """Height that is left of a wave of a ship after a way over walls, and its direction at the end."""
        walls = [self.walls[i] for i in way]
        c, s = cos(beta), sin(beta)
        directions = []
        for w in reversed(walls):  # forward, from the ship
            into = c * w.n[0] + s * w.n[1]
            if into >= -0.02:
                return 0.0, 0.0
            c, s = c - 2.0 * into * w.n[0], s - 2.0 * into * w.n[1]
            directions.append((c, s))
        height, n, e, length, after = 1.0, north, east, 2.0 * pi * GRAVITY / omega ** 2, None
        for w, m, (c, s) in zip(walls, way, reversed(directions)):  # back from the point
            up, by = c * w.n[0] + s * w.n[1], c * w.d[0] + s * w.d[1]
            rn, re = n - w.a[0], e - w.a[1]
            off, x = rn * w.n[0] + re * w.n[1], rn * w.d[0] + re * w.d[1]
            if off < 0.0:
                return 0.0, 0.0
            foot = min(max(x - off * by / up, 0.0), w.length)
            height *= _part(off, x, w.length, up, by, k, self._ends(m, c, s).tolist())
            if height < 0.01:
                return 0.0, 0.0
            fn, fe = w.a[0] + foot * w.d[0], w.a[1] + foot * w.d[1]
            height *= self._passed((m, after), fn, fe, n, e, c, s, k)
            n, e, after = fn, fe, m
        c, s = cos(beta), sin(beta)
        height *= self._passed((after,), hull.north, hull.east, n, e, c, s, k)
        for w in walls:
            height *= coefficient(w.kind, w.slope, 2.0 * a, length)
        c, s = directions[-1]
        return height, atan2(s, c)

    def _passed(self, but, from_north, from_east, north, east, c, s, k):
        """Height of a wave that other walls leave on its way from one place to another. but: walls that do not count."""
        height = 1.0
        for m, w in enumerate(self.walls):
            if but is not None and m in but or c * w.n[0] + s * w.n[1] >= 0.0 \
                    or (north - w.a[0]) * w.n[0] + (east - w.a[1]) * w.n[1] >= 0.0 \
                    or (from_north - w.a[0]) * w.n[0] + (from_east - w.a[1]) * w.n[1] <= 0.0:
                continue
            height *= float(self.behind(w, north, east, c, s, k, self._shut(m, c, s)))
        return height


def _open(x):
    """The same as opening() for one number."""
    s, x = x, abs(x)
    f = (1.0 + 0.926 * x) / (2.0 + 1.792 * x + 3.104 * x * x)
    g = 1.0 / (2.0 + 4.142 * x + 3.492 * x * x + 6.670 * x ** 3)
    if s < 0.0:
        return sqrt(0.5 * (f * f + g * g))
    q = 0.5 * pi * x * x
    c, n = cos(q), sin(q)
    return hypot(1.0 - 0.5 * ((g + f) * c + (g - f) * n), 0.5 * ((g - f) * c - (g + f) * n))


def _part(off, x, size, up, by, k, ends=(0, 0)):
    """Height of a reflected wave relative to the one of an endless wall, for one point."""
    a = 2.0 * sqrt(k * hypot(off, x) / pi) * sin(0.5 * atan2(x * up - off * by, off * up + x * by))
    y = x - size
    b = 2.0 * sqrt(k * hypot(off, y) / pi) * sin(0.5 * atan2(off * by - y * up, off * up + y * by))
    out = -1.0
    for s, e in zip((a, b), ends):
        out += 1.0 if e == 1 else _open(s) if e == 0 else _open(s) / (_open(s) + _open(-s))
    return min(max(out, 0.0), 1.2)


__all__ = ['Wall', 'Reflections', 'find_walls', 'coefficient', 'opening', 'QUAY', 'STONES', 'BEACH']
