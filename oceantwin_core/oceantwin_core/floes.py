"""Pieces of broken ice in a channel or in a field of floes, and their force on vehicles.

Every piece is a round disc with a place, a mass and a speed. The pattern of the pieces is a tile that is repeated over the whole area, so
an area of many kilometres costs no memory. Only the pieces close to a small vehicle are moved. The viewer draws the same pieces.

Small vehicle   The hull hits single pieces, and the pieces hit each other. A contact is a spring with a damper along the line between the
                two bodies, and friction across it. The spring is chosen so that a contact lasts the time `contact`. The exchange of
                momentum depends on the masses, the speed and the restitution, and not on the spring. The friction is that of Huang,
                Tuhkuri et al., Marine Structures 74, 102817, 2020: 0.35 between pieces and 0.05 at the hull. The water slows a piece
                with 1/2 rho d t u^2 (form drag, coefficient 1) and 0.015 rho A u^2 (friction), the values of Løken et al., Physics of
                Fluids 34, 065133, 2022, for a floe of 4 x 3 x 1 m. d is the diameter, t the part of the thickness below the water, and A the area.
Large ship      Equation 4 of Huang, Li et al., Marine Structures 79, 103057, 2021, for the mean resistance in floes. Its authors compare
                it with two series of tank tests. It is used where the pieces are smaller than half the beam of the ship.

Check           In tank tests with a model of the container ship KCS (Huang et al., 2021, figure 19) the single pieces give 9 to 33 % less than
                the measured resistance at Froude numbers of 0.12 and 0.18. At 0.06 they give only a third of it. So for slow boats the
                resistance is too low. The outline of the ship and the restitution are assumed in this comparison.

Assumed: the size of the pieces, if it is not given, is a third of the characteristic length of the ice, 3.0 m in ice of 0.7 m. Behind the
icebreaker Araon pieces of about 1 to 3 m were seen in 2017 (Jeong et al., J. Soc. Naval Arch. Korea 55(1), 22-27, 2018). The part of
the water that the pieces cover (0.6) and the restitution (0.2) are assumed too. How much ice stays in a channel depends on the icebreaker.

Not included: pieces that turn over, slide below the hull of a small vehicle or break again, the added mass of a piece, waves that move the
pieces, and wind and current on them. The dense packing above a cover of 0.8 is not possible with round pieces.
"""
from math import atan2, atanh, cos, exp, pi, radians, sin, sqrt

import numpy as np

from .entries import check, number

ACROSS = [0, 1, 5]
SIDE = 32  # pieces along each side of the tile
BETWEEN, AT_HULL = 0.35, 0.05  # friction
FORM, SKIN = 1.0, 0.015  # drag in the water
ROUND = np.array([[cos(a), sin(a)] for a in np.arange(8) * pi / 4.0])


def floe_resistance(thickness, diameter, cover, speed, length, beam, buttock=58.0, waterline=18.0, density=900.0, g=9.81):
    """Mean resistance of a ship in floes in N, equation 4 of Huang et al. (2021). buttock: angle in deg, waterline: angle at a quarter of
    the beam in deg. The values here are those of the container ship KCS. In the paper buttock is 58 to 90 and cover 0.6 to 0.9."""
    u = abs(speed)
    if u < 1e-9 or thickness <= 0.0:
        return 0.0
    return 0.13665 * buttock * cos(radians(waterline)) * density * thickness * diameter * u * u * beam / length * cover ** 1.5 \
        * (u / sqrt(g * length)) ** -0.8


def tile(size, cover, seed=0):
    """Places, radii, angles and shapes of the pieces of one tile, and the sides of the tile in m. The tile fits to itself on all sides."""
    rng = np.random.default_rng(seed)
    n = SIDE * SIDE
    r = 0.5 * size * rng.uniform(0.7, 1.3, n)
    r *= 0.5 * size / sqrt(np.mean(r * r))  # the mean area is that of the given size
    step = sqrt(pi * np.mean(r * r) / cover / (0.5 * sqrt(3.0)))
    sides = np.array([SIDE * step * 0.5 * sqrt(3.0), SIDE * step])
    i, j = np.divmod(np.arange(n), SIDE)
    p = np.column_stack([i * step * 0.5 * sqrt(3.0), (j + 0.5 * (i % 2)) * step]) + rng.uniform(-0.3, 0.3, (n, 2)) * step
    d = p[None] - p[:, None]
    d -= sides * np.round(d / sides)
    a, b = np.nonzero(np.triu(np.hypot(d[..., 0], d[..., 1]) < 2.6 * step, 1))
    for _ in range(400):  # push pieces apart that lie on each other
        d = p[b] - p[a]
        d -= sides * np.round(d / sides)
        far = np.hypot(*d.T)
        over = 1.01 * (r[a] + r[b]) - far
        hit = over > 0.0
        if not hit.any():
            break
        move = (0.52 * over[hit] / np.maximum(far[hit], 1e-9))[:, None] * d[hit]
        for k in (0, 1):
            p[:, k] += np.bincount(b[hit], move[:, k], n) - np.bincount(a[hit], move[:, k], n)
    return p % sides, r, rng.uniform(0.0, 2.0 * pi, n), rng.integers(0, 6, n), sides


def spring(restitution, contact):
    """Stiffness and damping, each divided by the mass that takes part, of a contact that lasts the given time and gives the restitution.

    The contact ends where the force gets zero, because the bodies do not pull each other. With the damping ratio z and the natural
    frequency w this is at w t = (pi - atan2(2 z b, 1 - 2 z^2)) / b, b = sqrt(1 - z^2), and the restitution is exp(-z w t)."""
    def last(z):
        b = sqrt(abs(1.0 - z * z))
        if b < 1e-6:
            return 2.0
        return (pi - atan2(2.0 * z * b, 1.0 - 2.0 * z * z)) / b if z < 1.0 else atanh(2.0 * z * b / (2.0 * z * z - 1.0)) / b

    low, high = 0.0, 50.0
    for _ in range(60):
        z = 0.5 * (low + high)
        low, high = (z, high) if exp(-z * last(z)) > restitution else (low, z)
    w = last(z) / contact
    return w * w, 2.0 * z * w


class Floes:
    """The pieces of the ice of a scenario. All vehicles share them."""

    KEYS = ('size', 'cover', 'restitution', 'contact')

    def __init__(self, ice, size=None, cover=0.6, restitution=0.2, contact=None):
        self.ice = ice
        self.size = float(size or ice.stiff / 3.0)
        self.cover, self.restitution = float(cover), float(restitution)
        if self.size <= 0.0 or not 0.0 < self.cover <= 0.8 or not 0.05 <= self.restitution <= 1.0:
            raise ValueError('the pieces of ice need a size above zero, a cover above 0 and up to 0.8, and a restitution of 0.05 to 1')
        self.contact = float(contact or 0.058 * sqrt(self.size))  # s
        self.stiffness, self.damping = spring(self.restitution, self.contact)
        self.places, self.radius, self.angle, self.shape, self.sides = tile(self.size, self.cover)
        self.hulls = []  # small vehicles in this ice
        self.reset()

    @classmethod
    def from_config(cls, ice, entry):
        check(entry, cls.KEYS, 'the floes')
        return cls(ice, **{k: number(v, k, 'the floes') for k, v in entry.items()})

    def reset(self):
        self.state = {}  # of the pieces that were moved: north, east, angle, their rates, and the time up to which it holds
        self.track = {}  # for the viewer: rows of time, north, east, angle

    def around(self, north, east, reach):
        """The pieces that touch a circle: number of the tile and of the piece, and north, east and angle now."""
        low, high = ((np.array([north, east]) - self.ice.origin + s * (reach + 2.0 * self.size)) // self.sides for s in (-1.0, 1.0))
        out, at = [], []
        for i in range(int(low[0]), int(high[0]) + 1):
            for j in range(int(low[1]), int(high[1]) + 1):
                p = self.places + self.ice.origin + self.sides * (i, j)
                k = np.flatnonzero(np.hypot(p[:, 0] - north, p[:, 1] - east) < reach + 2.0 * self.size)
                out += [(i, j, int(m)) for m in k]
                at.append(np.column_stack([p[k], self.angle[k]]))
        at = np.concatenate(at)
        whole, loose = self.ice.at(at[:, 0], at[:, 1])
        keep = np.flatnonzero(loose > 0.0)
        ids, at, thick = [out[m] for m in keep], at[keep], loose[keep]
        moved = np.zeros((len(ids), 4))
        for m, key in enumerate(ids):
            s = self.state.get(key)
            if s is not None:
                at[m], moved[m] = s[:3], s[3:]
        known, far = set(ids), reach + self.size
        come = [key for key, s in self.state.items() if abs(s[0] - north) < far and abs(s[1] - east) < far and key not in known]
        if come:  # pieces that were pushed here from further away
            home = np.array([self.places[k[2]] + self.ice.origin + self.sides * k[:2] for k in come])
            rows = np.array([self.state[k] for k in come])
            ids, at, moved = ids + come, np.vstack([at, rows[:, :3]]), np.vstack([moved, rows[:, 3:]])
            thick = np.concatenate([thick, self.ice.at(home[:, 0], home[:, 1])[1]])
        near = np.hypot(at[:, 0] - north, at[:, 1] - east) < reach + self.radius[[key[2] for key in ids]] if ids else np.zeros(0, bool)
        return [key for key, n in zip(ids, near) if n], at[near], moved[near], thick[near]


class HullInFloes:
    """The contacts of one small vehicle with the pieces around it."""

    def __init__(self, floes, vehicle, outline):
        """outline: corners of the waterline in body axes, once around."""
        self.floes, self.vehicle = floes, vehicle
        floes.hulls.append(self)
        p = np.asarray(outline, float)
        if np.sum(p[:, 0] * np.roll(p[:, 1], -1) - np.roll(p[:, 0], -1) * p[:, 1]) < 0.0:
            p = p[::-1]
        self.a, self.d = p, np.roll(p, -1, 0) - p
        size = np.hypot(*self.d.T)
        self.a, self.d, size = self.a[size > 1e-9], self.d[size > 1e-9], size[size > 1e-9]
        self.long2 = size ** 2
        self.normal = np.column_stack([self.d[:, 1], -self.d[:, 0]]) / size[:, None]  # outward
        self.reach = float(np.hypot(*p.T).max()) + 4.0 * floes.size
        self.reset()

    def reset(self):
        self.list = self.center = None
        self.contacts = 0.0  # s in which a piece touched the hull

    def _nearest(self, x):
        """Signed distance of places in body axes from the hull, the direction away from it, and the closest point of the hull."""
        w = x[:, None] - self.a
        t = np.clip((w * self.d).sum(-1) / self.long2, 0.0, 1.0)
        near = self.a + t[..., None] * self.d
        away = x[:, None] - near
        far = np.hypot(away[..., 0], away[..., 1])
        flat = (w * self.normal).sum(-1)  # below zero on the inner side of an edge
        k, m = np.argmin(far, 1), np.arange(len(x))
        within = flat.max(1) < 0.0
        e = np.argmax(flat, 1)
        dist = np.where(within, flat[m, e], far[m, k])
        n = np.where(within[:, None], self.normal[e], away[m, k] / np.maximum(far[m, k], 1e-9)[:, None])
        return dist, n, x - dist[:, None] * n

    def push(self, position, heading, nu, gain, change, t, h):
        """Mean force (surge, sway, yaw) on the vehicle for a step of h seconds. nu: surge, sway, yaw rate. gain: acceleration for a force,
        change: acceleration of the vehicle without the ice. The vehicle and the pieces move together in shorter steps."""
        fl, place = self.floes, np.asarray(position[:2], float)
        crowd = any(o is not self and o.center is not None and np.hypot(*(o.center - place)) < self.reach + o.reach for o in fl.hulls)
        if self.list is None or crowd or np.hypot(*(place - self.center)) > 0.5 * fl.size or t >= self.until:
            self.save()
            left = {} if self.list is None else {frozenset((self.list[a], self.list[b])): self.lap[k] for k in np.flatnonzero(self.lap > 0.0)
                                                 for a, b in ((self.i[k], self.j[k]),)}
            before = None if self.list is None else set(self.list)
            ids, at, rate, thick = fl.around(*place, self.reach)
            self.list, self.center, self.until = ids, place.copy(), t + 1.0
            self.first = at.copy()
            self.at, self.rate, self.time = at, rate[:, :3].copy(), rate[:, 3].copy()
            self.r = fl.radius[[k[2] for k in ids]] if ids else np.zeros(0)
            ice = fl.ice
            self.m = ice.density * thick * pi * self.r ** 2
            self.turn = 1.0 / np.maximum(0.5 * self.m * self.r ** 2, 1e-9)
            deep = thick * ice.density / ice.rho
            self.slow = ice.rho * (0.5 * FORM * 2.0 * self.r * deep + SKIN * pi * self.r ** 2) / np.maximum(self.m, 1e-9)
            self._pairs()
            self._apart(t, before, place, heading)
            self._pairs()
            # What still lies on each other gives no force. This part of the overlap gets smaller when the two pieces move apart
            d = self.at[self.j, :2] - self.at[self.i, :2]
            self.lap = np.maximum(self.r[self.i] + self.r[self.j] - np.sqrt((d * d).sum(1)), 0.0)
            for k in np.flatnonzero(self.lap > 0.0):
                a, b = ids[self.i[k]], ids[self.j[k]]
                if before is not None and a in before and b in before:
                    self.lap[k] = min(self.lap[k], left.get(frozenset((a, b)), 0.0))
        out = np.zeros(3)
        if not self.list:
            return out
        steps = max(1, int(np.ceil(h * 15.0 / fl.contact)))
        s, stiff, damp = h / steps, fl.stiffness, fl.damping  # the last two are multiplied by the mass that takes part
        at, v, w = self.at, self.rate[:, :2], self.rate[:, 2]
        own = self.time < t + 0.5 * h  # the other pieces were moved by another vehicle in this step already
        nu, place, psi = np.array(nu, float), place.copy(), float(heading)
        i, j, r, n = self.i, self.j, self.r, len(self.r)
        # Whole ice stops a piece: it takes away the speed towards the ice
        q = at[:, None, :2] + r[:, None, None] * ROUND
        wall = (fl.ice.at(q[..., 0], q[..., 1])[0] > 0.0) @ ROUND
        size = np.hypot(*wall.T)
        wall /= np.maximum(size, 0.1)[:, None]
        walls, touched = bool(size.any()), False
        for _ in range(steps):
            f, moment = np.zeros((n, 2)), np.zeros(n)
            # The hull against the pieces, in body axes
            R = np.array([[cos(psi), -sin(psi)], [sin(psi), cos(psi)]])
            x = (at[:, :2] - place) @ R
            load = np.zeros(3)
            close = np.flatnonzero(np.abs(x).max(1) < self.reach)
            dist, nn, on = self._nearest(x[close])
            hit = dist < r[close]
            if hit.any():
                k, nn, on, deep = close[hit], nn[hit], on[hit], (r[close] - dist)[hit]
                J = np.column_stack([nn, on[:, 0] * nn[:, 1] - on[:, 1] * nn[:, 0]])
                mass = 1.0 / (1.0 / self.m[k] + np.einsum('ka,ab,kb->k', J, gain, J))
                hull = np.column_stack([nu[0] - nu[2] * on[:, 1], nu[1] + nu[2] * on[:, 0]])
                across = np.column_stack([-nn[:, 1], nn[:, 0]])
                rel = v[k] @ R - hull
                vn, vt = (rel * nn).sum(1), (rel * across).sum(1) - w[k] * r[k]
                fn = np.maximum(mass * (stiff * deep - damp * vn), 0.0)
                ft = -np.clip(mass * damp * vt, -AT_HULL * fn, AT_HULL * fn)
                force = fn[:, None] * nn + ft[:, None] * across
                np.add.at(f, k, force @ R.T)
                np.add.at(moment, k, -ft * r[k])
                load -= [force[:, 0].sum(), force[:, 1].sum(), (on[:, 0] * force[:, 1] - on[:, 1] * force[:, 0]).sum()]
                touched = True
            # The pieces against each other
            d = at[j, :2] - at[i, :2]
            far = np.sqrt((d * d).sum(1))
            deep = r[i] + r[j] - far
            np.minimum(self.lap, np.maximum(deep, 0.0), out=self.lap)
            deep = deep - self.lap
            hit = deep > 0.0
            if hit.any():
                a, b, nn, deep = i[hit], j[hit], d[hit] / np.maximum(far[hit], 1e-9)[:, None], deep[hit]
                mass = self.m[a] * self.m[b] / (self.m[a] + self.m[b])
                across, rel = np.column_stack([-nn[:, 1], nn[:, 0]]), v[b] - v[a]
                vn, vt = (rel * nn).sum(1), (rel * across).sum(1) - w[a] * r[a] - w[b] * r[b]
                fn = np.maximum(mass * (stiff * deep - damp * vn), 0.0)
                ft = -np.clip(mass * damp * vt, -BETWEEN * fn, BETWEEN * fn)
                force = fn[:, None] * nn + ft[:, None] * across
                for c in (0, 1):
                    f[:, c] += np.bincount(b, force[:, c], n) - np.bincount(a, force[:, c], n)
                moment -= np.bincount(a, ft * r[a], n) + np.bincount(b, ft * r[b], n)
            v += s * f / self.m[:, None]
            w += s * moment * self.turn
            if walls:
                v -= np.maximum((v * wall).sum(1), 0.0)[:, None] * wall
            v /= (1.0 + s * own * self.slow * np.sqrt((v * v).sum(1)))[:, None]  # drag of the water, for the speed at the end of the step
            w /= 1.0 + s * own * self.slow * np.abs(w) * r
            at[:, :2] += (s * own)[:, None] * v
            at[:, 2] += s * own * w
            nu += s * (change + gain @ load)
            place += s * R @ nu[:2]
            psi += s * nu[2]
            out += load / steps
        self.time[own] = t + h
        self.contacts += h * touched
        self._note(t + h)
        if crowd:
            self.save()
        return out

    def _pairs(self):
        """Pieces that are close enough to touch each other before the list is made again."""
        d = self.at[None, :, :2] - self.at[:, None, :2]
        self.i, self.j = np.nonzero(np.triu(np.hypot(d[..., 0], d[..., 1]) < self.r[:, None] + self.r + 0.8 * self.floes.size, 1))

    def _apart(self, t, before, place, heading):
        """Separate pieces that lie on each other, without a gain of speed. Such pairs come from pieces that were pushed into others too far
        away to be moved. The pieces that were in the list before stay. At the start all pieces may move, and those below the hull go out."""
        at, i, j, n, start = self.at, self.i, self.j, len(self.r), before is None
        if not n:
            return
        free = np.array([start or k not in before for k in self.list], float)
        if not start:
            some = free[i] + free[j] > 0.0
            i, j = i[some], j[some]
        R = np.array([[cos(heading), -sin(heading)], [sin(heading), cos(heading)]])
        moved = False
        for turn in range(400 if start else 60):
            if start and turn % 10 == 9:
                self._pairs()
                i, j = self.i, self.j
            a, b = 1.04 * free[i] / (free[i] + free[j]), 1.04 * free[j] / (free[i] + free[j])
            d = at[j, :2] - at[i, :2]
            far = np.hypot(*d.T)
            over = np.maximum(self.r[i] + self.r[j] - far, 0.0)
            busy = bool((over > 0.005 * self.floes.size).any())
            step = (over / np.maximum(far, 1e-9))[:, None] * d
            for c in (0, 1):
                at[:, c] += np.bincount(j, b * step[:, c], n) - np.bincount(i, a * step[:, c], n)
            if start:
                dist, out, _ = self._nearest((at[:, :2] - place) @ R)
                deep = np.maximum(self.r - dist, 0.0)
                at[:, :2] += (1.02 * deep[:, None] * out) @ R.T
                busy = busy or bool((deep > 0.0).any())
            if not busy:
                break
            moved = True
        if moved:
            for k in np.flatnonzero(np.hypot(*(at - self.first)[:, :2].T) > 0.02 * self.floes.size):
                self.floes.track.setdefault(self.list[k], []).append((t, *at[k]))

    def _note(self, t):
        """Keep the way of the pieces that move, for the viewer."""
        for k in np.flatnonzero((self.rate[:, :2] ** 2).sum(1) > 1e-4):
            row, a = self.floes.track.setdefault(self.list[k], []), self.at[k]
            if not row or t - row[-1][0] > 0.4 and (abs(a[0] - row[-1][1]) + abs(a[1] - row[-1][2]) > 0.06 or abs(a[2] - row[-1][3]) > 0.06):
                row.append((t, a[0], a[1], a[2]))

    def save(self):
        """Give the pieces back, so that the next vehicle finds them where they are."""
        if self.list:
            for k in np.flatnonzero(np.abs(self.at - self.first).sum(1) + np.abs(self.rate).sum(1) > 1e-6):
                self.floes.state[self.list[k]] = (*self.at[k], *self.rate[k], self.time[k])
