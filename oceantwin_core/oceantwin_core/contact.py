"""Contact: a vehicle stops at the ground, at a structure and at another vehicle.

A contact is a sudden change of velocity. While it lasts the forces of the water stay finite, only the impulse at the point of
contact counts, and the water that moves with the hull takes part: the mass of the body in this moment is the rigid mass and the
added mass together. So the change of the velocity is

    M (nu_after - nu_before) = sum of J_i^T p_i

with J_i for the velocity of point i of the hull and p_i for its impulse. The impulse along the normal pushes only, and it is as large
as needed to leave with the restitution e times the speed of the approach. The impulse of the friction is at most mu times the
one along the normal. All points are solved together by repeated passes (projected Gauss-Seidel), E. Catto, Iterative dynamics with
temporal coherence, 2005. For ships the energy of a collision is found in the same way, from the momentum with the added mass, since
V. U. Minorsky, 1959. D. Chen, Simplified ship collision model, Virginia Tech, 2000, has the formulas that the tests compare with.

For a robot with joints nu also has the rates of the joints, the mass matrix is that of all links, and J_i has the levers of the joints.

The hull is a prism with round edges: in the plan a rectangle, for a ship with a wedge as the bow. A robot with joints has a cylinder with
round ends for every long link. Structures are the boxes and
cylinders of world.py. Restitution, friction and the length of the bow are assumed values. Nothing bends or breaks.
"""
from math import ceil, sqrt

import numpy as np

from .entries import arguments
from .frames import cross, quaternion_rate
from .world import Solids

PASSES = 30
BOW = 0.2  # assumed: part of the length of a ship in which the sides come together
EDGE = 0.4  # assumed: radius of the edges to half of the smallest size. An AUV is round


class Hull:
    """The convex core of a hull and its radius: every point that is closer than the radius to the core belongs to the hull."""

    def __init__(self, vehicle, size=None):
        L, B, H = 0.5 * np.asarray(vehicle.size if size is None else size, float)
        if vehicle.kind == 'drone':  # the legs end at the bottom of the hull
            H = vehicle.legs
        if vehicle.on_surface:
            H = 0.5 * (vehicle.cfg.get('depth') or vehicle.size[2])
            self.middle = vehicle.draft - H
        else:
            self.middle = 0.0
        self.radius = r = min(L, B, H) * (1.0 if vehicle.kind in ('auv', 'snake') else EDGE)
        self.reach = sqrt(L * L + B * B + (abs(self.middle) + H) ** 2)
        self.up = H - r
        x, y = L - r, B - r
        bow = [(x, 0.0), (max(x - 2.0 * BOW * L, 0.0), y)] if vehicle.kind == 'ship' and L > 5.0 else [(x, y)]
        side = [*bow, (-x, y)]
        self.plan = np.array(list(dict.fromkeys([*side, *((a, -b) for a, b in reversed(side))])), float)
        self.closed = len(self.plan) > 2
        ends = (self.middle - self.up, self.middle + self.up) if self.up > 0.0 else (self.middle,)
        self.corners = np.array([[*p, z] for p in self.plan for z in ends])
        # Points of the bottom that look for the ground
        n = 1 + 2 * ceil(min(x / max(2.0 * r, 1e-9), 4)) if x > 0.0 else 1
        lines = [(a, b) for a in np.linspace(-x, x, n) for b in ((-y, 0.0, y) if y > 0.0 else (0.0,))]
        self.keel = np.array([[*self._in_plan(np.array(p)), self.middle + self.up] for p in dict.fromkeys(lines)])
        self.keel = np.unique(np.round(self.keel, 9), axis=0)
        if vehicle.kind == 'drone':
            self.keel = vehicle.feet - [0.0, 0.0, r]

    def _in_plan(self, p):
        """Nearest point of the outline and what is in it."""
        a = self.plan
        if len(a) == 1:
            return a[0]
        b = np.roll(a, -1, 0)
        d, w = b - a, p - a
        if self.closed:
            side = d[:, 0] * w[:, 1] - d[:, 1] * w[:, 0]
            if (side >= 0.0).all() or (side <= 0.0).all():
                return p
        s = np.clip((w * d).sum(1) / np.maximum((d * d).sum(1), 1e-12), 0.0, 1.0)
        q = a + s[:, None] * d
        return q[np.argmin(((p - q) ** 2).sum(1))]

    def nearest(self, p):
        """Nearest point of the core, body axes."""
        return np.array([*self._in_plan(p[:2]), min(max(p[2], self.middle - self.up), self.middle + self.up)])


class Chain(Hull):
    """The hulls of a robot with joints, one for every link that is longer than its diameter. The rest of the program gets the straight robot."""

    def __init__(self, vehicle):
        super().__init__(vehicle)
        self.vehicle, r = vehicle, vehicle.radius
        self.reach = max(vehicle.length[:vehicle.base].sum(), vehicle.length[vehicle.base + 1:].sum()) + 0.5 * vehicle.length[vehicle.base] + r
        self.links = [(i, Hull(vehicle, (a, 2.0 * r, 2.0 * r))) for i, a in enumerate(vehicle.length) if a > 2.0 * r]

    def parts(self, position, R):
        turn, place = self.vehicle.poses(self.vehicle.inner[:self.vehicle.joints])
        return [(i, Placed(h, position + R @ (place[i] + 0.5 * self.vehicle.length[i] * turn[i][:, 0]), R @ turn[i])) for i, h in self.links]


class Frame(Hull):
    """A platform: all its columns, pontoons, decks, tower and blades, see Solids.of_platform. It touches vehicles and the ground, not structures."""

    def __init__(self, vehicle):
        boxes, tubes = vehicle.shape()
        ends = np.array([p + 0.5 * s * m[:, 0] * 2.0 * h[0] for p, h, m in boxes for s in (1.0, -1.0)] + [p for a, b, _ in tubes for p in (a, b)]).reshape(-1, 3)
        self.radius = 0.5
        self.reach = float(np.sqrt((ends ** 2).sum(1)).max()) + float(max([h[1] + h[2] for _, h, _ in boxes] + [r for *_, r in tubes]))
        low = np.array([p for m in vehicle.members if m.load for p in (m.a, m.b)])
        thick = np.array([0.5 * (max(m.d) if m.round else m.high) * sqrt(max(1.0 - m.axis[2] ** 2, 0.0)) for m in vehicle.members if m.load for _ in (0, 1)])
        self.keel = low + np.column_stack([np.zeros((len(low), 2)), thick - self.radius])


def parts(sim):
    """The number of the link and the placed hull for every part of a vehicle. Only a robot with joints has more than one."""
    hull = sim.contact.hull
    return hull.parts(sim.position, sim.R) if isinstance(hull, Chain) else [(0, Placed(hull, sim.position, sim.R))]


class Placed:
    """A hull at the place of its vehicle."""

    def __init__(self, hull, position, R):
        self.hull, self.position, self.R, self.radius = hull, position, R, hull.radius

    def nearest(self, p):
        return self.position + self.R @ self.hull.nearest(self.R.T @ (p - self.position))

    @property
    def corners(self):
        return self.position + self.hull.corners @ self.R.T

    def way_out(self, p):
        """Direction out of this hull for a point in its core."""
        w = p - self.position
        w[2] = 0.0
        d = np.linalg.norm(w)
        return w / d if d > 1e-9 else self.R[:, 1]


class Solid:
    """One box or cylinder of the world."""

    radius = 0.0

    def __init__(self, solids, k):
        n = len(solids.center)
        self.box = k < n
        if self.box:
            self.center, self.half, self.R = solids.center[k], solids.half[k], solids.R[k]
        else:
            self.a, self.axis, self.length, self.r = solids.a[k - n], solids.axis[k - n], solids.length[k - n], solids.radius[k - n]

    def nearest(self, p):
        if self.box:
            return self.center + self.R @ np.clip(self.R.T @ (p - self.center), -self.half, self.half)
        w = p - self.a
        along = w @ self.axis
        side = w - along * self.axis
        d = sqrt(side @ side)
        return self.a + min(max(along, 0.0), self.length) * self.axis + (side if d <= self.r else side * (self.r / d))

    def way_out(self, p):
        """Normal of the nearest face for a point inside."""
        if self.box:
            q = self.R.T @ (p - self.center)
            k = int(np.argmin(self.half - np.abs(q)))
            return self.R[:, k] * (1.0 if q[k] >= 0.0 else -1.0)
        w = p - self.a
        side = w - (w @ self.axis) * self.axis
        d = sqrt(side @ side)
        return side / d if d > 1e-9 else cross(self.axis, np.array([1.0, 0.0, 0.0]) if abs(self.axis[0]) < 0.9 else np.array([0.0, 1.0, 0.0]))


def _touch(p, q, other, reach):
    """Point, normal from the other body to the hull and depth of a contact, or None. p is in the core of the hull, q the nearest in the other."""
    d = p - q
    far = sqrt(d @ d)
    if far >= reach:
        return None
    if far > 1e-9:
        n = d / far
    else:
        n = other.way_out(p)  # the core itself is in the other body
    return q + other.radius * n, n, reach - far


def meet(hull, other):
    """The gap between a placed hull and a solid or another placed hull, and all points where they touch.

    The nearest two points of two convex bodies come from going to and fro between them (alternating projections)."""
    reach = hull.radius + other.radius
    p = hull.nearest(other.nearest(hull.position))
    for _ in range(40):
        q = other.nearest(p)
        new = hull.nearest(q)
        step = new - p
        p = new
        if step @ step < (1e-3 * reach) ** 2:
            break
    q = other.nearest(p)
    first = _touch(p, q, other, reach)
    if first is None:
        return sqrt((p - q) @ (p - q)) - reach, []
    out = [first]
    for c in hull.corners:
        t = _touch(c, other.nearest(c), other, reach)
        if t is not None and np.abs(t[0] - first[0]).max() > 0.05 * reach:
            out.append(t)
    if isinstance(other, Placed):
        for c in other.corners:
            q = hull.nearest(c)
            t = _touch(q, c, other, reach)
            if t is not None and np.abs(t[0] - first[0]).max() > 0.05 * reach:
                out.append(t)
    return 0.0, out


def solve(bodies, touches, restitution, friction, slow, start=None):
    """New velocities after a contact.

    bodies: one or two times (nu, inverse mass matrix, position, R, and the vehicle if it has joints). The first is the one to which the normals point.
    touches: point, normal, depth, and the number of the link for each body with joints.
    start: nu of the bodies at the begin of the time step. Only the speed from before the step bounces, not the speed that the weight or
    the thrust gave in the step to a vehicle that rests or leans.
    Returns the changes of nu, the impulses along the normals, the speeds of the approach, and whether all points were at rest."""
    rows = []
    for point, n, _, *links in touches:
        links = links[0] if links else (0, 0)
        a = np.array([1.0, 0.0, 0.0]) if abs(n[0]) < 0.7 else np.array([0.0, 1.0, 0.0])
        t1 = a - (a @ n) * n
        t1 /= sqrt(t1 @ t1)
        for d in (n, t1, cross(n, t1)):
            row = []
            for sign, link, (_, _, x, R, *vehicle) in zip((1.0, -1.0), links, bodies):
                b, q = R.T @ d, R.T @ (point - x)
                row.append(sign * np.concatenate([b, cross(q, b), *(v.levers(link, q) @ b for v in vehicle if v.joints)]))
            rows.append(np.concatenate(row))
    J = np.array(rows)
    nu = np.concatenate([b[0] for b in bodies])
    W, k = np.zeros((nu.size, nu.size)), 0
    for b in bodies:
        n = b[0].size
        W[k:k + n, k:k + n] = b[1]
        k += n
    JW = J @ W
    A, v = JW @ J.T, J @ nu
    speed = -v[::3]
    begin = speed if start is None else np.minimum(speed, -(J @ np.concatenate(start))[::3])
    goal = np.where(begin > slow, restitution * begin, 0.0)
    p, count = np.zeros(len(J)), len(touches)
    for _ in range(PASSES):
        change = 0.0
        for i in range(count):
            k = 3 * i
            old = p[k]
            p[k] = max(0.0, old - (v[k] + A[k] @ p - goal[i]) / A[k, k])
            change = max(change, abs(p[k] - old) * A[k, k])
            limit = friction * p[k]
            for j in (k + 1, k + 2):
                if A[j, j] > 1e-9 * A[k, k]:  # else nothing can move in this direction
                    p[j] -= (v[j] + A[j] @ p) / A[j, j]
            size = sqrt(p[k + 1] ** 2 + p[k + 2] ** 2)
            if size > limit:
                p[k + 1:k + 3] *= limit / size if size > 0.0 else 0.0
        if change < 1e-7:
            break
    return JW.T @ p, p[::3], speed, bool(np.all(begin <= slow))


class Contact:
    """The contacts of one vehicle with the ground and with structures, and the list of all its contacts."""

    def __init__(self, vehicle, world=None, restitution: float = 0.2, friction: float = 0.4):
        if not 0.0 <= restitution <= 1.0 or friction < 0.0:
            raise ValueError('contact: restitution must be between 0 and 1, and friction not below 0')
        self.hull = Chain(vehicle) if vehicle.joints else Frame(vehicle) if vehicle.kind == 'platform' else Hull(vehicle)
        self.world, self.restitution, self.friction = world, restitution, friction
        self.fixed = False  # True for a vehicle that follows a given track
        r = self.hull.radius
        self.gap, self.slow = 0.004 * r, 0.02 * sqrt(9.81 * r)  # it may sink in so far, and hits slower than this do not bounce
        self.solids = self.names = None
        if world is not None and world.hard and vehicle.kind != 'platform':
            self.solids = world.barriers
            self.names = [s['name'] for shape in ('box', 'cylinder') for s in world.hard for p in s['parts'] if p['shape'] == shape and not p.get('visual')]
        self.reset()

    @classmethod
    def from_config(cls, cfg, vehicle, world):
        """cfg is the entry contact of a scenario: true, false or a dictionary."""
        if cfg is False:
            return None
        return cls(vehicle, world, **arguments(cls, {} if cfg in (None, True) else cfg, 'contact', hidden=('vehicle', 'world')))

    def reset(self):
        self.log = []  # every contact with its partner, begin, end, speed of the approach, and the largest impulse and loss of energy in one time step
        self.wait = [0, 0]  # steps until the ground and the structures can be reached
        self.pairs = {}  # the same for every other vehicle
        self.start = None  # nu, and the rates of joints, at the begin of the time step

    def apply(self, sim, start=None):
        """After a time step: stop the vehicle at the ground and at structures. start: nu at the begin of the step."""
        self.start = start
        if self.fixed:
            return
        touches = {}
        for k, find in enumerate((self._ground, self._structures)):
            if self.wait[k] > 0:
                self.wait[k] -= 1
                continue
            free, found = find(sim)
            self.wait[k] = _steps(free, sim.nu, sim.dt)
            for name, t in found:
                touches.setdefault(name, []).append(t)
        if touches:
            self._stop(sim, touches)

    def _ground(self, sim):
        if not isinstance(self.hull, Chain):
            return self._ground_below(sim, sim.position + self.hull.keel @ sim.R.T, 0)
        found = [self._ground_below(sim, p.position + np.vstack([p.hull.keel, p.hull.keel * [1.0, 1.0, -1.0]]) @ p.R.T, i) for i, p in parts(sim)]
        return min(f for f, _ in found), [t for _, out in found for t in out]

    def _ground_below(self, sim, x, link):
        r = self.hull.radius
        hills = self.world is not None and self.world.terrain is not None
        free = (-self.world.height(x[:, 0], x[:, 1]) if hills else sim.ocean.depth_at(x[0, 0], x[0, 1])) - x[:, 2]
        low = float(free.min())
        if low > r:
            return (0.5 if hills else 1.0) * (low - r), []  # half of it for ground that rises steeply
        out = []
        for p, f in zip(x, free):
            if f < r:
                n = self._up(p)
                depth = r + f * n[2]
                if depth > 0.0:
                    out.append(('ground', (p - (r - depth) * n, n, depth, (link,))))
        return 0.0, out

    def _up(self, p):
        """Normal of the ground, it points up."""
        w = self.world
        if w is None or w.terrain is None:
            return np.array([0.0, 0.0, -1.0])
        e = 0.5 * w.terrain.spacing
        n = np.array([float(w.height(p[0] - e, p[1]) - w.height(p[0] + e, p[1])) / (2.0 * e),
                      float(w.height(p[0], p[1] - e) - w.height(p[0], p[1] + e)) / (2.0 * e), -1.0])
        return n / sqrt(n @ n)

    def _structures(self, sim):
        if self.solids is None or not len(self.solids):
            return np.inf, []
        far = self.solids.reaches(sim.position) - self.hull.reach
        near = np.flatnonzero(far < 0.0)
        if not near.size:
            return float(far.min()), []
        out, free = [], float(far[far >= 0.0].min(initial=np.inf))
        for link, hull in parts(sim):
            for k in near:
                gap, touches = meet(hull, Solid(self.solids, k))
                free = min(free, gap)
                out += [(self.names[k], (*t, (link,))) for t in touches]
        return free, out

    def _stop(self, sim, touches):
        points = [t for part in touches.values() for t in part]
        before = _speeds(sim)
        change, p, speed, rest = solve([(before, _inverse(sim.vehicle), sim.position, sim.R, sim.vehicle)], points, self.restitution, self.friction, self.slow,
                                       None if self.start is None else [self.start])
        _change(sim, change, rest)
        sim.position = sim.position + _shift(points, self.gap)
        lost = energy(sim.vehicle, before) - energy(sim.vehicle, _speeds(sim))
        k = 0
        for name, part in touches.items():
            n = len(part)
            self.note(name, sim, float(speed[k:k + n].max()), float(p[k:k + n].sum()), lost)
            k += n

    def note(self, name, sim, speed, impulse, lost):
        """Continue the last contact with this partner, or begin a new one."""
        for c in reversed(self.log):
            if c['with'] == name and sim.t - c['end'] < 0.5:
                c.update(end=sim.t, speed=max(c['speed'], speed), impulse=max(c['impulse'], impulse), energy=max(c['energy'], lost))
                return
        self.log.append({'with': name, 'start': sim.t, 'end': sim.t, 'speed': speed, 'impulse': impulse, 'energy': max(lost, 0.0)})


def _speeds(sim):
    """nu, and for a robot with joints also their rates."""
    m = sim.vehicle.joints
    return np.concatenate([sim.nu, sim.vehicle.inner[m:]]) if m else sim.nu


def _inverse(vehicle):
    return vehicle.inverse if vehicle.joints else vehicle.Minv


def _change(sim, change, rest):
    """Give a vehicle the change of its nu. At rest the force of the contact acted during the whole time step and not only at its end,
    so it also takes back half of change * dt of the way. Without this a vehicle on the ground creeps along with the current."""
    m = sim.vehicle.joints
    if m:
        change, rates = change[:6], change[6:]
        inner = sim.vehicle.inner.copy()
        inner[m:] += rates
        inner[:m] += 0.5 * sim.dt * rates if rest else 0.0
        sim.vehicle.inner = sim.vehicle.settle(inner)
    if rest:
        sim.position = sim.position + 0.5 * sim.dt * (sim.R @ change[:3])
        q = sim.quaternion + 0.5 * sim.dt * quaternion_rate(sim.quaternion, change[3:])
        sim.quaternion = q / sqrt(q @ q)
    sim.nu = sim.nu + change
    sim.nu_dot = sim.nu_dot + change / sim.dt  # the accelerometer feels the hit


def _shift(touches, gap):
    """The way that brings the hull out of the other body, but for a small gap that keeps the contact."""
    out = np.zeros(3)
    for _ in range(5):
        for _, n, depth, _ in touches:
            out += max(0.0, 0.3 * (depth - gap) - n @ out) * n
    return out


def _steps(gap, nu, dt, other=0.0):
    """How many time steps a vehicle surely needs for a gap: its speed may grow by 2 m/s in the time, at most one second."""
    return int(min(0.8 * gap / ((sqrt(nu[:3] @ nu[:3]) + other + 2.0) * dt), 1.0 / dt)) if gap > 0.0 else 0


def energy(vehicle, nu):
    """Kinetic energy in J with the water that moves along."""
    return 0.5 * float(nu @ (np.linalg.solve(vehicle.inverse, nu) if vehicle.joints else vehicle.mass_matrix @ nu))


def _near(sim, solids):
    """Smallest gap between a vehicle and some solids, and the touches: point, normal to the vehicle, depth, link and number of the solid."""
    if not len(solids):
        return np.inf, []
    far = solids.reaches(sim.position) - sim.contact.hull.reach
    out, free = [], float(far[far >= 0.0].min(initial=np.inf))
    for k in np.flatnonzero(far < 0.0):
        for link, hull in parts(sim):
            gap, touches = meet(hull, Solid(solids, k))
            free = min(free, gap)
            out += [(*t, link, k) for t in touches]
    return free, out


def _with_lines(able):
    """Contacts of vehicles with mooring lines. A line counts as fixed for the vehicle: it is heavy or tight. The line does not feel the vehicle."""
    for owner, m in able:
        if m.mooring is None:
            continue
        for name, s in able:
            if s is m or s.contact.fixed or s.vehicle.airborne or isinstance(s.contact.hull, Frame):
                continue
            key = owner, 'lines'
            if s.contact.pairs.get(key, 0) > 0:
                s.contact.pairs[key] -= 1
                continue
            lines = Solids.of_lines(m)
            gap, found = _near(s, lines)
            s.contact.pairs[key] = _steps(gap, s.nu, s.dt, 1.0)
            if found:
                s.contact._stop(s, _by_name(found, lambda k: f'{owner} line {lines.of[k] + 1}'))


def _by_name(found, name):
    out = {}
    for p, n, depth, link, k in found:
        out.setdefault(name(k), []).append((p, n, depth, (link,)))
    return out


def between(simulators):
    """After a time step of all vehicles: contacts of two vehicles. simulators: name and simulator of every vehicle."""
    able = [(n, s) for n, s in simulators if s.contact is not None and s.capsized is None]
    if len(able) < 2:
        return
    if any(s.mooring is not None for _, s in able):
        _with_lines(able)
    x = np.array([s.position for _, s in able])
    reach = np.array([s.contact.hull.reach for _, s in able])
    i, j = np.triu_indices(len(able), 1)
    d = x[i] - x[j]
    for k in np.flatnonzero((d * d).sum(1) < (reach[i] + reach[j]) ** 2):
        (na, a), (nb, b) = able[i[k]], able[j[k]]
        wait = a.contact.pairs.get(nb, 0)
        if wait > 0 or a.contact.fixed and b.contact.fixed:
            a.contact.pairs[nb] = wait - 1
            continue
        gap, points, fast = np.inf, [], 0.0
        frames = [isinstance(s.contact.hull, Frame) for s in (a, b)]
        if all(frames):
            continue
        if any(frames):
            rig, boat, sign = (a, b, -1.0) if frames[0] else (b, a, 1.0)
            gap, found = _near(boat, Solids.of_platform(rig))
            points = [(p, sign * n, depth, (link, 0)[::int(sign)]) for p, n, depth, link, _ in found]
            fast = 0.0 if rig.vehicle.turbine is None else rig.vehicle.turbine.speed * rig.vehicle.turbine.radius
        else:
            for m, p in parts(a):
                for n, q in parts(b):
                    free, found = meet(p, q)
                    gap = min(gap, free)
                    points += [(*t, (m, n)) for t in found]
        for s, other, sign in ((a, b, 1.0), (b, a, -1.0)):  # the feet of a drone on the deck of a boat
            if other.pad is not None and s.vehicle.kind == 'drone':
                free, found = other.pad.meet(s)
                gap = min(gap, free)
                points += [(p, sign * n, depth, links) for p, n, depth, links in found]
        a.contact.pairs[nb] = _steps(gap, a.nu, a.dt, sqrt(b.nu[:3] @ b.nu[:3]) + fast)
        if not points:
            continue
        speeds = [_speeds(s) for s in (a, b)]
        inverse = [np.zeros((v.size, v.size)) if s.contact.fixed else _inverse(s.vehicle) for s, v in zip((a, b), speeds)]
        change, p, speed, rest = solve([(v, m, s.position, s.R, s.vehicle) for s, v, m in zip((a, b), speeds, inverse)], points,
                                       min(a.contact.restitution, b.contact.restitution), min(a.contact.friction, b.contact.friction),
                                       min(a.contact.slow, b.contact.slow), [v if s.contact.start is None else s.contact.start for s, v in zip((a, b), speeds)])
        before = [0.0 if s.contact.fixed else energy(s.vehicle, v) for s, v in zip((a, b), speeds)]
        way = _shift(points, min(a.contact.gap, b.contact.gap))
        share = np.array([m[:3, :3].trace() for m in inverse])
        share = share / share.sum()
        for s, sign, part, c in ((a, 1.0, share[0], change[:speeds[0].size]), (b, -1.0, share[1], change[speeds[0].size:])):
            if not s.contact.fixed:
                _change(s, c, rest)
                s.position = s.position + sign * part * way
        lost = sum(before) - sum(0.0 if s.contact.fixed else energy(s.vehicle, _speeds(s)) for s in (a, b))
        for s, name in ((a, nb), (b, na)):
            s.contact.note(name, s, float(speed.max()), float(p.sum()), lost)
