"""A planner that finds its own way around quays, piles, shallow water and other vehicles.

    vehicles:
      - name: boat
        model: survey_boat
        mission: {type: follow, points: [[120, 0]]}
        planner: true                                 # or {samples: 800, clearance: 4, horizon: 30}
        # planner: {code: my_planner.py:MyPlanner}    # your own method, see examples/own_planner.py

It is model predictive path integral control (MPPI): many random plans are followed into the future, each gets a cost, and the
new plan is their mean with the weight exp(-cost/temperature). The steps are those of algorithms 1 and 2 of G. Williams, P. Drews,
B. Goldfain, J. M. Rehg and E. A. Theodorou, "Information Theoretic Model Predictive Control: Theory and Applications to
Autonomous Driving", arXiv 1707.02342, with the smoothing filter of Savitzky and Golay.

Ours are the model, the costs and all numbers: the vehicle is a point with a turn rate and a speed that follow their commands
with a delay. A hull is three circles in a row. The plan goes to the autopilot as a course and a speed, so the same planner works
for boats, ships and AUVs. Two additions to the algorithm: some plans are not random (hard to port, hard to starboard, stop), and
if the mean plan hits something while a single plan does not, the best single plan is taken, because the mean of a way to the left
and a way to the right of a pile leads into the pile.

It looks as far as its horizon. A long quay across the route or a deep dead end is too big for it, give it a route around those.
What it knows: the chart (all structures and the depth) and the true place and speed of the vehicles on the surface, which it
expects to go straight on. It does not know the rules of the road, use `avoid` for those (colregs.py).
"""
from math import exp, hypot, pi

import numpy as np

from .entries import dice
from .frames import wrap
from .guidance import distance_to_path
from .world import Solids

PIECES, SUB = 12, 4  # the plan has 12 pieces with constant commands, the model makes 4 steps in each


def _savitzky_golay(count, order):
    """Weights of the filter that puts a polynomial through `count` values and takes its value in the middle."""
    x = np.arange(count) - count // 2
    return np.linalg.pinv(np.vander(x, order + 1, increasing=True))[0]


def _distance_transform(blocked):
    """Distance from every cell to the nearest blocked cell, in cells."""
    n, m = blocked.shape
    i, far = np.arange(n)[:, None], float(n + m)
    before = np.maximum.accumulate(np.where(blocked, i, -far), axis=0)
    after = np.minimum.accumulate(np.where(blocked, i, far * 2)[::-1], axis=0)[::-1]
    g2 = np.minimum(np.minimum(i - before, after - i), far) ** 2
    gap2 = (np.arange(m)[:, None] - np.arange(m)) ** 2.0
    return np.sqrt(np.stack([(row[:, None] + gap2).min(0) for row in g2]))


class Chart:
    """Distance to the nearest thing that the vehicle must not touch, on a grid that moves with the vehicle. Not more than far."""

    def __init__(self, world, reach, cell, far, draft, under_keel, height=0.0):
        self.world, self.reach, self.cell = world, float(reach), float(cell)
        self.far = float(far)
        self.draft, self.under_keel, self.height = draft, under_keel, height  # height above the water or above the center
        self.count = 2 * int(np.ceil(1.5 * reach / cell)) + 1
        self.center = self.grid = None
        self.parts = [p for s in world.structures for p in s['parts'] if not p.get('visual')]
        self.place = np.array([p['center'] if p['shape'] == 'box' else 0.5 * (np.asarray(p['a'], float) + p['b']) for p in self.parts], float).reshape(-1, 3)
        self.size = np.array([0.5 * np.linalg.norm(p['size']) if p['shape'] == 'box' else 0.5 * np.linalg.norm(np.subtract(p['b'], p['a'])) + max(p['radius'], p['top'])
                              for p in self.parts], float)

    def look(self, position):
        """Make the grid new when the vehicle comes near its edge or changes its depth."""
        p = np.asarray(position, float)
        if self.center is not None and hypot(*(p - self.center)[:2]) < 0.45 * self.reach and abs(p[2] - self.center[2]) < 0.5:
            return
        self.center = p.copy()
        half = 0.5 * (self.count - 1) * self.cell
        self.origin = p[:2] - half
        n, e = (self.origin[i] + self.cell * np.arange(self.count) for i in (0, 1))
        grid = np.full((self.count, self.count), self.far)
        around = self.size + self.far
        some = (np.abs(self.place[:, :2] - p[:2]) < half + around[:, None]).all(1) & (np.abs(self.place[:, 2] - p[2]) < around + self.draft + self.height)
        for k in np.flatnonzero(some):  # each part only where it is near
            (i, j), (i2, j2) = ([np.searchsorted(x, c + side * around[k]) for x, c in zip((n, e), self.place[k])] for side in (-1, 1))
            if i < i2 and j < j2:
                q = np.stack(np.meshgrid(n[i:i2], e[j:j2], indexing='ij'), -1).reshape(-1, 2)
                solid = Solids([self.parts[k]])
                for z in (p[2], p[2] + 0.8 * self.draft, p[2] - self.height):  # at the center, a sill below, a low bridge above
                    grid[i:i2, j:j2] = np.minimum(grid[i:i2, j:j2], solid.distance(np.column_stack([q, np.full(len(q), z)])).reshape(i2 - i, j2 - j))
        if self.world.terrain is not None:
            shallow = np.asarray(self.world.height(*np.meshgrid(n, e, indexing='ij'))) > -(p[2] + self.draft + self.under_keel)
            if shallow.any():
                grid = np.minimum(grid, self.cell * _distance_transform(shallow))
        self.grid = grid

    def __call__(self, points):
        x = np.clip((points - self.origin) / self.cell, 0.0, self.count - 1.001)
        i = x.astype(int)
        f, g = np.moveaxis(x - i, -1, 0)
        i, j = np.moveaxis(i, -1, 0)
        flat, k = self.grid.ravel(), i * self.count + j
        return (flat[k] * (1 - f) + flat[k + self.count] * f) * (1 - g) + (flat[k + 1] * (1 - f) + flat[k + self.count + 1] * f) * g


class Mppi:
    """Course and speed for one vehicle that follows a path between obstacles.

    samples: number of plans, clearance: distance in m that it likes to keep, horizon: how far it plans in s,
    temperature: a low one takes nearly the best plan, a high one the mean of many
    """

    def __init__(self, vehicle, samples=500, clearance=None, horizon=None, temperature=0.05, seed=0):
        control, (L, B, H) = vehicle.cfg['control'], vehicle.size
        self.length, self.beam, self.draft = float(L), float(B), float(getattr(vehicle, 'draft', 0.5 * H))
        self.height = max(float(H) - self.draft, 0.0)
        self.cruise = float(control['cruise_speed'])
        self.top = 0.8 * float(control.get('max_yaw_rate', 0.3))                     # rad/s
        self.clearance = float(clearance if clearance is not None else max(L, 2.0 * B))
        self.horizon = float(horizon if horizon is not None else pi / self.top + 8.0 * L / self.cruise)
        self.lag = 1.0 / float(control.get('yaw_bandwidth', 1.0)) + 0.3              # s, delay of the turn rate
        self.slowing = 4.0 * L / self.cruise                                         # s, delay of the speed
        self.samples, self.temperature = int(samples), float(temperature)
        self.rng = dice(seed)
        self.piece = self.horizon / PIECES
        self.dt = self.piece / SUB
        self.period = max(0.2, self.horizon / 100.0)
        self.sigma = np.array([0.5 * self.top, 0.25])                                # turn rate in rad/s, share of the speed
        self.plan = np.zeros((PIECES, 2))                                            # turn rate, change of the speed as share
        self.smooth = _savitzky_golay(5, 2)
        # Turn rate and speed after each step as a sum over the commands, from the first-order delay
        steps = PIECES * SUB
        self.delay = [self._response(steps, 1.0 - exp(-self.dt / T)) for T in (self.lag, self.slowing)]
        self.next, self.said, self.chart, self.world = 0.0, None, None, None
        self.ways, self.way, self.blocked, self.t = None, None, False, 0.0            # for the pictures

    @staticmethod
    def _response(steps, a):
        k = np.arange(steps)
        gap = k[:, None] - k
        single = np.where(gap >= 0, a * (1.0 - a) ** np.maximum(gap, 0), 0.0)
        return single.reshape(steps, PIECES, SUB).sum(2).T, (1.0 - a) ** (k + 1.0)

    def update(self, t, position, course, rate, moving, path, speed, others, world=None):
        """(course over ground in rad, speed in m/s) for now.

        position: north, east, down. course, rate, moving: present course over ground, turn rate and speed. path: the points of
        the path still ahead. speed: the planned one. others: {name: (position, velocity, length)} of the vehicles on the surface.
        """
        if t < self.next:
            return self.said
        moved = self.period if self.said is None else t - self.t
        self.t, self.next = t, t + self.period - 1e-9
        speed = max(float(speed), 1e-3)
        if world is not None and self.world is not world:
            self.world = world
            reach = 1.3 * speed * self.horizon + 0.5 * self.length + 2.0 * self.clearance
            self.chart = Chart(world, reach, max(0.25 * self.beam, reach / 90.0), self.clearance + self.length,
                               self.draft, max(0.3, 0.2 * self.draft), self.height) if not world.empty else None
        p = np.asarray(position, float)
        if self.chart is not None:
            self.chart.look(p)
        # The rest of the last plan, moved by the time that has passed. The new end goes straight on with the planned speed
        f = min(moved / self.piece, 1.0)
        plan = (1.0 - f) * self.plan + f * np.vstack([self.plan[1:], np.zeros((1, 2))])
        noise = self.rng.normal(size=(self.samples, PIECES, 2)) * self.sigma
        noise[-self.samples // 10:] -= plan                  # a tenth of them around zero, to forget a plan that became bad
        noise[0] = 0.0
        for i, one in enumerate(((self.top, 0.0), (-self.top, 0.0), (0.0, -1.0), (self.top, -0.5), (-self.top, -0.5)), 1):
            noise[i] = np.array(one) - plan
        start = p[:2], float(course), float(np.clip(rate, -self.top, self.top)), max(float(moving), 0.0), speed
        goal = self._goal(path, speed * self.horizon)
        ships = [(np.asarray(q, float)[:2], np.asarray(w, float)[:2], 0.5 * float(length)) for q, w, length in others.values()] if others else []
        tried = plan + noise
        ways, courses, v = self._follow(tried, *start)
        cost, hit = self._cost(ways, courses, v, start, path, goal, ships)
        cost = cost + self.temperature * np.einsum('mc,kmc->k', plan / self.sigma ** 2, tried)
        weight = np.exp(-(cost - cost.min()) / self.temperature)
        weight /= weight.sum()
        change = np.einsum('k,kmc->mc', weight, noise)
        padded = np.vstack([change[:1], change[:1], change, change[-1:], change[-1:]])
        plan = plan + np.stack([np.convolve(padded[:, c], self.smooth[::-1], 'valid') for c in (0, 1)], -1)
        plan = np.clip(plan, [-self.top, -1.0], [self.top, 0.0])
        way, c, v = self._follow(plan[None], *start)
        best = int(np.argmin(cost))
        wrong = bool(self._cost(way, c, v, start, path, goal, ships)[1][0])
        if wrong and not hit[best]:
            plan, way = np.clip(tried[best], [-self.top, -1.0], [self.top, 0.0]), ways[best:best + 1]
        self.blocked = bool(wrong and hit[best])
        self.plan, self.way = plan, np.vstack([p[:2], way[0, 1::2]])
        order = np.argsort(cost)[:max(24, self.samples // 8)]
        self.ways = np.concatenate([np.broadcast_to(p[:2], (len(order), 1, 2)), ways[order][:, 1::2]], 1)
        # The course filter of the autopilot turns with half of the difference between the wanted and the present heading
        self.said = float(wrap(course + 2.0 * plan[0, 0])), float(max(0.0, 1.0 + plan[0, 1]) * speed)
        return self.said

    @staticmethod
    def _goal(path, distance):
        """Path up to a distance ahead, its last point is where the plans should end."""
        points, left = [np.asarray(path[0], float)[:2]], distance
        for b in path[1:]:
            a, b = points[-1], np.asarray(b, float)[:2]
            d = hypot(*(b - a))
            if d >= left:
                points.append(a + (b - a) * left / d)
                break
            points.append(b)
            left -= d
        return np.array(points)

    def _follow(self, plans, p, course, rate, moving, speed):
        """Places, courses and speeds of all plans. A plan cannot ask for more than the vehicle can do."""
        r = np.clip(plans[..., 0], -self.top, self.top)
        u = np.clip(1.0 + plans[..., 1], 0.0, 1.0) * speed
        r = r @ self.delay[0][0] + rate * self.delay[0][1]
        u = u @ self.delay[1][0] + moving * self.delay[1][1]
        c = course + np.cumsum(r, 1) * self.dt - 0.5 * r * self.dt
        return p + np.cumsum(np.stack([np.cos(c), np.sin(c)], -1) * (u * self.dt)[..., None], 1), c, u

    def _cost(self, ways, courses, speeds, start, path, goal, ships):
        """Cost of every plan, and whether it hits something. All weights are chosen."""
        p, speed = start[0], start[4]
        n, reach = ways.shape[1], speed * self.horizon
        off = distance_to_path(goal, ways.reshape(-1, 2)).reshape(ways.shape[:2]) / (self.clearance + 0.5 * self.length)
        cost = 0.4 * np.mean(np.minimum(off ** 2, 4.0), 1) + 0.3 * np.mean((1.0 - speeds / speed) ** 2, 1)
        cost += 3.0 * np.linalg.norm(ways[:, -1] - goal[-1], axis=1) / reach
        free = np.full(ways.shape[:2], np.inf)
        ahead = np.stack([np.cos(courses), np.sin(courses)], -1) * 0.5 * max(self.length - self.beam, 0.0)
        circles = [ways, ways + ahead, ways - ahead]
        if self.chart is not None:
            for q in circles:
                free = np.minimum(free, self.chart(q))
        s = self.dt * np.arange(1, n + 1)[:, None]
        for q, w, half in ships:
            # A ship is a line from its stern to its bow
            size = hypot(*w)
            along = w / size * half if size > 0.1 else np.zeros(2)
            for x in circles:
                d = x - (q + s * w)
                t = np.clip((d @ along) / max(along @ along, 1e-9), -1.0, 1.0)[..., None]
                free = np.minimum(free, np.linalg.norm(d - t * along, axis=-1) - (0.15 * half if size > 0.1 else half))
        free = free - 0.5 * self.beam
        near = np.clip(1.0 - free / self.clearance, 0.0, 1.0)
        cost += 6.0 * np.mean(near ** 2, 1) + 1.5 * near.max(1)
        inside = free <= 0.0
        hit = inside.any(1)
        first = np.where(hit, np.argmax(inside, 1), n)
        return cost + hit * (20.0 + 40.0 * (1.0 - first / n)), hit
