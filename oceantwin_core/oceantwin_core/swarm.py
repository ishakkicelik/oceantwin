"""Swarms: many vehicles that talk to each other and move as a group.

A scenario file describes a swarm like this:

    swarms:
      - name: school
        model: micro_auv
        count: 12
        start: [0, 0, 5]
        formation: {shape: wedge, spacing: 8}
        behavior: formation            # formation, flock or coverage
        link: {type: acoustic}         # acoustic, radio or ideal
        mission: {type: follow, points: [[150, 0, 8], [150, 80, 8]], speed: 1.0}
        failures: [{member: 3, time: 60}]

Every member knows only its own navigation solution and the messages it has received. With the
acoustic link one vehicle can talk at a time (time slots), sound needs its travel time, and
packets get lost. Between two messages a member predicts the others: in a formation from the plan
that all of them know, otherwise from their last velocity. A member that fails says nothing more.
Boats still see it on the radar. AUVs see it with a sonar that looks ahead, and pass below it.
A swarm of aircraft flies in a formation or as a flock, with radio. The speed of its mission is that over ground.
"""
from math import atan2, ceil, cos, exp, hypot, pi, sin, sqrt

import numpy as np

from .agent import Agent
from .entries import check
from .link import LINKS, Link
from .trajectories import lawnmower

PERIOD = 0.2  # s between two decisions
RADAR = 300.0  # m, a surface vehicle sees silent members up to this distance
SONAR = 15.0  # m, the same for an AUV, only ahead. Assumed. Both without an error


def offsets(shape, count, spacing):
    """Positions in the formation: forward, starboard and down, relative to its reference point."""
    k = np.arange(count)
    if shape == 'column':
        p = [(-i, 0, 0) for i in k]
    elif shape == 'line':
        p = [(0, i - (count - 1) / 2, 0) for i in k]
    elif shape == 'wedge':
        p = [(-0.75 * ((i + 1) // 2), 0.85 * ((i + 1) // 2) * (-1) ** i, 0) for i in k]
    elif shape == 'grid':
        n = ceil(sqrt(count))
        p = [(-(i // n), i % n - (n - 1) / 2, 0) for i in k]
    elif shape == 'circle':
        r = max(0.5, 0.5 / sin(pi / max(count, 2)))
        p = [(r * cos(2 * pi * i / count), r * sin(2 * pi * i / count), 0) for i in k]
    elif shape == 'school':  # sunflower pattern in three layers
        r, a = 0.62 * np.sqrt(k + 0.3), k * pi * (3.0 - sqrt(5.0))
        p = np.column_stack([1.5 * r * np.cos(a), r * np.sin(a), (k % 3 - 1) * 0.45])
    else:
        raise ValueError(f"unknown formation '{shape}', use column, line, wedge, grid, circle or school")
    return np.asarray(p, float) * spacing


def _rounded(path, radius):
    """Replace the corners of a path by arcs."""
    out = [path[0]]
    for a, b, c in zip(path, path[1:], path[2:]):
        u, v = (a - b)[:2], (c - b)[:2]
        lu, lv = hypot(*u), hypot(*v)
        u, v = u / lu, v / lv
        half = 0.5 * np.arccos(np.clip(u @ v, -1.0, 1.0))  # half of the inner angle
        if half > 1.55 or half < 0.05:
            out.append(b)
            continue
        cut = min(radius / np.tan(half), 0.48 * lu, 0.48 * lv)
        r = cut * np.tan(half)
        w = (u + v) / np.linalg.norm(u + v)
        center = b[:2] + w * r / sin(half)
        p, q = b[:2] + u * cut - center, b[:2] + v * cut - center
        start = atan2(p[1], p[0])
        sweep = (atan2(q[1], q[0]) - start + pi) % (2 * pi) - pi
        z0, z1 = b[2] + (a[2] - b[2]) * cut / lu, b[2] + (c[2] - b[2]) * cut / lv
        for f in np.linspace(0.0, 1.0, 13):
            t = start + f * sweep
            out.append(np.array([*(center + r * np.array([cos(t), sin(t)])), z0 + f * (z1 - z0)]))
    return np.array([*out, path[-1]])


TURNS = np.radians([0, 10, -10, 20, -20, 30, -30, 45, -45, 60, -60, 90, -90, 120, -120])
CHOICES = np.array([(c, u) for u in (1.0, 0.5, 0.25) for c in TURNS] + [(0.0, 0.0)])
AHEAD = np.arange(1.0, 31.0)  # s
TURN_SHARE = 0.7  # share of the largest turning rate that the look ahead expects


def tracks(position, course, goal, speed, rate):
    """Positions at the times AHEAD of vehicles that turn from their course to a goal course."""
    turn = (np.asarray(goal) - course + pi) % (2 * pi) - pi
    c = np.asarray(course)[..., None] + np.clip(turn[..., None], -rate * AHEAD, rate * AHEAD)
    step = np.asarray(speed)[..., None, None] * np.stack([np.cos(c), np.sin(c)], axis=-1) * AHEAD[0]
    return np.asarray(position)[..., None, :2] + np.cumsum(step, axis=-2)


def give_way(position, course, goal, speed, rate, others, safe, last=(0.0, 1.0), touch=0.0, waited=0.0):
    """Smallest change of course and speed that keeps the distance `safe` to all others.

    Every choice is followed for 30 s with the turning rate of the vehicle, in the manner of
    Johansen, Perez and Cristofaro (2016). `others` are the tracks of the others. A turn to
    starboard costs less than one to port, and the last choice costs less than a new one.
    Closer than `touch` the hulls can meet. This costs more than everything else, so a vehicle
    that is already too close to another one does not try to slip past its bow.
    A vehicle that has `waited` for others accepts a longer way around them, and it goes by with less
    room, after 30 s with two thirds of `safe`. Without this it could wait for ever behind one that has failed.
    This is not a complete set of the rules of the road (COLREG).
    """
    if not len(others):
        return 0.0, 1.0
    turn, pace = CHOICES.T
    patience = 1.0 - min(waited / 30.0, 1.0)
    safe = max(safe * (2.0 + patience) / 3.0, min(safe, 1.2 * touch))
    own = tracks(np.broadcast_to(position, (len(CHOICES), len(position))), np.full(len(CHOICES), course), goal + turn, speed * pace, rate)
    d = np.linalg.norm(own[:, None] - others[None], axis=-1)
    lack = np.maximum(0.0, 1.0 - d / safe) * (1.0 - 0.5 * AHEAD / AHEAD[-1])
    worst = lack.max(axis=-1)
    cost = np.sum(20.0 * worst + 20.0 * lack.mean(axis=-1) + 2.0 * (worst > 0.0), axis=1)
    if touch > 0.0:
        cost += 200.0 * np.maximum(0.0, 1.0 - d / touch).max(axis=(1, 2))
    cost += np.abs(turn) * np.where(turn >= 0.0, 1.0, 1.3) + 1.2 * (1.0 - pace) + 0.15 * min(waited, 120.0) * (pace == 0.0)
    cost += 0.15 * np.any(np.abs(CHOICES - last) > 1e-6, axis=1)
    return tuple(float(x) for x in CHOICES[np.argmin(cost)])


class Swarm:
    keys = ('name', 'model', 'count', 'start', 'heading', 'formation', 'behavior', 'link', 'mission', 'failures',
            'navigation', 'sensors', 'gains', 'safe_distance', 'sonar')

    def __init__(self, cfg, ocean, seed, dt, world=None, first=0):
        check(cfg, self.keys, 'a swarm')
        self.name, self.count = cfg.get('name', 'swarm'), int(cfg['count'])
        self.behavior = cfg.get('behavior', 'formation')
        if self.behavior not in ('formation', 'flock', 'coverage'):
            raise ValueError(f"unknown behavior '{self.behavior}', use formation, flock or coverage")
        f = cfg.get('formation') or {}
        self.spacing = float(f.get('spacing', 8.0))
        self.offset = offsets(f.get('shape', 'wedge'), self.count, self.spacing)
        start, heading = np.asarray(cfg.get('start', [0, 0, 0]), float), np.radians(cfg.get('heading', 0.0))
        c, s = cos(heading), sin(heading)
        self.start = start
        places = start + np.column_stack([c * self.offset[:, 0] - s * self.offset[:, 1],
                                          s * self.offset[:, 0] + c * self.offset[:, 1], self.offset[:, 2]])
        self.agents = []
        for i, p in enumerate(places):
            v = {'name': f'{self.name}_{i + 1:02d}', 'model': cfg['model'], 'start': [*p[:2], p[2] if start[2] < 0.0 else max(0.0, p[2])],
                 'heading': cfg.get('heading', 0.0), 'navigation': cfg.get('navigation', 'truth')}
            if cfg.get('sensors'):
                v['sensors'] = cfg['sensors']
            self.agents.append(Agent(v, ocean, [seed, first + i], dt, world, sea_seed=seed))
        if self.agents[0].kind in ('rov', 'snake'):
            raise ValueError('a swarm needs vehicles that move forward: AUVs, USVs, ships, aircraft or drones')
        self.airborne = self.agents[0].sim.vehicle.airborne
        if self.airborne and (self.behavior == 'coverage' or (cfg.get('link') or {}).get('type', 'acoustic') == 'acoustic'):
            raise ValueError('a swarm in the air needs the behavior formation or flock and a link of the type radio or ideal')
        self.alive = np.ones(self.count, bool)
        self.failures = sorted((f['time'], f['member']) for f in cfg.get('failures') or ())
        self.link = Link(cfg.get('link'), self.count, seed,
                         float(np.hypot(*self.agents[0].sim.ocean.wind.mean)) if self.agents[0].sim.ocean.breaking else None)
        self.known = [dict() for _ in range(self.count)]
        size = float(self.agents[0].sim.vehicle.size[:2].max() if self.airborne else self.agents[0].sim.vehicle.size[0])
        safe = max(2.5 * size, 0.45 * self.spacing)
        if self.behavior == 'coverage':  # about three lengths, but boats on neighboring lanes must not disturb each other
            safe = min(3.1 * size, 0.9 * float((cfg.get('mission') or {}).get('spacing', np.inf)))
        self.safe = cfg.get('safe_distance', safe)
        self.touch = min(1.5 * size, 0.8 * self.safe)  # m between the middles, closer than this two hulls can meet
        self.sonar = float(cfg.get('sonar', SONAR))
        self.world, self.on_surface = world, self.agents[0].sim.vehicle.on_surface
        self.gains = {'position': 0.12, 'separation': 0.6, 'alignment': 0.35, 'cohesion': 0.05, **(cfg.get('gains') or {})}
        self.speed = (cfg.get('mission') or {}).get('speed') or self.agents[0].pilot.cruise
        self.top = 1.35 * self.speed
        self.rate = TURN_SHARE * self._limit()  # turning rate for the look ahead
        self.every = max(1, round(PERIOD / dt))
        self.error, self.reference = [], None
        turn = self.count * self.link.slot  # s until the same member talks again
        self.ahead, self.memory = max(15.0, 1.5 * turn), max(60.0, 3.0 * turn)  # s, longest prediction and longest silence
        self.slots = {}  # places of all members at the times of the decisions
        self._mission(dict(cfg['mission']), start)

    def _limit(self):
        """Largest turn rate of a member in rad/s."""
        pilot = self.agents[0].pilot
        return pilot.turn_rate_at(self.speed) if self.airborne else pilot.cfg.get('max_yaw_rate', 0.3)

    def _mission(self, m, start):
        kind = m.pop('type')
        m.pop('speed', None)
        self.lanes = []
        if self.behavior == 'coverage':
            if kind != 'survey':
                raise ValueError('coverage needs a mission of the type survey')
            m['heading'] = np.radians(m.get('heading', 0.0))
            p = [np.asarray(x[:3], float) for x in lawnmower(**m)]
            self.lanes = [(p[k], p[k + 1]) for k in range(0, len(p) - 1, 2)]
            self.todo, self.done = list(range(len(self.lanes))), []
            self.job = [None] * self.count
            self.berth = {}  # places where members wait that have nothing to do
            self.waited = np.zeros(self.count)  # s that a member has stopped for others
            path = np.array(p)
        else:
            if kind != 'follow':
                raise ValueError('formation and flock need a mission of the type follow')
            path = np.array([start, *[p[:3] for p in m['points']]], float)
        for a in self.agents:
            a.path = None
        self.path = path
        if self.behavior != 'coverage':
            # The outer members must keep up in a turn, and the inner ones must be able to turn.
            limit = self._limit()
            arm = float(np.linalg.norm(self.offset[:, :2], axis=1).max())
            self.path = _rounded(path, max(arm / 0.3, 1.6 * self.speed / limit))
            # Vehicles that cannot stop wait on a circle.
            self.circle = max(self.agents[0].pilot.cfg.get('loiter_radius', 0.0), 1.6 * self.speed / limit)
            self.stops = 'loiter_radius' not in self.agents[0].pilot.cfg
        self.s = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(self.path, axis=0), axis=1))])
        self.length = float(self.s[-1])
        self.finish_time = None

    def _point(self, s):
        """Reference point at the distance s along the path, course and turn per metre."""
        p = np.array([np.interp(s, self.s, self.path[:, k]) for k in range(3)])
        h = 0.5 * self.spacing
        ends = [np.array([np.interp(q, self.s, self.path[:, k]) for k in range(2)])
                for q in (max(0.0, s - h), s, min(self.length, s + h))]
        a, b = ends[1] - ends[0], ends[2] - ends[1]
        if hypot(*a) < 1e-6:
            a = b
        if hypot(*b) < 1e-6:
            b = a
        ca, cb = atan2(a[1], a[0]), atan2(b[1], b[0])
        turn = (cb - ca + pi) % (2 * pi) - pi
        return p, ca + 0.5 * turn, turn / h

    def step(self, t, step):
        """Send, receive and set the course and speed of every member."""
        while self.failures and t >= self.failures[0][0]:
            _, i = self.failures.pop(0)
            self.alive[i] = False
            self.agents[i].pilot.stop()
            if self.behavior == 'coverage' and self.job[i] is not None:
                self.todo.append(self.job[i])
                self.job[i] = None
        if step % self.every:
            return
        states = [a.state for a in self.agents]
        velocity = [s.R @ s.nu[:3] for s in states]

        def report(i):
            return t, states[i].position.copy(), velocity[i].copy(), self._intention(i, velocity[i])
        truth = [a.sim.position for a in self.agents]
        for j, i, message in self.link.step(t, report, truth, self.alive):
            self.known[j][i] = message
        if self.behavior == 'coverage':
            self._coverage(t, states)
            return
        reach = self.speed * t
        point, angle, turn = self._point(min(reach, self.length))
        d, rate = np.array([cos(angle), sin(angle)]), turn * self.speed
        moving = reach < self.length
        if not moving:
            self.finish_time = t if self.finish_time is None else self.finish_time
            if not self.stops:  # all go around on equal circles side by side, so that their distances stay
                a, r, rate = angle + (reach - self.length) / self.circle, self.circle, 0.0
                point = point + np.array([r * (sin(a) - sin(angle)), r * (cos(angle) - cos(a)), 0.0])
                d = np.array([cos(a), sin(a)])
        self.reference = point
        self.slots[t] = np.array([self._slot(i, point, angle) for i in range(self.count)])
        while next(iter(self.slots)) < t - self.memory - PERIOD:
            del self.slots[next(iter(self.slots))]
        errors = []
        for i, (a, s) in enumerate(zip(self.agents, states)):
            if not self.alive[i]:
                continue
            if not moving and self.stops:
                if a.pilot.status.mode == 'course':
                    a.pilot.go_to(self._slot(i, point, angle), speed=self.speed)
                continue
            v, depth = (self._formation if self.behavior == 'formation' else self._flock)(i, t, s, velocity[i], point, d, angle, rate)
            speed = float(np.clip(hypot(*v), 0.35 * self.speed, self.top))
            if self.airborne:  # the autopilot of an aircraft with wings holds the speed through the air
                over = v * speed / max(hypot(*v), 1e-9)
                a.pilot.keep_course(atan2(v[1], v[0]), hypot(*(over - a.pilot.wind)) if a.kind == 'plane' else speed, depth)
            else:
                a.pilot.keep_course(atan2(v[1], v[0]), speed, max(self._clear(s, depth), 0.0))
            errors.append(np.linalg.norm((self.slots[t][i] - a.sim.position)[:2]))
        if errors and moving:
            self.error.append((t, float(np.sqrt(np.mean(np.square(errors))))))

    def _slot(self, i, point, angle):
        x, y, z = self.offset[i]
        return point + [x * cos(angle) - y * sin(angle), x * sin(angle) + y * cos(angle), z if point[2] != 0.0 else 0.0]

    def _others(self, i, t):
        """Predicted positions and last velocities of the members that were not silent for too long.

        In a formation a member moves with its place, and the distance to it fades as in _formation."""
        heard = []
        for j, (t0, p, v, _) in self.known[i].items():
            if t - t0 < self.memory:
                if self.behavior == 'formation':
                    heard.append((self.slots[t][j] + (p - self.slots[t0][j]) * exp(-self.gains['position'] * (t - t0)), v))
                else:
                    heard.append((p + v * min(t - t0, self.ahead), v))
        return (np.array([h[0] for h in heard]).reshape(-1, 3), np.array([h[1] for h in heard]).reshape(-1, 3))

    def _silent(self):
        """True positions of the failed members."""
        return [a.sim.position for a, alive in zip(self.agents, self.alive) if not alive]

    def _clear(self, s, depth):
        """Depth that passes two lengths below a silent member ahead, or above it when the seabed or the member itself is too low."""
        size = float(self.agents[0].sim.vehicle.size[0])
        gap, bow = 2.0 * size, s.R[:2, 0] / max(hypot(*s.R[:2, 0]), 1e-6)
        for p in [] if self.on_surface else self._silent():
            d = p - s.position
            ahead, side = float(bow @ d[:2]), abs(float(bow[0] * d[1] - bow[1] * d[0]))
            if -1.5 * size < ahead < self.sonar and side < 0.6 * max(ahead, 0.0) + 2.0 * size and abs(p[2] - depth) < gap:
                low = np.inf if self.world is None else -float(self.world.height(p[0], p[1])) - gap
                depth = p[2] - gap if p[2] > depth + 0.5 * gap or p[2] + gap > low else p[2] + gap
        return depth

    def _apart(self, position, others):
        """Velocity away from members that are too close."""
        v = np.zeros(2)
        for p in [*others, *(self._silent() if self.on_surface else ())]:
            d = position - p
            r = max(float(np.linalg.norm(d)), 0.1)
            if r < self.safe:
                flat = max(hypot(d[0], d[1]), 0.1)
                v += self.gains['separation'] * self.speed * (self.safe / r - 1.0) * d[:2] / flat
        return v

    def _formation(self, i, t, s, own, point, d, angle, rate):
        slot = self._slot(i, point, angle)
        arm = slot[:2] - point[:2]
        v = self.speed * d + rate * np.array([-arm[1], arm[0]])
        pull = self.gains['position'] * (slot[:2] - s.position[:2])
        size = hypot(*pull)
        pull *= min(1.0, 0.6 * self.speed / max(size, 1e-9))
        return v + pull + self._apart(s.position, self._others(i, t)[0]), slot[2]

    def _flock(self, i, t, s, own, point, d, angle, rate):
        """Separation, alignment and cohesion with the known neighbors, and a common goal."""
        others, speeds = self._others(i, t)
        v = self.speed * d
        near = np.linalg.norm(others - s.position, axis=1) < 3.5 * self.spacing if len(others) else []
        if np.any(near):
            v = v + self.gains['alignment'] * (speeds[near][:, :2].mean(0) - own[:2]) \
                + self.gains['cohesion'] * (others[near][:, :2].mean(0) - s.position[:2])
        goal = self.gains['position'] * 0.5 * (point[:2] - s.position[:2])
        goal *= min(1.0, 0.5 * self.speed / max(hypot(*goal), 1e-9))
        return v + goal + self._apart(s.position, others), point[2] + self.offset[i][2]

    def _intention(self, i, velocity):
        """Course and speed that the member wants, or None when it only drifts or stays."""
        pilot = self.agents[i].pilot
        if self.behavior != 'coverage' or pilot.status.mode != 'follow' or pilot.status.finished:
            return None
        return pilot.course + pilot.give_way[0], self.speed * pilot.give_way[1]

    def _traffic(self, i, t):
        """Expected tracks of the others. Radar shows a silent one, here without an error of the radar."""
        rows = []
        for j, (t0, p, v, plan) in self.known[i].items():
            if self.alive[j] and t - t0 < self.memory:
                rows.append((p + v * min(t - t0, self.ahead), v, plan))
        if self.agents[i].sim.vehicle.on_surface:
            for j, a in enumerate(self.agents):
                if not self.alive[j] and np.linalg.norm(a.sim.position - self.agents[i].sim.position) < RADAR:
                    rows.append((a.sim.position, a.state.R @ a.state.nu[:3], None))
        if not rows:
            return np.zeros((0, len(AHEAD), 2))
        course = np.array([atan2(v[1], v[0]) for _, v, _ in rows])
        goal = np.array([plan[0] if plan else c for (_, _, plan), c in zip(rows, course)])
        speed = np.array([plan[1] if plan else hypot(v[0], v[1]) for _, v, plan in rows])
        return tracks(np.array([p for p, _, _ in rows]), course, goal, speed, self.rate)

    def _coverage(self, t, states):
        """Every free member takes the nearest open lane, or one from a member that is still far from it.
        The assignment is made in one place."""
        for i, (a, s) in enumerate(zip(self.agents, states)):
            if not self.alive[i]:
                continue
            if self.job[i] is not None and a.pilot.status.mode == 'follow' and a.pilot.status.finished:
                self.done.append(self.job[i])
                self.job[i] = None
            if self.job[i] is None:
                p = s.position[:2]
                if self.todo:
                    k = min(self.todo, key=lambda k: self._way(k, p))
                    self.todo.remove(k)
                else:
                    k = self._take_over(p)
                if k is not None:
                    self.berth.pop(i, None)
                elif i not in self.berth:
                    self._wait(i, p)
            if self.job[i] is None and k is not None:
                self.job[i] = k
                lane = self.lanes[k]
                if np.linalg.norm(lane[1][:2] - p) < np.linalg.norm(lane[0][:2] - p):
                    lane = lane[::-1]
                a.pilot.follow(lane, self.speed)
            if a.pilot.status.mode == 'follow' and not a.pilot.status.finished:
                v = s.R @ s.nu[:3]
                course = atan2(v[1], v[0]) if hypot(v[0], v[1]) > 0.3 else atan2(s.R[1, 0], s.R[0, 0])
                a.pilot.give_way = give_way(s.position, course, a.pilot.course, self.speed, self.rate,
                                            self._traffic(i, t), self.safe, a.pilot.give_way, self.touch, self.waited[i])
                if a.pilot.give_way[1] == 0.0:
                    self.waited[i] += PERIOD
                elif a.pilot.give_way == (0.0, 1.0):  # the way is free again
                    self.waited[i] = 0.0
        if self.finish_time is None and len(self.done) == len(self.lanes):
            self.finish_time = t

    def _wait(self, i, p):
        """A member with nothing to do goes to a finished lane and waits there, not at the end, where the others turn."""
        places = []
        for k in self.done:
            a, b = self.lanes[k]
            inside = min(1.3 * self.safe / max(np.linalg.norm(b - a), 1e-6), 0.5)
            places += [a + inside * (b - a), b - inside * (b - a)]
        free = [q for q in places if all(np.linalg.norm(q[:2] - o[:2]) > self.safe for o in self.berth.values())]
        if free:
            self.berth[i] = min(free, key=lambda q: np.linalg.norm(q[:2] - p))
            self.agents[i].pilot.follow([self.berth[i]], self.speed)

    def _way(self, k, p):
        """Distance from the place p to the nearer end of the lane k."""
        return min(np.linalg.norm(q[:2] - p) for q in self.lanes[k])

    def _take_over(self, p):
        """A lane whose member is on its way and has more than twice as far to go as from p. That member becomes free."""
        best = None
        for j, k in enumerate(self.job):
            status = self.agents[j].pilot.status
            if k is not None and self.alive[j] and status.mode == 'follow' and not status.finished:
                rest = status.distance_to_go - np.linalg.norm(self.lanes[k][1] - self.lanes[k][0])  # to the beginning of the lane
                gain = rest - 2.0 * self._way(k, p)
                if gain > 0.0 and (best is None or gain > best[0]):
                    best = gain, j, k
        if best is None:
            return None
        _, j, k = best
        self.job[j] = None
        self.agents[j].pilot.hold()
        return k

    def metrics(self, histories):
        """Results of the group. histories maps the names to the logged arrays."""
        p = np.array([histories[a.name]['position'] for a in self.agents])
        time = histories[self.agents[0].name]['time']
        best = np.inf
        for i in range(self.count):
            for j in range(i):
                best = min(best, float(np.linalg.norm(p[i] - p[j], axis=1).min()))
        out = {'members': self.count, 'lost_members': int(np.sum(~self.alive)), 'min_distance_m': best,
               'messages_delivered': self.link.received / self.link.sent if self.link.sent else None,
               'finish_time_s': self.finish_time}
        if self.behavior == 'coverage':
            out['lanes_done'] = f'{len(self.done)}/{len(self.lanes)}'
        elif self.error:
            e = np.array(self.error)
            late = e[e[:, 0] > 0.25 * min(time[-1], self.finish_time or np.inf), 1]
            if self.behavior == 'formation':
                out['formation_error_rms_m'] = float(np.sqrt(np.mean(late ** 2)))
        return out
