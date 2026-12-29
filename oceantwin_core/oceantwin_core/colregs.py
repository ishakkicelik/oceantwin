"""Rules of the road at sea: who has to give way, a pilot that follows the rules, and a judge that checks a run.

    vehicles:
      - name: ship
        model: container_ship
        mission: {type: follow, points: [[20000, 0]]}
        avoid: true                                   # or {distance: 1400, range: 12000}
        # avoid: {code: my_avoidance.py:MyAvoidance}  # your own method, see examples/own_avoidance.py

The rules are the International Regulations for Preventing Collisions at Sea, 1972 (COLREG), here for ships with an engine
that see each other:
  13 overtaking   who comes from more than 22.5 degrees abaft the beam of the other keeps clear
  14 head-on      both turn to starboard
  15 crossing     who has the other on the starboard side gives way and does not cross ahead of it
  16 give way     early and with a clear change
  17 stand on     keep course and speed, act when the other one does not, then not to port for a ship on the port side
   8              a change of course must be large enough to be seen
Rules for narrow channels, traffic lanes, sailing and fishing ships and for fog are not part of this.

The method looks ahead: it follows a few courses and speeds into the future and takes the best one, in the manner of T. A.
Johansen, T. Perez and A. Cristofaro (2016), "Ship collision avoidance and COLREGS compliance using simulation-based control
behavior selection with predictive hazard assessment". Weights, distances and times are our own choice. The rules give no
numbers for "nearly reciprocal", "early" and "large enough" either, the numbers for them are marked with "chosen".
"""
from math import atan2, cos, hypot, pi, radians, sin

import numpy as np

from .frames import wrap

STERN = radians(112.5)                       # rule 13: 90 + 22.5 degrees from the bow
HEAD_ON = radians(10.0)                      # chosen: courses that differ less than this from opposite are "nearly reciprocal"
CLEAR_TURN = radians(20.0)                   # chosen: smallest change of course that others can see (rule 8)
TURNS = np.radians([0, 25, -25, 35, -35, 45, -45, 60, -60, 75, -75, 90, -90, 120, -120])
PACES = (1.0, 0.6, 0.0)
CHOICES = np.array([(c, u) for u in PACES for c in TURNS])
STEPS = 60                                   # of the look ahead


def approach(p, v, q, w):
    """Time until two ships are closest and the distance then. p, q: positions, v, w: velocities (north, east)."""
    d, r = np.asarray(q, float)[:2] - np.asarray(p, float)[:2], np.asarray(w, float)[:2] - np.asarray(v, float)[:2]
    rr = float(r @ r)
    t = 0.0 if rr < 1e-9 else -float(d @ r) / rr
    return t, float(np.linalg.norm(d + max(t, 0.0) * r))


def bearing(p, course, q):
    """Direction of q seen from p, relative to the course, positive to starboard."""
    return wrap(atan2(q[1] - p[1], q[0] - p[0]) - course)


def situation(p, v, q, w):
    """What the rules say to the ship at p about the ship at q: head_on, give_way, stand_on, overtaking or overtaken."""
    a, b = atan2(v[1], v[0]), atan2(w[1], w[0])
    mine, theirs = bearing(p, a, q), bearing(q, b, p)  # where I see it, where it sees me
    if abs(theirs) > STERN and hypot(*v[:2]) > hypot(*w[:2]):
        return 'overtaking'
    if abs(mine) > STERN and hypot(*w[:2]) > hypot(*v[:2]):
        return 'overtaken'
    if abs(wrap(b - a - pi)) < HEAD_ON and abs(mine) < HEAD_ON:
        return 'head_on'
    return 'give_way' if mine > 0.0 else 'stand_on'


class Avoidance:
    """Course and speed for one vehicle when others are in the way.

    distance: how far it wants to stay away from others in m, plus half of their length
    range: how far it sees them in m
    """

    def __init__(self, vehicle, distance=None, range=None):
        control, L = vehicle.cfg['control'], float(vehicle.size[0])
        self.cruise = float(control['cruise_speed'])
        self.rate = 0.7 * float(control.get('max_yaw_rate', 0.3))
        self.lookahead = float(control.get('lookahead', 5.0 * L))
        self.distance = float(distance if distance is not None else max(8.0 * L, 30.0))              # chosen
        self.horizon = 1.2 * 0.5 * pi / self.rate + 6.0 * self.distance / self.cruise                 # chosen
        self.act = 0.5 * pi / self.rate + 2.0 * self.distance / self.cruise  # rule 17: when the other one is late
        self.range = float(range) if range is not None else 2.5 * self.horizon * self.cruise
        self.slowing = 8.0 * L / self.cruise                          # s, time constant of the speed, chosen
        self.period = max(0.2, self.horizon / 300.0)
        self.half = 0.5 * L
        self.role, self.last, self.next, self.returning = {}, None, 0.0, False
        self.said = None

    def update(self, t, position, velocity, path, speed, others, world=None):
        """What to do now: None to stay on the path, or (course over ground in rad, speed in m/s).

        position, velocity: the own ones (north, east). path: the points of the path still ahead, the first one is the place
        on the path next to the vehicle. speed: the planned one. others: {name: (position, velocity, length)}.
        """
        if t < self.next:
            return self.said
        self.next = t + self.period - 1e-9
        p, v = np.asarray(position, float)[:2], np.asarray(velocity, float)[:2]
        line = path[1] - path[0]
        leg, speed = atan2(line[1], line[0]), max(speed, 1e-3)
        heading = atan2(v[1], v[0]) if hypot(*v) > 0.1 * self.cruise else leg
        plan = speed * np.array([cos(leg), sin(leg)])
        risky, back = [], None
        for name, (q, w, length) in others.items():
            q, w = np.asarray(q, float)[:2], np.asarray(w, float)[:2]
            keep, now = self.distance + 0.5 * length, float(np.linalg.norm(np.asarray(q, float)[:2] - p))
            if now > self.range:
                self.role.pop(name, None)
                continue
            # The present way or the planned way can lead to it
            (ta, da), (tb, db) = approach(p, v, q, w), approach(p, plan, q, w)
            if name in self.role:  # the duty stays until the other one is past and clear (rule 13 d)
                if ta <= 0.0 and tb <= 0.0 and now > 0.8 * keep:
                    if back is None:  # and the way back to the path does not lead to it again
                        s = np.linspace(self.horizon / STEPS, self.horizon, STEPS)
                        back = self._along(p, heading, path, speed + (hypot(*v) - speed) * np.exp(-s / self.slowing), s[0])
                    if np.linalg.norm(back - q - s[:, None] * w, axis=1).min() > 0.95 * min(now, keep):
                        del self.role[name]
            elif (0.0 < ta < self.horizon and da < keep) or (0.0 < tb < self.horizon and db < keep):
                self.role[name] = situation(p, plan, q, w)
            if name in self.role:
                risky.append((self.role[name], q, w, keep, min([x for x in (ta, tb) if x > 0.0], default=0.0)))
        self.last = self._choose(p, heading, leg, path, speed, hypot(*v), risky, world) if risky else None
        if self.last is None:  # back to the path at an angle of up to about 35 degrees
            self.returning = self.returning and hypot(*(p - path[0])) > self.lookahead
            self.said = (self._course(p, path), speed) if self.returning else None
        else:
            self.said, self.returning = self.last, True
        return self.said

    def _choose(self, p, heading, leg, path, speed, now, risky, world):
        s = np.linspace(self.horizon / STEPS, self.horizon, STEPS)
        turn, pace = CHOICES.T
        u = pace[:, None] * speed + (now - pace[:, None] * speed) * np.exp(-s / self.slowing)
        c = heading + np.clip(((leg + turn - heading + pi) % (2 * pi) - pi)[:, None], -self.rate * s, self.rate * s)
        way = p + np.cumsum(np.stack([np.cos(c), np.sin(c)], -1) * u[..., None] * s[0], axis=1)
        for i in np.flatnonzero(turn == 0.0):  # without a turn the vehicle follows its path
            way[i] = self._along(p, heading, path, u[i], s[0])
        cost = 0.5 * np.abs(turn) + 1.5 * (1.0 - pace)
        if self.last is not None:  # rather go on than change again
            cost += 0.3 * (((np.abs((leg + turn - self.last[0] + pi) % (2 * pi) - pi) > 0.2) | (np.abs(pace * speed - self.last[1]) > 0.2 * speed))
                           & (turn != 0.0))
        soon = 1.0 - 0.5 * s / s[-1]
        # At the end the way back to the path must be free, or the other one must go away. Else both would sail side by side for ever
        end = way[:, -1]
        side = (end[:, 1] - path[0][1]) * cos(leg) - (end[:, 0] - path[0][0]) * sin(leg)
        home = leg - np.arctan2(side, np.maximum(self.lookahead, 1.5 * np.abs(side)))
        home, final = speed * np.column_stack([np.cos(home), np.sin(home)]), (way[:, -1] - way[:, -2]) / s[0]
        for role, q, w, keep, left in risky:
            if role in ('stand_on', 'overtaken') and left > self.act and not self.returning:
                continue  # rule 17: keep course and speed on the path, the other one has to act
            off = way - (q + s[:, None] * w)
            room = np.where((turn == 0.0) & (self.last is not None), 1.1 * keep, keep)[:, None]  # go back to the path only when it is really free
            lack = np.maximum(0.0, 1.0 - np.linalg.norm(off, axis=-1) / room) * soon
            worst = lack.max(axis=1)
            cost += 30.0 * worst + 20.0 * lack.mean(axis=1) + 2.0 * (worst > 0.0)
            d, r = q + s[-1] * w - end, w - home
            t = np.maximum(-np.sum(d * r, axis=1) / np.maximum(np.sum(r * r, axis=1), 1e-9), 0.0)
            near = 1.0 - np.linalg.norm(d + t[:, None] * r, axis=1) / keep
            cost += np.where(near > 0.05, 1.0 + 0.6 * near, 0.0) * np.clip(1.0 - np.linalg.norm(w - final, axis=1) / (0.6 * speed), 0.0, 1.0)
            if role in ('head_on', 'give_way', 'stand_on'):
                cost += 8.0 * (turn < 0.0)  # rules 14, 15 and 17 c
            if role == 'give_way':  # ahead of the bow of the other one, closer than three times the distance
                b = atan2(w[1], w[0])
                x, y = off[..., 0] * cos(b) + off[..., 1] * sin(b), off[..., 1] * cos(b) - off[..., 0] * sin(b)
                cost += 6.0 * np.any((np.sign(y[:, 1:]) != np.sign(y[:, :-1])) & (x[:, 1:] > 0.0) & (x[:, 1:] < 3.0 * keep), axis=1)
        if world is not None and not world.empty:
            cost += self._land(way, world)
        k = int(np.argmin(cost))
        if turn[k] == 0.0:
            return None if pace[k] == 1.0 else (self._course(p, path), float(pace[k] * speed))
        return wrap(leg + float(turn[k])), float(pace[k] * speed)

    def _course(self, p, path):
        """Course to a point of the path one lookahead further, more when the path is far away."""
        rest, a = max(self.lookahead, 1.5 * hypot(*(p - path[0]))), path[0]
        for b in path[1:]:
            d = hypot(*(b - a))
            if d >= rest:
                break
            rest, a = rest - d, b
        else:
            a, b = path[-2], path[-1]
            rest += hypot(*(b - a))
        aim = a + (b - a) * rest / hypot(*(b - a)) - p
        return atan2(aim[1], aim[0])

    def _along(self, p, course, path, speeds, dt):
        """Way of the vehicle when it follows its path."""
        out, p, path = np.zeros((len(speeds), 2)), p.copy(), [np.asarray(q, float) for q in path]
        for i, u in enumerate(speeds):
            d = path[1] - path[0]
            length = hypot(*d)
            along = float((p - path[0]) @ d) / length
            if along > length and len(path) > 2:
                path.pop(0)
            elif along > 0.0:
                path[0] = path[0] + d * min(along / length, 0.999)
            course += min(max(wrap(self._course(p, path) - course), -self.rate * dt), self.rate * dt)
            p += u * dt * np.array([cos(course), sin(course)])
            out[i] = p
        return out

    def _land(self, way, world):
        """Ways that lead over shallow ground or into a structure."""
        some = way[:, 2::5]
        n, e = some[..., 0].ravel(), some[..., 1].ravel()
        bad = np.zeros(n.size, bool)
        if world.terrain is not None:
            bad |= np.asarray(world.height(n, e)) > -1.0 - 0.1 * self.half
        if world.structures:
            bad |= world.clearance(np.column_stack([n, e, np.zeros(n.size)])) < self.half
        return 60.0 * np.any(bad.reshape(some.shape[:2]), axis=1)


def judge(result, distance=None):
    """Who met whom, who had to do what, and which rules were broken. One entry for each pair of vehicles on the surface.

    distance: a risk of collision exists when two ships on their first course would come closer than this, and the pass is
    safe when they stay farther apart than half of it. Default: 8 lengths of the longer one (chosen).
    """
    out, names = [], [n for n, a in result.agents.items() if a.sim.vehicle.on_surface and getattr(a, 'kind', None) != 'platform']
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            meeting = _meeting(result, a, b, distance)
            if meeting is not None:
                out.append(meeting)
    # Who has to give way to one ship cannot keep its course and speed for another one at the same time
    for m in out:
        for name, broken in m['broken_rules'].items():
            if any(o is not m and o['roles'].get(name) in ('head_on', 'give_way', 'overtaking') and o['time_s'] < m['closest_s'] and o['closest_s'] > m['time_s']
                   for o in out):
                broken[:] = [b for b in broken if not b.startswith('17')]
    return out


def _velocity(d):
    yaw, (u, v) = d['euler'][:, 2], d['nu'][:, :2].T
    return np.column_stack([u * np.cos(yaw) - v * np.sin(yaw), u * np.sin(yaw) + v * np.cos(yaw)])


def _meeting(result, a, b, distance):
    if all(result.agents[n].cfg.get('track') is not None for n in (a, b)):
        return None  # both only follow their tracks
    da, db = result.vehicles[a], result.vehicles[b]
    size = [float(result.agents[n].sim.vehicle.size[0]) for n in (a, b)]
    keep = distance or max(8.0 * max(size), 30.0)
    every = max(1, len(da['time']) // 2000)
    t, p, q = da['time'][::every], da['position'][::every, :2], db['position'][::every, :2]
    v, w = _velocity(da)[::every], _velocity(db)[::every]
    d, r = q - p, w - v
    rr = np.maximum(np.sum(r * r, axis=1), 1e-9)
    left = -np.sum(d * r, axis=1) / rr
    closest = np.linalg.norm(d + np.maximum(left, 0.0)[:, None] * r, axis=1)
    risk = np.flatnonzero((left > 0.0) & (closest < keep) & (rr > 1e-4))
    if not len(risk):
        return None
    k = int(risk[0])
    gap = np.linalg.norm(d, axis=1)
    m = k + int(np.argmin(gap[k:]))
    out = {'vehicles': [a, b], 'time_s': float(t[k]), 'closest_s': float(t[m]), 'distance_without_action_m': float(closest[k]),
           'distance_min_m': float(gap[m]), 'safe': bool(gap[m] >= 0.5 * keep), 'roles': {}, 'turns_deg': {}, 'broken_rules': {}}
    for me, x, y, vx, vy in ((a, p, q, v, w), (b, q, p, w, v)):
        role = situation(x[k], vx[k], y[k], vy[k])
        own = np.unwrap(np.arctan2(vx[:, 1], vx[:, 0]))
        change = own[k:m + 1] - own[k]
        speed = np.linalg.norm(vx[k:m + 1], axis=1) / max(np.linalg.norm(vx[k]), 1e-6)
        clear = np.flatnonzero((np.abs(change) >= CLEAR_TURN) | (speed < 0.7))
        first = float(change[clear[0]]) if len(clear) else float(change[np.argmax(np.abs(change))])
        most = float(change.max() if first > 0.0 else change.min())
        broken = []
        forced = result.agents[me].cfg.get('track') is not None  # it cannot do anything
        if not forced:
            rest = 1.0 - (t[k + clear[0]] - t[k]) / left[k] if len(clear) else 0.0  # share of the time that was left
            if role in ('head_on', 'give_way', 'overtaking'):
                if not len(clear):
                    if gap[m] < 0.9 * keep:
                        broken.append('8 and 16: no clear change')
                elif rest < 0.5 and gap[m] < 0.9 * keep:
                    broken.append('16: too late')
            if role in ('head_on', 'give_way') and first < -0.5 * CLEAR_TURN:
                broken.append(f"{'14' if role == 'head_on' else '15'}: turned to port")
            if role == 'give_way' and _ahead(x[k:m + 1], y[k:m + 1], vy[k:m + 1], 1.5 * keep):
                broken.append('15: crossed ahead')
            if role in ('stand_on', 'overtaken') and rest > 0.6:
                broken.append('17: did not keep course and speed')
            if not out['safe']:
                broken.append('8: passed too close')
        out['roles'][me] = 'on a track' if forced else role
        out['turns_deg'][me], out['broken_rules'][me] = float(np.degrees(most)), broken
    return out


def _ahead(x, y, w, near):
    """True when x crosses the line ahead of the ship y with the velocity w."""
    course, d = np.arctan2(w[:, 1], w[:, 0]), x - y
    along = d[:, 0] * np.cos(course) + d[:, 1] * np.sin(course)
    side = d[:, 1] * np.cos(course) - d[:, 0] * np.sin(course)
    cross = np.flatnonzero(np.sign(side[1:]) != np.sign(side[:-1])) + 1
    return bool(np.any((along[cross] > 0.0) & (along[cross] < near)))
