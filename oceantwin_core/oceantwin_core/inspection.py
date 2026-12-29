"""Inspection of a platform: an ROV follows its mooring lines with a sonar, and a boat goes around it with a lidar.

    mission: {type: inspect, of: rig, lines: [1, 2], down_to: 70, distance: 4, speed: 0.4}      an ROV
    mission: {type: inspect, of: turbine, distance: 60, laps: 1, speed: 2.0}                    a boat

ROV       It knows the drawing of the mooring: anchors, fairleads, lengths and weights, and the platform tells its place through the cable.
          The horizontal fan of the sonar cuts the line in one point at the depth of the ROV. The points beside the drawing move the
          reference, so the ROV stays at the distance from the line that is really there. The tension comes from the shape: a line at rest
          has only one tension for each shape (Irvine, Cable Structures, 1981). The anchor of the drawing is moved along the line until the
          drawn line goes through the measured points, and the tension of this line at the platform is the result. The same shape
          can come from an anchor that slipped or from a line that is too long, so the slip is only one possible reason.
boat      It goes around the platform on a circle. The place of the platform comes from its AIS or from itself. The lidar watches the distance:
          the boat turns away from everything that is nearer than 70 % of the entry distance. Results are the share of the platform
          that was seen, and the lean of the tower. For the lean, the axis of a cone with the diameters of the drawing is fitted to the points
          of every scan, and the mean of all scans is the result.

The results are compared with the truth of the simulation. The vehicle itself uses only its sensors, its navigation, the drawing and the place that
the platform tells. Waves move the lines and the platform during the measurement, so a result is a mean over that time.
Assumed: the limits of the filters, and the alarm for a line with less than 80 % of its tension in the drawing.
"""
from math import atan2, cos, hypot, pi, radians, sin, sqrt

import numpy as np

from .frames import euler_from_rotation, wrap
from .mooring import at_rest, shape
from .trajectories import Reference
from .world import Solids


class Goal:
    """A reference that runs after a moving goal with a limited speed and acceleration."""

    def __init__(self, here, speed, pace=0.6, push=0.15, turn=0.25):
        self.eta, self.rate, self.t = np.array(here, float), np.zeros(6), 0.0
        self.eta[3:5] = 0.0
        self.speed, self.pace, self.push, self.turn = speed, pace, push, turn
        self.goal, self.flow = self.eta.copy(), np.zeros(6)

    def set(self, place, yaw, velocity=(0.0, 0.0, 0.0)):
        self.goal[:3], self.goal[5], self.flow[:3] = place, yaw, velocity

    def __call__(self, t):
        h, self.t = t - self.t, t
        d = self.goal - self.eta
        d[5] = wrap(d[5])
        w, wanted = self.pace, self.flow + 0.5 * self.pace * d
        for part, most in ((slice(0, 3), self.speed), (slice(5, 6), self.turn)):
            n = sqrt(wanted[part] @ wanted[part])
            wanted[part] *= min(1.0, most / max(n, 1e-9))
        a = 2.0 * w * (wanted - self.rate)
        for part, most in ((slice(0, 3), self.push), (slice(5, 6), 0.1)):
            n = sqrt(a[part] @ a[part])
            a[part] *= min(1.0, most / max(n, 1e-9))
        self.rate = self.rate + h * a
        self.eta = self.eta + h * self.rate
        return Reference(self.eta.copy(), self.rate.copy(), a)


class _Inspection:
    """Common to both: the platform, the events and the end."""

    def __init__(self, agent, of):
        self.agent, self.rig_name, self.rig = agent, of, None
        self.finished = self.failed = False
        self.found, self.doing, self.events = None, 'approach', {}

    def join(self, agents):
        if self.rig_name not in agents or agents[self.rig_name].kind != 'platform':
            raise ValueError(f"{self.agent.name}: the mission inspect needs a platform, but there is no platform with the name '{self.rig_name}'")
        self.rig = agents[self.rig_name]

    def route(self, start):
        return np.array([start, start], float)

    def _go(self, doing, t, event=None):
        self.doing = doing
        self.events.setdefault(event or doing, t)


class LineInspection(_Inspection):
    """The mission of the ROV."""

    def __init__(self, agent, of: str, lines: tuple = (), down_to: float = None, start_at: float = None, distance: float = 4.0, alarm: float = 0.8, speed: float = None):
        """lines: numbers of the lines, the first is 1. down_to, start_at: depths in m. distance: m from the ROV to the line. alarm: share of the tension of the drawing."""
        super().__init__(agent, of)
        if 'sonar' not in agent.sensors.settings:
            raise ValueError(f'{agent.name}: the mission inspect needs the sensor sonar')
        self.numbers, self.low, self.high, self.distance, self.alarm = [int(k) for k in lines], down_to, start_at, distance, alarm
        self.speed = speed or 0.4
        self.job, self.goal, self.z, self.shift, self.contact, self.last = 0, None, None, np.zeros(2), -np.inf, None
        self.clouds, self.results, self.true, self.near, self.wait, self.drawn = [], [], [], np.inf, -np.inf, None

    def join(self, agents):
        super().join(agents)
        m = self.mooring = self.rig.sim.mooring
        if m is None:
            raise ValueError(f'{self.agent.name}: {self.rig_name} has no mooring lines to inspect')
        self.numbers = self.numbers or list(range(1, len(m.lines) + 1))
        for k in self.numbers:
            if not 1 <= k <= len(m.lines):
                raise ValueError(f'{self.agent.name}: there is no line {k}, {self.rig_name} has {len(m.lines)}')
        self.clouds = [[] for _ in self.numbers]

    # the drawing

    def _ends(self, k):
        """Fairlead at the place that the platform tells, and the anchor of the drawing."""
        line, s = self.mooring.lines[k], self.rig.state
        return s.position + s.R @ line.at, line.design

    def _drawing(self, k, slip=0.0):
        """Points of the line from the fairlead down to the seabed, as in the drawing or with a slipped anchor. Also the horizontal and vertical pull."""
        top, anchor = self._ends(k)
        return top, *self._shape(k, np.hypot(*(anchor - top)[:2]) - slip, anchor[2] - top[2], (anchor - top)[:2])

    def _shape(self, k, x, z, way):
        line = self.mooring.lines[k]
        H, V, _ = at_rest(x, z, line.static, line.ground)
        s = shape(H, V, line.static, line.ground, np.linspace(0.0, line.length, 240))
        hangs = np.concatenate([[True], np.diff(s[:, 1]) > 1e-6])
        return s[hangs], np.asarray(way) / np.hypot(*way), H, V

    def _cut(self, k, z):
        """Where the drawn line passes the depth z: north and east, the way along the line in the horizontal, and its slope (down per m along the horizontal)."""
        top, s, e, _, _ = self.drawn
        u = float(np.interp(z - top[2], s[:, 1], s[:, 0]))
        i = min(max(int(np.searchsorted(s[:, 1], z - top[2])), 1), len(s) - 1)
        d = s[i] - s[i - 1]
        return top[:2] + u * e, e, float(d[1] / max(d[0], 1e-9))

    # the way

    def _begin(self, sim, state):
        """Next line: which side, and from which depth to which."""
        k = self.k = self.numbers[self.job] - 1
        self.drawn = self._drawing(k)
        top, s, e, _, _ = self.drawn
        self.shift, self.contact, self.true, self.wait = np.zeros(2), -np.inf, [], sim.t
        first = self.high if self.high is not None else top[2] + 12.0
        bottom = top[2] + s[-1, 1]
        last = min(self.low if self.low is not None else 0.6 * bottom, bottom - 3.0)
        if last <= first:
            raise ValueError(f'{self.agent.name}: down_to must be deeper than {first:.0f} m')
        self.z, self.to = (first, last) if self.job % 2 == 0 else (last, first)
        n = np.array([-e[1], e[0]])
        # Between two lines the ROV stays on the side of the other one, so that it never crosses a line with its cable
        other = self.job + 1 if self.job + 1 < len(self.numbers) else self.job - 1
        if len(self.numbers) > 1:
            f, a = self._ends(self.numbers[other] - 1)
            side = (0.5 * (f + a) - 0.5 * sum(self._ends(k)))[:2] @ n
        else:
            side = (state.position[:2] - self._cut(k, self.z)[0]) @ n
        self.side = n if side >= 0.0 else -n

    def update(self, pilot, state, sim):
        t = sim.t
        self._judge(sim)
        if self.finished:
            return
        if self.goal is None:
            self.goal = Goal([*state.position, *euler_from_rotation(state.R)], 1.5 * self.speed)
            self._begin(sim, state)
            pilot.track(self.goal)
            self.clock, self.events['approach'] = t, t
        h, self.clock = t - self.clock, t
        if t - self.wait >= 1.0:  # the platform moves
            self.drawn, self.wait = self._drawing(self.k), t
        self._look(state, sim)
        place, e, slope = self._cut(self.k, self.z)
        seen, velocity = t - self.contact < 3.0, np.zeros(3)
        goal = np.array([*(place + self.shift + self.distance * self.side), self.z])
        far = sqrt((goal - state.position) @ (goal - state.position))
        if self.doing in ('approach', 'transit'):
            if far < 1.0 and seen and t - self.found_at > 5.0:
                self._go('follow', t, f'line {self.k + 1}')
        elif self.doing == 'follow':
            way = 1.0 if self.to > self.z else -1.0
            pace = self.speed * (1.0 if seen and far < 1.5 else 0.3 if far < 1.5 else 0.0)
            down = way * pace * slope / sqrt(1.0 + slope * slope)
            self.z += down * h
            velocity = np.array([*(down / slope * e), down])
            self.true.append(self.mooring.tension[self.k, 0])
            if way * (self.to - self.z) <= 0.0:
                self._result(t)
                self.job += 1
                if self.job == len(self.numbers):
                    self.finished = True
                    self._go('done', t)
                    pilot.hold()
                    return
                self._begin(sim, state)
                self._go('transit', t)
                return
        self.goal.set(goal, atan2(-self.side[1], -self.side[0]), velocity)

    found_at = np.inf

    def _look(self, state, sim):
        """The cut of the sonar fan with the line."""
        scan = self.agent.measurements.get('sonar')
        if scan is None or not len(scan['points']):
            return
        p = scan['points']
        far = np.linalg.norm(p, axis=1)
        width = self.mooring.lines[self.k].pieces[-1]['width']
        q = state.position + (p * (1.0 + 0.5 * width / np.maximum(far, 0.1))[:, None]) @ state.R.T  # to the middle of the line
        top, s, e, _, _ = self.drawn
        drawn = top[:2] + np.interp(q[:, 2] - top[2], s[:, 1], s[:, 0])[:, None] * e
        off = q[:, :2] - drawn
        known = sim.t - self.contact < 10.0
        d = np.linalg.norm(off - self.shift, axis=1)
        near = d < (1.5 if known else 8.0)
        if near.any():  # the group next to the best one, not the hull behind it
            near &= np.linalg.norm(q - q[np.argmin(d)], axis=1) < 0.6
        if not near.any() or near.sum() > 40:
            return
        middle = np.median(off[near], 0)
        self.shift = middle if not known else self.shift + 0.3 * (middle - self.shift)
        if not known:
            self.found_at = sim.t
        self.contact = sim.t
        if self.doing == 'follow':
            point = np.median(q[near], 0)
            self.clouds[self.job].append([sim.t, *point, *top])

    # the result

    def _result(self, t):
        """The tension from the shape that the points show."""
        k, c = self.k, np.array(self.clouds[self.job]).reshape(-1, 7)
        out = {'line': k + 1, 'points': len(c), 'depth_m': [float(c[:, 3].min()), float(c[:, 3].max())] if len(c) else None}
        self.results.append(out)
        if len(c) < 10:
            return
        top, anchor = c[:, 4:7].mean(0), self.mooring.lines[k].design
        x, z, way = np.hypot(*(anchor - top)[:2]), anchor[2] - top[2], (anchor - top)[:2]
        u = np.linalg.norm(c[:, 1:3] - c[:, 4:6], axis=1)
        down = c[:, 3] - c[:, 6]

        def miss(slip):
            s, _, H, V = self._shape(k, x - slip, z, way)
            return u - np.interp(down, s[:, 1], s[:, 0]), hypot(H, V)
        slip = 0.0
        for _ in range(12):  # Gauss-Newton with one unknown
            r, _ = miss(slip)
            J = (miss(slip + 0.05)[0] - miss(slip - 0.05)[0]) / 0.1
            step = -float(J @ r) / max(float(J @ J), 1e-12)
            slip += min(max(step, -5.0), 5.0)
            if abs(step) < 1e-4:
                break
        r, tension = miss(slip)
        drawn, true = miss(0.0)[1], float(np.mean(self.true))
        out.update(tension_kN=tension / 1e3, tension_in_drawing_kN=drawn / 1e3, true_tension_kN=true / 1e3, error_percent=100.0 * (tension / true - 1.0),
                   slack=bool(tension < self.alarm * drawn), slip_of_anchor_m=float(slip), points_off_line_rms_m=float(np.sqrt(np.mean(r * r))))
        if out['slack']:
            self.events.setdefault(f'line {k + 1} slack', t)

    def _judge(self, sim):
        """With the truth: the smallest distance between the middle of the ROV and a line."""
        if sim.steps % 25 == 0 or self.near < self.distance:
            self.near = min(self.near, float(Solids.of_lines(self.rig.sim).reaches(sim.position).min(initial=np.inf)))

    def metrics(self):
        out = {'inspected_lines': self.results, 'distance_to_line_min_m': self.near}
        if 'done' in self.events:
            out['inspection_time_s'] = float(self.events['done'])
        return out


class TowerInspection(_Inspection):
    """The mission of the boat."""

    def __init__(self, agent, of: str, distance: float = 60.0, laps: float = 1.0, clockwise: bool = True, speed: float = None):
        """distance: m between the boat and the nearest column. laps: how many times around. clockwise: seen from above."""
        super().__init__(agent, of)
        if 'lidar' not in agent.sensors.settings:
            raise ValueError(f'{agent.name}: the mission inspect needs the sensor lidar')
        self.distance, self.laps, self.turn, self.speed = distance, laps, 1.0 if clockwise else -1.0, speed or min(agent.pilot.cruise, 2.0)
        self.center, self.gap, self.gap_at, self.start_angle, self.angle = None, None, -np.inf, None, None
        self.axes, self.lean, self.near, self.last, self.scans, self.points = [], [], np.inf, -np.inf, 0, 0

    def join(self, agents):
        super().join(agents)
        v = self.rig.sim.vehicle
        self.reach = max(float(np.hypot(*p[:2])) + 0.5 * max(m.d) for m in v.members for p in (m.a, m.b) if p[2] > -12.0)  # of the part near the water
        self.high = 0.0 if v.turbine is None else 1.05 * v.turbine._rotor['radius']
        self.places, self.groups = self._samples()
        self.seen = np.zeros(len(self.places), bool)

    def update(self, pilot, state, sim):
        t = sim.t
        if self.finished:
            return
        if 'ais' in self.agent.sensors.settings:
            told = self.agent.sensors.last.get('ais') or {}
            for r in told.get('targets', ()):
                if r['name'] == self.rig.sim.vehicle.name:  # moved on with the speed of the report
                    self.center = np.array(r['position'], float) + (t - told['time']) * r['speed'] * np.array([cos(r['course']), sin(r['course'])])
        else:
            self.center = self.rig.state.position[:2].copy()
        if self.center is None:
            pilot.hold()
            return
        self._scan(state, sim)
        w = state.position[:2] - self.center
        far, around = hypot(*w), atan2(w[1], w[0])
        error = far - self.reach - self.distance  # positive: too far away
        if t - self.gap_at < 5.0 and self.gap < 0.7 * self.distance:
            error = min(error, self.gap - self.distance)
        if self.angle is None:
            self.angle, self.total = around, 0.0
        if self.doing == 'approach':
            self.events.setdefault('approach', t)
            if abs(error) < 0.15 * self.distance + 3.0:
                self._go('around', t)
        else:
            self.total += self.turn * wrap(around - self.angle)
            if self.total >= 2.0 * pi * self.laps:
                self.finished = True
                self._go('done', t)
                pilot.hold()
                return
        self.angle = around
        # Along the circle, and towards it the more the farther the boat is away from it
        course = around + self.turn * (0.5 * pi + min(max(atan2(error, 0.35 * self.distance), -1.2), 1.4))
        pilot.keep_course(wrap(course), self.speed)

    def _scan(self, state, sim):
        scan = self.agent.measurements.get('lidar')
        if scan is None or not len(scan['points']):
            return
        q = state.position + scan['points'] @ state.R.T
        q = q[np.hypot(*(q[:, :2] - self.center).T) < self.reach + self.high]
        if not len(q):
            return
        low = q[-q[:, 2] < 12.0]
        if len(low) > 5:
            gap = float(np.percentile(np.hypot(*(low[:, :2] - state.position[:2]).T), 2.0))
            self.gap = gap if sim.t - self.gap_at > 5.0 else self.gap + 0.2 * (gap - self.gap)
            self.gap_at = sim.t
        if sim.t - self.last < 1.0 - 1e-6 or self.doing == 'approach':
            return
        self.last, self.scans = sim.t, self.scans + 1
        self.points += len(q)
        self._judge(sim, q)
        axis = self._tower(q)
        if axis is not None:
            self.axes.append(axis[2:])
            up = -self.rig.sim.R[:, 2]
            self.lean.append(up[:2] / -up[2])

    # what was seen

    def _samples(self):
        """Points on everything above the water, in the axes of the platform or of its turbine part, about one for every meter."""
        v = self.rig.sim.vehicle
        places, groups = [], []
        boxes, tubes = v.shape()
        own = len(tubes) - (9 if v.turbine is not None else 0)
        for i, (a, b, r) in enumerate(tubes):
            a, b = np.asarray(a, float), np.asarray(b, float)
            long = sqrt((b - a) @ (b - a))
            x = (b - a) / long
            s = np.cross(x, [0.0, 0.0, 1.0] if abs(x[2]) < 0.9 else [1.0, 0.0, 0.0])
            s /= sqrt(s @ s)
            u = np.cross(x, s)
            n = max(6, int(2.0 * pi * r))
            for k in np.linspace(0.0, long, max(2, int(long) + 1)):
                for q in 2.0 * pi * np.arange(n) / n:
                    places.append((i, True, a + k * x + r * (cos(q) * s + sin(q) * u)))
                    groups.append('platform' if i < own else 'tower' if i < own + 8 else 'nacelle')
        for i in range(len(boxes) - (0 if v.turbine is None else 1 + 4 * v.turbine._rotor['blades']), len(boxes)):
            middle, h, m = boxes[i]
            blade = i > len(boxes) - 1 - 4 * v.turbine._rotor['blades']
            for k in np.arange(-h[0] + 0.5, h[0], 1.0):
                for y, z in ((0.0, 0.0),) if blade else ((-h[1], 0.0), (h[1], 0.0), (0.0, -h[2])):
                    places.append((i, False, middle + m @ [k, y, z]))
                    groups.append('blades' if blade else 'nacelle')
        self.first = [m for _, _, m in boxes], [b[0] for b in boxes]
        self.local = np.array([self.first[0][i].T @ (p - self.first[1][i]) if not tube else p for i, tube, p in places])
        self.box = np.array([-1 if tube else i for i, tube, _ in places])
        keep = (self.box >= 0) | (np.array([p[2] for *_, p in places]) < -1.0)
        self.local, self.box = self.local[keep], self.box[keep]
        return self.local, np.array(groups)[keep]

    def _judge(self, sim, q):
        """With the truth: which places the lidar has hit, the lean of the tower and the smallest distance."""
        rig = self.rig.sim
        boxes, _ = rig.vehicle.shape()
        p = self.local.copy()
        for i in np.unique(self.box[self.box >= 0]):
            k = self.box == i
            p[k] = boxes[i][0] + p[k] @ boxes[i][2].T
        p = rig.position + p @ rig.R.T
        size = 1.2
        key = lambda x: (x[:, 0] + 2 ** 20) * 2 ** 42 + (x[:, 1] + 2 ** 20) * 2 ** 21 + x[:, 2] + 2 ** 20
        cells = np.unique(np.floor(q / size).astype(np.int64), axis=0)
        more = np.array([[a, b, c] for a in (-1, 0, 1) for b in (-1, 0, 1) for c in (-1, 0, 1)])
        self.seen |= np.isin(key(np.floor(p / size).astype(np.int64)), key((cells[:, None] + more).reshape(-1, 3)))
        self.near = min(self.near, float(Solids.of_platform(rig).reaches(sim.position).min()) - 0.5 * float(sim.vehicle.size[1]))

    def _tower(self, q):
        """The axis of the tower from one scan: north and east at the height 0, and their change per m of height. None with too few points."""
        turbine = self.rig.sim.vehicle.turbine
        if turbine is None:
            return None
        t = turbine.cfg['tower']
        h = -q[:, 2]
        low, high = t['base'] + 0.05 * (t['top'] - t['base']), t['top'] - 0.12 * (t['top'] - t['base'])
        use = (h > low) & (h < high) & (np.hypot(*(q[:, :2] - self.center).T) < 12.0)
        q, h = q[use], h[use]
        if len(q) < 30 or np.ptp(h) < 0.5 * (high - low):
            return None
        r = 0.5 * np.interp(h, [t['base'], t['top']], t['diameter'])
        axis = np.array([*self.center, 0.0, 0.0])
        # From the bottom to the top, because the blades cannot come close to the lower part
        for top, gate in [*[(low + 0.25 * (high - low), 5.0)] * 3, *((x, 1.5) for x in np.repeat(np.linspace(low + 0.25 * (high - low), high, 7), 2)), *[(high, 0.5)] * 4]:
            d = q[:, :2] - axis[:2] - h[:, None] * axis[2:]
            n = np.hypot(*d.T)
            off = n - r
            k = (np.abs(off) < gate) & (h <= top)
            if k.sum() < 12:
                return None
            e = d[k] / np.maximum(n[k], 1e-6)[:, None]
            J = np.column_stack([-e, -e * h[k, None]])
            step = np.linalg.lstsq(J, -off[k], rcond=None)[0]
            axis = axis + step
        if np.ptp(h[k]) < 0.7 * (high - low) or k.mean() < 0.4:
            return None
        return axis

    def metrics(self):
        out = {'scans': self.scans, 'points': self.points, 'distance_to_platform_min_m': float(self.near)}
        if self.scans:
            out['seen_percent'] = {g: round(float(100.0 * self.seen[self.groups == g].mean()), 1) for g in dict.fromkeys(self.groups.tolist())}
            if len(self.axes) > 5:
                found, true = np.array(self.axes), np.array(self.lean)
                degrees = lambda x: float(np.degrees(np.arctan(hypot(*x))))
                out.update(tower_lean_deg=degrees(found.mean(0)), true_tower_lean_deg=degrees(true.mean(0)), lean_error_deg=degrees((found - true).mean(0)),
                           lean_error_of_one_scan_deg=float(np.degrees(np.sqrt(np.mean(np.sum((found - true) ** 2, 1))))))
        if 'done' in self.events:
            out['inspection_time_s'] = float(self.events['done'])
        return out


def inspection(agent):
    """The class for the vehicle."""
    if agent.kind == 'rov':
        return LineInspection
    if agent.sim.vehicle.on_surface and agent.kind in ('usv', 'ship'):
        return TowerInspection
    raise ValueError(f'{agent.name}: the mission inspect is for ROVs, which follow mooring lines, and for boats, which go around a platform')


__all__ = ['inspection', 'LineInspection', 'TowerInspection', 'Goal']
