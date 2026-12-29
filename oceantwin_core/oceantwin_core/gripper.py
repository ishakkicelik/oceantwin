"""A gripper for an ROV, and loose objects that it picks up, carries and puts down.

    objects:
      - {name: sample, type: cylinder, size: [0.05, 0.25], mass: 1.0, at: [6, 2]}
    vehicles:
      - name: rov
        model: bluerov2_heavy
        gripper: {}
        mission: {type: carry, object: sample, to: [10, -3]}

A loose object has a position and a velocity, but it does not turn. In the water act on it

weight      minus buoyancy. A light object rises and floats. The type person is a floating person with a life jacket
wind        on the part above the water, so that a floating object drifts
drag        for each axis with the area of the object across it, from the velocity against the water
inertia     of the object and of the water around it (added mass), and the push of the accelerated water of the waves
seabed      The object lies on it and slides only when the water pushes harder than the friction

When the jaws close around an object, ROV and object become one body. Mass, added mass, weight and buoyancy of the object are added to those
of the ROV at the place of the jaws, so its center of gravity moves and it reacts slower. At this moment the momentum stays the same. The
autopilot and the digital twin know nothing about the object. They only see how the ROV behaves.

The jaws hold with friction. When the object needs more than 2 x friction x force of the jaws, it slips out and is lost.

The opening and the force of the jaws are those of the Newton Subsea Gripper of Blue Robotics (62 mm and 97 N at the tip). Its place on the
ROV, the time to close, the friction and the reach are assumed. Not included: objects that turn or roll, contact of a loose object with
vehicles and structures, and the drag of the gripper itself.
"""
from math import cos, pi, radians, sin, sqrt

import numpy as np

from .frames import cross, euler_from_rotation, rotation_from_euler
from .hydrodynamics import transform
from .entries import arguments, check, number

COEFFICIENTS = {'sphere': (0.5, 0.47), 'cylinder': (1.0, 1.0), 'box': (1.0, 1.0)}  # added mass, drag. Assumed for cylinder and box
NUMBERS = {'sphere': 1, 'cylinder': 2, 'box': 3}
PERSON = {'type': 'box', 'size': [0.45, 0.35, 0.62], 'mass': 82.0}  # leans back in a life jacket, assumed: the upper 11 cm are above the water
AIR = 1.225  # kg/m^3
PAINT = {'orange': (0.72, 0.13, 0.012), 'yellow': (0.86, 0.37, 0.012), 'red': (0.50, 0.03, 0.02), 'green': (0.03, 0.30, 0.06), 'blue': (0.012, 0.16, 0.42),
         'white': (0.72, 0.72, 0.70), 'grey': (0.20, 0.21, 0.22), 'black': (0.02, 0.02, 0.02)}  # linear red, green and blue


class LooseObject:
    """A thing on the seabed, in the water or in the jaws. The origin is its center."""

    keys = ('name', 'type', 'size', 'mass', 'at', 'heading', 'grip', 'added_mass', 'drag', 'friction', 'color')

    def __init__(self, cfg, ocean, g=9.81):
        """size in m: diameter of a sphere, diameter and length of a cylinder that lies, length, width and height of a box.
        at: north, east and down. Without down the object lies on the seabed. grip: width for the jaws, the smallest size without it."""
        self.person = isinstance(cfg, dict) and cfg.get('type') == 'person'
        if self.person:
            cfg = {'at': None, **{k: v for k, v in PERSON.items() if k != 'type'}, **cfg, 'type': 'box'}
        check(cfg, self.keys, 'an object', ('name', 'type', 'size', 'mass', 'at'))
        self.name, self.type = str(cfg['name']), cfg['type']
        what = f'the object {self.name}'
        if self.type not in NUMBERS:
            raise ValueError(f"{what}: type must be one of {', '.join(NUMBERS)}, not {self.type!r}")
        size = np.atleast_1d(np.asarray(cfg['size'], float))
        if size.shape != (NUMBERS[self.type],) or not (size > 0.0).all():
            raise ValueError(f'{what}: a {self.type} needs {NUMBERS[self.type]} sizes above zero in m, got {cfg["size"]}')
        self.mass = number(cfg['mass'], 'mass', what)
        if self.mass <= 0.0:
            raise ValueError(f'{what}: the mass must be above zero')
        self.size, self.yaw, self.ocean, self.g = size, radians(cfg.get('heading', 0.0)), ocean, g
        a = size[0]
        if self.type == 'sphere':
            self.volume, self.box, self.area = pi * a ** 3 / 6.0, np.full(3, a), np.full(3, 0.25 * pi * a * a)
            self.inertia = np.full(3, 0.1 * self.mass * a * a)
        elif self.type == 'cylinder':
            b = size[1]
            self.volume, self.box, self.area = 0.25 * pi * a * a * b, np.array([b, a, a]), np.array([0.25 * pi * a * a, a * b, a * b])
            self.inertia = self.mass * np.array([a * a / 8.0, a * a / 16.0 + b * b / 12.0, a * a / 16.0 + b * b / 12.0])
        else:
            x, y, z = size
            self.volume, self.box, self.area = x * y * z, size.copy(), np.array([y * z, x * z, x * y])
            self.inertia = self.mass / 12.0 * np.array([y * y + z * z, x * x + z * z, x * x + y * y])
        ca, cd = COEFFICIENTS[self.type]
        self.ca, self.cd = float(cfg.get('added_mass', ca)), float(cfg.get('drag', cd))
        self.friction, self.grip = float(cfg.get('friction', 0.5)), float(cfg.get('grip', self.box.min()))
        if min(self.ca, self.cd, self.friction) < 0.0 or self.grip <= 0.0:
            raise ValueError(f'{what}: added_mass, drag and friction must not be below zero, and grip must be above')
        color = cfg.get('color', 'orange')
        if color not in PAINT:
            raise ValueError(f"{what}: color must be one of {', '.join(PAINT)}, not {color!r}")
        self.color, self.half = PAINT[color], 0.5 * self.box[2]
        self.rho = ocean.rho
        self.water = self.rho * self.volume  # kg, mass of the water in its place
        self.heavy = self.mass + self.ca * self.water
        at = [number(x, 'at', what) for x in cfg['at']]
        if len(at) not in (2, 3):
            raise ValueError(f'{what}: at needs north and east, and down if it does not lie on the seabed')
        if len(at) == 2:
            at.append(ocean.depth_at(*at) - self.half)
            if not np.isfinite(at[2]):
                raise ValueError(f'{what}: without a seabed at needs three numbers')
        self.position, self.velocity, self.holder = np.array(at, float), np.zeros(3), None
        self.start, self.tilt = self.position.copy(), (0.0, 0.0)  # tilt: roll and pitch in the jaws

    @property
    def R(self):
        return rotation_from_euler(*self.tilt, self.yaw)

    def drag_force(self, velocity, R):
        """Drag for a velocity against the water. R: from the axes of the object to those of the velocity."""
        v = R.T @ velocity
        return -0.5 * self.rho * self.cd * sqrt(v @ v) * R @ (self.area * v)

    def step(self, t, h):
        """One time step of a loose object. The drag is implicit, so a light object cannot make the calculation unstable."""
        p, ocean = self.position, self.ocean
        u, local, gradient = ocean.flow(p, t)
        up = 0.0 if ocean.waves is None else float(ocean.elevation(p[0], p[1], t))
        under = min(max((p[2] + self.half + up) / self.box[2], 0.0), 1.0)  # share of its height below the surface
        rate = local + gradient @ u
        force = under * self.water * (1.0 + self.ca) * rate
        force[2] += (self.mass - under * self.water) * self.g
        heavy = self.mass + under * self.ca * self.water
        R, w = self.R, self.velocity - u
        k = 0.5 * under * self.rho * self.cd * sqrt(w @ w) * self.area
        if under < 1.0 and ocean.wind is not None:  # on the part above the water
            blow = np.array([*ocean.wind.at(p[0], p[1], 0.5 * (1.0 - under) * self.box[2]), 0.0]) - self.velocity
            force += (1.0 - under) * 0.5 * ocean.air_density(AIR) * self.cd * sqrt(blow[:2] @ blow[:2]) * R @ (self.area * [1.0, 1.0, 0.0] * (R.T @ blow))
        a = R.T @ (force / heavy - rate)  # for the velocity against the water
        w = R @ ((R.T @ w + h * a) / (1.0 + h * k / heavy))
        v = u + h * rate + w
        bottom = ocean.depth_at(p[0], p[1]) - self.half
        if p[2] + h * v[2] >= bottom - 1e-9:
            press = max(heavy * (v[2] - max(bottom - p[2], 0.0) / h) / h, 0.0) if v[2] > 0.0 else 0.0  # N, from the seabed
            slide = sqrt(v[0] ** 2 + v[1] ** 2)
            v[:2] *= max(0.0, 1.0 - self.friction * press * h / heavy / slide) if slide > 0.0 else 0.0
            v[2] = 0.0
            p = np.array([p[0], p[1], bottom])
        self.velocity = v
        self.position = p + h * v
        bottom = ocean.depth_at(self.position[0], self.position[1]) - self.half
        self.position[2] = min(self.position[2], bottom)


class LooseObjects(dict):
    """All objects of a scenario by their names. They go one time step ahead when the first vehicle has done its step."""

    def __init__(self, entries, ocean, dt, g=9.81, sample=0.1):
        super().__init__()
        if not isinstance(entries, (list, tuple)):
            raise ValueError('objects must be a list. Every object begins with a dash: - name: ...')
        for e in entries:
            o = LooseObject(e, ocean, g)
            if o.name in self:
                raise ValueError(f"two objects have the name '{o.name}'")
            self[o.name] = o
        self.dt, self.steps, self.every = dt, 0, max(1, round(sample / dt))
        # time, and for each object rows of north, east, down, roll, pitch, heading and 1 when it is held
        self.history = {'time': [0.0], **{n: [self._row(o)] for n, o in self.items()}}

    @staticmethod
    def _row(o):
        return [*o.position, *o.tilt, o.yaw, float(o.holder is not None)]

    def advance(self, steps):
        """Go on until the given number of time steps."""
        while self.steps < steps:
            for o in self.values():
                if o.holder is None:
                    o.step(self.steps * self.dt, self.dt)
            self.steps += 1
            if self.steps % self.every == 0:
                self.history['time'].append(self.steps * self.dt)
                for n, o in self.items():
                    self.history[n].append(self._row(o))


class Gripper:
    """Two jaws in front of an ROV. close() and open() are the only commands."""

    def __init__(self, cfg, sim, at=(0.30, 0.0, 0.11), opening=0.062, force=97.0, time=1.0, friction=0.4, reach=0.05):
        """at: middle of the jaws in body axes, m. opening: largest width between them, m. force: of the jaws, N. time: s to close.
        friction: between the jaws and an object. reach: largest distance of an object from the middle of the jaws, m."""
        self.sim, self.at = sim, np.asarray(at, float)
        if self.at.shape != (3,) or min(opening, force, time, friction, reach) <= 0.0:
            raise ValueError('gripper: at needs three numbers, and opening, force, time, friction and reach must be above zero')
        self.opening, self.force, self.time, self.friction, self.reach = opening, force, time, friction, reach
        self.width, self.closing, self.held, self.load = opening, False, None, 0.0
        self.lost = []  # (time, name) of objects that the jaws could not hold
        self.objects = None

    @classmethod
    def from_config(cls, cfg, sim):
        cfg = {} if cfg is True else cfg
        return cls(cfg, sim, **arguments(cls, cfg, 'gripper', hidden=('cfg', 'sim')))

    @property
    def strength(self):
        """Largest force in N that the friction of both jaws can carry."""
        return 2.0 * self.friction * self.force

    @property
    def position(self):
        return self.sim.position + self.sim.R @ self.at

    def close(self):
        self.closing = True

    def open(self):
        self.closing = False

    def near(self, o):
        """Distance of an object from the middle of the jaws in m."""
        d = o.position - self.position
        return sqrt(d @ d)

    def update(self):
        """After the time step of the vehicle: move the jaws, take or lose an object, and carry it."""
        sim, h = self.sim, self.sim.dt
        before, step = self.width, h * self.opening / self.time
        least = self.held.grip if self.held is not None else 0.0
        self.width = max(least, before - step) if self.closing else min(self.opening, before + step)
        if self.held is not None:
            if not self.closing or sim.capsized is not None:
                self._release()
            else:
                self._carry()
        elif self.closing and self.objects:
            for o in self.objects.values():  # an object that slipped out stays out until the jaws open again
                if o.holder is None and self.width <= o.grip < before and self.near(o) <= self.reach:
                    self._take(o)
                    break

    def _take(self, o):
        v, sim = self.sim.vehicle, self.sim
        self.alone = v.MRB, v.MA, v.weight, v.buoyancy, v.r_g, v.r_b, v.volume
        self.place, self.turn = sim.R.T @ (o.position - sim.position), sim.R.T @ o.R
        H = transform(self.place)
        dry, wet = np.zeros((6, 6)), np.zeros((6, 6))
        dry[:3, :3], wet[:3, :3] = o.mass * np.eye(3), o.ca * o.water * np.eye(3)
        dry[3:, 3:] = self.turn @ np.diag(o.inertia) @ self.turn.T
        momentum = v.mass_matrix @ sim.nu + H.T @ np.concatenate([o.heavy * sim.R.T @ o.velocity, np.zeros(3)])
        weight, lift = o.mass * v.g, o.water * v.g
        v.r_g = (v.weight * v.r_g + weight * self.place) / (v.weight + weight)
        v.r_b = (v.buoyancy * v.r_b + lift * self.place) / (v.buoyancy + lift)
        v.weight, v.buoyancy, v.volume = v.weight + weight, v.buoyancy + lift, v.volume + o.volume
        v.MRB, v.MA = v.MRB + H.T @ dry @ H, v.MA + H.T @ wet @ H
        v._finish()
        sim.nu = v.Minv @ momentum
        self.held, o.holder, self.width = o, self, o.grip
        self._keel(o)
        self._follow()

    def _keel(self, o):
        """The lowest point of the object also looks for the seabed."""
        contact = self.sim.contact
        if contact is None:
            return
        self.keel = contact.hull.keel
        contact.hull.keel = np.vstack([self.keel, self.place + [0.0, 0.0, o.half - contact.hull.radius]])

    def _follow(self):
        sim, o = self.sim, self.held
        o.position = sim.position + sim.R @ self.place
        o.velocity = sim.R @ (sim.nu[:3] + cross(sim.nu[3:], self.place))
        R = sim.R @ self.turn
        *o.tilt, o.yaw = euler_from_rotation(R)

    def _carry(self):
        sim, o = self.sim, self.held
        self._follow()
        nu, rate, R, ocean = sim.nu, sim.nu_dot, sim.R, sim.ocean
        u, local, gradient = ocean.flow(o.position, sim.t)
        drag = o.drag_force(nu[:3] + cross(nu[3:], self.place) - R.T @ u, self.turn)
        sim.pulls[id(self)] = np.concatenate([drag, cross(self.place, drag)])
        a = rate[:3] + cross(nu[3:], nu[:3]) + cross(rate[3:], self.place) + cross(nu[3:], cross(nu[3:], self.place))
        water = o.water * (1.0 + o.ca) * (R.T @ (local + gradient @ u))
        need = o.heavy * a - drag - water - (o.mass - o.water) * o.g * R[2]
        self.load = sqrt(need @ need)
        if self.load > self.strength:
            self.lost.append((sim.t, o.name))
            self._release()

    def _release(self):
        v, sim = self.sim.vehicle, self.sim
        self._follow()
        v.MRB, v.MA, v.weight, v.buoyancy, v.r_g, v.r_b, v.volume = self.alone
        v._finish()
        sim.pulls.pop(id(self), None)
        if sim.contact is not None:
            sim.contact.hull.keel = self.keel
        self.held.tilt = (0.0, 0.0)
        self.held.holder, self.held, self.load = None, None, 0.0


class Carry:
    """The mission carry: go to an object, take it, bring it to a place and put it down there. It knows where the object is."""

    keys = ('object', 'to', 'speed', 'height', 'tries')

    def __init__(self, gripper, objects, object, to, speed=0.3, height=0.5, tries=3):
        """to: north and east, and down if the object shall not go to the seabed. height: m above the ground on the way."""
        if gripper is None:
            raise ValueError('the mission carry needs the entry gripper in the vehicle')
        if object not in objects:
            raise ValueError(f"the mission carry looks for the object '{object}', but the scenario has {', '.join(objects) or 'none'}")
        self.gripper, self.object, self.speed, self.height, self.tries = gripper, objects[object], speed, height, int(tries)
        to = [number(x, 'to', 'the mission carry') for x in to]
        down = self.object.ocean.depth_at(*to[:2]) - self.object.half
        if len(to) not in (2, 3) or not np.isfinite([*to, down][:3][-1]):
            raise ValueError('the mission carry: to needs north and east, and down when there is no seabed')
        self.target = np.array([*to[:2], to[2] if len(to) == 3 else down])
        d = self.object.position - gripper.sim.position
        self.yaw = float(np.arctan2(d[1], d[0]))
        self.phase, self.since, self.finished, self.failed = None, 0.0, False, False

    def _place(self, jaws):
        """Where the vehicle is when its jaws are at a place."""
        c, s, a = cos(self.yaw), sin(self.yaw), self.gripper.at
        return np.array([jaws[0] - c * a[0] + s * a[1], jaws[1] - s * a[0] - c * a[1], jaws[2] - a[2]])

    def route(self, start):
        """The way of the vehicle at its height above the ground, without the short ways down."""
        up = np.array([0.0, 0.0, -self.height])
        return np.array([start, self._place(self.object.position + up), self._place(self.target + up)], float)

    def _go(self, pilot, phase, jaws, speed, t):
        """Send the jaws to a place."""
        point = self._place(jaws)
        pilot.go_to([*point, self.yaw], None, speed)
        self.phase, self.since, self.point, self.arrived = phase, t, point, None

    def update(self, pilot, state, t):
        """Before every control step."""
        g, o, up = self.gripper, self.object, np.array([0.0, 0.0, -self.height])
        ended = pilot.status.finished and self.phase is not None
        there = ended and np.linalg.norm(state.position - self.point) < 0.15
        slow = 0.3 * self.speed
        if ended and self.arrived is None:
            self.arrived = t
        if self.phase is None or self.phase == 'back' and there:
            g.open()
            self._go(pilot, 'over', o.position + up, self.speed, t)
        elif self.phase == 'over' and there:
            self._go(pilot, 'down', o.position, slow, t)
        elif self.phase == 'down' and there and g.near(o) < 0.6 * g.reach:
            g.close()
            self.phase, self.since = 'close', t
        elif self.phase == 'down' and ended and t - self.arrived > 15.0:
            self._again(pilot, t)
        elif self.phase == 'close' and g.held is o:
            self.offset = o.position - g.position
            self._go(pilot, 'up', g.position + up, slow, t)
        elif self.phase == 'close' and t - self.since > 1.5 * g.time:
            self._again(pilot, t)
        elif self.phase in ('up', 'move', 'lower') and g.held is None:
            self._again(pilot, t)  # lost
        elif self.phase == 'up' and there:
            self._go(pilot, 'move', self.target - self.offset + up, self.speed, t)
        elif self.phase == 'move' and there:
            self._go(pilot, 'lower', self.target - self.offset, slow, t)
        elif self.phase == 'lower' and ended and (np.linalg.norm(o.position - self.target) < 0.03 or t - self.arrived > 15.0):
            g.open()
            self._go(pilot, 'leave', self.target - self.offset + up, slow, t)
        elif self.phase == 'leave' and there:
            self.phase, self.finished = 'done', True

    def _again(self, pilot, t):
        self.tries -= 1
        if self.tries <= 0:
            self.phase, self.failed = 'failed', True
            pilot.hold()
            return
        self.gripper.open()
        self._go(pilot, 'back', self.gripper.position + [0.0, 0.0, -self.height], self.speed, t)
