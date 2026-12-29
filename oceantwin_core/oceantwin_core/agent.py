"""One complete vehicle: simulation, sensors, navigation, autopilot and digital twin."""
from inspect import signature

import numpy as np

from .autopilot import State, make_autopilot
from .camera import cameras, lamps
from .entries import arguments, check, number
from .frames import euler_from_rotation, quaternion_from_euler, rotation_from_euler, rotation_from_quaternion
from .gripper import Carry, Gripper
from .inspection import inspection
from .lights import lights
from .colregs import Avoidance
from .mooring import Mooring
from .mppi import Mppi
from .ocean import Ocean
from .sensors import NavigationFilter, Sensors
from .simulator import Simulator
from .tether import Tether
from .track import Moved, Track
from .trajectories import TESTS, FixedPath, lawnmower
from .twin import DigitalTwin
from .vehicles import load_config, load_vehicle
from .own import load
from .wake import Neighbors
from .pad import Pad
from .scout import Assist, Scout
from .team import Report

CONTROL_PERIOD = 0.05


def in_the_air(vehicle, sea, start, attitude, speed):
    """Place, attitude and velocity at the start of an aircraft: level flight at the airspeed, in the wind."""
    if start[2] > -vehicle.size[1]:
        raise ValueError(f'{vehicle.name} starts in the air: the third number of its start must be negative, for example -60 for a height of 60 m')
    roll, pitch, nu, turning, _ = vehicle.trim(speed)
    attitude = (roll, pitch, attitude[2])
    velocity = nu.copy()
    velocity[:3] += rotation_from_euler(*attitude).T @ [*sea.wind.at(start[0], start[1], -start[2]), 0.0]
    vehicle.inner = np.array([turning])
    return start, attitude, velocity


def on_the_water(vehicle, sea, start, attitude, speed):
    """Place, attitude and velocity at the start. A boat lies on the waves and moves with them. If it began at the height of
    the calm sea instead, it could begin deep under a crest, and the first seconds could turn it over."""
    velocity = np.array([speed, 0.0, 0.0, 0.0, 0.0, 0.0])
    if not vehicle.on_surface or sea.waves is None:
        return start, attitude, velocity
    L, B, _ = vehicle.size
    x, y = (a.ravel() for a in np.meshgrid(np.linspace(-0.45, 0.45, 9) * L, np.linspace(-0.45, 0.45, 5) * B))
    c, s = np.cos(attitude[2]), np.sin(attitude[2])
    # The plane that fits the water under the hull best, in heave, roll and pitch
    plane = np.linalg.pinv(np.column_stack([-np.ones_like(x), -y, x]))
    before, now, after = (plane @ sea.elevation(start[0] + c * x - s * y, start[1] + s * x + c * y, t) for t in (-0.05, 0.0, 0.05))
    velocity[2:5] = (after - before) / 0.1
    return start + [0.0, 0.0, now[0]], (np.arctan(now[1]), np.arctan(now[2]), attitude[2]), velocity


class Agent:
    """Built from one entry of the vehicles list of a scenario file. Angles are in degrees."""

    keys = ('name', 'model', 'start', 'heading', 'mission', 'controller', 'navigation', 'sensors', 'sensor_faults',
            'actuator_faults', 'twin', 'reconfigure', 'autopilot', 'initial_speed', 'lamps', 'lights', 'track', 'avoid', 'planner',
            'tether', 'gripper', 'gyro', 'pad', 'deck', 'icing', 'mooring', 'turbine', 'offset')

    def __init__(self, cfg, ocean=None, seed=0, dt=0.01, world=None, sea_seed=None, objects=None, carrier=None):
        """seed is for the sensors. sea_seed gives all vehicles of a scenario the same sea."""
        check(cfg, self.keys, 'a vehicle', ('model',))
        self.cfg, self.name = cfg, cfg.get('name', cfg['model'])
        sea = Ocean.from_config(ocean, seed if sea_seed is None else sea_seed)
        place = cfg.get('start')
        water = sea.loading(number(place[2], 'start', self.name) if np.shape(place) == (3,) else 0.0)
        if sea.air_temperature is not None and load_config(cfg['model']).get('type') in ('plane', 'drone'):
            water = {**water, 'air_density': sea.air_density()}
        changes = {'gyro': cfg['gyro']} if 'gyro' in cfg else {}
        if 'turbine' in cfg:
            changes['turbine'] = self._together(load_config(cfg['model']).get('turbine'), cfg['turbine'], 'model')
        vehicle = load_vehicle(cfg['model'], **water, **changes)
        self.kind = vehicle.kind
        if self.kind == 'platform':
            self._only_a_platform(cfg)
        elif cfg.get('turbine') or cfg.get('offset') is not None:
            raise ValueError(f'{self.name}: turbine and offset are for platforms')
        self.team, self.heard, self.task, self.carrier = None, {}, None, carrier  # see team.py, scout.py and pad.py
        if cfg.get('deck') is not None:
            if self.kind != 'drone' or 'start' in cfg:
                raise ValueError(f'{self.name}: the entry deck is for drones, and it stands instead of start')
            if carrier is None or carrier.pad is None:
                raise ValueError(f"{self.name}: deck needs a boat with a pad that stands before the drone in the list of vehicles, not '{cfg['deck']}'")
            place, _, turn = carrier.pad.state()
            cfg = {**cfg, 'start': (place - turn[:, 2] * vehicle.legs).tolist()}
        start = cfg.get('start', [0.0, 0.0, 0.0 if vehicle.on_surface else -60.0 if self.kind == 'plane' else -10.0 if vehicle.airborne else 2.0])
        if np.shape(start) != (3,):
            raise ValueError(f'the start of {self.name} needs three numbers: north, east and down in m, got {start}')
        start = np.array([number(x, 'start', self.name) for x in start], float)
        attitude = (0.0, 0.0, np.radians(cfg.get('heading', 0.0)))
        sea.enter(world)
        effects = (ocean or {}).get('vehicle_effects', True)
        if effects and not vehicle.airborne and self.kind != 'platform':
            sea.neighbors = Neighbors(vehicle, effects if isinstance(effects, dict) else None)
            sea.neighbors.mirror = sea.reflections
            sea.neighbors.ice = sea.ice.sheet if sea.ice is not None else None
        # The model of the container ship is valid for forward speed only.
        speed = cfg.get('initial_speed', vehicle.cfg['control']['cruise_speed'] if hasattr(vehicle, 'max_rudder') or self.kind == 'plane' else 0.0)
        self.moved = cfg.get('track') is not None  # its way is known, see track.py
        if self.moved:
            if not vehicle.on_surface or cfg.get('mission') or cfg.get('controller') or cfg.get('avoid') or cfg.get('planner'):
                raise ValueError(f'{self.name}: a track is for vehicles on the surface, without mission, controller, avoid and planner')
            self.sim = Moved(vehicle, sea, dt, Track.of(cfg['track']))
            start = self.sim.position.copy()
        else:
            self.sim = Simulator(vehicle, sea, dt, *(in_the_air if self.kind == 'plane' else on_the_water)(vehicle, sea, start, attitude, speed), icing=cfg.get('icing'))
        if self.kind == 'drone':
            self._begin(vehicle, cfg)
        self.pad = None
        if cfg.get('pad'):
            self.pad = self.sim.pad = Pad.from_config(cfg['pad'], self.sim)
        lines = self._together(vehicle.cfg.get('mooring'), cfg.get('mooring', {}), 'file')
        if lines:
            if vehicle.airborne or self.moved:
                raise ValueError(f'{self.name}: the entry mooring is for vehicles in the water that do not follow a track')
            self.sim.mooring = Mooring(lines, self.sim)
        if self.kind == 'platform':
            self._settle(cfg)
        self.start = start
        self.tether = None
        if cfg.get('tether'):
            if vehicle.on_surface or vehicle.airborne:
                raise ValueError(f'{self.name}: the entry tether is for the vehicle under water, its other end can be a boat')
            self.tether = Tether(cfg['tether'], sea.rho, vehicle.g)
        self.objects, self.gripper, self.carry = objects, None, None  # loose objects of the scenario, see gripper.py
        if cfg.get('gripper') not in (None, False):
            if self.kind != 'rov':
                raise ValueError(f'{self.name}: only an ROV can have a gripper')
            self.gripper = Gripper.from_config(cfg['gripper'], self.sim)
            self.gripper.objects = objects
        options = dict(cfg.get('autopilot') or {})
        if self.gripper is not None:  # room for the weight of an object in front of the ROV
            options.setdefault('integral_limit', (2.0, 2.0, 12.0, 2.0, 20.0, 1.0))
        self.pilot = make_autopilot(vehicle if self.kind == 'platform' else load_vehicle(cfg['model'], **water), **options)
        self.every = max(1, round(vehicle.cfg.get('control', {}).get('period', CONTROL_PERIOD) / dt))

        mode = cfg.get('navigation', 'truth')
        if mode not in ('truth', 'sensors'):
            raise ValueError("navigation must be 'truth' or 'sensors'")
        settings = {k: dict(v) if isinstance(v, dict) else v for k, v in (cfg.get('sensors') or {}).items()}
        if settings.get('battery'):  # the file of the vehicle knows the battery
            settings['battery'] = {**(vehicle.cfg.get('battery') or {}), **(settings['battery'] if isinstance(settings['battery'], dict) else {})}
        self.cameras = cameras(settings, vehicle)  # Gazebo makes their pictures
        self.lamps = lamps(cfg.get('lamps'), vehicle)
        self.lights = lights(cfg.get('lights'), vehicle, sea.ice is not None)
        # The USBL reference can be the name of another vehicle.
        self.usbl_vehicle = None
        if isinstance(settings.get('usbl'), dict) and isinstance(settings['usbl'].get('reference'), str):
            self.usbl_vehicle = settings['usbl'].pop('reference')
        self.sensors = Sensors(self.kind, settings, cfg.get('sensor_faults') or (), seed)
        self.navigation = None
        if mode == 'sensors':
            self.navigation = NavigationFilter(start, self.sim.velocity_ned, vehicle.g, self.sensors.settings,
                                               surface=vehicle.on_surface)
        if cfg.get('twin') and (vehicle.airborne or vehicle.joints):
            raise ValueError(f'{self.name}: the digital twin is for boats, ships, AUVs and ROVs')
        self.twin = DigitalTwin(load_vehicle(cfg['model'], **water), self.sim.ocean) if cfg.get('twin') else None
        self.reconfigure = bool(cfg.get('reconfigure'))
        if self.reconfigure and (self.twin is None or self.kind != 'rov'):
            raise ValueError('reconfigure needs an ROV with twin: true')
        self.faults = []
        for f in cfg.get('actuator_faults') or ():
            check(f, ('actuator', 'loss', 'start'), 'an actuator fault', ('actuator', 'loss'))
            if not 0 <= f['actuator'] < vehicle.command.size or not 0.0 <= f['loss'] <= 1.0:
                raise ValueError(f'actuator fault {f}: the index must be below {vehicle.command.size}, '
                                 'the loss between 0 and 1')
            self.faults.append(f)
        self.command = np.zeros(vehicle.command.size)
        self.controller = None  # code of the user instead of the autopilot, see own.py
        if cfg.get('controller'):
            options = dict(cfg['controller'])
            self.controller = load(options.pop('code', ''), vehicle=load_vehicle(cfg['model'], **water), **options)
            self.every = max(1, round(getattr(self.controller, 'period', CONTROL_PERIOD) / dt))
            if hasattr(self.controller, 'attach'):
                self.controller.attach(self.sim)
        self.avoid = None  # keeps clear of other vehicles, see colregs.py
        if cfg.get('avoid'):
            if not vehicle.on_surface:
                raise ValueError(f'{self.name}: avoid is for vehicles on the surface')
            options = dict(cfg['avoid']) if isinstance(cfg['avoid'], dict) else {}
            code = options.pop('code', None)
            self.avoid = load(code, vehicle=load_vehicle(cfg['model'], **water), **options) if code else Avoidance(vehicle, **options)
        self.planner = None  # finds a way between obstacles, see mppi.py
        if cfg.get('planner'):
            if self.kind in ('rov', 'snake', 'plane', 'drone') or self.avoid is not None:
                raise ValueError(f'{self.name}: planner is for boats, ships and AUVs, and not together with avoid')
            options = dict(cfg['planner']) if isinstance(cfg['planner'], dict) else {}
            code = options.pop('code', None)
            self.planner = load(code, vehicle=load_vehicle(cfg['model'], **water), **options) if code else Mppi(vehicle, **{'seed': seed, **options})
        self.manual = None  # set it to send commands to the actuators instead of the autopilot
        self.measurements = {}
        self.path = None
        self.seed = seed
        self._mission(cfg.get('mission') or {'type': 'hold'})
        if self.moved:
            self.path = None
        if self.sensors.supply is not None and self.moved:
            raise ValueError(f'{self.name}: a vehicle with a track uses no power, so it can have no battery')

    def _mission(self, m):
        what = f'the mission of {self.name}'
        m = m if isinstance(m, dict) else {'type': m}
        allowed = {'hold': (), 'drift': (), 'follow': ('points',), 'survey': tuple(signature(lawnmower).parameters), 'go_to': ('point', 'yaw'), 'heading': ('heading', 'depth'), 'test': ('path',),
                   'carry': ('object', 'to', 'height', 'tries'), 'scout': tuple(n for n in signature(Scout).parameters if n not in ('agent', 'objects', 'seed')),
                   'assist': ('of', 'points', 'distance'),
                   'inspect': tuple(n for n in signature(inspection(self)).parameters if n not in ('agent', 'speed')) if m.get('type') == 'inspect' else ()}
        needed = {'follow': ('points',), 'go_to': ('point',), 'heading': ('heading',), 'test': ('path',), 'carry': ('object', 'to'), 'assist': ('of',), 'inspect': ('of',)}
        if m.get('type') not in allowed:
            raise ValueError(f"{what} needs a type: {', '.join(allowed)}. Got {m.get('type')!r}")
        m = dict(m)
        kind = m.pop('type')
        check(m, (*allowed[kind], 'speed'), what, needed.get(kind, ()))
        speed = m.pop('speed', None)
        speed = None if speed is None else number(speed, 'speed', what)
        start = self.start
        if kind == 'hold':
            self.pilot.hold()
            self.path = np.array([start, start])
        elif kind == 'drift':  # all engines off
            self.pilot.stop()
        elif kind in ('follow', 'survey'):
            if kind == 'survey':
                m['heading'] = np.radians(m.get('heading', 0.0))
                points = lawnmower(**arguments(lawnmower, m, what))
            else:
                if not all(np.ndim(p) == 1 and len(p) in (3, 4) for p in m['points']):
                    raise ValueError(f'{what}: every point needs north, east and down in m, and an ROV or a robot with joints can have a heading as the fourth number')
                points = [[*p[:3], *np.radians(p[3:])] for p in m['points']]
            self._in_the_air(points, what)
            self.pilot.follow(points, speed)
            self.path = np.array([start, *[p[:3] for p in points]], float)
        elif kind == 'go_to':
            point, yaw = m['point'], m.get('yaw')
            self._in_the_air([point], what)
            self.pilot.go_to(point, None if yaw is None else np.radians(yaw), speed)
            self.path = np.array([start, point], float)
        elif kind == 'test':
            if self.kind != 'rov':
                raise ValueError(f'{what}: the test paths are for ROVs, which can move in all six directions')
            if m['path'] not in TESTS:
                raise ValueError(f"{what}: path must be one of {', '.join(TESTS)}, not {m['path']!r}")
            if speed is not None:
                raise ValueError(f'{what}: a test path has its own speed')
            way = FixedPath(m['path'], start)
            self.pilot.track(way)
            self.path = np.array([way(t).eta[:3] for t in np.arange(0.0, way.duration + 0.5, 0.5)])
        elif kind == 'carry':
            self.carry = Carry(self.gripper, self.objects or {}, **m, **({} if speed is None else {'speed': speed}))
            self.path = self.carry.route(start)
        elif kind == 'scout':
            self.task = Scout(self, self.objects, self.seed, **arguments(Scout, m, what, hidden=('agent', 'objects', 'seed')))
            self.task.speed, self.path = speed, self.task.route(start)
        elif kind == 'assist':
            self.task = Assist(self, **arguments(Assist, m, what, hidden=('agent', 'speed')), speed=speed)
            self.path = self.task.route(start)
        elif kind == 'inspect':
            self.task = inspection(self)(self, **arguments(inspection(self), m, what, hidden=('agent', 'speed')), speed=speed)
        elif kind == 'heading':
            self.pilot.keep_heading(np.radians(m['heading']), speed, m.get('depth', start[2]))

    @staticmethod
    def _together(own, entry, key):
        """The entry of the vehicle file with the changes of the scenario. false switches it off, and another file replaces all of it."""
        if entry is False or entry is None:
            return None
        entry = {} if entry is True else {key: entry} if isinstance(entry, str) else entry
        if not isinstance(entry, dict):
            raise ValueError(f'mooring and turbine need entries or the name of a file, not {entry!r}')
        own = {key: own} if isinstance(own, str) else own or {}
        return dict(entry) if entry.get(key) not in (None, own.get(key)) else {**own, **entry}

    def _only_a_platform(self, cfg):
        for k in ('controller', 'twin', 'reconfigure', 'autopilot', 'initial_speed', 'track', 'avoid', 'planner', 'tether', 'gripper', 'gyro', 'pad', 'icing', 'actuator_faults'):
            if cfg.get(k):
                raise ValueError(f'{self.name} is a platform and cannot have the entry {k}')
        if cfg.get('start') is not None and np.shape(cfg['start']) == (3,) and cfg['start'][2] != 0:
            raise ValueError(f'{self.name}: the third number of the start of a platform is 0. Its draft follows from its file, and an offset has its own entry')

    def _settle(self, cfg):
        """A platform begins where it rests in the mean wind and the current, or at an offset from there."""
        sim, v = self.sim, self.sim.vehicle
        v.upright(None if sim.mooring is None else sim.mooring.stiffness())
        place, attitude = v.rest(sim.position, sim.euler[2], sim.ocean, sim.mooring)
        off = np.asarray(cfg.get('offset', np.zeros(6)), float)
        if off.shape != (6,) or not np.isfinite(off).all():
            raise ValueError(f'{self.name}: offset needs six numbers, north, east and down in m, and roll, pitch and yaw in degrees')
        self.rest = place, np.array(attitude)
        sim.initial = place + off[:3], np.array(attitude) + np.radians(off[3:]), np.zeros(6)
        sim.reset()

    def _in_the_air(self, points, what):
        low = -5.0 if self.kind == 'plane' else 0.0
        if self.sim.vehicle.airborne and any(p[2] > low for p in points):
            raise ValueError(f'{what}: the third number of a point is negative in the air, for example -60 for a height of 60 m')

    def _keep_clear(self, state, others):
        """Leave the path for other vehicles. Their place and speed are the true ones, as from an ideal AIS."""
        pilot, sim = self.pilot, self.sim
        if self.avoid is None and self.planner is None:
            return
        pilot.detour = None
        if self.planner is None and not others or pilot.status.mode not in ('follow', 'go_to') or pilot.path is None or pilot.path.finished or not sim.steps:
            return
        seen = {n: (o.sim.position, o.sim.velocity_ned, float(o.sim.vehicle.size[0]))
                for n, o in (others or {}).items() if o is not self and (o.sim.vehicle.on_surface or self.planner is not None) and not o.sim.vehicle.airborne}
        if self.planner is not None:
            seen = {n: o for n, o in seen.items() if abs(o[0][2] - state.position[2]) < 3.0 + 0.1 * o[2]}  # at the same depth
            pilot.detour = self.planner.update(sim.t, state.position, euler_from_rotation(state.R)[2] + pilot.crab, state.nu[5], state.nu[0],
                                               pilot.path.ahead, pilot.planned, seen, sim.ocean.world)
            return
        pilot.detour = self.avoid.update(sim.t, state.position, state.R @ state.nu[:3], pilot.path.ahead, pilot.planned, seen,
                                         sim.ocean.world)

    @property
    def finished(self):
        """True when the mission is done."""
        for task in (self.carry, self.task):
            if task is not None:
                return task.finished
        return self.pilot.status.finished

    def _begin(self, vehicle, cfg):
        """A drone begins on the deck of its boat with still rotors, or it hovers."""
        sim = self.sim
        if cfg.get('deck') is None:
            vehicle.speed[:] = vehicle.hover
            return
        boat = self.carrier
        _, velocity, turn = boat.pad.state()
        yaw = self.sim.euler[2]
        c, s = np.cos(yaw), np.sin(yaw)
        R = turn @ np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
        sim.initial = (sim.position.copy(), np.array(euler_from_rotation(R)), np.array([*(R.T @ velocity), *(R.T @ turn @ boat.sim.nu[3:])]))
        sim.reset()

    def report(self):
        """What this vehicle tells its team, see team.py."""
        s, task = self.state, self.task
        return Report(time=self.sim.t, position=s.position.copy(), velocity=s.R @ s.nu[:3], euler=np.array(euler_from_rotation(s.R)), rates=s.nu[3:].copy(),
                      doing=None if task is None else task.doing, found=None if task is None or task.found is None else dict(task.found))

    @property
    def state(self):
        """State for the autopilot: the truth or the estimate from the sensors."""
        if self.navigation is None:
            return State.of(self.sim)
        n = self.navigation
        return State(n.position.copy(), n.R, n.nu, n.nu_dot.copy())

    def step(self, others=None):
        """Advance by one time step. others maps vehicle names to agents."""
        sim = self.sim
        if self.usbl_vehicle is not None:
            self.sensors.settings['usbl']['reference'] = others[self.usbl_vehicle].sim.position.copy()
        for f in self.faults:
            if sim.t >= f.get('start', 0.0):
                sim.vehicle.efficiency[f['actuator']] = 1.0 - f['loss']
        self.sensors.others = [o.sim for o in others.values() if o is not self] if others else ()
        if sim.ocean.neighbors is not None:
            sim.ocean.neighbors.others = [o.ocean.neighbors.hull for o in self.sensors.others if o.ocean.neighbors is not None]
        self.measurements = self.sensors.measure(sim)
        if self.navigation is not None:
            self.navigation.update(self.measurements)
        if sim.steps % self.every == 0 and not self.moved:
            state, dt = self.state, self.every * sim.dt
            if self.twin is not None:
                if sim.steps:
                    self.twin.update(state.position, state.R, state.nu, self.command, dt,
                                     sim.ocean.wind.at(sim.position[0], sim.position[1]), self.every,
                                     0.0 if self.navigation is None else self.navigation.velocity_doubt)
                if self.reconfigure:
                    self.pilot.efficiency = self.twin.efficiency
            if self.manual is not None:
                self.command = np.asarray(self.manual, float)
            elif self.controller is not None:
                command = np.asarray(self.controller.update(state, dt, self.sensors.last), float)
                if command.shape != self.command.shape or not np.isfinite(command).all():
                    raise ValueError(f"the controller of {self.name} must return {self.command.size} finite numbers "
                                     f"({', '.join(sim.vehicle.command_names)}), got {command}")
                self.command = command
            else:
                if self.kind == 'plane':
                    self.pilot.wind = sim.ocean.wind.at(sim.position[0], sim.position[1], -sim.position[2])
                elif self.kind == 'snake':
                    self.pilot.joints = sim.vehicle.inner
                self._keep_clear(state, others)
                if self.carry is not None and not self.carry.finished and not self.carry.failed:
                    self.carry.update(self.pilot, state, sim.t)
                if self.task is not None and sim.capsized is None:
                    self.task.update(self.pilot, state, sim)
                self.command = self.pilot.update(state, dt)
            if self.sensors.supply is not None and sim.steps and not self.sensors.drain(sim, dt):
                self.command = np.zeros(self.command.size)  # the battery is empty
        if self.tether is not None:
            self.tether.update()
        sim.step(self.command)
        if sim.mooring is not None:
            sim.mooring.update()
        if self.gripper is not None:
            self.gripper.update()
        if self.objects:
            self.objects.advance(sim.steps)
