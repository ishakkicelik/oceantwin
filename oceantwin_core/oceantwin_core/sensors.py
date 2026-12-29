"""Navigation and perception sensors with noise, bias, dropouts and faults.

The default noise levels are typical orders of magnitude for small vehicles. They do not
describe one product. Replace them with the values from your data sheets.

The perception sensors send rays into the world: altimeter, sonar (forward-looking fan),
multibeam (fan across the track, to the seabed), lidar and radar. ais gives the reports of the
other vehicles. Their results have ranges (inf without an echo), directions (body axes) and
points (body axes, only the hits). Echoes from the water surface, multipath and absorption are
not modeled.

Instruments for the water, the wind, sound, magnetism and the battery, and the sonars that make
pictures are in instruments.py.
"""
from collections import deque
from copy import deepcopy
from math import cos, exp, radians, sqrt

import numpy as np

from .entries import check, dice
from .frames import cross, rotation_from_euler, wrap
from .instruments import DEFAULTS as INSTRUMENTS
from .instruments import Instruments
from .own import load
from .world import Solids, World

ATMOSPHERE = 101325.0  # Pa

DEFAULTS = {
    # rate in Hz, noise as standard deviation per sample
    'imu': {'rate': 50.0, 'accel_noise': 0.02, 'gyro_noise': 0.002, 'accel_bias': 0.02, 'gyro_bias': 0.0005},
    'ahrs': {'rate': 50.0, 'noise': [0.005, 0.005, 0.015], 'heading_bias': 0.0},
    'pressure': {'rate': 10.0, 'noise': 100.0},                   # Pa, 100 Pa is about 1 cm
    'dvl': {'rate': 5.0, 'noise': 0.01, 'min_altitude': 0.2, 'max_altitude': 50.0, 'dropout': 0.0},
    'gnss': {'rate': 1.0, 'noise': 0.8, 'velocity_noise': 0.05, 'max_depth': 0.2, 'dropout': 0.0},
    'usbl': {'rate': 0.5, 'noise': 0.5, 'relative_noise': 0.005, 'max_range': 500.0, 'dropout': 0.05,
             'latency': 0.5, 'reference': [0.0, 0.0, 1.0]},
    # Perception. position is in body axes in m, angles are in degrees.
    'altimeter': {'rate': 5.0, 'noise': 0.02, 'max_range': 100.0},
    'sonar': {'rate': 2.0, 'noise': 0.03, 'max_range': 40.0, 'beams': 96, 'fov': 120.0, 'tilt': 0.0},
    'multibeam': {'rate': 2.0, 'noise': 0.03, 'max_range': 150.0, 'beams': 96, 'fov': 120.0},
    'lidar': {'rate': 5.0, 'noise': 0.03, 'max_range': 100.0, 'beams': 180, 'channels': 8, 'vertical_fov': 30.0, 'tilt': 0.0},
    'radar': {'rate': 0.4, 'noise': 3.0, 'max_range': 3000.0, 'beams': 360},
    'ais': {'rate': 0.2, 'max_range': 20000.0},
    **INSTRUMENTS,  # new ones only at the end, because the number of a sensor is part of its random numbers
}
RAYS = ('altimeter', 'sonar', 'multibeam', 'lidar', 'radar')
SUITES = {'rov': ('imu', 'ahrs', 'pressure', 'dvl'),
          'auv': ('imu', 'ahrs', 'pressure', 'dvl', 'gnss'),
          'usv': ('imu', 'ahrs', 'gnss'),
          'ship': ('imu', 'ahrs', 'gnss', 'ais'),
          'snake': ('imu', 'ahrs', 'pressure', 'dvl'),
          'plane': ('imu', 'ahrs', 'gnss', 'barometer'),
          'drone': ('imu', 'ahrs', 'gnss', 'barometer'),
          'platform': ('imu', 'ahrs', 'gnss')}
FAULTS = ('dropout', 'bias', 'freeze', 'noise')


def ned_to_geodetic(origin, north, east):
    """Latitude and longitude in deg of a point near the origin (flat earth, WGS 84)."""
    a, e2 = 6378137.0, 6.69437999014e-3
    s = np.sin(radians(origin[0]))
    w = sqrt(1.0 - e2 * s * s)
    meridian, normal = a * (1.0 - e2) / w ** 3, a / w
    return origin[0] + np.degrees(north / meridian), \
        origin[1] + np.degrees(east / (normal * cos(radians(origin[0]))))


class Sensors(Instruments):
    """All sensors of one vehicle.

    config maps sensor names to changed settings. None or False removes a sensor. faults
    is a list such as {'sensor': 'dvl', 'type': 'dropout', 'start': 60, 'end': 90}. The
    types are dropout, freeze (repeats the last value), bias (adds value) and noise
    (multiplies the noise by value).
    """

    def __init__(self, kind, config=None, faults=(), seed=0):
        config = config or {}
        own = {n: c for n, c in config.items() if n not in DEFAULTS and isinstance(c, dict) and 'code' in c}
        unknown = set(config) - set(DEFAULTS) - set(own)
        if unknown:
            raise ValueError(f'unknown sensors {sorted(unknown)}, available: {sorted(DEFAULTS)}. '
                             'A sensor of your own needs the entry code, see own.py')
        self.settings, self.own = {}, {}
        for name in DEFAULTS:
            change = config.get(name, {} if name in SUITES[kind] else None)
            if change is None or change is False:
                continue
            if isinstance(change, dict):
                check(change, dict.fromkeys([*DEFAULTS[name], 'position', 'dropout', 'latency', *(('fov',) if name in RAYS else ())]), f'the sensor {name}')
            self.settings[name] = {**deepcopy(DEFAULTS[name]), **(change if isinstance(change, dict) else {})}
        for name, c in own.items():
            if not name.isidentifier():
                raise ValueError(f"the sensor name '{name}' may have only letters, digits and _")
            basic = {'rate': 10.0, **{k: c[k] for k in ('rate', 'latency', 'dropout') if k in c}}
            self.settings[name] = basic
            self.own[name] = load(c['code'], **{k: v for k, v in c.items() if k not in ('code', *basic)})
        self.faults = [dict(f) for f in faults]
        for f in self.faults:
            if f.get('sensor') not in self.settings or f.get('type') not in FAULTS:
                raise ValueError(f'sensor fault {f} needs a sensor of {sorted(self.settings)} and a type of {FAULTS}')
        self.rng = {name: dice(seed, 10 + i) for i, name in enumerate(DEFAULTS)}
        self.rng.update({name: dice(seed, 100 + i) for i, name in enumerate(self.own)})
        for f in self.faults:
            if f['sensor'] in self.own and f['type'] not in ('dropout', 'freeze'):
                raise ValueError('a sensor of your own can have the faults dropout and freeze')
        self.next = {name: 0.0 for name in self.settings}
        self.last, self.pending = {}, deque()
        self.others = ()  # simulators of the other vehicles, for the perception sensors and AIS
        self.prepare()
        self.rays = {name: self._directions(name, self.settings[name]) for name in RAYS if name in self.settings}
        if 'imu' in self.settings:
            s, r = self.settings['imu'], self.rng['imu']
            self.accel_bias = s['accel_bias'] * r.standard_normal(3)
            self.gyro_bias = s['gyro_bias'] * r.standard_normal(3)

    def _fault(self, name, t):
        """Active faults of one sensor: dropout, freeze, bias, noise factor."""
        out = {'dropout': False, 'freeze': False, 'bias': 0.0, 'noise': 1.0}
        for f in self.faults:
            if f['sensor'] == name and f.get('start', 0.0) <= t < f.get('end', np.inf):
                out[f['type']] = np.asarray(f['value'], float) if f['type'] in ('bias', 'noise') else True
        return out

    def measure(self, sim):
        """New measurements at the present time, as a dictionary of sensor name to values."""
        t, out = sim.t, {}
        for name, s in self.settings.items():
            if t + 1e-9 < self.next[name]:
                continue
            self.next[name] += 1.0 / s['rate']
            fault = self._fault(name, t)
            if fault['dropout'] or self.rng[name].random() < s.get('dropout', 0.0):
                continue
            if fault['freeze'] and name in self.last:
                value = {**self.last[name], 'time': t}
            else:
                value = self.own[name].measure(sim, self.rng[name], self.others) if name in self.own \
                    else getattr(self, '_' + name)(sim, s, fault, self.rng[name])
            if value is None:
                continue
            if not isinstance(value, dict):
                raise TypeError(f"the sensor '{name}' must return a dictionary or None, got {type(value).__name__}")
            value['time'] = t
            self.last[name] = value
            if s.get('latency'):
                self.pending.append((t + s['latency'], name, value))
            else:
                out[name] = value
        while self.pending and self.pending[0][0] <= t + 1e-9:
            _, name, value = self.pending.popleft()
            out[name] = value
        return out

    def _imu(self, sim, s, fault, rng):
        gravity = sim.R[2] * sim.vehicle.g
        force = sim.nu_dot[:3] + cross(sim.nu[3:], sim.nu[:3]) - gravity
        return {'acceleration': force + self.accel_bias + fault['bias']
                + fault['noise'] * s['accel_noise'] * rng.standard_normal(3),
                'angular_velocity': sim.nu[3:] + self.gyro_bias + fault['noise'] * s['gyro_noise'] * rng.standard_normal(3)}

    def _ahrs(self, sim, s, fault, rng):
        e = sim.euler + fault['noise'] * np.asarray(s['noise']) * rng.standard_normal(3)
        e[2] += s['heading_bias'] + fault['bias']
        return {'euler': wrap(e)}

    def _pressure(self, sim, s, fault, rng):
        rho_g = sim.ocean.rho * sim.vehicle.g
        p = ATMOSPHERE + rho_g * max(0.0, sim.position[2]) + fault['bias'] + fault['noise'] * s['noise'] * rng.standard_normal()
        return {'pressure': p, 'depth': (p - ATMOSPHERE) / rho_g}

    def _dvl(self, sim, s, fault, rng):
        if sim.vehicle.breaker > 0.5:
            return None  # air bubbles below the hull
        altitude = sim.ocean.depth_at(sim.position[0], sim.position[1]) - sim.position[2]
        if not s['min_altitude'] <= altitude <= s['max_altitude']:
            return None
        return {'velocity': sim.nu[:3] + fault['bias'] + fault['noise'] * s['noise'] * rng.standard_normal(3),
                'altitude': altitude + fault['noise'] * s['noise'] * rng.standard_normal()}

    def _gnss(self, sim, s, fault, rng):
        surface = -sim.ocean.elevation(sim.position[0], sim.position[1], sim.t)
        if not sim.vehicle.on_surface and sim.position[2] - surface > s['max_depth']:
            return None
        return {'position': sim.position[:2] + fault['bias'] + fault['noise'] * s['noise'] * rng.standard_normal(2),
                'velocity': sim.velocity_ned[:2] + fault['noise'] * s['velocity_noise'] * rng.standard_normal(2)}

    def _usbl(self, sim, s, fault, rng):
        distance = float(np.linalg.norm(sim.position - np.asarray(s['reference'], float)))
        if distance > s['max_range']:
            return None
        sigma = sqrt(s['noise'] ** 2 + (s['relative_noise'] * distance) ** 2)
        return {'position': sim.position + fault['bias'] + fault['noise'] * sigma * rng.standard_normal(3),
                'sigma': sigma}

    @staticmethod
    def _directions(name, s):
        """Unit vectors of all rays in body axes."""
        if name == 'altimeter':
            return np.array([[0.0, 0.0, 1.0]])
        half = radians(s.get('fov', 360.0)) / 2.0
        n = s['beams']
        a = np.linspace(-half, half, n) if half < 3.14 else np.linspace(-np.pi, np.pi, n, endpoint=False)
        if name == 'multibeam':
            return np.column_stack([np.zeros(n), np.sin(a), np.cos(a)])
        if name == 'radar':
            return np.column_stack([np.cos(a), np.sin(a), np.zeros(n)])
        if name == 'sonar':
            t = radians(s['tilt'])
            return np.column_stack([np.cos(a) * cos(t), np.sin(a), np.cos(a) * np.sin(t)])
        v = np.radians(np.linspace(-0.5, 0.5, s['channels']) * s['vertical_fov'] + s['tilt']) if s['channels'] > 1 else np.full(1, radians(s['tilt']))
        return np.stack([np.outer(np.cos(v), np.cos(a)), np.outer(np.cos(v), np.sin(a)),
                         np.outer(np.sin(v), np.ones(n))], 2).reshape(-1, 3)

    def mount(self, name, vehicle):
        """Position of a sensor in body axes: the entry position, or a usual place."""
        L, _, H = vehicle.size
        return np.asarray(self.settings[name].get('position') or {
            'lidar': [0.0, 0.0, -max(1.0, H)], 'radar': [0.0, 0.0, -max(1.2, 1.2 * H)], 'anemometer': [0.0, 0.0, -max(1.5, 1.5 * H)],
            'magnetometer': [0.0, 0.0, 0.0], 'lbl': [0.0, 0.0, 0.0], 'sonar': [0.5 * L + 0.02, 0.0, 0.0],
            'imaging_sonar': [0.5 * L + 0.02, 0.0, 0.0]}.get(name, [0.0, 0.0, 0.5 * H]), float)

    def _scan(self, name, sim, s, fault, rng):
        """Ranges of one ray sensor."""
        if name not in ('lidar', 'radar') and sim.vehicle.breaker > 0.5:
            return None  # air bubbles around the sensor
        mount, body = self.mount(name, sim.vehicle), self.rays[name]
        R = sim.R if name != 'radar' else rotation_from_euler(0.0, 0.0, sim.euler[2])
        origin, directions = sim.position + sim.R @ mount, body @ R.T
        world = sim.ocean.world or World(sim.ocean.seabed_depth)
        r = world.cast(origin, directions, s['max_range'], Solids.of_vehicles(self.others) if self.others else None)
        # Sound stays below the surface and light and radar stay above it.
        with np.errstate(divide='ignore', invalid='ignore'):
            surface = np.where(directions[:, 2] != 0.0, -origin[2] / directions[:, 2], np.inf)
        if name in ('lidar', 'radar') and origin[2] > 0 or name not in ('lidar', 'radar') and origin[2] < 0:
            return None
        r = np.where((surface > 0) & (r > surface), np.inf, r)
        r = r + fault['bias'] + fault['noise'] * s['noise'] * rng.standard_normal(r.size)
        hit = np.isfinite(r)
        out = {'ranges': r, 'directions': body, 'points': mount + (r[hit, None] * body[hit])}
        if name == 'radar':
            out['points'] = r[hit, None] * body[hit]
        if name == 'lidar':
            out['ranges'] = r.reshape(s['channels'], s['beams'])
        if name == 'altimeter':
            out = {'altitude': float(r[0])} if hit[0] else None
        return out

    def _altimeter(self, *a):
        return self._scan('altimeter', *a)

    def _sonar(self, *a):
        return self._scan('sonar', *a)

    def _multibeam(self, *a):
        return self._scan('multibeam', *a)

    def _lidar(self, *a):
        return self._scan('lidar', *a)

    def _radar(self, *a):
        return self._scan('radar', *a)

    def _ais(self, sim, s, fault, rng):
        """Reports of the other surface vehicles in range."""
        out = []
        for o in self.others:
            if o.vehicle.on_surface and np.linalg.norm(o.position - sim.position) <= s['max_range']:
                v = o.velocity_ned
                out.append({'name': o.vehicle.name, 'position': o.position[:2].copy(), 'speed': float(np.hypot(v[0], v[1])),
                            'course': float(np.arctan2(v[1], v[0])), 'heading': float(o.euler[2]),
                            'length': float(o.vehicle.size[0]), 'beam': float(o.vehicle.size[1])})
        return {'targets': out}


class NavigationFilter:
    """Strapdown navigation aided by DVL, pressure, GNSS, USBL and LBL.

    A Kalman filter with position, velocity and accelerometer bias. The attitude comes
    from the AHRS. A late USBL position is compared with the estimate at its own time.
    """

    def __init__(self, position, velocity=(0.0, 0.0, 0.0), gravity=9.81, settings=None, surface=False):
        """surface=True for a USV: the mean height is zero, because no sensor measures it."""
        self.x = np.concatenate([np.asarray(position, float), np.asarray(velocity, float), np.zeros(3)])
        self.P = np.diag([0.25] * 3 + [0.04] * 3 + [0.0025] * 3)
        self.g, self.surface = gravity, surface
        s = settings or DEFAULTS
        self.s = {**DEFAULTS, **s}
        self.euler, self.omega, self.force = np.zeros(3), np.zeros(3), None
        self.R, self.time = np.eye(3), None
        self.nu_dot, self._old_omega = np.zeros(6), None
        self.history = deque(maxlen=1000)
        self.rejected = 0
        self.measured = -np.inf  # last time that a sensor gave the velocity

    def _update(self, z, H, sigma, estimate=None, gate=5.0):
        H = np.atleast_2d(H)
        y = np.atleast_1d(z) - (H @ self.x if estimate is None else estimate)
        S = H @ self.P @ H.T + np.diag(np.broadcast_to(np.square(sigma), y.shape))
        if y @ np.linalg.solve(S, y) > gate ** 2 + 3.0 * y.size:  # outlier
            self.rejected += 1
            return False
        K = np.linalg.solve(S, H @ self.P).T
        self.x = self.x + K @ y
        A = np.eye(9) - K @ H
        self.P = A @ self.P @ A.T + K @ np.diag(np.broadcast_to(np.square(sigma), y.shape)) @ K.T
        return True

    def update(self, m):
        """Use the measurements of one time step."""
        if 'ahrs' in m:
            self.euler = m['ahrs']['euler']
            self.R = rotation_from_euler(*self.euler)
        if 'imu' in m:
            t = m['imu']['time']
            dt = 0.0 if self.time is None else t - self.time
            self.time, self.force = t, m['imu']['acceleration']
            omega = m['imu']['angular_velocity']
            if dt > 0:
                alpha = (omega - self.omega) / dt
                self.nu_dot[3:] += (1.0 - exp(-dt / 0.1)) * (alpha - self.nu_dot[3:])
                self._predict(dt)
            self.omega = omega
            self.nu_dot[:3] = self.force - self.x[6:] + self.R[2] * self.g - cross(omega, self.R.T @ self.x[3:6])
            self.history.append((t, self.x[:3].copy()))
        I = np.eye(9)
        if 'pressure' in m:
            self._update(m['pressure']['depth'], I[2:3], max(0.02, self.s['pressure']['noise'] / 1e4))
        if 'barometer' in m:
            self._update(-m['barometer']['height'], I[2:3], max(0.1, self.s['barometer']['noise'] / 12.0))
        if 'dvl' in m:
            H = np.zeros((3, 9))
            H[:, 3:6] = self.R.T
            if self._update(m['dvl']['velocity'], H, 1.5 * self.s['dvl']['noise']):
                self.measured = m['dvl']['time']
        if 'gnss' in m:
            if self._update(np.concatenate([m['gnss']['position'], m['gnss']['velocity']]), I[[0, 1, 3, 4]],
                            np.array([self.s['gnss']['noise']] * 2 + [self.s['gnss']['velocity_noise']] * 2)):
                self.measured = m['gnss']['time']
            if self.surface:
                self._update(0.0, I[2:3], 0.3)
        if 'usbl' in m:
            t = m['usbl']['time']
            old = min(self.history, key=lambda h: abs(h[0] - t))[1] if self.history else self.x[:3]
            self._update(m['usbl']['position'], I[:3], m['usbl']['sigma'], old)
        if 'lbl' in m:
            t = m['lbl']['time']
            then = min(self.history, key=lambda h: abs(h[0] - t))[1] if self.history else self.x[:3]
            now = self.x[:3].copy()
            for place, distance, sigma in zip(m['lbl']['places'], m['lbl']['ranges'], m['lbl']['sigma']):
                way = then + self.x[:3] - now - place  # with what the other distances have corrected
                r = max(float(np.linalg.norm(way)), 1e-3)
                self._update(distance, np.concatenate([way / r, np.zeros(6)]), sigma, np.array([r]))

    def _predict(self, dt):
        a = self.R @ (self.force - self.x[6:]) + [0.0, 0.0, self.g]
        self.x[:3] += dt * self.x[3:6] + 0.5 * dt * dt * a
        self.x[3:6] += dt * a
        F = np.eye(9)
        F[:3, 3:6] = dt * np.eye(3)
        F[3:6, 6:] = -dt * self.R
        self.P = F @ self.P @ F.T + np.diag([1e-6 * dt] * 3 + [4e-3 * dt] * 3 + [1e-6 * dt] * 3)

    @property
    def position(self):
        return self.x[:3]

    @property
    def nu(self):
        return np.concatenate([self.R.T @ self.x[3:6], self.omega])

    @property
    def velocity_doubt(self):
        """Uncertainty of the horizontal velocity in m/s when no DVL or GNSS has measured it for 3 s, otherwise 0."""
        if self.time is None or self.time - self.measured < 3.0:
            return 0.0
        return float(np.sqrt(np.linalg.eigvalsh(self.P[3:5, 3:5])[-1]))

    @property
    def position_sigma(self):
        return np.sqrt(np.diag(self.P)[:3])
