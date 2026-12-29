"""Wind turbine on a floating platform or on a fixed base.

The rotor is calculated from its blades with blade element momentum theory, the method of the open-source program OpenFAST (AeroDyn): every
blade element has the lift and the drag of its airfoil, and the wind that the rotor slows down follows from the balance of momentum with the
losses at the tip and the root (Prandtl) and the correction for a heavily loaded rotor (Buhl, 2005, NREL/TP-500-36834). The equations are solved
in the form of S. A. Ning, A simple solution method for the blade element momentum equations with guaranteed convergence, Wind Energy 17, 2014.
The result is a table of power and thrust over the tip speed ratio and the blade pitch, made once and kept.

In the simulation the rotor turns with its own inertia. The generator and the blade pitch have the controller of the NREL 5-MW turbine
(Jonkman et al., 2009, NREL/TP-500-38060). The wind on the rotor is the one at the hub relative to the motion of the hub, so the rotor damps the
platform, or drives it if the controller is too fast (Jonkman, 2010, NREL/TP-500-47535). Its spin gives a gyroscopic moment.

A vehicle of the type platform has it with the entry

    turbine: {model: nrel_5mw}                   # or the path of an own file with the same entries
    turbine: {model: nrel_5mw, stop: 60}         # the blades turn out of the wind at 60 s, for an inspection. stop: 0 is a parked turbine

Not included: bending of the blades and the tower, the shadow of the tower, wind that differs over the rotor, and wind from the side.
"""
from math import cos, exp, pi, radians, sin, sqrt
from pathlib import Path

import numpy as np
import yaml

from .cache import kept
from .entries import check
from .frames import cross

FOLDER = Path(__file__).parent / 'turbines'
RATIOS = np.concatenate([[0.05, 0.5, 1.0, 1.5], np.arange(2.0, 14.01, 0.4), [15.0, 17.0, 20.0, 25.0]])
PITCH = np.concatenate([np.arange(-4.0, 30.01, 1.0), [35.0, 40.0, 50.0, 60.0, 70.0, 80.0, 90.0]])


def _losses(F, k):
    """Share of the wind that the rotor takes away, for the load k of an element. Buhl's curve for a heavily loaded rotor."""
    light = k <= 2.0 / 3.0
    g1, g2, g3 = 2.0 * F * k - (10.0 / 9.0 - F), 2.0 * F * k - F * (4.0 / 3.0 - F), 2.0 * F * k - (25.0 / 9.0 - 2.0 * F)
    root = np.sqrt(np.maximum(g2, 1e-12))
    heavy = np.where(np.abs(g3) < 1e-6, 1.0 - 0.5 / root, (g1 - root) / np.where(np.abs(g3) < 1e-6, 1.0, g3))
    return np.where(light, k / (1.0 + np.where(light, k, 0.0)), heavy)


def performance(blade, airfoils, radius, hub_radius, blades=3, cone=0.0, ratios=RATIOS, pitch=PITCH):
    """Power and thrust coefficient of a rotor, one row for every tip speed ratio and one column for every blade pitch in degrees.

    blade: rows of distance from the shaft in m, twist in degrees, length and chord in m, and the name of the airfoil.
    airfoils: for every name an array with the angle of attack in degrees, lift and drag."""
    lam, beta = np.meshgrid(np.asarray(ratios, float), np.asarray(pitch, float), indexing='ij')
    cc, power, thrust = cos(cone), np.zeros(lam.shape), np.zeros(lam.shape)
    for r, twist, length, chord, name in blade:
        p, solid, lr = airfoils[name], blades * chord / (2.0 * pi * r), lam * r / radius

        def element(phi):
            s, c = np.sin(phi), np.cos(phi)
            alpha = np.degrees(phi) - twist - beta
            cl, cd = np.interp(alpha, p[:, 0], p[:, 1]), np.interp(alpha, p[:, 0], p[:, 2])
            cn, ct = cl * c + cd * s, cl * s - cd * c
            f = np.ones_like(phi)
            for gap, base in ((radius - r, r), (r - hub_radius, hub_radius)):
                f = f * 2.0 / pi * np.arccos(np.minimum(np.exp(-0.5 * blades * gap / (base * np.maximum(np.abs(s), 1e-9))), 1.0))
            f = np.maximum(f, 1e-4)
            k, kp = solid * cn / (4.0 * f * s * s), solid * ct / (4.0 * f * s * np.where(np.abs(c) < 1e-12, 1e-12, c))
            a = np.where(phi > 0.0, _losses(f, k), np.where(k > 1.0, k / np.where(k > 1.0, k - 1.0, 1.0), 0.0))
            return s / np.where(np.abs(1.0 - a) < 1e-12, 1e-12, 1.0 - a) - c / lr * (1.0 - kp), a, kp, cn, ct
        lo, hi = np.full(lam.shape, 1e-6), np.full(lam.shape, 0.5 * pi)
        done = element(lo)[0] * element(hi)[0] <= 0.0
        for a, b in ((-0.25 * pi, -1e-6), (0.5 * pi, pi - 1e-6)):
            x, y = np.where(done, lo, a), np.where(done, hi, b)
            done = done | (element(x)[0] * element(y)[0] <= 0.0)
            lo, hi = x, y
        start = element(lo)[0]
        for _ in range(45):
            middle = 0.5 * (lo + hi)
            same = element(middle)[0] * start > 0.0
            lo, hi = np.where(same, middle, lo), np.where(same, hi, middle)
        _, a, kp, cn, ct = element(0.5 * (lo + hi))
        w2 = (cc * (1.0 - a)) ** 2 + (lr * cc / np.where(np.abs(1.0 - kp) < 1e-9, 1e-9, 1.0 - kp)) ** 2  # speed at the element to the wind speed, squared
        part = blades * chord * length / (pi * radius ** 2) * w2
        thrust += part * cn * cc
        power += part * ct * cc * lr
    return power, thrust


def load_turbine(name):
    """A turbine file of the package, or the path of an own one. The airfoil file lies beside it."""
    path = Path(name)
    if path.suffix not in ('.yaml', '.yml'):
        path = FOLDER / f'{name}.yaml'
    if not path.is_file():
        raise FileNotFoundError(f'no turbine file {path}. Built-in turbines: {sorted(p.stem for p in FOLDER.glob("*.yaml"))}')
    cfg = yaml.safe_load(path.read_text(encoding='utf-8'))
    tables = {}
    for line in (path.parent / cfg['airfoils']).read_text(encoding='utf-8').splitlines():
        if line.strip() and not line.startswith('#'):
            n, *x = line.split(',')
            tables.setdefault(n.strip(), []).append([float(v) for v in x])
    cfg['airfoils'] = {n: np.array(sorted(v)) for n, v in tables.items()}
    missing = {b[4] for b in cfg['blade']} - set(cfg['airfoils'])
    if missing:
        raise ValueError(f'{path.name}: there is no airfoil {sorted(missing)[0]} in its airfoil file')
    return cfg


class Turbine:
    """Rotor, generator and controller. The axes are those of the vehicle that carries it."""

    ENTRIES = ('model', 'stop', 'tower', 'controller', 'yaw')

    def __init__(self, cfg, g=9.81, stop=None, yaw=None):
        self.cfg, self.name, self.stop, self.g = cfg, cfg['name'], stop, g
        r, t, n = cfg['rotor'], cfg['tower'], cfg['nacelle']
        self.radius, self.tilt, self.inertia = r['radius'], radians(r.get('tilt', 0.0)), r['inertia']
        self.area = pi * self.radius ** 2
        self.gear, self.generator_inertia, self.efficiency = (cfg['generator'][k] for k in ('gearbox', 'inertia', 'efficiency'))
        self.spin_inertia = self.inertia + self.generator_inertia * self.gear ** 2
        self.height = t['top'] + r['shaft'] + r['overhang'] * sin(self.tilt)  # of the hub above the water
        self.ratios, self.pitches = RATIOS, PITCH
        parts = [cfg['blade'], sorted((k, v) for k, v in cfg['airfoils'].items()), r['radius'], r['hub_radius'], r['blades'], r.get('cone', 0.0)]
        self.cp, self.ct = kept('rotor', parts, lambda: performance(cfg['blade'], cfg['airfoils'], r['radius'], r['hub_radius'], r['blades'], radians(r.get('cone', 0.0))))
        m = np.array(t['mass'], float)
        z = np.linspace(m[0, 0], m[-1, 0], 2001)
        q = np.interp(z, m[:, 0], m[:, 1])
        total = lambda f: float(np.sum(0.5 * (f[1:] + f[:-1]) * np.diff(z)))
        mass = total(q)
        middle = total(q * z) / mass
        side = total(q * (z - middle) ** 2)
        spin = mass * (np.mean(t['diameter']) / 2.0) ** 2  # a thin tube
        self.tower = mass, np.array([0.0, 0.0, -middle]), np.diag([side, side, spin])
        # The tower in the wind, in ten pieces: height, half of drag times area
        edges = np.linspace(t['base'], t['top'], 11)
        self.sail = 0.5 * (edges[1:] + edges[:-1])
        self.sail_area = 0.5 * t.get('drag', 0.7) * np.interp(self.sail, [t['base'], t['top']], t['diameter']) * np.diff(edges)
        self._nacelle, self._rotor = n, r
        self.box = n.get('size', (3.2 * r['overhang'], 5.0 / 3.87 * t['diameter'][1]))  # length and width of the nacelle
        c = self.control = cfg['controller']
        self.sync = c['rated_speed'] / (1.0 + 0.01 * c['slip'])
        torque = c['rated_mechanical_power'] / (c['reference_speed'] if c['constant_torque'] else c['rated_speed'])
        self.slope15 = c['region_2_constant'] * c['region_2_speed'] ** 2 / (c['region_2_speed'] - c['cut_in_speed'])
        self.slope25 = torque / (c['rated_speed'] - self.sync)
        self.change = (self.slope25 - sqrt(self.slope25 * (self.slope25 - 4.0 * c['region_2_constant'] * self.sync))) / (2.0 * c['region_2_constant'])
        self.rated_torque = c['rated_mechanical_power'] / c['reference_speed']
        self.given = yaw is not None
        self.face(radians(yaw or 0.0))
        self.speed, self.pitch, self.torque, self.angle = 0.0, 0.0, 0.0, 0.0  # rad/s of the rotor, rad, N m of the generator, rad
        self.filtered, self.sum, self.wind, self.thrust, self.aero, self.t = 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
        self.begin = {}

    @classmethod
    def from_config(cls, entry, g=9.81):
        entry = {'model': entry} if isinstance(entry, str) else entry
        check(entry, cls.ENTRIES, 'the entry turbine', ('model',))
        cfg = load_turbine(entry['model'])
        for part in ('tower', 'controller'):
            if entry.get(part):
                check(entry[part], cfg[part], f'the entry {part} of the turbine')
                cfg[part] = {**cfg[part], **entry[part]}
        return cls(cfg, g, entry.get('stop'), entry.get('yaw'))

    def face(self, yaw):
        """Turn the nacelle: yaw is the direction from the tower to the rotor, from the bow of the vehicle to starboard, in rad."""
        c, s, r, n, t = cos(yaw), sin(yaw), self._rotor, self._nacelle, self.cfg['tower']
        self.yaw = yaw
        level = np.array([c, s, 0.0])
        self.ahead = cos(self.tilt) * level + np.array([0.0, 0.0, -sin(self.tilt)])  # along the shaft into the wind
        self.hub = np.array([0.0, 0.0, -t['top'] - r['shaft']]) + r['overhang'] * self.ahead
        spin = 0.5 * r['inertia']  # of a flat rotor about an axis in its plane
        self.masses = [self.tower, (n['mass'], -n['behind'] * level + [0.0, 0.0, -t['top'] - n['above']], np.diag([0.0, 0.0, n['yaw_inertia']])),
                       (r['mass'], self.hub, spin * np.eye(3) + (r['inertia'] - spin) * np.outer(self.ahead, self.ahead))]

    def coefficients(self, ratio, pitch):
        """Power and thrust coefficient for a tip speed ratio and a pitch in rad."""
        x, y = min(max(ratio, self.ratios[0]), self.ratios[-1]), min(max(np.degrees(pitch), self.pitches[0]), self.pitches[-1])
        i, j = min(np.searchsorted(self.ratios, x, 'right') - 1, len(self.ratios) - 2), min(np.searchsorted(self.pitches, y, 'right') - 1, len(self.pitches) - 2)
        f, g = (x - self.ratios[i]) / (self.ratios[i + 1] - self.ratios[i]), (y - self.pitches[j]) / (self.pitches[j + 1] - self.pitches[j])
        w = np.array([[(1 - f) * (1 - g), (1 - f) * g], [f * (1 - g), f * g]])
        return float((w * self.cp[i:i + 2, j:j + 2]).sum()), float((w * self.ct[i:i + 2, j:j + 2]).sum())

    def loads(self, U, speed, pitch, air):
        """Thrust in N and torque of the wind in N m, for the wind speed U along the shaft."""
        if U <= 0.05:
            return 0.0, 0.0
        ratio = max(speed * self.radius / U, self.ratios[0])
        cp, ct = self.coefficients(ratio, pitch)
        q = 0.5 * air * self.area * U * U
        torque = q * self.radius * cp / min(ratio, self.ratios[-1])
        return q * ct, torque

    def power(self):
        """Electrical power in W."""
        return self.torque * self.speed * self.gear * self.efficiency

    @property
    def stopped(self):
        return self.stop is not None and self.t >= self.stop

    def _generator(self, w):
        c = self.control
        if w >= c['rated_speed'] or self.pitch >= c['region_3_pitch']:
            return self.rated_torque if c['constant_torque'] else c['rated_mechanical_power'] / max(w, 1.0)
        if w <= c['cut_in_speed']:
            return 0.0
        if w < c['region_2_speed']:
            return self.slope15 * (w - c['cut_in_speed'])
        if w < self.change:
            return c['region_2_constant'] * w * w
        return self.slope25 * (w - self.sync)

    def advance(self, dt, U, air):
        """One time step of rotor and controller in the wind U along the shaft. Returns the thrust."""
        c, w = self.control, self.speed * self.gear
        old = exp(-dt * c['filter'])
        self.filtered = (1.0 - old) * w + old * self.filtered
        if self.stopped or U > self.cfg['cut_out'] * 1.5:
            wanted, target = 0.0, c['largest_pitch']
        else:
            wanted = min(self._generator(self.filtered), c['largest_torque'])
            gain = 1.0 / (1.0 + self.pitch / c['gain_half'])
            error = self.filtered - c['reference_speed']
            self.sum = min(max(self.sum + error * dt, 0.0), c['largest_pitch'] / (gain * c['pitch_integral']))
            target = min(max(gain * (c['pitch_gain'] * error + c['pitch_integral'] * self.sum), 0.0), c['largest_pitch'])
        self.torque += min(max(wanted - self.torque, -c['torque_rate'] * dt), c['torque_rate'] * dt)
        self.pitch += min(max(target - self.pitch, -c['pitch_rate'] * dt), c['pitch_rate'] * dt)
        self.thrust, self.aero = self.loads(U, self.speed, self.pitch, air)
        self.speed = max(self.speed + dt * (self.aero - self.torque * self.gear) / self.spin_inertia, 0.0)
        if self.stopped and self.speed < 0.1:  # the brake holds the rotor when it is almost still
            self.speed = max(self.speed - 0.02 * dt, 0.0)
        self.angle = (self.angle + dt * self.speed) % (2.0 * pi)
        self.wind, self.t = U, self.t + dt
        return self.thrust

    def settle(self, U, air=1.225, seconds=400.0):
        """Speed, pitch and torque that the turbine has in a steady wind. The simulation begins with them."""
        self.t = 0.0
        if self.stopped:
            self.speed, self.pitch, self.torque = 0.0, self.control['largest_pitch'], 0.0
        else:
            stop, self.stop = self.stop, None
            self.speed, self.pitch, self.torque = 0.9 * self.control['rated_speed'] / self.gear if U > self.cfg['cut_in'] else 0.0, 0.0, 0.0
            self.filtered = self.speed * self.gear
            fast = {**self.control, 'pitch_gain': 0.01882681 / 0.006275604 * self.control['pitch_gain']} if self.control['constant_torque'] else self.control
            keep, self.control = self.control, fast
            for _ in range(int(seconds / 0.05)):
                self.advance(0.05, U, air)
            self.control, self.stop = keep, stop
        self.t, self.filtered = 0.0, self.speed * self.gear
        self.thrust, self.aero = self.loads(U, self.speed, self.pitch, air)
        self.begin = {k: getattr(self, k) for k in ('t', 'speed', 'pitch', 'torque', 'angle', 'filtered', 'sum', 'wind', 'thrust', 'aero')}
        return self.thrust

    def restart(self):
        """Back to the state from settle."""
        for k, x in self.begin.items():
            setattr(self, k, x)

    def step(self, dt, nu, position, R, ocean):
        """Advance rotor and controller, and give the force and moment on the vehicle in body axes."""
        p, air = position + R @ self.hub, ocean.air_density()
        U = R.T @ np.array([*ocean.wind.at(p[0], p[1], max(-p[2], 1.0)), 0.0]) - nu[:3] - cross(nu[3:], self.hub)
        T = self.advance(dt, float(-U @ self.ahead), air)
        return self.push(T, nu, R, lambda z: ocean.wind.at(p[0], p[1], z), air)

    def push(self, T, nu, R, wind, air):
        """Force and moment on the vehicle in body axes for the thrust T. wind: function of the height for its north and east part."""
        out = np.empty(6)
        out[:3] = F = -T * self.ahead
        spin = -self.speed * self.inertia * self.ahead  # clockwise for someone who stands in front of the rotor
        out[3:] = cross(self.hub, F) - self.torque * self.gear * self.ahead - cross(nu[3:], spin)
        for z, a in zip(self.sail, self.sail_area):
            u = R.T @ np.array([*wind(z), 0.0]) - nu[:3] - cross(nu[3:], np.array([0.0, 0.0, -z]))
            D = air * a * sqrt(u[0] * u[0] + u[1] * u[1]) * np.array([u[0], u[1], 0.0])
            out[:3] += D
            out[3:] += cross(np.array([0.0, 0.0, -z]), D)
        return out

    def parts(self):
        """Tower, nacelle, hub and blades at this moment, for sensors and contacts: cylinders as (from, to, radius) and boxes as (middle, half size,
        3 x 3 matrix of the axes), all in the axes of the vehicle."""
        t, r = self.cfg['tower'], self._rotor
        z = np.linspace(t['base'], t['top'], 9)
        d = np.interp(z, [t['base'], t['top']], t['diameter'])
        tubes = [((0.0, 0.0, -a), (0.0, 0.0, -b), 0.25 * (p + q)) for a, b, p, q in zip(z[:-1], z[1:], d[:-1], d[1:])]
        tubes.append((self.hub - 1.5 * self.ahead, self.hub + 1.5 * self.ahead, r['hub_radius']))
        side = np.array([-sin(self.yaw), cos(self.yaw), 0.0])
        up = cross(self.ahead, side)  # -down for a rotor without tilt
        up = up if up[2] < 0.0 else -up
        long, wide = self.box
        middle = self.hub - (0.5 * long + 1.5) * self.ahead
        boxes = [(middle, 0.5 * np.array([long, wide, wide]), np.column_stack([self.ahead, side, up]))]
        cone = radians(r.get('cone', 0.0))
        cuts = np.linspace(0, len(self.cfg['blade']), 5).astype(int)
        for k in range(r['blades']):
            # Clockwise for someone who looks along the wind, so from up to starboard of the wind, and that is to -side
            a = self.angle + 2.0 * pi * k / r['blades']
            out = cos(cone) * (cos(a) * up - sin(a) * side) + sin(cone) * self.ahead
            along = cross(out, self.ahead)  # the way of the blade
            along = along / sqrt(along @ along)
            behind = cross(out, along)  # down the wind. The front edge of the blade turns into the wind with the pitch
            for i, j in zip(cuts[:-1], cuts[1:]):
                rows = self.cfg['blade'][i:j]
                first, last = rows[0][0] - 0.5 * rows[0][2], rows[-1][0] + 0.5 * rows[-1][2]
                chord, turn = np.mean([q[3] for q in rows]), radians(np.mean([q[1] for q in rows])) + self.pitch
                c, s = cos(turn), sin(turn)
                axes = np.column_stack([out, c * along - s * behind, c * behind + s * along])
                boxes.append((self.hub + 0.5 * (first + last) * out, 0.5 * np.array([last - first, chord, max(0.2 * chord, 0.3)]), axes))
        return tubes, boxes


__all__ = ['Turbine', 'performance', 'load_turbine']
