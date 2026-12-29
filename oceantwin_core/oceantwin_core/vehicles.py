"""Vehicle models: ROV with thrusters, torpedo-shaped AUV, twin-propeller USV and ships. Aircraft are in aircraft.py, robots with
joints in snake.py.

All models solve the same equation of motion for the body velocity nu in a moving fluid

    (M_RB + M_A) nu_dot = tau - C_RB nu - C_A(nu_r) nu_r - d(nu_r) - g(eta) + fluid loads

with nu_r the velocity relative to the water. For the fluid acceleration the added mass
sees the change of the water velocity along the path of the vehicle, and the pressure
force uses the acceleration of the water itself. ROVs, AUVs and small boats take the water
velocity at one point, which is a good approximation while the waves are much longer than the
vehicle. Ships take the mean over a box with the size of the hull.

The body axes are FRD and the world is NED. The state of a vehicle is kept outside this
module, in Simulator. The actuators keep their own state here.
"""
from math import atan2, exp, pi, radians, sqrt
from pathlib import Path

import numpy as np
import yaml

from . import hydrodynamics as hd
from .actuators import Lag, ThrusterCurve
from .drift import WaveDrift
from .frames import cross
from .gyro import Gyro
from .stability import Righting

CONFIG_DIR = Path(__file__).parent / 'config'

# Blendermann (1994), the values of blendermann94.m in MSS: drag across the hull, drag along the hull with the wind
# from ahead and from behind, cross-flow parameter, factor of the heeling moment
WIND_SHAPES = {
    'car_carrier': (0.95, 0.55, 0.60, 0.80, 1.2), 'cargo_vessel': (0.85, 0.65, 0.55, 0.40, 1.7),
    'container_ship': (0.90, 0.55, 0.55, 0.40, 1.4), 'diving_support_vessel': (0.90, 0.60, 0.80, 0.55, 1.7),
    'ferry': (0.90, 0.45, 0.50, 0.80, 1.1), 'fishing_vessel': (0.95, 0.70, 0.70, 0.40, 1.1),
    'supply_vessel': (0.90, 0.55, 0.80, 0.55, 1.2), 'passenger_liner': (0.90, 0.40, 0.40, 0.80, 1.2),
    'research_vessel': (0.85, 0.55, 0.65, 0.60, 1.4), 'speed_boat': (0.90, 0.55, 0.60, 0.60, 1.1),
    'tanker': (0.70, 0.90, 0.55, 0.40, 3.1), 'tender': (0.85, 0.55, 0.55, 0.65, 1.1)}


def _matrix(values):
    values = np.asarray(values, float)
    return np.diag(values) if values.ndim == 1 else values


class Vehicle:
    """Common parts of all models."""

    kind = ''
    command_names = ()
    on_surface = False
    airborne = False
    inner = None  # more states that the simulator integrates together with the motion, for example the gimbal of a gyro
    joints = 0  # of a robot with links, see snake.py
    gyro = None  # see gyro.py
    coupling = None  # damping besides the diagonal

    def __init__(self, cfg):
        self.cfg, self.name = cfg, cfg['name']
        self.size = np.asarray(cfg['size'], float)
        self.g, self.rho = cfg.get('gravity', 9.81), cfg.get('rho', 1025.0)
        self.viscosity = cfg.get('viscosity', 1e-6)
        self.tau = np.zeros(6)
        self.power = 0.0
        self.command = np.zeros(len(self.command_names))
        self.efficiency = np.ones(len(self.command_names))  # below 1 for a damaged actuator
        self.windage = cfg.get('windage')
        self._drift = None
        # Set by breaking.Breaking: thrust relative to deep water, strength of a breaker, its force
        self.immersion = np.ones(len(self.command_names))
        self.breaker, self.impact = 0.0, None
        self.propellers = None  # position in body axes and radius of every propeller
        self.propeller_of = None  # the commands that belong to them

    @property
    def gain(self):
        """Effect of every actuator relative to a healthy one in deep water."""
        return self.efficiency * self.immersion

    def set_immersion(self, factors):
        self.immersion[self.propeller_of] = factors

    @property
    def mass_matrix(self):
        return self.MRB + self.MA

    def _finish(self):
        self.Minv = np.linalg.inv(self.MRB + self.MA)

    def set_command(self, command):
        command = np.asarray(command, float)
        if command.shape != self.command.shape:
            raise ValueError(f'{self.name} needs {self.command.size} commands: {self.command_names}')
        if not np.all(np.isfinite(command)):
            raise ValueError('commands must be finite')
        self.command = command

    def actuate(self, step, dt):
        """Advance the actuators at the start of a step. step is the step counter."""
        raise NotImplementedError

    def actuator_wrenches(self, nu):
        """Body force and moment of every actuator without faults, one column each."""
        raise NotImplementedError

    def acceleration(self, t, nu, position, R, ocean):
        """Time derivative of the body velocity."""
        raise NotImplementedError

    def add_gyro(self, entry):
        self.gyro, self.inner = Gyro.from_config(entry, self), np.zeros(2)

    def inner_rate(self, nu, a):
        """Time derivative of inner. a: acceleration of the body."""
        return self.gyro.rate(self.inner, nu[3], a[3])

    def settle(self, inner):
        """The inner states after a time step, inside their limits."""
        return self.gyro.settle(inner)

    def _fluid(self, nu, position, R, ocean, t):
        """Relative velocity, rate of the water velocity seen by the vehicle, water acceleration."""
        v, local, grad = ocean.flow(position, t)
        vb = R.T @ v
        nu_r = nu.copy()
        nu_r[:3] -= vb
        steady = -cross(nu[3:], vb)
        path = R.T @ (local + grad @ (R @ nu[:3]))
        water = R.T @ (local + grad @ v)
        return nu_r, steady, path, water

    def _sway_in_roll(self, D):
        """Linear damping in 1/s that a free roll gets because the boat also moves to the side and in yaw."""
        i, K = np.ix_([1, 3, 5], [1, 3, 5]), np.zeros((3, 3))
        M, K[1, 1] = self.mass_matrix[i], self.G[3, 3]
        motion = np.linalg.eigvals(np.block([[np.zeros((3, 3)), np.eye(3)], [-np.linalg.solve(M, K), -np.linalg.solve(M, D[i])]]))
        roll = motion[np.argmax(motion.imag)]
        return -roll.real - 0.5 * self.Minv[3, 3] * D[3, 3] if roll.imag > 0.0 else 0.0

    def _righting(self, cfg, length, beam, draft, block, waterplane, volume, offset=None):
        """The righting arm at large angles, for a vehicle file with the entry depth. See stability.py."""
        self.righting, self.weight = None, self.rho * self.g * volume
        if cfg.get('depth') is not None and self.cfg.get('stability', 'hull') != 'linear':
            self.righting = Righting(self.gm, cfg.get('righting_form'), length=length, beam=beam, draft=round(draft, 4), depth=cfg['depth'], block=round(block, 5),
                                     waterplane=waterplane, midship=cfg.get('midship_coefficient'), offset=offset)

    def righting_arm(self, heel):
        """GZ in m for an angle between the deck and the water in rad."""
        return self.gm * heel if self.righting is None else self.righting(heel)

    def beyond_linear(self, heel):
        """Righting moment in Nm that comes on top of the linear one."""
        return 0.0 if self.righting is None else self.weight * (self.righting(heel) - self.gm * heel)

    def _upright(self, force, out, a, R, eta):
        """Buoyancy acts at right angles to the water surface. The linear model has it along the mast of the boat.

        out: change of the buoyancy in N against the vessel at rest, positive when the hull is deeper in the water. a: acceleration of
        the water in body axes. eta: heave, roll and pitch against the surface. A hull that follows the water needs the force m a. Only
        the rest comes from the hull that is too deep or too high, and that part stands on the surface. Without this a boat that heels
        and heaves in calm water would push itself sideways.
        """
        down = R[2] @ a
        rest, s, c = out + self.mass * down, np.sin(eta[3]), np.cos(eta[3])
        t, d = np.sin(eta[4]), np.cos(eta[4])
        extra = rest * np.array([t, -d * s, 1.0 - d * c])
        extra[2] += self.mass * (a[2] - down)
        force[:3] += extra
        x = self.flotation
        force[4] -= x * extra[2]
        force[5] += x * extra[1]

    def _roll(self, lightness, share, quadratic=0.0, elsewhere=(0.0, 0.0)):
        """The entry roll_damping of the vehicle file, see roll.py.

        lightness: roll acceleration for a moment of 1 Nm when the hull is free to move sideways. share: how much of the angular
        acceleration of a wave turns the hull against the water, 1 without added mass. quadratic: value in N m s^2 for a file without
        this entry. elsewhere: linear part in 1/s, can be negative, and quadratic part in 1/rad of the roll damping that other parts
        of the model make. The entry of the file means the whole damping that a decay test finds, so they are taken off.
        """
        entry = self.cfg.get('roll_damping') or {}
        unknown = set(entry) - {'linear', 'quadratic', 'cubic'}
        if unknown or any(float(x) < 0.0 for x in entry.values()):
            raise ValueError(f'{self.name}: roll_damping has the entries linear, quadratic and cubic, and none is negative')
        self.lightness, self.roll_share, self.elsewhere = float(lightness), float(share), elsewhere
        if 'linear' in entry:
            self.dl[3] = 2.0 * (float(entry['linear']) - elsewhere[0]) / lightness
        self.roll_drag = (float(entry.get('quadratic', 0.0)) - elsewhere[1]) / lightness, float(entry.get('cubic', 0.0)) / lightness
        if not entry:
            self.roll_drag = float(quadratic), 0.0

    def roll_resistance(self, p):
        """Quadratic and cubic part of the roll damping in Nm. p: roll rate against the water in rad/s."""
        b, c = self.roll_drag
        return (b * abs(p) + c * p * p) * p

    def roll_damping(self, speed=0.0):
        """Linear part in 1/s, quadratic part in 1/rad and cubic part in s/rad^2, as in roll.py."""
        return (0.5 * self.lightness * self.dl[3] + self.elsewhere[0], self.lightness * self.roll_drag[0] + self.elsewhere[1],
                self.lightness * self.roll_drag[1])

    def drift_force(self, nu, position, R, ocean, t):
        """Slow push of the waves, see drift.py."""
        if ocean.waves is None or not self.on_surface:
            return np.zeros(6)
        if self._drift is None:
            pontoon = self.cfg.get('pontoon')
            self._drift = WaveDrift(self.size[0], pontoon['beam'] if pontoon else self.size[1], self.draft,
                                    self.cfg.get('wave_drift'), 2 if pontoon else 1, self.rho)
        return self._drift.force(ocean.waves, position, atan2(R[1, 0], R[0, 0]), nu[0], t)

    def wind_force(self, nu, R, ocean, position=None):
        """Force and moment of the wind on the hull above the water, Blendermann (1994) as in blendermann94.m of MSS."""
        a = self.windage
        if not a:
            return np.zeros(6)
        if position is None or not ocean.wind.shelter or self.size[0] < 8.0:
            wind = ocean.wind.velocity if position is None else ocean.wind.at(position[0], position[1], a['height'])
            return self._wind_on(wind, 0.0, nu, R, ocean.air_density())
        # A long hull can lie with one end in the lee of a building. Five parts of it feel their own wind.
        out, mean, gust = np.zeros(6), *ocean.wind.parts(position[0], position[1], a['height'])
        for x in np.array([-0.4, -0.2, 0.0, 0.2, 0.4]) * self.size[0]:
            part = ocean.wind.shelter.part(position[0] + x * R[0, 0], position[1] + x * R[1, 0], a['height'])
            out += 0.2 * self._wind_on(part * mean + gust, x, nu, R, ocean.air_density())
        return out

    def _wind_on(self, wind, x0, nu, R, air=1.224):
        """The load of one wind velocity on the whole hull. x0 is the place where the force of a part of the hull acts."""
        a = self.windage
        rel = R.T @ np.array([*wind, 0.0]) - nu[:3]
        speed2 = rel[0] ** 2 + rel[1] ** 2
        if speed2 < 1e-9:
            return np.zeros(6)
        q = 0.5 * air * speed2
        gamma = atan2(-rel[1], -rel[0])  # where the wind comes from, measured from the bow
        cdt, bow, stern, delta, kappa = WIND_SHAPES[a.get('shape', 'speed_boat')]
        af, al, length = a['frontal_area'], a['lateral_area'], self.size[0]
        head = bow if abs(gamma) <= pi / 2 else stern
        den = 1.0 - 0.5 * delta * (1.0 - head * af / al / cdt) * np.sin(2.0 * gamma) ** 2
        x = -head * np.cos(gamma) / den * q * af
        y = -cdt * np.sin(gamma) / den * q * al
        n = (a['offset'] / length - 0.18 * (abs(gamma) - pi / 2)) * y * length + x0 * y
        return np.array([x, y, 0.0, kappa * a['height'] * y, 0.0, n])


class Rov(Vehicle):
    """Open-frame vehicle with fixed thrusters. The commands are thruster forces in N."""

    kind = 'rov'

    def __init__(self, cfg):
        t = cfg['thrusters']
        self.command_names = tuple(f'thruster_{i + 1}' for i in range(len(t['position'])))
        super().__init__(cfg)
        self.r_g = np.asarray(cfg['center_of_gravity'], float)
        self.r_b = np.asarray(cfg['center_of_buoyancy'], float)
        self.mass, self.weight = cfg['mass'], cfg['mass'] * self.g
        self.buoyancy = cfg['buoyancy']
        self.volume = self.buoyancy / (self.rho * self.g)
        self.MRB = hd.rigid_body_mass(self.mass, cfg['inertia'], self.r_g)
        self.MA = _matrix(cfg['added_mass'])
        D = _matrix(cfg['linear_damping'])
        self.dl, self.coupling = np.diag(D).copy(), D - np.diag(np.diag(D))
        self.dq = np.asarray(cfg['quadratic_damping'], float)
        self._finish()

        self.thruster_position = np.asarray(t['position'], float) + self.r_g
        if 'direction' in t:  # of the force, as vectors
            axes = np.asarray(t['direction'], float)
            axes = axes / np.linalg.norm(axes, axis=1)[:, None]
        else:
            axes = [[0.0, 0.0, 1.0] if a == 'down' else [np.cos(radians(a)), np.sin(radians(a)), 0.0] for a in t['direction_deg']]
        self.thruster_axis = np.array(axes)
        self.K = np.vstack([self.thruster_axis.T, np.cross(self.thruster_position, self.thruster_axis).T])
        self.K_pinv = np.linalg.pinv(self.K, rcond=1e-6)  # six thrusters of a BlueROV2 cannot pitch it
        self.polarity = np.asarray(t['polarity'], float)
        if isinstance(t['curve'], dict):  # thrust = constant * speed * |speed|, up to a highest thrust. The power is not known
            n = np.linspace(-1.0, 1.0, 161)
            table = np.column_stack([1500.0 + 400.0 * n, t['curve']['max_thrust'] * n * np.abs(n), 0.0 * n, 0.0 * n])
        else:
            table = np.loadtxt(CONFIG_DIR / t['curve'], delimiter=',', comments='#')
        self.curve = ThrusterCurve(table)
        self.propellers = np.column_stack([self.thruster_position, np.full(len(axes), t['propeller_diameter'] / 2.0)])
        self.propeller_of = np.arange(len(axes))
        horizontal, vertical = t.get('thrust_share', (1.0, 1.0))  # of the thrust in the table, found by identify.py
        self.share = np.where(np.abs(self.thruster_axis[:, 2]) > 0.7, vertical, horizontal)
        self.period = t.get('update_period', 0.02)
        self.lag = Lag(t['time_constant'], len(axes))
        self.pwm = np.full(len(axes), 1500.0)
        self.forces = np.zeros(len(axes))

    def scale_hydrodynamics(self, factors):
        """Multiply added mass, linear and quadratic damping by 6 factors each (18 values)."""
        f = np.asarray(factors, float)
        self.MA = self.MA @ np.diag(f[:6])
        self.dl, self.dq = self.dl * f[6:12], self.dq * f[12:18]
        self._finish()

    def allocate(self, wrench, efficiency=None):
        """Thruster forces with the smallest norm that give the body force and moment.

        With the efficiency of the thrusters (0 to 1) the load goes to the healthy ones.
        """
        if efficiency is None or np.all(np.asarray(efficiency) == 1.0):
            return self.K_pinv @ wrench
        e = np.asarray(efficiency, float)
        return np.where(e > 0.1, np.linalg.pinv(self.K * np.where(e > 0.1, e, 0.0), rcond=1e-3) @ wrench, 0.0)

    def actuate(self, step, dt):
        if step % max(1, round(self.period / dt)):
            return
        self.pwm = self.curve.pwm_for(self.polarity * self.command / self.share)
        self.power = float(self.curve.power_at(self.pwm).sum())
        self.forces = self.lag.step(self.polarity * self.share * self.curve.force_at(self.pwm), self.period)
        self.tau = self.K @ (self.gain * self.forces)

    def actuator_wrenches(self, nu):
        return self.K * self.forces

    def restoring(self, R):
        return hd.restoring_force(self.weight, self.buoyancy, R, self.r_g, self.r_b)

    def acceleration(self, t, nu, position, R, ocean):
        nu_r, steady, path, water = self._fluid(nu, position, R, ocean, t)
        force = self.tau - hd.coriolis_force(self.MRB, nu) - hd.coriolis_force(self.MA, nu_r) \
            - (self.dl + self.dq * np.abs(nu_r)) * nu_r - self.restoring(R) \
            + self.MA[:, :3] @ (steady + path)
        if self.coupling.any():
            force -= self.coupling @ nu_r
        pressure = self.rho * self.volume * water
        force[:3] += pressure
        force[3:] += cross(self.r_b, pressure)
        return self.Minv @ force


class Auv(Vehicle):
    """Torpedo-shaped AUV. The commands are rudder and stern plane angle in rad and rpm.

    Port of remus100.m (MSS), with the loads from waves added. A positive rudder angle turns
    the vehicle to starboard and a positive stern plane angle pushes the nose down, as in MSS.
    The motor turns the hull against the propeller.

    The hull is a spheroid. With the entry added_mass the file gives the mass, the radii of gyration, the added mass and the
    damping of the hull itself, for example from the program Capytaine, as in lauvMarie.m (MSS).
    """

    kind = 'auv'
    command_names = ('rudder_rad', 'stern_rad', 'propeller_rpm')

    def __init__(self, cfg):
        super().__init__(cfg)
        L, B, D = self.size
        self.r_g = np.asarray(cfg['center_of_gravity'], float)
        self.r_b = np.asarray(cfg['center_of_buoyancy'], float)
        self.from_file = 'added_mass' in cfg
        if self.from_file:
            self.a = L / 2.0
            self.mass = float(cfg['mass'])
            inertia = self.mass * np.square(np.asarray(cfg['gyration_radii'], float))
            self.MA = _matrix(cfg['added_mass'])
            radius = D / 2.0
        else:
            k = cfg.get('hull_scale', 1.0)
            self.a, radius = k * L / 2.0, k * D / 2.0
            self.mass, inertia = hd.spheroid_mass(self.a, radius, 1025.0)
            self.MA = np.diag(hd.spheroid_added_mass(self.a, radius, cfg['roll_added_inertia'], self.rho))
        self.inertia = np.diag(inertia)
        self.weight = self.buoyancy = self.mass * self.g
        self.MRB = hd.rigid_body_mass(self.mass, inertia, self.r_g)
        self._finish()

        if self.from_file:
            self.dl = np.asarray(cfg['linear_damping'], float)
            self.turning = self.dl[3:] * np.asarray(cfg.get('damping_growth', (0.0, 0.0, 0.0)), float)
        else:
            M = np.diag(self.MRB + self.MA)
            T1, T2, T6 = cfg['time_constants']
            z4, z5 = cfg['damping_ratios']
            stiffness = self.weight * (self.r_g[2] - self.r_b[2])
            w4, w5 = sqrt(stiffness / M[3]), sqrt(stiffness / M[4])
            self.dl = np.array([M[0] / T1, M[1] / T2, M[2] / T2, 2 * z4 * w4 * M[3], 2 * z5 * w5 * M[4], M[5] / T6])
            self.turning = np.zeros(3)
        self.area = 0.7 * L * D
        self.cd0 = cfg['drag_coefficient'] * pi * radius ** 2 / self.area
        self.cross_flow = hd.CrossFlowDrag(L, D, B, self.rho)
        p, f = cfg['propeller'], cfg['fins']
        self.prop, self.fins = p, f
        self.propellers, self.propeller_of = np.array([[-0.5 * L, 0.0, 0.0, 0.5 * p['diameter']]]), np.array([2])
        self.lever = f.get('lever', self.a)  # from the origin to the fins in m
        self.max_angle, self.max_rpm = radians(f['max_angle_deg']), p['max_rpm']
        self.lag = Lag([f['time_constant'], f['time_constant'], p['time_constant']], 3)
        self.actuator = np.zeros(3)

    def actuate(self, step, dt):
        target = np.clip(self.command, [-self.max_angle, -self.max_angle, -self.max_rpm],
                         [self.max_angle, self.max_angle, self.max_rpm])
        self.actuator = self.lag.step(target, dt)

    def actuator_wrenches(self, nu):
        return np.column_stack([self._actuator_force(row, nu) for row in np.diag(self.actuator)])

    def propulsion(self, rpm, speed):
        """Propeller thrust in N and shaft torque in N m. speed: through the water, in m/s."""
        p = self.prop
        n, D, Ja = rpm / 60.0, p['diameter'], p['max_advance_ratio']
        kt, kq = p['kt'][0] * abs(n) * n, p['kq'][0] * abs(n) * n
        if n > 0:
            advance = (1.0 - p['wake']) * speed / D * n
            kt += (p['kt'][1] - p['kt'][0]) / Ja * advance
            kq += (p['kq'][1] - p['kq'][0]) / Ja * advance
        return self.rho * D ** 4 * kt, self.rho * D ** 5 * kq

    def _actuator_force(self, actuator, nu_r):
        rudder, stern, rpm = actuator
        thrust, torque = self.propulsion(rpm, sqrt(nu_r[0] ** 2 + nu_r[1] ** 2 + nu_r[2] ** 2))
        f = self.fins
        qr = 0.5 * self.rho * (nu_r[0] ** 2 + nu_r[1] ** 2) * f['area'] * f['rudder_lift'] * rudder
        qs = 0.5 * self.rho * (nu_r[0] ** 2 + nu_r[2] ** 2) * f['area'] * f['stern_lift'] * stern
        return np.array([(1.0 - self.prop['thrust_deduction']) * thrust - qr * rudder - qs * stern,
                         -qr, -qs, -self.prop['roll_moment_factor'] * torque, -self.lever * qs, self.lever * qr])

    def acceleration(self, t, nu, position, R, ocean):
        nu_r, steady, path, water = self._fluid(nu, position, R, ocean, t)
        speed = sqrt(nu_r[0] ** 2 + nu_r[1] ** 2 + nu_r[2] ** 2)
        gain = self.gain
        if np.all(gain == 1.0):
            self.tau = self._actuator_force(self.actuator, nu_r)
        else:
            self.tau = sum(e * self._actuator_force(row, nu_r)
                           for e, row in zip(gain, np.diag(self.actuator)))
        damping = self.dl * nu_r
        damping[0] *= exp(-3.0 * (abs(nu_r[0]) if self.from_file else speed))  # the drag of the hull takes over at speed
        damping[3:] += self.turning * np.abs(nu[3:]) * nu[3:]
        force = self.tau - damping \
            + hd.lift_drag_force(self.size[2], self.area, self.cd0, atan2(nu_r[2], nu_r[0]), speed, self.rho) \
            + self.cross_flow(hd.cylinder_drag(self.size[0], self.size[1], nu_r[1], nu_r[2], self.viscosity), nu_r) \
            - hd.coriolis_force_cg(self.mass, self.inertia, self.r_g, nu_r, nu[3:]) \
            - hd.reduced_coriolis_force(self.MA @ nu_r, nu_r) \
            - hd.restoring_force(self.weight, self.buoyancy, R, self.r_g, self.r_b) \
            + self.MA[:, :3] @ path
        pressure = self.mass * water  # displaced water weighs as much as the vehicle
        force[:3] += pressure
        force[3:] += cross(self.r_b, pressure)
        out = self.Minv @ force
        out[:3] += steady
        return out


class Usv(Vehicle):
    """Catamaran with two fixed propellers. The commands are shaft speeds in rad/s.

    Port of otter.m (MSS). With the entry hydrodynamics the added mass, the damping of the waves that the hull makes and the
    stiffness come from tables for one or two loads, made with the program Capytaine. A catamaran without tables gets them
    from its dimensions, as in otter_legacy.m.

    In waves the hydrostatic stiffness acts on the motion relative to the water surface, sampled at four points of the hull,
    and the horizontal pressure force follows from the acceleration of the water. Wave diffraction is not modeled, and
    Simulator adds the drift forces, see drift.py. Wind loads follow Blendermann (1994) with the data for a small fast craft.
    """

    kind = 'usv'
    on_surface = True
    command_names = ('port_rad_s', 'starboard_rad_s')

    def __init__(self, cfg):
        super().__init__(cfg)
        L, _, _ = self.size
        rho, g, p, q = self.rho, self.g, cfg['pontoon'], cfg['propeller']
        hull, load = cfg['mass'], cfg['payload']['mass']
        r_h, r_p = np.asarray(cfg['center_of_gravity'], float), np.asarray(cfg['payload']['position'], float)
        self.mass = m = hull + load
        volume = m / rho
        self.draft = T = volume / (2.0 * p['block_coefficient'] * p['beam'] * L)
        self.r_g = r_g = (hull * r_h + load * r_p) / m
        S_h, S_p = hd.skew(r_h - r_g), hd.skew(r_p - r_g)
        self.inertia = hull * np.diag(np.square(cfg['gyration_radii'])) - hull * S_h @ S_h - load * S_p @ S_p
        self.MRB = hd.rigid_body_mass(m, self.inertia, r_g)
        self.reduced = bool(cfg.get('hydrodynamics'))
        if self.reduced:
            D = self._tables(cfg)
        else:
            D = self._estimate(cfg, volume)
        self._finish()
        self.dl, self.coupling = np.diag(D).copy(), D - np.diag(np.diag(D))
        self.flotation = -self.G[2, 4] / self.G[2, 2]
        bp, yp = p['beam'], p['offset']
        self._righting(p, L, bp, T, p['block_coefficient'], round(self.G[2, 2] / (rho * g * 2.0 * L * bp), 5), volume, offset=yp)
        roll, self.more_pitch, self.more_yaw = cfg.get('quadratic_damping') or (0.0, 0.0, 10.0)
        self.cd = hd.hoerner_drag(bp, T)
        up_and_down = self.Minv[3, 3] * rho * self.cd * bp * L * yp ** 3  # when the boat rolls, one hull goes down and one comes up
        self._roll(self.Minv[3, 3], (self.Minv @ self.MRB)[3, 3], roll * self.dl[3], (self._sway_in_roll(D), up_and_down))
        self.xuu = 2.0 * q['max_forward_thrust'] / cfg['max_speed'] ** 2
        self.cross_flow = hd.CrossFlowDrag(L, T, bp, rho, yp)
        self.payload = np.array([0.0, 0.0, load * g])
        self.arm = yp

        self.k_fwd, self.k_rev = q['forward'], q['reverse']
        self.n_max, self.n_min = sqrt(q['max_forward_thrust'] / self.k_fwd), -sqrt(q['max_reverse_thrust'] / self.k_rev)
        self.lag = Lag(q['time_constant'], 2)
        if 'radius' in q:
            self.propellers = np.array([[-0.5 * L, s * yp, q['depth'], q['radius']] for s in (-1.0, 1.0)])
            self.propeller_of = np.arange(2)
        self.shaft = np.zeros(2)
        self.thrust = np.zeros(2)
        # Four points on the pontoons where the wave surface is sampled.
        self.hull_points = np.array([[0.35 * L, -yp], [0.35 * L, yp], [-0.35 * L, -yp], [-0.35 * L, yp]])

    def _tables(self, cfg):
        """Added mass and stiffness from the entry hydrodynamics. Returns the linear damping.

        The tables belong to the center of gravity of their load. Between two loads the values are interpolated.
        """
        parts = []
        for t in cfg['hydrodynamics']:
            A, B, C = (np.asarray(t[k], float) for k in ('added_mass', 'wave_damping', 'stiffness'))
            M = np.array([t['mass']] * 3 + list(t['inertia'])) + np.diag(A)
            D = B.copy()
            for i, seconds in zip((0, 1, 5), cfg['time_constants']):
                D[i, i] = max(B[i, i], M[i] / seconds)
            for i, ratio in zip((2, 3, 4), cfg['damping_ratios']):
                D[i, i] += 2.0 * ratio * sqrt(M[i] * C[i, i])
            r = np.asarray(t['center_of_gravity'], float)
            H = hd.transform(r)
            parts.append((H.T @ A @ H, H.T @ D @ H, H.T @ C @ H, C[3, 3], r))
        masses = [float(t['mass']) for t in cfg['hydrodynamics']]
        share = 0.0 if len(parts) == 1 else min(max((self.mass - masses[0]) / (masses[1] - masses[0]), 0.0), 1.0)
        self.MA, D, self.G, stiffness, r = ((1.0 - share) * a + share * b for a, b in zip(parts[0], parts[-1]))
        # The tables hold the weight of a payload at one place. Only the way from there to the real place turns with the hull.
        self.table_place = np.asarray(cfg.get('table_payload', (0.0, 0.0, 0.0)), float)
        self.place = np.asarray(cfg['payload']['position'], float)
        self.gm = stiffness / (self.mass * self.g) + self.r_g[2] - r[2]
        return D

    def _estimate(self, cfg, volume):
        """The same from the dimensions of the pontoons, for a catamaran without tables."""
        L, T, p, m, g, rho = self.size[0], self.draft, cfg['pontoon'], self.mass, self.g, self.rho
        inertia = np.diag(self.inertia)
        self.MA = np.diag([hd.surge_added_mass(m, L, rho), 1.5 * cfg['mass'], cfg['mass'],
                           0.2 * inertia[0], 0.8 * inertia[1], 1.7 * inertia[2]])
        cw, bp, yp = p['waterplane_coefficient'], p['beam'], p['offset']
        aw = cw * L * bp
        i_t = 2.0 / 12.0 * L * bp ** 3 * (6.0 * cw ** 3 / ((1.0 + cw) * (1.0 + 2.0 * cw))) + 2.0 * aw * yp ** 2
        i_l = 0.8 * 2.0 / 12.0 * bp * L ** 3
        kb = (5.0 * T / 2.0 - 0.5 * volume / aw) / 3.0
        kg = T - self.r_g[2]
        self.gm = kb + i_t / volume - kg
        stiffness = np.diag([0.0, 0.0, rho * g * 2.0 * aw, m * g * self.gm, m * g * (kb + i_l / volume - kg), 0.0])
        M = np.diag(self.MRB + self.MA)
        w = np.sqrt(np.diag(stiffness)[2:5] / M[2:5])
        T1, T2, T6 = cfg['time_constants']
        z = np.asarray(cfg.get('damping_ratios') or (0.3, 0.2, 0.4), float)
        if z.min() <= 0.0:
            raise ValueError(f'{self.name}: a catamaran without the entry hydrodynamics needs damping_ratios above zero for heave, '
                             'roll and pitch. Without this entry it gets 0.3, 0.2 and 0.4')
        H = hd.transform(np.array([cfg.get('center_of_flotation', 0.0), 0.0, 0.0]))
        self.G = H.T @ stiffness @ H
        self.place = np.asarray(cfg['payload']['position'], float)
        self.table_place = np.asarray(self.place if cfg.get('table_payload') is None else cfg['table_payload'], float)  # its weight is in the metacentric height
        return np.diag([M[0] / T1, M[1] / T2, *(2.0 * z * w * M[2:5]), M[5] / T6])

    def resistance(self, u):
        """Resistance in N at the speed u through deep water."""
        return (self.dl[0] * exp(-3.0 * abs(u)) + self.xuu * abs(u)) * u

    def yaw_resistance(self, r):
        """Moment in N m against a turn at the rate r in rad/s."""
        return self.dl[5] * (1.0 + self.more_yaw * abs(r)) * r

    def shaft_speed(self, thrust):
        """Shaft speed in rad/s that gives a thrust in N."""
        thrust = np.asarray(thrust, float)
        n = np.where(thrust > 0, np.sqrt(np.maximum(thrust, 0.0) / self.k_fwd),
                     -np.sqrt(np.maximum(-thrust, 0.0) / self.k_rev))
        return np.clip(n, self.n_min, self.n_max)

    def actuate(self, step, dt):
        self.shaft = self.lag.step(np.clip(self.command, self.n_min, self.n_max), dt)
        self.apply_shaft_speed(self.shaft)

    def apply_shaft_speed(self, n):
        n = np.clip(n, self.n_min, self.n_max)
        self.thrust = np.where(n > 0, self.k_fwd, self.k_rev) * n * np.abs(n)
        self.tau = self.actuator_wrenches(None) @ self.gain

    def actuator_wrenches(self, nu):
        zero = np.zeros(2)
        return np.array([self.thrust, zero, zero, zero, zero, self.arm * self.thrust * [1.0, -1.0]])

    def wave_slope(self, k):
        """How much of the slope of a wave from the side the hull feels. k: wave number in rad/m."""
        return np.sinc(k * self.arm / pi)

    def surface(self, position, R, ocean, t):
        """Heave, roll and pitch of the wave surface under the hull, in the body heading."""
        h = np.hypot(R[0, 0], R[1, 0])
        c, s = R[0, 0] / h, R[1, 0] / h
        x, y = self.hull_points.T
        zeta = ocean.elevation(position[0] + c * x - s * y, position[1] + s * x + c * y, t)
        fore, aft = 0.5 * (zeta[0] + zeta[1]), 0.5 * (zeta[2] + zeta[3])
        port, starboard = 0.5 * (zeta[0] + zeta[2]), 0.5 * (zeta[1] + zeta[3])
        return np.array([-zeta.mean(), atan2(port - starboard, 2.0 * self.arm),
                         atan2(fore - aft, x[0] - x[2])])

    def acceleration(self, t, nu, position, R, ocean):
        at_surface = np.array([position[0], position[1], 0.0])
        nu_r, steady, path, water = self._fluid(nu, at_surface, R, ocean, t)
        eta = np.array([0.0, 0.0, position[2], atan2(R[2, 1], R[2, 2]), np.arcsin(np.clip(-R[2, 0], -1, 1)), 0.0])
        turn, lift = np.zeros((2, 2)), 0.0
        if ocean.waves is not None or ocean.neighbors is not None:
            before, now, after = (self.surface(position, R, ocean, t + h) for h in (-0.05, 0.0, 0.05))
            eta[2:5] -= now
            turn = np.array([(after - before)[1:] / 0.1, (after - 2.0 * now + before)[1:] / 0.0025])
            lift = (after[0] - 2.0 * now[0] + before[0]) / 0.0025
        if ocean.neighbors is not None:
            eta[2:5] -= ocean.neighbors.pose
        rel = nu_r.copy()
        rel[3:5] -= turn[0]  # roll and pitch relative to the turning water, as for the ships
        damping = self.coupling @ rel + self.dl * rel
        damping[0] += self.resistance(rel[0]) - self.dl[0] * rel[0]
        damping[4] += self.more_pitch * self.dl[4] * abs(rel[4]) * rel[4]
        damping[5] += self.yaw_resistance(rel[5]) - self.dl[5] * rel[5]
        added = hd.reduced_coriolis_force(self.MA @ nu_r, nu_r) if self.reduced else hd.coriolis_force(self.MA, nu_r)
        back = self.G @ eta
        force = self.tau - damping + self.cross_flow(self.cd, nu_r) \
            - hd.coriolis_force_cg(self.mass, self.inertia, self.r_g, nu_r, nu[3:]) \
            - added - back + self.MA[:, :3] @ path + self.wind_force(nu, R, ocean, position)
        force[3] -= self.beyond_linear(eta[3]) + self.roll_resistance(rel[3])
        load = R.T @ self.payload
        force[2] += load[2]
        force[3:5] += (cross(self.place - self.table_place, load) + cross(self.table_place, self.payload))[:2]
        if self.righting is not None:
            water = water + R[2] * (lift - R[2] @ water)  # up and down as the mean surface under the hull
            self._upright(force, back[2] - self.payload[2], water, R, eta)
        force += self.MRB[:, :2] @ water[:2] + self.MA[:, 3:5] @ turn[1]
        out = self.Minv @ force
        out[:3] += steady
        return out


def equivalent_box(length, beam, draft, block, waterplane, inertia):
    """The box on which the waves act: it has the volume, the waterplane area and the longitudinal inertia of the waterplane
    of the hull. inertia is that inertia over L^3 B / 12."""
    longer = sqrt(inertia / waterplane)
    return longer * length, waterplane / longer * beam, block / waterplane * draft


class Ship(Vehicle):
    """Monohull with tunnel thrusters, azimuth thrusters and fixed propellers, built from its main dimensions.

    Port of osv.m (MSS) of November 2025. Every coefficient follows from the entries of the vehicle file, so
    a new hull needs only its length, beam, draft, form coefficients and thrusters. Without
    the entry added_mass the added mass is estimated, see hydrodynamics.ship_added_mass.
    osv.m is made for low speed. With damping_at_speed: clarke the hull also has the sway and
    yaw damping that grows with the forward speed.

    The entry horizontal_damping takes the place of time_constants: the linear damping for surge, sway and yaw as a 3x3 matrix.

    With the entry hydrodynamics the added mass, the damping and the stiffness come from the file, as 6x6 matrices about the
    center of gravity, for example from the program Capytaine as in surveyUSV.m (MSS). The entry mass then takes the place of
    the form coefficients.

    The commands are the shaft speeds in rpm of all thrusters and then the angles in rad of
    the azimuth thrusters. Two terms differ from osv.m: the quadratic resistance also slows
    a ship that moves astern, and the added-mass Coriolis force uses the relative velocity.
    """

    kind = 'ship'
    on_surface = True

    def __init__(self, cfg):
        t = cfg['thrusters']
        self.azimuth, self.fixed = (np.array([x['type'] == kind for x in t]) for kind in ('azimuth', 'propeller'))
        self.main = self.azimuth | self.fixed  # the thrusters that drive the ship ahead
        self.command_names = tuple(f"{x['name']}_rpm" for x in t) \
            + tuple(f"{x['name']}_angle_rad" for x in t if x['type'] == 'azimuth')
        super().__init__(cfg)
        L, B, _ = self.size
        rho, g, T = self.rho, self.g, cfg['draft']
        self.draft, self.r_g = T, np.asarray(cfg['center_of_gravity'], float)
        tables = cfg.get('hydrodynamics')
        if tables:
            A, D, C = (np.asarray(tables[k], float) for k in ('added_mass', 'damping', 'stiffness'))
            volume = cfg['mass'] / rho
            block, water = volume / (L * B * T), C[2, 2] / (rho * g * L * B)
        else:
            block, water = cfg['block_coefficient'], cfg['waterplane_coefficient']
            volume = block * L * B * T
        self.mass = m = rho * volume
        inertia = m * np.square(np.asarray(cfg['gyration_radii'], float))
        self.inertia = np.diag(inertia)
        self.MRB = hd.rigid_body_mass(m, inertia, self.r_g)
        area = water * B * L
        kb = cfg.get('center_of_buoyancy_height', (5.0 * T / 2.0 - volume / area) / 3.0)
        bg = T - kb - self.r_g[2]
        if tables:
            H = hd.transform(self.r_g)
            self.MA, D, self.G = H.T @ A @ H, H.T @ D @ H, H.T @ C @ H
            self._finish()
            self.gm, self.flotation = C[3, 3] / (m * g), -self.G[2, 4] / self.G[2, 2]
            longitudinal = 12.0 * (C[4, 4] / (m * g) + bg) * volume / (L ** 3 * B)
            self.dl, self.coupling, self.xu = np.diag(D).copy(), D - np.diag(np.diag(D)), D[0, 0]
            self.dl[0] = 0.0
            self._roll(self.Minv[3, 3], (self.Minv @ self.MRB)[3, 3], tables.get('quadratic_roll', 0.0), (self._sway_in_roll(D), 0.0))
        else:
            self.MA = np.asarray(cfg['added_mass'], float) if 'added_mass' in cfg \
                else hd.ship_added_mass(L, B, T, block, m, inertia, rho)
            self._finish()
            munro_smith = cfg.get('transverse_inertia_factor', 6.0 * water ** 3 / ((1.0 + water) * (1.0 + 2.0 * water)))
            longitudinal = cfg.get('longitudinal_inertia_factor', 0.7)
            self.gm = munro_smith * B ** 3 * L / 12.0 / volume - bg
            gm_long = longitudinal * L ** 3 * B / 12.0 / volume - bg
            stiffness = np.diag([0.0, 0.0, rho * g * area, rho * g * volume * self.gm, rho * g * volume * gm_long, 0.0])
            self.flotation = float(cfg['center_of_flotation'])
            H = hd.transform(np.array([self.flotation, 0.0, 0.0]))
            self.G = H.T @ stiffness @ H
        if self.gm <= 0:
            raise ValueError(f'{self.name} is not stable: the metacentric height is {self.gm:.2f} m')
        self._righting(cfg, L, B, T, block, water, volume)
        M = np.diag(self.mass_matrix)
        w = np.sqrt(np.diag(self.G)[2:5] / M[2:5])
        self.periods = 2.0 * pi / w
        if not tables:
            z = np.asarray(cfg['damping_ratios'], float)
            self.dl = np.array([0.0, 0.0, *(2.0 * z * w * M[2:5]), 0.0])
            if 'horizontal_damping' in cfg:
                D = np.asarray(cfg['horizontal_damping'], float)
                self.xu, self.dl[1], self.dl[5] = np.diag(D)
                self.coupling = np.zeros((6, 6))
                self.coupling[1, 5], self.coupling[5, 1] = D[1, 2], D[2, 1]
            else:
                T1, T2, T6 = cfg['time_constants']
                self.xu, self.dl[1], self.dl[5] = (m + hd.surge_added_mass(m, L, rho)) / T1, M[1] / T2, M[5] / T6
            self._roll(self.Minv[3, 3], (self.Minv @ self.MRB)[3, 3])
        self.max_speed, self.crossover = cfg['max_speed'], cfg.get('crossover_speed', 2.0)
        self.max_thrust = np.array([x['max_thrust'] for x in t], float)
        self.max_rpm = np.array([x['max_rpm'] for x in t], float)
        self.xuu = self.max_thrust[self.main].sum() / self.max_speed ** 2
        self.at_speed = hd.clarke_damping(L, B, T, block, rho) if cfg.get('damping_at_speed') == 'clarke' else None
        self.cd = hd.hoerner_drag(B, T)
        self.cross_flow = hd.CrossFlowDrag(L, T, B, rho)
        self.box = equivalent_box(L, B, T, block, water, longitudinal)

        self.count = n = len(t)
        self.thruster_position = np.array([x['position'] for x in t], float)
        near = [i for i, x in enumerate(t) if 'radius' in x]
        if near:
            self.propellers = np.array([[*t[i]['position'], t[i]['depth'], t[i]['radius']] for i in near])
            self.propeller_of = np.array(near)
        self.max_angle = np.radians([x.get('max_angle_deg', 180.0) for x in t if x['type'] == 'azimuth'])
        self.lag = Lag(cfg.get('thruster_time_constant', 1.0), n)
        self.turn_rate = radians(cfg.get('azimuth_rate_deg', 12.0))
        self.shaft, self.angle = np.zeros(n), np.zeros(self.max_angle.size)

    def surge_resistance(self, u):
        """Resistance in N at the speed u through the water."""
        blend = np.tanh(abs(u) / self.crossover)
        return (1.0 - blend) * self.xu * u + blend * self.xuu * abs(u) * u

    resistance = surge_resistance

    def wave_slope(self, k):
        """How much of the slope of a wave from the side the hull feels, see WaveField.hull. k: wave number in rad/m."""
        y = 0.5 * k * self.box[1]
        return exp(-k * self.box[2]) * (3.0 * (np.sin(y) / y - np.cos(y)) / (y * y) if y > 1e-3 else 1.0)

    def rpm_for(self, thrust):
        """Shaft speeds that give the thrusts in N."""
        f = np.clip(np.asarray(thrust, float) / self.max_thrust, -1.0, 1.0)
        return np.sign(f) * np.sqrt(np.abs(f)) * self.max_rpm

    def actuate(self, step, dt):
        n = self.count
        self.shaft = self.lag.step(np.clip(self.command[:n], -self.max_rpm, self.max_rpm), dt)
        turn = np.arctan2(np.sin(self.command[n:] - self.angle), np.cos(self.command[n:] - self.angle))
        if np.any(self.max_angle < 3.1):  # a limited drive takes the way through zero
            turn = np.where(self.max_angle < 3.1, self.command[n:] - self.angle, turn)
        angle = self.angle + np.clip(turn, -self.turn_rate * dt, self.turn_rate * dt)
        self.angle = np.where(self.max_angle < 3.1, np.clip(angle, -self.max_angle, self.max_angle),
                              np.arctan2(np.sin(angle), np.cos(angle)))
        self.apply(self.shaft, self.angle)

    def apply(self, shaft, angle):
        self.shaft, self.angle = np.asarray(shaft, float), np.asarray(angle, float)
        self.tau = self.actuator_wrenches(None)[:, :self.count] @ self.gain[:self.count]

    def actuator_wrenches(self, nu):
        """The thrusters act in the plane of the CO, as in osv.m. The angles have no force of their own."""
        force = self.max_thrust * self.shaft * np.abs(self.shaft) / self.max_rpm ** 2
        x, y = self.thruster_position.T
        fx, fy = np.zeros(self.count), force.copy()
        fx[self.fixed], fy[self.fixed] = force[self.fixed], 0.0
        fx[self.azimuth] = force[self.azimuth] * np.cos(self.angle)
        fy[self.azimuth] = force[self.azimuth] * np.sin(self.angle)
        out = np.zeros((6, self.command.size))
        out[[0, 1, 5], :self.count] = fx, fy, x * fy - y * fx
        return out

    def _water(self, t, nu, position, R, ocean):
        """Relative velocity, wave and current rates in body axes, pose of the wave surface and how it turns."""
        v = ocean.current.velocity(0.5 * self.draft)
        path = local = pose = np.zeros(3)
        turn = np.zeros((2, 2))
        if ocean.waves is not None:
            wave, path, local, pose, turn = ocean.waves.hull(position, atan2(R[1, 0], R[0, 0]), R @ nu[:3], self.box, t)
            v = v + wave
        near = ocean.neighbors
        if near is not None:
            heading, moving = atan2(R[1, 0], R[0, 0]), R @ nu[:3]
            passing = near.waves(position[0], position[1], t, ocean.seabed_depth, ocean.current.surface)
            if passing is not None:
                wave, p2, l2, s2, t2 = passing.hull(position, heading, moving, self.box, t)
                v, path, local, pose, turn = v + wave, path + p2, local + l2, pose + s2, turn + t2
            stream, rate = near.drift(position, heading, moving, t)
            v, path, pose = v + stream, path + rate, pose + near.pose
        body = R.T @ v
        nu_r = nu.copy()
        nu_r[:3] -= body
        return nu_r, -cross(nu[3:], body), R.T @ path, R.T @ local, pose, turn

    def acceleration(self, t, nu, position, R, ocean):
        nu_r, steady, path, local, pose, turn = self._water(t, nu, position, R, ocean)
        eta = np.array([0.0, 0.0, position[2] - pose[0], atan2(R[2, 1], R[2, 2]) - pose[1],
                        np.arcsin(np.clip(-R[2, 0], -1, 1)) - pose[2], 0.0])
        back = self.G @ eta
        force = self.tau - self.dl * nu_r + self.cross_flow(self.cd, nu_r) \
            - hd.coriolis_force_cg(self.mass, self.inertia, self.r_g, nu_r, nu[3:]) \
            - hd.coriolis_force(self.MA, nu_r) - back + self.MA[:, :3] @ path + self.wind_force(nu, R, ocean, position)
        force[0] -= self.surge_resistance(nu_r[0])
        force[3] -= self.beyond_linear(eta[3]) + self.roll_resistance(nu_r[3] - turn[0, 0])
        if self.righting is not None:
            self._upright(force, back[2], local, R, eta)
        if self.at_speed is not None:
            force[[1, 5]] -= abs(nu_r[0]) * (self.at_speed @ nu_r[[1, 5]])
        # The water pushes the hull along with it. The force acts so that a hull in very long waves moves like the water.
        # In roll and pitch the damping and the added mass act on the motion relative to the turning water.
        force += self.MRB[:, :2] @ local[:2] + self.MA[:, 3:5] @ turn[1]
        force[3:5] += self.dl[3:5] * turn[0]
        if self.coupling is not None:
            rel = nu_r.copy()
            rel[3:5] -= turn[0]
            force -= self.coupling @ rel
        out = self.Minv @ force
        out[:3] += steady
        return out


class ContainerShip(Vehicle):
    """Container ship of 175 m with one propeller and one rudder.

    The model of Son and Nomoto (1981) for surge, sway, yaw and roll. container.m of MSS is the same model, but it differs
    from the paper in four places: one value of the flow straightening at the rudder instead of two, no distance between midship
    and the center of gravity, a constant roll damping and one misprinted coefficient. With coefficients: mss in the vehicle
    file the numbers are those of container.m.
    Heave and pitch are second-order responses to the waves with the natural frequency
    and the damping of Jensen, Mansour and Olsen (2004), as in waveresponse345.m. The model
    is made for forward speed, so the ship cannot stop or go astern.
    The commands are the rudder angle in rad and the shaft speed in rpm.
    """

    kind = 'ship'
    on_surface = True
    command_names = ('rudder_rad', 'propeller_rpm')
    min_speed = 1.0  # m/s, below this the equations are evaluated at this speed

    m, mx, my = 0.00792, 0.000238, 0.007049
    Ix, Iz, Jx, Jz = 0.0000176, 0.000456, 0.0000034, 0.000419
    alpha_y = 0.05
    KM, KB = 10.39, 4.6154  # m above the keel

    def __init__(self, cfg):
        super().__init__(cfg)
        L, B, _ = self.size
        self.draft = T = cfg['draft']
        self.volume, self.gm = cfg['displacement'], cfg['metacentric_height']
        self.mass = self.rho * self.volume
        self.box = equivalent_box(L, B, T, self.mass / (self.rho * L * B * T), cfg.get('waterplane_coefficient', 0.8),
                                  cfg.get('longitudinal_inertia_factor', 0.7))
        self._righting(cfg, L, B, T, self.volume / (L * B * T), cfg.get('waterplane_coefficient', 0.8), self.volume)
        self.max_rudder = radians(cfg['max_rudder_deg'])
        self.rudder_rate, self.rudder_time = radians(cfg['max_rudder_rate_deg']), cfg['rudder_time_constant']
        self.mss = {'son_nomoto': False, 'mss': True}[cfg.get('coefficients', 'son_nomoto')]
        # Heights over L: center of gravity above the center of buoyancy, above the side force of the hull (0.65 of the draft)
        # and above that of the rudder. Center of gravity aft of midship. The numbers of MSS are those for a GM of 0.3 m.
        kg = self.KM - self.gm
        self.lx = self.ly = 0.0313 if self.mss else (kg - self.KB) / L
        self.l_hull, self.z_rudder = (kg - 0.65 * T) / L, 0.033 if self.mss else 0.033 + (0.3 - self.gm) / L
        self.x_g = 0.0 if self.mss else -0.018
        self.w4 = sqrt(self.g * self.volume * self.gm / (0.5 * (self.Ix + self.Jx) * L ** 5))  # natural frequency of the roll
        self.max_rpm = cfg['max_rpm']
        self.rudder, self.rpm = 0.0, cfg['initial_rpm']
        self.propellers, self.propeller_of = np.array([[-0.526 * L, 0.0, cfg['shaft_depth'], 0.5 * 6.533]]), np.array([1])
        self.command = np.array([0.0, self.rpm])
        m22, m32, m42 = self.m + self.my, -self.my * self.ly, self.my * self.alpha_y
        m33, m44 = self.Ix + self.Jx, self.Iz + self.Jz
        self._m = m22, m32, m42, m33, m44, m22 * m33 * m44 - m32 ** 2 * m44 - m42 ** 2 * m33
        # Heave and pitch, with the damping of a wave at the natural frequency.
        self.w3 = sqrt(self.g / (2.0 * T))
        k = self.w3 ** 2 / self.g
        self.z3 = (2.0 * np.sin(0.5 * k * B) * exp(-k * T)) ** 2 / B * sqrt(1.0 / (8.0 * k ** 3 * T))
        scale = 0.5 * self.rho * L ** 3
        self.MRB = np.diag([self.m, self.m, self.m, self.Ix * L * L, 0.0625 * self.m * L * L, self.Iz * L * L]) * scale
        self.MA = np.diag([self.mx, self.my, self.m, self.Jx * L * L, 0.0625 * self.m * L * L, self.Jz * L * L]) * scale
        self._finish()
        self.added = scale * self.my * np.array([1.0, -self.ly * L, self.alpha_y * L])  # sway force, roll and yaw moment for the sway rate
        self.side = np.linalg.inv(scale * np.array([[m22, m32 * L, m42 * L], [m32 * L, m33 * L * L, 0.0], [m42 * L, 0.0, m44 * L * L]]))
        self.dl = np.full(6, np.nan)  # the damping of this model is in horizontal
        self._roll(self.side[1, 1], self.side[1, 1] * self.MRB[3, 3])

    def roll_damping(self, speed=0.0):
        if np.isnan(self.dl[3]):
            U, L = max(speed, self.min_speed), self.size[0]
            one = 0.0000075 * U / L if self.mss else (self.Ix + self.Jx) * min(max(U / sqrt(self.g * L), 0.1), 0.2) * self.w4
            linear = 0.5 * self.lightness * 0.5 * self.rho * L ** 5 * one
        else:
            linear = 0.5 * self.lightness * self.dl[3]
        return linear, self.lightness * self.roll_drag[0], self.lightness * self.roll_drag[1]

    def resistance(self, u):
        """Resistance in N at the speed u through deep water, the first term of X in container.m."""
        return 0.0004226 * 0.5 * self.rho * self.size[0] ** 2 * u * abs(u)

    def set_command(self, command):
        # A shaft speed of zero is outside the model. Keep it turning slowly.
        command = np.array(command, float)
        if command.size == 2:
            command[1] = max(command[1], 5.0)
        super().set_command(command)

    def actuator_rates(self, rudder, rpm, command):
        """Time derivative of the rudder angle in rad/s and of the shaft speed in rpm/s."""
        c = np.clip(command[0], -self.max_rudder, self.max_rudder)
        delta = np.clip((c - rudder) / self.rudder_time, -self.rudder_rate, self.rudder_rate)
        n = rpm / 60.0
        lag = 5.65 / n if n > 0.3 else 18.83
        return delta, (np.clip(command[1] / 60.0, -self.max_rpm / 60.0, self.max_rpm / 60.0) - n) / lag * 60.0

    def actuate(self, step, dt):
        a, b = self.actuator_rates(self.rudder, self.rpm, self.command)
        self.rudder, self.rpm = self.rudder + dt * a, max(1.0, self.rpm + dt * b)

    def horizontal(self, u, v, r, p, phi, delta, rpm, eff=(1.0, 1.0), roll_pose=0.0, water_roll=0.0):
        """Rates of surge, sway, yaw and roll velocity. roll_pose and water_roll are the slope of the waves and its rate."""
        L = self.size[0]
        U = max(sqrt(u * u + v * v), self.min_speed)
        W = self.rho * self.g * self.volume / (0.5 * self.rho * L ** 2 * U ** 2)
        u, v, p, r, n = u / U, v / U, (p - water_roll) * L / U, r * L / U, rpm / 60.0
        delta = delta * eff[0]
        D, wp, tau, xp = 6.533, 0.184, 1.09, -0.526
        straightening = 0.088 if v > 0.0 or self.mss else 0.193
        vR = straightening * v - 0.156 * r - 0.275 * r ** 3 + 1.96 * r ** 2 * v
        uP = u * ((1.0 - wp) + tau * (v + xp * r) ** 2)
        # KT = 0.527 - 0.455 J with J = uP U / (n D), written so that a ship at rest and a stopped shaft are allowed
        KTn2 = 0.527 * n * n - 0.455 * uP * U * n / D
        uR = np.copysign(0.921, uP) * sqrt(max(0.0, uP ** 2 + 8.0 * 0.631 * KTn2 * (D / U) ** 2 / pi))
        attack = delta + (np.arctan(vR / uR) if abs(uR) > 1e-9 else 0.5 * pi * np.sign(vR))
        FN = -(6.13 * 1.8219 / (1.8219 + 2.25)) * (33.0376 / L ** 2) * (uR ** 2 + vR ** 2) * np.sin(attack)
        T = 2.0 * D ** 4 / (U ** 2 * L ** 2) * KTn2 * np.sign(n) * eff[1]
        m, mx, my, aH, xH, xR = self.m, self.mx, self.my, 0.237, -0.48, -0.5
        X = -0.0004226 * u ** 2 + (1.0 - 0.175) * T - 0.00311 * v * r - 0.00386 * v ** 2 + 0.00020 * r ** 2 \
            - 0.00020 * phi ** 2 + 0.71 * FN * np.sin(delta) + (m + my) * v * r
        side = -0.0116 * v + 0.00242 * r - 0.109 * v ** 3 + 0.00177 * r ** 3 + 0.0214 * v ** 2 * r \
            - 0.0405 * v * r ** 2 + 0.04605 * v ** 2 * phi + 0.00304 * v * phi ** 2 + 0.009325 * r ** 2 * phi \
            - 0.001368 * r * phi ** 2
        Y = side - 0.000063 * phi + (1.0 + aH) * FN * np.cos(delta)
        own = not np.isnan(self.dl[3])  # with a linear roll damping of its own in the vehicle file
        if self.mss:
            K = 0.0003026 * v - 0.000063 * r - 0.0000075 * p + 0.002843 * v ** 3 - 0.0000462 * r ** 3 \
                - 0.000588 * v ** 2 * r + 0.0010565 * v * r ** 2 - 0.0012012 * v ** 2 * phi - 0.0000793 * v * phi ** 2 \
                - 0.000243 * r ** 2 * phi + 0.00003569 * r * phi ** 2
        else:
            # Equations (11), (15) and Table 2: the side force of the hull acts 0.65 of the draft above the keel
            damping = 0.0 if own else min(max(U / sqrt(self.g * L), 0.1), 0.2)
            K = -self.l_hull * side - L / U * (self.Ix + self.Jx) * damping * self.w4 * p
        if own:
            K += (0.0000075 * self.mss - self.dl[3] / (0.5 * self.rho * L ** 4 * U)) * p
        K += -0.000021 * phi - (1.0 + aH) * self.z_rudder * FN * np.cos(delta) \
            + mx * self.lx * u * r - W / L * self.righting_arm(phi - roll_pose)
        N = -0.0038545 * v - 0.00222 * r + (0.000213 if self.mss else my * self.ly - mx * self.lx) * p \
            - 0.0001424 * phi + 0.001492 * v ** 3 - 0.00229 * r ** 3 \
            - 0.0424 * v ** 2 * r + 0.00156 * v * r ** 2 - 0.019058 * v ** 2 * phi - 0.0053766 * v * phi ** 2 \
            - 0.0038592 * r ** 2 * phi + 0.0024195 * r * phi ** 2 + (xR + aH * xH) * FN * np.cos(delta) - self.x_g * Y
        Y -= (m + mx) * u * r
        m22, m32, m42, m33, m44, det = self._m
        a = U ** 2 / L
        return np.array([X * a / (m + mx),
                         (m33 * m44 * Y - m32 * m44 * K - m42 * m33 * N) / det * a,
                         (-m42 * m33 * Y + m32 * m42 * K + N * m22 * m33 - N * m32 ** 2) / det * a / L,
                         (-m32 * m44 * Y + K * m22 * m44 - K * m42 ** 2 + m32 * m42 * N) / det * a / L])

    _water, wave_slope = Ship._water, Ship.wave_slope

    def acceleration(self, t, nu, position, R, ocean):
        nu_r, steady, path, local, pose, turn = self._water(t, nu, position, R, ocean)
        roll, pitch = atan2(R[2, 1], R[2, 2]), np.arcsin(np.clip(-R[2, 0], -1, 1))
        c, s = np.cos(roll), np.sin(roll)
        # The model has the axes of the leaning ship, but no heave and no pitch. In the paper and in container.m the ship then
        # turns with r cos(roll) and drifts with v cos(roll). So v and r of the model come from the motion in the plane of the
        # water, and its rates go back to the axes of the ship, which also has heave and pitch.
        across, down = c * nu_r[1] - s * nu_r[2], s * nu_r[1] + c * nu_r[2]
        turning, nodding = s * nu[4] + c * nu[5], c * nu[4] - s * nu[5]
        v, r, p = across / c, turning / c, nu[3]
        du, dv, dr, dp = self.horizontal(nu_r[0], v, r, p, roll, self.rudder, self.rpm, self.gain, pose[1], turn[0, 0])
        # Froude-Krylov force and added mass in the plane of the water. The origin of this model is the center of gravity.
        push = (self.MA[0, 0] * path[0] + self.mass * local[0]) / self.mass_matrix[0, 0]
        side = self.side @ np.array([self.added[0] * path[1] + self.mass * local[1],
                                     self.added[1] * path[1] + self.MA[3, 3] * turn[1, 0] - self.roll_resistance(p - turn[0, 0]),
                                     self.added[2] * path[1]])
        w, z = self.w3, self.z3
        across_rate, turning_rate = c * (dv + side[0]) - s * p * v, c * (dr + side[2]) - s * p * r
        # The added mass is half of the whole mass. It and the damping act on the motion relative to the water.
        down_rate = w * w * (pose[0] - position[2]) - 2.0 * z * w * down + 0.5 * path[2]
        nodding_rate = w * w * (pose[2] - pitch) - 2.0 * z * w * (nodding - turn[0, 1]) + 0.5 * turn[1, 1]
        rates = np.array([du + push, c * across_rate + s * down_rate + p * nu_r[2], c * down_rate - s * across_rate - p * nu_r[1],
                          dp + side[1], c * nodding_rate + s * turning_rate + p * nu[5], c * turning_rate - s * nodding_rate - p * nu[4]])
        rates[:3] += steady
        return rates + self.Minv @ self.wind_force(nu, R, ocean, position)


from .aircraft import Plane  # noqa: E402, it needs the class Vehicle
from .snake import Snake  # noqa: E402
from .multirotor import Multirotor  # noqa: E402
from .rudder_ship import RudderShip  # noqa: E402
from .floating import Floater  # noqa: E402

_KINDS = {'platform': Floater, 'rov': Rov, 'auv': Auv, 'usv': Usv, 'ship': Ship, 'rudder_ship': RudderShip, 'container_ship': ContainerShip, 'plane': Plane, 'snake': Snake, 'drone': Multirotor}


def available_vehicles():
    """Names of the vehicles that come with the package."""
    return sorted(p.stem for p in CONFIG_DIR.glob('*.yaml'))


def describe(name):
    """The first sentence of a built-in vehicle file, for the command oceantwin list."""
    with open(CONFIG_DIR / f'{name}.yaml', encoding='utf-8') as f:
        text = f.readline().lstrip('# ').strip()
    text = text.split('. ')[0].rstrip('.')
    return text + (', experimental' if load_config(name)['type'] in ('drone', 'plane') else '')


def load_config(name):
    """Read a vehicle file. name is a built-in vehicle or a path to a YAML file."""
    path = Path(name)
    if path.suffix not in ('.yaml', '.yml'):
        path = CONFIG_DIR / f'{name}.yaml'
    if not path.is_file():
        raise FileNotFoundError(f'no vehicle file {path}. Built-in vehicles: {available_vehicles()}')
    with open(path, encoding='utf-8') as f:
        cfg = yaml.safe_load(f)
    for entry, key in (('mooring', 'file'), ('turbine', 'model')):  # files next to the vehicle file
        if isinstance(cfg.get(entry), dict):
            cfg[entry] = beside(cfg[entry], key, path.parent)
    return cfg


def beside(entry, key, folder):
    """The same entry with the full path of the file that it names, if this file is in the folder."""
    own = folder / str(entry.get(key) or '')
    return {**entry, key: own.as_posix()} if own.is_file() else entry


def load_vehicle(name, **changes):
    """Create a vehicle. Keyword arguments replace entries of the file, e.g. mass=12.0."""
    cfg = load_config(name)
    cfg.update(changes)
    if cfg.get('type') not in _KINDS:
        raise ValueError(f"vehicle type must be one of {sorted(_KINDS)}, got {cfg.get('type')!r}")
    vehicle = _KINDS[cfg['type']](cfg)
    if cfg.get('gyro'):
        vehicle.add_gyro(cfg['gyro'])
    return vehicle
