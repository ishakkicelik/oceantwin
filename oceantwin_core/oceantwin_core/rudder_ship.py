"""Ship with fixed propellers and rudders behind them, with the resistance and the thrust of its whole range of speed.

Resistance   Holtrop's method from the form of the hull, see resistance.py.
Thrust       The net thrust of a ship at full power is T_B (1 - v/(3 v0) - 2/3 (v/v0)^2) with the bollard pull T_B and the speed v0 in
             open water (Juva and Riska 2002, printed in Zhou et al., J. Mar. Sci. Eng. 8(3), 179, 2020). It is the thrust less the
             resistance R. With R(v0) = r T_B this gives the thrust T_B (1 - v/(3 v0) - (2/3 - r) (v/v0)^2). At other shaft speeds
             the same curve holds for the same advance ratio, so the thrust grows with n^2 at the same v/n.
Rudder       F = 1/2 rho A f U^2 sin(attack) with f = 6.13 a / (a + 2.25) for the aspect ratio a, and the flow behind the propeller and
             in a turn of the MMG method (Yasukawa and Yoshimura, J. Mar. Sci. Technol. 20, 37-52, 2015). The factors of the entry rudders
             that are not given are those of a ship with two propellers and two rudders in Wicaksono et al. (Int. J. Nav. Archit. Ocean
             Eng. 13, 57-64, 2021).

Entries of the vehicle file, besides those of the class Ship:

    max_speed: 9.69            m/s in open water at full power
    astern: 0.7                thrust astern at full shaft speed, divided by the bollard pull
    resistance: {midship_coefficient, transom_area, entrance_angle, wetted_surface, center_of_buoyancy, appendages: [area, factor]}
    rudders: {position: [[x, y], ...], depth, area, height, max_angle_deg, rate_deg, propeller_diameter}

Going astern the flow meets the rudder from behind and without the stream of the propeller.
"""
from math import copysign, cos, hypot, pi, radians, sin, sqrt

import numpy as np

from .entries import check
from .resistance import friction, holtrop
from .vehicles import Ship

FACTORS = {'wake': 0.2, 'deduction': 0.24, 'epsilon': 0.69, 'kappa': 0.79, 'gamma': 0.31, 'steering_drag': 0.39, 'hull': 0.29, 'hull_position': -0.4}


class RudderShip(Ship):
    """The commands are the shaft speeds in rpm and then the angle of all rudders in rad, positive for a turn to starboard."""

    curve = None

    def __init__(self, cfg):
        super().__init__(cfg)
        L, B, _ = self.size
        if not self.fixed.all():
            raise ValueError(f'{self.name}: all thrusters of a rudder_ship are propellers')
        r = dict(cfg['resistance'])
        check(r, ('midship_coefficient', 'transom_area', 'entrance_angle', 'wetted_surface', 'center_of_buoyancy', 'appendages', 'bulb'), 'the resistance')
        area, factor = r.pop('appendages', (0.0, 1.0))
        volume = self.mass / self.rho
        water = cfg['waterplane_coefficient']
        speeds = np.linspace(0.0, 1.25 * self.max_speed, 126)

        def total(v, **thick):
            more = 0.5 * self.rho * v * v * area * factor * friction(v, L, self.rho, **thick)
            return more + holtrop(v, L, B, self.draft, volume, r['midship_coefficient'], water, r.get('center_of_buoyancy', 0.0), r.get('transom_area', 0.0),
                                  r.get('entrance_angle'), r.get('wetted_surface'), bulb=r.get('bulb'), rho=self.rho, g=self.g, **thick)

        self.knot = speeds[1]
        cold = {'viscosity': cfg['viscosity']} if cfg.get('viscosity') else {}
        self.curve = [0.0] + [total(v, **cold) for v in speeds[1:]]
        self.pull = float(self.max_thrust.sum())  # bollard pull
        self.fall = 2.0 / 3.0 - total(self.max_speed) * 1025.0 / self.rho / self.pull  # max_speed is for sea water of 15 deg C
        self.astern = float(cfg.get('astern', 0.7))
        s = {**FACTORS, **cfg['rudders']}
        check(s, (*FACTORS, 'position', 'depth', 'area', 'height', 'max_angle_deg', 'rate_deg', 'propeller_diameter'), 'the rudders',
              ('position', 'depth', 'area', 'height', 'propeller_diameter'))
        self.s, self.rudders = s, np.asarray(s['position'], float)
        aspect = s['height'] ** 2 / s['area']
        self.lift = 0.5 * self.rho * s['area'] * 6.13 * aspect / (aspect + 2.25)
        self.disc = 0.5 * self.rho * 0.25 * pi * s['propeller_diameter'] ** 2
        self.covered = min(s['propeller_diameter'] / s['height'], 1.0)
        self.largest, self.rate = radians(s.get('max_angle_deg', 35.0)), radians(s.get('rate_deg', 2.32))
        self.behind = [int(np.argmin(np.hypot(*(self.thruster_position - p).T))) for p in self.rudders]  # the propeller before each rudder
        self.rudder = 0.0
        self.command_names = (*(f"{x['name']}_rpm" for x in cfg['thrusters']), 'rudder_rad')
        self.command, self.efficiency, self.immersion = np.zeros(self.count + 1), np.ones(self.count + 1), np.ones(self.count + 1)

    def surge_resistance(self, u):
        if self.curve is None:
            return super().surge_resistance(u)
        a = abs(u) / self.knot
        i = min(int(a), len(self.curve) - 2)
        return copysign(self.curve[i] + (a - i) * (self.curve[i + 1] - self.curve[i]), u)

    resistance = surge_resistance

    def thrust(self, share, u):
        """Thrust of the propellers divided by their bollard pull. share: shaft speed over its largest value. u: speed ahead in m/s."""
        n, x = np.abs(share), np.maximum(np.sign(share) * u, 0.0) / self.max_speed
        ahead = n * n - n * x / 3.0 - self.fall * x * x
        return np.where(share > 0.0, ahead, -self.astern * ahead) * (n > 0.0)

    def share_for(self, thrust, u):
        """The shaft speed over its largest value that gives a thrust divided by the bollard pull."""
        f = np.asarray(thrust, float)
        x = np.maximum(np.sign(f) * u, 0.0) / self.max_speed
        want = np.where(f >= 0.0, f, -f / self.astern)
        n = x / 6.0 + np.sqrt((x / 6.0) ** 2 + self.fall * x * x + want)
        return np.where(want > 0.0, np.sign(f) * np.minimum(n, 1.0), 0.0)

    def rpm_for(self, thrust, u=0.0):
        return self.share_for(np.asarray(thrust, float) / self.max_thrust, u) * self.max_rpm

    def rudder_force(self, angle, nu, thrust):
        """Surge, sway, roll and yaw of all rudders. nu: velocity through the water. thrust: of each propeller in N."""
        s, L, out = self.s, self.size[0], np.zeros(4)
        c, d, u = cos(angle), sin(angle), (1.0 - s['wake']) * nu[0]
        for (x, _), i in zip(self.rudders, self.behind):
            ahead = u
            if thrust[i] > 0.0 and u >= 0.0:
                stream = u + s['kappa'] * (sqrt(u * u + thrust[i] / (1.0 - s['deduction']) / self.disc) - u)
                ahead = sqrt(self.covered * stream ** 2 + (1.0 - self.covered) * u * u)
            ahead *= s['epsilon']
            side = -s['gamma'] * (nu[1] + x * nu[5])
            f = self.lift * hypot(ahead, side) * (ahead * d - side * c)
            y = -(1.0 + s['hull']) * f * c
            out += [-(1.0 - s['steering_drag']) * f * d, y, -s['depth'] * y, -(x + s['hull'] * s['hull_position'] * L) * f * c]
        return out

    def actuate(self, step, dt):
        n = self.count
        self.shaft = self.lag.step(np.clip(self.command[:n], -self.max_rpm, self.max_rpm), dt)
        turn = min(max(self.command[n], -self.largest), self.largest) - self.rudder
        self.rudder += min(max(turn, -self.rate * dt), self.rate * dt)

    def apply(self, shaft, rudder):
        self.shaft, self.rudder = np.asarray(shaft, float), float(np.ravel(rudder)[0])

    def actuator_wrenches(self, nu):
        nu = np.zeros(6) if nu is None else nu
        force = self.max_thrust * self.thrust(self.shaft / self.max_rpm, nu[0])
        out = np.zeros((6, self.count + 1))
        out[0, :-1], out[5, :-1] = force, -self.thruster_position[:, 1] * force
        out[[0, 1, 3, 5], -1] = self.rudder_force(self.rudder, nu, force * self.gain[:-1])
        return out

    def acceleration(self, t, nu, position, R, ocean):
        through = nu.copy()
        through[:3] -= R.T @ ocean.current.velocity(self.s['depth'])
        self.tau = self.actuator_wrenches(through) @ self.gain
        return super().acceleration(t, nu, position, R, ocean)

    def allocate(self, surge, moment, nu):
        """Commands for a surge force in N and a yaw moment in Nm. The rudders come first, and what they cannot do the propellers add."""
        share = np.clip(surge / self.pull, -self.astern, 1.0)
        force = self.max_thrust * np.clip(share, self.thrust(-1.0, nu[0]), self.thrust(1.0, nu[0]))
        test = 0.1
        zero, some = (self.rudder_force(a, nu, force)[3] for a in (0.0, test))
        slope = (some - zero) / test
        angle = min(max((moment - zero) / slope, -self.largest), self.largest) if slope > 1.0 else 0.0
        rest = moment - self.rudder_force(angle, nu, force)[3]
        y = self.thruster_position[:, 1]
        if abs(rest) > 0.05 * abs(moment) and np.any(y):
            force = force - rest * y / (y @ y)
            if nu[0] > 0.25 * self.max_speed:  # no propeller turns backward at speed
                force = np.maximum(force, 0.0)
        return np.append(self.rpm_for(force, nu[0]), angle)
