"""Instruments that measure the sea itself, sound and the vehicle's own supply. They are part of the sensors, see sensors.py.

ctd             conductivity, temperature and pressure of the water, and salinity, sound speed and density from them
adcp            profile of the current from the Doppler shift in four beams
anemometer      wind as the moving vehicle feels it
magnetometer    field of the earth, of steel bodies and of the vehicle itself
transmissometer clearness of the water
hydrophone      level of the underwater noise in bands
lbl             distances to transponders at known places on the seabed (long baseline)
battery         voltage, current and charge
sidescan        picture of the seabed on both sides of the track, see echo.py
imaging_sonar   picture of what lies ahead, see echo.py
barometer       air pressure and the height above the calm sea from it, for aircraft

The water column comes from the entry water of the ocean, see water.Water. All angles in the settings are in degrees.

Where the numbers in DEFAULTS come from
  sidescan       450 kHz and the beam of 0.5 by 50 degrees: data of the Cerulean Omniscan 450 SS
  imaging_sonar  750 kHz and the view of 130 by 20 degrees: data of the Blueprint Oculus M750d. It has 512 beams, we take 256
  adcp           beams of 20 degrees, a usual angle. The noise of one ping is between some mm/s and 0.5 m/s in real devices,
                 depending on frequency, cell and mode (Teledyne RDI, principles of operation), and 0.03 m/s is assumed
  all others     assumed. This holds for every noise and rate, the noise floor of the sonars, the tilt, and for the energy, the
                 voltage, the load of the electronics (hotel_load, W) and the efficiency of the battery
mirror of the two sonars: {} for the assumed values in echo.MIRROR, false for straight ways only, or your own values for one kind of
surface: {structure: [0.5, 3]} is the part 0.5 of the intensity that a smooth wall throws back, and a roughness of 3 degrees.
Put in the data sheet of your own device. The pictures have not been compared with recordings of a real sonar.
"""
from math import atan2, cos, exp, hypot, log10, radians, sin, sqrt

import numpy as np

from . import noise as sound
from .battery import Battery, shaft_power
from .echo import ImagingSonar, SideScan
from .frames import cross
from .magnetic import dipole, earth_field
from .water import C_35_15_0, T68, absorption, density, salinity, sound_speed
from .world import Solids, World

DEFAULTS = {
    # noise as standard deviation per sample
    'ctd': {'rate': 4.0, 'temperature_noise': 0.002, 'conductivity_noise': 0.0003, 'pressure_noise': 0.02},  # deg C, S/m, dbar
    'adcp': {'rate': 1.0, 'noise': 0.03, 'beam_angle': 20.0, 'cell': 1.0, 'cells': 30, 'blank': 0.5, 'max_range': 100.0, 'up': False},
    'anemometer': {'rate': 5.0, 'noise': 0.1},                    # m/s for each axis
    'magnetometer': {'rate': 10.0, 'noise': 20.0, 'place': None, 'year': 2026.0, 'field': None, 'hard_iron': [0.0, 0.0, 0.0],
                     'soft_iron': None, 'bodies': []},            # nT
    'transmissometer': {'rate': 4.0, 'noise': 0.01, 'path': 0.25},  # 1/m, m
    'hydrophone': {'rate': 1.0, 'noise': 1.0, 'low': 20.0, 'high': 20000.0, 'shipping': 0.5},  # dB, Hz
    'lbl': {'rate': 0.5, 'noise': 0.1, 'relative_noise': 0.002, 'max_range': 1000.0, 'dropout': 0.05, 'latency': 0.5,
            'sound_speed': 1500.0, 'transponders': []},
    'battery': {'rate': 1.0, 'noise': 0.02, 'energy': 1000.0, 'voltage': 25.0, 'charge': 1.0, 'hotel_load': 15.0, 'efficiency': 0.5},
    'sidescan': {'rate': 5.0, 'max_range': 100.0, 'cells': 600, 'frequency': 450.0, 'beam_width': 0.5, 'vertical_beam': 50.0,
                 'tilt': 30.0, 'rays': 500, 'noise': -50.0, 'looks': 1, 'strength': {}, 'mirror': {}},
    'imaging_sonar': {'rate': 2.0, 'max_range': 40.0, 'cells': 400, 'frequency': 750.0, 'fov': 130.0, 'beams': 256, 'beam_width': 1.0,
                      'vertical_beam': 20.0, 'tilt': 15.0, 'rays': 64, 'noise': -50.0, 'looks': 1, 'strength': {}, 'mirror': {}},
    'barometer': {'rate': 10.0, 'noise': 5.0},                    # Pa, 5 Pa is about 0.4 m
}
ATMOSPHERE, AIR = 101325.0, 1.225  # Pa and kg/m^3 at the sea
BLACK_DISC = 4.8  # visibility times beam attenuation, J. R. V. Zaneveld and W. S. Pegau, Optics Express 11, 2003


class Instruments:
    """The measurements. Sensors calls _name(simulator, settings, fault, random numbers)."""

    def prepare(self):
        """What stays the same during a run."""
        self.pictures = {n: kind(self.settings[n]) for n, kind in (('sidescan', SideScan), ('imaging_sonar', ImagingSonar)) if n in self.settings}
        self.supply = None
        if 'battery' in self.settings:
            s = self.settings['battery']
            cell = 3.3 * 2.3  # Wh, energy of the cell that was measured, see battery.py
            self.supply = Battery(s['voltage'] / 3.3, s['energy'] / cell / (s['voltage'] / 3.3), s['charge'])
            self.power, self.empty_at = s['hotel_load'], None
        if 'adcp' in self.settings:
            a = radians(self.settings['adcp']['beam_angle'])
            z = -cos(a) if self.settings['adcp']['up'] else cos(a)
            # Beams 1 and 2 to starboard and port, 3 and 4 to the bow and the stern
            self.beams = np.array([[0.0, sin(a), z], [0.0, -sin(a), z], [sin(a), 0.0, z], [-sin(a), 0.0, z]])
        if 'magnetometer' in self.settings:
            self.earth = None

    def drain(self, sim, dt):
        """The vehicle takes its power from the battery for one time step. True as long as it has some."""
        s = self.settings['battery']
        power = sim.vehicle.power
        if sim.vehicle.kind != 'rov':
            shaft = shaft_power(sim.vehicle, max(float(sim.nu[0]), 0.0))
            if shaft is None:
                raise ValueError(f'the battery is for electric vehicles, and {sim.vehicle.name} has no data for the power of its propellers')
            power = shaft / s['efficiency']
        self.supply.step(power + s['hotel_load'], dt)
        self.power = power + s['hotel_load']
        if self.supply.empty and self.empty_at is None:
            self.empty_at = sim.t
        return not self.supply.empty

    def _ctd(self, sim, s, fault, rng):
        w, z = sim.ocean.water, max(float(sim.position[2]), 0.0)
        if sim.vehicle.on_surface:
            z = max(z, 0.5 * getattr(sim.vehicle, 'draft', sim.vehicle.size[2]))
        n = fault['noise'] * rng.standard_normal(3)
        t = float(w.temperature(z)) + fault['bias'] + s['temperature_noise'] * n[0]
        c = float(w.conductivity(z)) + s['conductivity_noise'] * n[1]
        p = max(float(w.pressure(z)) + s['pressure_noise'] * n[2], 0.0)
        salt = float(salinity(max(c, 0.0) / C_35_15_0, T68 * t, p))
        return {'temperature': t, 'conductivity': c, 'pressure': p, 'salinity': salt, 'sound_speed': float(sound_speed(salt, T68 * t, p)),
                'density': float(density(salt, T68 * t, p))}

    def _adcp(self, sim, s, fault, rng):
        """Velocity of the water relative to the vehicle in body axes, for cells at growing vertical distance from the sensor."""
        if sim.vehicle.breaker > 0.5:
            return None  # air bubbles around the sensor
        R, arm = sim.R, self.mount('adcp', sim.vehicle)
        origin = sim.position + R @ arm
        away = s['blank'] + s['cell'] * (np.arange(int(s['cells'])) + 0.5)
        away = away[away <= s['max_range']]
        rays, tilt = self.beams @ R.T, cos(radians(s['beam_angle']))
        distance = self._world(sim).cast(origin, rays, s['max_range'] / tilt + 5.0, self._solids())
        if s['up']:
            surface = np.where(rays[:, 2] < 0, origin[2] / np.maximum(-rays[:, 2], 1e-9), np.inf)
            distance = np.minimum(distance, surface)
        # The strong echo of the seabed or the surface through the side lobes hides the last part, Rmax = D cos(angle).
        end = distance.min() * tilt * tilt - 0.5 * s['cell']
        v0 = sim.nu[:3] + cross(sim.nu[3:], arm)
        z = origin[2] + (-away if s['up'] else away)
        out, error = np.full((away.size, 3), np.nan), np.full(away.size, np.nan)
        inverse = np.linalg.pinv(self.beams)
        for k in np.flatnonzero((away <= end) & (z > 0.0)):
            u = np.array([(R.T @ sim.ocean.flow(origin + away[k] / tilt * b, sim.t)[0] - v0) @ a for a, b in zip(self.beams, rays)])
            u += fault['bias'] + fault['noise'] * s['noise'] * rng.standard_normal(4)
            out[k] = inverse @ u
            # Four beams measure three velocities. The rest shows whether the flow is the same in all beams.
            error[k] = (u[0] + u[1] - u[2] - u[3]) / (2.0 * sqrt(2.0) * sin(radians(s['beam_angle'])))
        return {'distance': away, 'velocity': out, 'error': error}

    def _barometer(self, sim, s, fault, rng):
        """The air has the same density at every height, as for the wings in aircraft.py."""
        weight = sim.ocean.air_density(getattr(sim.vehicle, 'air_density', AIR)) * sim.vehicle.g
        p = ATMOSPHERE + weight * float(sim.position[2]) + fault['bias'] + fault['noise'] * s['noise'] * rng.standard_normal()
        return {'pressure': p, 'height': (ATMOSPHERE - p) / weight}

    def _anemometer(self, sim, s, fault, rng):
        """Apparent wind: speed, and the direction from which it comes, from the bow, positive to starboard."""
        arm = self.mount('anemometer', sim.vehicle)
        p = sim.position + sim.R @ arm
        if p[2] > -0.05:
            return None  # under water
        wind = np.array([*sim.ocean.wind.at(p[0], p[1], -p[2]), 0.0])
        v = sim.R.T @ wind - sim.nu[:3] - cross(sim.nu[3:], arm) + fault['bias'] + fault['noise'] * s['noise'] * rng.standard_normal(3)
        return {'velocity': v, 'speed': hypot(v[0], v[1]), 'direction': atan2(-v[1], -v[0]), 'height': float(-p[2])}

    def _magnetometer(self, sim, s, fault, rng):
        if self.earth is None:
            if s['field'] is not None:
                self.earth = np.asarray(s['field'], float)
            else:
                ground = sim.ocean.world.terrain if sim.ocean.world is not None else None
                place = s['place'] or (ground.place if ground is not None else None)
                if place is None:
                    raise ValueError('the magnetometer needs its place on the earth: place: [latitude, longitude], or field: [north, east, down] in nT')
                self.earth = earth_field(place[0], place[1], 0.0, s['year'])
        p = sim.position + sim.R @ self.mount('magnetometer', sim.vehicle)
        b = self.earth + sum((dipole(p - np.asarray(q['at'], float), q['moment']) for q in s['bodies']), np.zeros(3))
        b = sim.R.T @ b
        if s['soft_iron'] is not None:
            b = np.asarray(s['soft_iron'], float) @ b
        b = b + s['hard_iron'] + fault['bias'] + fault['noise'] * s['noise'] * rng.standard_normal(3)
        return {'field': b, 'total': float(np.linalg.norm(b))}

    def _transmissometer(self, sim, s, fault, rng):
        c = max(BLACK_DISC / sim.ocean.visibility + fault['bias'] + fault['noise'] * s['noise'] * rng.standard_normal(), 0.0)
        return {'attenuation': c, 'transmission': exp(-c * s['path']), 'visibility': BLACK_DISC / max(c, 1e-3)}

    def _hydrophone(self, sim, s, fault, rng):
        """Noise of the sea and of the ships, in decidecade bands. The noise of the own vehicle is not in it."""
        ocean, f = sim.ocean, sound.bands(s['low'], s['high'])
        p = sim.position + sim.R @ self.mount('hydrophone', sim.vehicle)
        depth, z = ocean.depth_at(p[0], p[1]), max(float(p[2]), 0.1)
        parts = [sound.sea_noise(f, float(np.hypot(*ocean.wind.mean)), s['shipping'])]
        water = ocean.water
        loss = absorption(f / 1000.0, float(water.temperature(z)), float(water.salinity(z)), z) / 1000.0
        rough = 0.25 * sqrt(sum(q.hs ** 2 for q in ocean.waves.states)) if ocean.waves is not None else 0.0
        for o in self.others:
            level = sound.source_level(o.vehicle, f, float(np.linalg.norm(o.nu[:2])))
            if level is None:
                continue
            distance = hypot(o.position[0] - p[0], o.position[1] - p[1])
            source = min(sound.SOURCE_DEPTH, 0.7 * depth)
            bottom = None if not np.isfinite(depth) else max(depth, z + 0.1)
            parts.append(level - sound.transmission_loss(f, distance, source, z, bottom, water.mean_sound_speed(source, z), loss, rough))
        level = sound.total(parts) + fault['bias'] + fault['noise'] * s['noise'] * rng.standard_normal(f.size)
        return {'frequency': f, 'level': level, 'total': 10.0 * log10(float(np.sum(10.0 ** (0.1 * level))))}

    def _lbl(self, sim, s, fault, rng):
        """Distances to the transponders in reach. The sound tells the time, and the assumed sound speed turns it into a distance."""
        p, out = sim.position + sim.R @ self.mount('lbl', sim.vehicle), {'places': [], 'ranges': [], 'sigma': [], 'numbers': []}
        if p[2] < 0.0 or sim.vehicle.breaker > 0.5:
            return None
        world, water = self._world(sim), sim.ocean.water
        for i, q in enumerate(np.asarray(s['transponders'], float).reshape(-1, 3)):
            way = q - p
            r = float(np.linalg.norm(way))
            if r > s['max_range'] or r > 1.0 and np.isfinite(world.cast(p, (way / r)[None], r - 0.5, self._solids())[0]):
                continue  # too far, or something is in the way
            sigma = sqrt(s['noise'] ** 2 + (s['relative_noise'] * r) ** 2)
            seen = r / water.mean_sound_speed(p[2], q[2]) * s['sound_speed']
            out['places'].append(q)
            out['ranges'].append(seen + fault['bias'] + fault['noise'] * s['noise'] * rng.standard_normal())
            out['sigma'].append(sigma)
            out['numbers'].append(i)
        return {k: np.array(v) for k, v in out.items()} if out['ranges'] else None

    def _battery(self, sim, s, fault, rng):
        b, n = self.supply, fault['noise'] * s['noise'] * rng.standard_normal(2)
        return {'voltage': max(b.voltage + fault['bias'] + n[0], 0.0), 'current': b.current * b.parallel + n[1], 'charge': max(b.charge, 0.0),
                'energy_used': b.energy, 'power': 0.0 if b.empty else self.power}

    def _picture(self, name, sim, s, fault, rng):
        if sim.vehicle.breaker > 0.5:
            return None  # air bubbles around the sensor
        origin = sim.position + sim.R @ self.mount(name, sim.vehicle)
        height = sim.ocean.depth_at(origin[0], origin[1]) - origin[2]
        if origin[2] < 0.0 or height <= 0.0:
            return None
        w = sim.ocean.water
        loss = float(absorption(s['frequency'], float(w.temperature(origin[2])), float(w.salinity(origin[2])), origin[2])) / 1000.0
        level = -float(sim.ocean.elevation(origin[0], origin[1], sim.t))
        surface = (level, sim.ocean.facet_slope()) if origin[2] > level else None
        return self.pictures[name].ping(self._world(sim), self._solids(), origin, sim.R, min(height, 1e4), loss, rng, fault['noise'] ** 2, surface)

    def _sidescan(self, *a):
        return self._picture('sidescan', *a)

    def _imaging_sonar(self, *a):
        return self._picture('imaging_sonar', *a)

    def _solids(self):
        return Solids.of_vehicles(self.others) if self.others else None

    @staticmethod
    def _world(sim):
        return sim.ocean.world or World(sim.ocean.seabed_depth)
