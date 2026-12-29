"""Ice from spray.

In cold air the spray that the waves throw on a ship freezes there. The ice makes the ship heavier and it lies high, so the ship rolls over
more easily. All of this needs the entry air_temperature of the ocean, below the freezing point of the sea. Without it nothing here is used.

Growth        PPR = V (Tf - Ta) / (1 + 0.3 (Tw - Tf)) with the wind V in m/s, the temperatures of the air Ta and of the sea Tw and its freezing
              point Tf in deg C. PPR of 22.4, 53.3 and 83 are the limits for 0.7, 2 and 4 cm of ice per hour: table 4 of J. E. Overland,
              Weather and Forecasting 5, 1990, 62-77, printed again in J. E. Overland and T. Spindler, NOAA Technical Memorandum OAR PMEL-152,
              2025. The third rate is in P. Guest, Mariners Weather Log 49 (3), 2005. Between the limits the rate is linear. Above the last
              one it stays at 4 cm/h, because the table ends there. No ice forms on a sea that is warmer than 7 deg C (Guest).
Spray         Ships throw spray over themselves in waves higher than 4 percent of their length: the table of Guest for 15 to 150 m. The
              table of Overland is for a ship that goes into the wind or across it. In the 15 cases of C. H. Pease and A. L. Comiskey, NOAA Data
              Report ERL PMEL-14, 1985, in which the wind came from more than 120 deg off the bow, the ice grew with 0.53 of that rate. This
              number is our own result from their data. In ice there is no spray.
Load          The thickness counts for all surfaces that one sees from above. Ice on decks weighs 887 kg/m^3, the mean of five samples, and
              there are 1.4 times as many kg on a square meter of deck as on a wall: C. C. Ryerson and A. J. Gow, ERDC/CRREL TR-00-11, 2000,
              measured on a cutter of 115 m. Spray seldom gets higher than 15 m above the sea (E. P. Lozowski, Sea Spray Icing of Ships and
              Offshore Structures, EOLSS). Both sides of the ship get the same ice.
Allowance     The load that the rules ask for in the calculation of stability: 30 kg/m^2 on decks and 7.5 kg/m^2 on each side, with 5 percent
              more area and 10 percent more moment for rails and rigging. High-Speed Craft Code of the IMO, annex 5.

The rates come from ships of 20 to 75 m. The ice covers the whole ship evenly, and a real ship has more of it at the bow and on the side of the
wind. The model does not know this list, or the ice that breaks off. The wind area, the resistance and the hydrodynamic coefficients of the ship
stay as they are.
"""
import warnings
from math import cos, hypot, radians, sqrt

import numpy as np

from . import hydrodynamics as hd
from .entries import check, number
from .frames import cross

PPR, RATES = (0.0, 22.4, 53.3, 83.0), (0.0, 0.7, 2.0, 4.0)  # m deg C/s and cm/h
WARMEST = 7.0  # deg C
WAVES = 0.04  # significant height over the length of the ship
SPRAY = 15.0  # m
DOWNWIND, ABAFT = 0.53, cos(radians(120.0))
DECK, WALL = 887.0, 887.0 / 1.4  # kg for one cubic meter: area times the thickness on the decks
RULE = 30.0, 7.5  # kg/m^2
SHIPS, TABLE = (20.0, 75.0), (15.0, 150.0)  # lengths in m


def icing_rate(wind, air, sea, freezing=-1.8):
    """Growth of the ice in cm per hour on a ship in high waves. wind in m/s, temperatures in deg C."""
    wind, air, sea = (np.asarray(x, float) for x in (wind, air, sea))
    ppr = wind * np.maximum(freezing - air, 0.0) / (1.0 + 0.3 * np.maximum(sea - freezing, 0.0))
    return np.where(sea > WARMEST, 0.0, np.interp(ppr, PPR, RATES))


class Icing:
    """The ice on one ship. entry: hours in this weather before the start, or thickness in cm, or allowance (1 for the load of the rules)."""

    def __init__(self, vehicle, ocean, entry=None):
        self.vehicle, self.ocean, self.name = vehicle, ocean, vehicle.name
        self.linear = getattr(vehicle, 'righting', None) is None
        entry = {} if entry in (None, True) else entry
        if not isinstance(entry, dict):
            raise ValueError(f'the icing of {self.name} has entries like hours: 6, or it is false, not {entry!r}')
        check(entry, ('hours', 'thickness', 'allowance', 'growth'), f'the icing of {self.name}')
        given = [k for k in ('hours', 'thickness', 'allowance') if k in entry]
        if len(given) > 1:
            raise ValueError(f'the icing of {self.name}: give only one of hours, thickness and allowance')
        self.entry = {k: number(entry[k], k, f'the icing of {self.name}') for k in given}
        if any(x < 0.0 for x in self.entry.values()):
            raise ValueError(f'the icing of {self.name}: {given[0]} cannot be negative')
        surfaces = vehicle.cfg.get('icing_surfaces')
        if surfaces is None:
            raise ValueError(f'{self.name} has no entry icing_surfaces in its file: the areas where spray can freeze')
        check(surfaces, ('above', 'side'), f'the icing_surfaces of {self.name}', ('above', 'side'))
        # Height above the water, area, place and length along the ship. Every row of side stands for both sides
        self.above, self.side = (np.asarray(surfaces[k], float).reshape(-1, 4) for k in ('above', 'side'))
        self.fixed = 'allowance' in self.entry
        self.length = float(vehicle.size[0])
        self.grows = bool(entry.get('growth', True)) and not self.fixed and TABLE[0] <= self.length <= TABLE[1]
        if 'hours' in self.entry and not TABLE[0] <= self.length <= TABLE[1]:
            raise ValueError(f'{self.name}: how fast ice grows is known for ships of {TABLE[0]:g} to {TABLE[1]:g} m, not for {self.length:g} m. '
                             'Give the thickness of the ice in cm, or the allowance of the rules')
        self.told = False
        self.reset()

    @classmethod
    def of(cls, vehicle, ocean, entry=None):
        """The ice of a vehicle, or None where none can form."""
        cold = ocean.air_temperature is not None and ocean.air_temperature < ocean.freezing()
        if entry in (None, False):
            known = vehicle.on_surface and vehicle.cfg.get('icing_surfaces') is not None and TABLE[0] <= vehicle.size[0] <= TABLE[1]
            if entry is False or not cold or not known:
                return None
        elif not vehicle.on_surface:
            raise ValueError(f'{vehicle.name}: only a ship or a boat can have the entry icing')
        elif not cold:
            raise ValueError(f'the icing of {vehicle.name}: spray freezes only in cold air. Give the ocean an air_temperature below {ocean.freezing():.1f} deg C')
        return cls(vehicle, ocean, entry)

    @property
    def on_deck(self):
        """Thickness of the ice on the decks in cm, also for the load of the rules."""
        return 100.0 * RULE[0] * self.entry['allowance'] / DECK if self.fixed else self.thickness

    def reset(self):
        self.thickness, self.wait, self.speed = float(self.entry.get('thickness', 0.0)), 0, 0.0  # cm, steps, cm/h
        self._weigh()

    def start(self, position, R):
        """The ice from the time before the start. Returns how much deeper the ship lies and its trim."""
        if self.entry.get('hours'):
            self.speed = self.rate(position, R)
            if self.speed <= 0.0:
                raise ValueError(f'the icing of {self.name}: no ice forms here. It needs air_temperature below the freezing point of the sea, a sea '
                                 f'below {WARMEST:g} deg C, wind, no ice around the ship and waves of at least {WAVES * self.length:.1f} m')
            self.thickness = self.speed * self.entry['hours']
            self._weigh()
        if self.mass <= 0.0:
            return 0.0, 0.0
        v, pull = self.vehicle, self.mass * self.vehicle.g
        K = v.G if hasattr(v, 'G') else np.diag(np.diag(v.mass_matrix) * v.w3 ** 2)
        return np.linalg.solve(K[np.ix_([2, 4], [2, 4])], [pull, -pull * self.place[0]])

    def rate(self, position, R):
        """Growth in cm/h at the place and on the course of the ship."""
        o, wind = self.ocean, self.ocean.wind.mean
        speed = hypot(*wind)
        if o.air_temperature is None or o.waves is None or speed < 0.1 or o.ice is not None and sum(map(float, o.ice.at(*position[:2]))) > 0.0:
            return 0.0
        height = 4.0 * sqrt(0.5 * float(np.sum(o.waves.at(position[0], position[1], 0.0)[0] ** 2)))
        if height < WAVES * self.length:
            return 0.0
        water = o.water
        rate = float(icing_rate(speed, o.air_temperature, float(water.temperature(0.0)), o.freezing()))
        if rate > 0.0 and not self.told and not SHIPS[0] <= self.length <= SHIPS[1]:
            self.told = True
            warnings.warn(f'{self.name}: the growth of the ice was measured on ships of {SHIPS[0]:g} to {SHIPS[1]:g} m. For {self.length:g} m it is a rough estimate')
        ahead = -(wind[0] * R[0, 0] + wind[1] * R[1, 0]) / max(speed * hypot(R[0, 0], R[1, 0]), 1e-9)
        return rate * (1.0 if ahead >= ABAFT else DOWNWIND)

    def _weigh(self):
        """Mass, center and mass matrix of the ice."""
        v, B = self.vehicle, float(self.vehicle.size[1])
        deck, wall, more, lift = DECK * self.thickness / 100.0, 2.0 * WALL * self.thickness / 100.0, 1.0, 1.0
        if self.fixed:
            deck, wall = (x * self.entry['allowance'] for x in (RULE[0], 2.0 * RULE[1]))
            more, lift = 1.05, 1.10 / 1.05
        self.matrix, self.mass, moment = np.zeros((6, 6)), 0.0, np.zeros(3)
        for rows, load, across, up in ((self.above, deck, B * B / 12.0, 1.0), (self.side, wall * more, B * B / 4.0, lift)):
            for h, area, x, length in rows:
                m = load * area if h < SPRAY or self.fixed else 0.0
                along, r = length * length / 12.0, np.array([x, 0.0, -h * up])
                self.matrix += hd.rigid_body_mass(m, [m * across, m * along, m * (along + across)], r)
                self.mass, moment = self.mass + m, moment + m * r
        self.place = moment / self.mass if self.mass > 0.0 else moment
        self.gm = (v.mass * v.gm + self.mass * self.place[2]) / (v.mass + self.mass)  # of the ship with its ice, in m

    def apply(self, sim):
        """Force and moment on the ship for the next step. The inertia of the ice is in matrix."""
        self.wait -= 1
        if self.grows and self.wait <= 0:
            self.wait = max(1, round(1.0 / sim.dt))
            self.speed = self.rate(sim.position, sim.R)
            if self.speed > 0.0:
                self.thickness += self.speed * self.wait * sim.dt / 3600.0
                self._weigh()
        if self.mass <= 0.0:
            return np.zeros(6)
        pull = self.mass * self.vehicle.g * sim.R[2]
        turn = cross(self.place, pull)
        if self.linear:  # the ship lies deeper, and the linear models have no part of that buoyancy along the deck, see deck.py
            pull[:2] = 0.0
        return np.concatenate([pull, turn]) - hd.coriolis_force(self.matrix, sim.nu)


__all__ = ['Icing', 'icing_rate']
