"""Battery of a vehicle: voltage, charge and energy.

The voltage follows Tremblay and Dessaint, Experimental validation of a battery dynamic model for EV applications, World Electric
Vehicle Journal 3 (2009), which the authors measured to be within 5 % between a charge of 100 % and 20 %. The parameters of
the lithium-ion cell are those of their table 1. A pack has cells in series and in parallel. The model has no temperature, no
aging and no self-discharge.

The thrusters of the ROV have a measured power. For the other vehicles the shaft power is the thrust times the speed of the water
through the propeller disc (momentum theory, the least power that this thrust can need), or torque times shaft speed where the
torque is known. The electrical power is the shaft power over an efficiency that is an assumption, the entry efficiency of the sensor battery.
"""
from math import exp, pi

import numpy as np

CELL = {'voltage': 3.366, 'resistance': 0.01, 'polarization': 0.0076, 'amplitude': 0.26422, 'inverse': 26.5487, 'capacity': 2.3}
FILTER = 30.0  # s, time constant of the filtered current
CUTOFF = 2.0   # V, assumed: below this voltage of a cell the protection switches the pack off


class Battery:
    def __init__(self, series=8, parallel=20, charge=1.0, cell=None):
        """series and parallel need not be whole numbers: a pack of other cells is then a pack of the same voltage and energy."""
        if not 0.0 < charge <= 1.0 or series <= 0 or parallel <= 0:
            raise ValueError('a battery needs a charge above 0 and up to 1, a voltage and an energy')
        self.series, self.parallel, self.cell = float(series), float(parallel), {**CELL, **(cell or {})}
        self.capacity = self.cell['capacity'] * self.parallel  # Ah
        self.used = (1.0 - charge) * self.cell['capacity']     # Ah of one cell
        self.current = self.filtered = 0.0                     # A of one cell
        self.energy = 0.0                                      # Wh taken from the pack
        self.off = False                                       # switched off by its protection
        self.voltage = self.series * self._cell_voltage(0.0, 0.0)

    def _cell_voltage(self, i, slow):
        c, Q = self.cell, self.cell['capacity']
        left = max(Q - self.used, 1e-3 * Q)
        # Charging: the polarization acts on the charge that is still missing, shifted by 10 % of the capacity
        part = Q / left * slow if slow >= 0 else Q / (self.used + 0.1 * Q) * slow
        v = c['voltage'] - c['resistance'] * i - c['polarization'] * (Q / left * self.used + part) + c['amplitude'] * exp(-c['inverse'] * self.used)
        return max(v, 0.0)

    @property
    def charge(self):
        """State of charge, 0 to 1."""
        return 1.0 - self.used / self.cell['capacity']

    @property
    def empty(self):
        """No charge left, or the load was too large for the pack."""
        return self.off or self.charge <= 0.0

    def step(self, power, dt):
        """Take a power in W for dt seconds, negative to charge. Returns the voltage of the pack."""
        if self.empty and power > 0:
            self.current, self.voltage = 0.0, 0.0
            return 0.0
        want, i = power / (self.series * self.parallel), self.current
        for _ in range(8):  # current and voltage depend on each other
            i = want / max(self._cell_voltage(i, self.filtered), 0.3 * self.cell['voltage'])
        self.current = i
        self.filtered += (1.0 - exp(-dt / FILTER)) * (i - self.filtered)
        self.used = min(max(self.used + i * dt / 3600.0, 0.0), self.cell['capacity'])
        cell = self._cell_voltage(i, self.filtered)
        self.off = power > 0 and cell < CUTOFF
        self.voltage = self.series * cell
        self.energy += self.voltage * i * self.parallel * dt / 3600.0
        return self.voltage


def disc_power(thrust, speed, radius, rho=1025.0):
    """Least power in W for a thrust in N at the speed of the water in m/s, from momentum theory."""
    T, u, area = np.abs(np.asarray(thrust, float)), np.maximum(np.asarray(speed, float), 0.0), pi * np.square(radius)
    return T * (0.5 * u + np.sqrt(0.25 * u * u + T / (2.0 * rho * area)))


def shaft_power(vehicle, speed):
    """Power in W that the propellers take from their shafts at a speed through the water, None if the vehicle file has no data for it."""
    if vehicle.airborne:
        return vehicle.shaft_power()
    if vehicle.kind == 'auv':
        rpm = float(vehicle.actuator[2])
        return abs(vehicle.propulsion(rpm, speed)[1] * 2.0 * pi * rpm / 60.0)
    if vehicle.propellers is None:
        return None
    if hasattr(vehicle, 'thrust'):
        thrust = vehicle.thrust
    elif hasattr(vehicle, 'max_thrust'):
        thrust = vehicle.max_thrust * (vehicle.shaft / vehicle.max_rpm) ** 2
    else:
        return None
    return float(disc_power(np.asarray(thrust)[vehicle.propeller_of], speed, vehicle.propellers[:, 3], vehicle.rho).sum())
