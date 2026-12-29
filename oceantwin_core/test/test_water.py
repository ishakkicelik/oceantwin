"""Sea water, magnetic field and battery against published values."""
from pathlib import Path

import numpy as np
import pytest

from oceantwin_core.battery import CELL, Battery, disc_power
from oceantwin_core.magnetic import declination, dipole, earth_field, inclination
from oceantwin_core.water import Water, absorption, conductivity_ratio, density, pressure_at, salinity, sound_speed

DATA = Path(__file__).parent / 'data'


def test_density_of_unesco(compare):
    """Page 22 of UNESCO Technical Papers in Marine Science 44."""
    s, t, p = [0, 0, 0, 0, 35, 35, 35, 35], [0, 0, 30, 30, 0, 0, 30, 30], [0, 10000] * 4
    known = [999.842594, 1045.33710972, 995.65113374, 1036.03148891, 1028.10633141, 1070.95838408, 1021.72863949, 1060.55058771]
    compare('Density of sea water', 'UNESCO Technical Paper 44', density(s, t, p) - known, 1e-7, 'kg/m3')


def test_sound_speed_of_unesco(compare):
    """Page 49 of the same paper, for the salinities 25 and 35."""
    t, p = np.repeat([0, 10, 20, 30, 40], 3), np.tile([0, 5000, 10000], 5)
    fresh = [1435.789875, 1520.358725, 1610.4074, 1477.68316464, 1561.30635914, 1647.39267114, 1510.31388348, 1593.59671798,
             1676.80967748, 1535.21434752, 1618.95631952, 1700.60547902, 1553.44506636, 1638.02522336, 1719.15088536]
    salt = [1449.13882813, 1533.96863705, 1623.15007097, 1489.82233602, 1573.40946928, 1658.99115504, 1521.4619731, 1604.4762822,
            1687.18305631, 1545.59485539, 1628.97322783, 1710.06294277, 1563.20925247, 1647.29949576, 1727.83176404]
    for s, known in ((25.0, fresh), (35.0, salt)):
        compare('Speed of sound in sea water', 'UNESCO Technical Paper 44', sound_speed(s, t, p) - known, 1e-6, 'm/s')


def test_conductivity_of_unesco(compare):
    """Page 9 of the same paper, and back to the salinity."""
    s, t, p = np.array([25.0, 25, 25, 25, 40, 40]), np.array([0.0, 10, 0, 10, 10, 30]), np.array([0.0, 0, 1000, 1000, 0, 0])
    ratio = conductivity_ratio(s, t, p)
    known = [0.49800825, 0.65499015, 0.50624434, 0.66297496, 1.00007311, 1.52996697]
    compare('Conductivity of sea water', 'UNESCO Technical Paper 44', ratio - known, 1e-7, 'ratio')
    assert np.allclose(salinity(ratio, t, p), s, atol=1e-8)
    assert salinity(1.0, 15.0) == pytest.approx(35.0, abs=1e-6)


def test_pressure_against_the_standard_ocean():
    """7321.45 m at 30 deg north are 7500 decibar (UNESCO), and our own integral of the weight agrees with that formula."""
    assert pressure_at(7321.45, 30.0) == pytest.approx(7500.0, abs=0.01)
    ocean = Water(0.0, 35.0)  # the formula is made for this water
    assert ocean.pressure(1000.0) == pytest.approx(pressure_at(1000.0, 45.0), rel=5e-4)


def francois_garrison(f, t, s, z, ph):
    """Absorption in dB/km after Francois and Garrison (1982), the formula that ours simplifies (as in arlpy, BSD licence)."""
    c = 1412.0 + 3.21 * t + 1.19 * s + 0.0167 * z
    a1, f1 = 8.86 / c * 10 ** (0.78 * ph - 5), 2.8 * np.sqrt(s / 35) * 10 ** (4 - 1245 / (t + 273))
    a2, f2 = 21.44 * s / c * (1 + 0.025 * t), 8.17 * 10 ** (8 - 1990 / (t + 273)) / (1 + 0.0018 * (s - 35))
    p2, p3 = 1 - 1.37e-4 * z + 6.2e-9 * z * z, 1 - 3.83e-5 * z + 4.9e-10 * z * z
    a3 = 4.937e-4 - 2.59e-5 * t + 9.11e-7 * t * t - 1.5e-8 * t ** 3 if t < 20 else \
        3.964e-4 - 1.146e-5 * t + 1.45e-7 * t * t - 6.5e-10 * t ** 3
    return a1 * f1 * f * f / (f1 * f1 + f * f) + a2 * p2 * f2 * f * f / (f2 * f2 + f * f) + a3 * p3 * f * f


@pytest.mark.parametrize('t, s, z, ph', [(4, 34, 1000, 7.9), (10, 35, 0, 8.0), (18, 36, 50, 8.1), (25, 38, 20, 8.2), (6, 30, 100, 7.9)])
def test_absorption_against_the_full_formula(t, s, z, ph, compare):
    f = np.geomspace(0.2, 1000.0, 60)
    ratio = absorption(f, t, s, z, ph) / francois_garrison(f, t, s, z, ph)
    compare('Absorption of sound, 0.2 to 1000 kHz', 'Francois and Garrison (1982)', ratio - 1.0, 0.12, 'relative')


def test_water_column():
    w = Water([20.0, 20.0, 12.0], [36.0, 36.0, 38.0], [0.0, 10.0, 15.0])
    assert w.temperature(12.5) == 16.0 and w.salinity(40.0) == 38.0
    assert w.density(20.0) - w.density(5.0) > 3.0  # the cold and salty water lies below
    a, b = 2.0, 30.0
    z = np.linspace(a, b, 2001)
    c = w.sound_speed(z)
    assert w.mean_sound_speed(a, b) == pytest.approx((b - a) / np.trapezoid(1.0 / c, z), rel=1e-5)
    assert w.mean_sound_speed(b, a) == pytest.approx(w.mean_sound_speed(a, b))
    for bad in ({'depth': [0, 5], 'temperature': [1, 2, 3]}, {'depth': [5, 0], 'temperature': [1, 2]}, {'temperature': 80}):
        with pytest.raises(ValueError):
            Water(**bad)


def test_magnetic_model_with_official_values(compare):
    """The 100 test values that NOAA gives with the model, printed to 1e-6 nT."""
    rows = np.array([line.split() for line in (DATA / 'WMM2025_TEST_VALUES.txt').read_text().splitlines()
                     if line and not line.startswith('#')], float)
    assert len(rows) == 100
    for year, height, lat, lon, dec, dip, *_, x, y, z, total in rows[:, :11]:
        b = earth_field(lat, lon, 1000.0 * height, year)
        compare('Magnetic field of the earth, 100 places', 'test values of the World Magnetic Model 2025', b - [x, y, z], 1e-3, 'nT')
        assert declination(b) == pytest.approx(dec, abs=0.0051) and inclination(b) == pytest.approx(dip, abs=0.0051)
        assert np.linalg.norm(b) == pytest.approx(total, abs=1e-3)
    with pytest.raises(ValueError):
        earth_field(40.0, 29.0, year=2019.0)


def test_dipole():
    m = np.array([0.0, 0.0, 100.0])
    assert np.allclose(dipole([0, 0, 2.0], m), [0, 0, 2 * 100.0 * 100.0 / 8.0])  # on the axis mu0 2 m / (4 pi r^3)
    assert np.allclose(dipole([2.0, 0, 0], m), [0, 0, -100.0 * 100.0 / 8.0])     # beside it half of that, the other way
    p, h = np.array([1.1, -0.7, 0.9]), 1e-4
    slope = np.array([(dipole(p + h * e, m) - dipole(p - h * e, m)) / (2 * h) for e in np.eye(3)])
    assert abs(np.trace(slope)) < 1e-4 * np.abs(slope).max() and np.allclose(slope, slope.T, rtol=1e-5)  # no sources, no currents


def test_battery_against_its_own_paper():
    """Equations (6) to (8) of the paper at a constant current, for one cell."""
    c, i = CELL, 1.0
    b = Battery(1, 1)
    assert b.voltage == pytest.approx(c['voltage'] + c['amplitude'])  # full, without current: E0 + A
    seen = {}
    for _ in range(7000):
        b.step(i * b.voltage, 1.0)
        seen[round(b.used, 3)] = b.voltage
    used = np.array(list(seen))
    for part in (0.2, 0.5, 0.8):
        k = used[np.argmin(np.abs(used - part * c['capacity']))]
        formula = c['voltage'] - c['resistance'] * i - c['polarization'] * c['capacity'] / (c['capacity'] - k) * (k + i) \
            + c['amplitude'] * np.exp(-c['inverse'] * k)
        assert seen[k] == pytest.approx(formula, abs=2e-3)
    for _ in range(4000):  # empty it with a constant power
        b.step(3.0, 1.0)
    assert b.empty and b.step(3.0, 1.0) == 0.0 and b.charge < 0.03  # its protection switches off at 2 V


def test_battery_energy_and_charging():
    b = Battery(8, 20)
    for _ in range(3600):
        b.step(200.0, 1.0)
    assert b.energy == pytest.approx(200.0, rel=1e-3)
    assert 1.0 - b.charge == pytest.approx(200.0 / (b.voltage * b.capacity), rel=0.05)
    low, before = b.voltage, b.charge
    b.step(-200.0, 60.0)
    assert b.voltage > low and b.charge > before


def test_power_of_a_propeller():
    """A hovering disc needs T^1.5 / sqrt(2 rho A), a fast one nearly T u."""
    area = np.pi * 0.1 ** 2
    assert disc_power(50.0, 0.0, 0.1) == pytest.approx(50.0 ** 1.5 / np.sqrt(2 * 1025.0 * area))
    assert disc_power(50.0, 20.0, 0.1) == pytest.approx(50.0 * 20.0, rel=0.01)
