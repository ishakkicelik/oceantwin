"""Heave, roll and pitch of ships in regular waves, against the tables of MSS from the strip theory program ShipX (VERES)."""
from pathlib import Path

import numpy as np
import pytest

from oceantwin_core.ocean import Ocean, SeaState, WaveField
from oceantwin_core.vehicles import load_vehicle

TABLE = dict(np.load(Path(__file__).parent / 'data' / 'mss_ship_motions.npz'))


def turned(yaw, roll, pitch):
    c, s, cr, sr, cp, sp = np.cos(yaw), np.sin(yaw), np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch)
    return np.array([[c * cp, c * sp * sr - s * cr, c * sp * cr + s * sr], [s * cp, s * sp * sr + c * cr, s * sp * cr - c * sr],
                     [-sp, cp * sr, cp * cr]])


def motions(vehicle, period, heading, free=(0, 1, 2, 3, 4)):
    """Heave over the wave height, roll and pitch over the wave slope as complex numbers, from the linear part of the model.

    heading: 0 deg for waves from behind, 180 deg for waves from the bow. The ship lies at rest.
    """
    sea = WaveField([SeaState(hs=1e-3, tp=8.0, spreading=0, components=1)], seed=1)
    w = 2.0 * np.pi / period
    k = w * w / 9.81
    sea.omega[:], sea.omega_e[:], sea.k[:], sea.a[:], sea.phase[:] = w, w, k, 1e-4, 0.0
    ocean, yaw = Ocean(waves=sea), float(sea.beta[0]) + np.radians(heading)

    def acceleration(t, nu, z=0.0, roll=0.0, pitch=0.0):
        return vehicle.acceleration(t, nu, np.array([0.0, 0.0, z]), turned(yaw, roll, pitch), ocean)
    rest = np.zeros(6)
    a0, a1, a2 = (acceleration(q * period, rest) for q in (0.0, 0.25, 0.5))
    mean = 0.5 * (a0 + a2)
    push = (a0 - mean) - 1j * (a1 - mean)
    e = 1e-6
    by_speed = np.column_stack([(acceleration(0.0, e * row) - a0) / e for row in np.eye(6)])
    by_place = np.zeros((6, 6))
    for i, name in ((2, 'z'), (3, 'roll'), (4, 'pitch')):
        by_place[:, i] = (acceleration(0.0, rest, **{name: e}) - a0) / e
    free = list(free)
    system = (1j * w * np.eye(6) - by_speed - by_place / (1j * w))[np.ix_(free, free)]
    x = np.zeros(6, complex)
    x[free] = np.linalg.solve(system, push[free]) / (1j * w)
    crest = [float(sea.elevation(0.0, 0.0, q * period)) for q in (0.0, 0.25)]
    crest = crest[0] - 1j * crest[1]
    return np.array([-x[2], x[3] / k, x[4] / k]) / crest


def shipx(name, period, heading):
    w, q = 2.0 * np.pi / period, TABLE[f'{name}_motion'][:, :, heading // 90]
    a = np.array([np.interp(w, TABLE[f'{name}_w'], row.real) + 1j * np.interp(w, TABLE[f'{name}_w'], row.imag) for row in q])
    return np.array([-a[0], -a[1], a[2]]) / [1.0, w * w / 9.81, w * w / 9.81]


NAMES = {'container_ship': 'Container ship', 'supply_vessel': 'Supply vessel'}
CONTAINER = 'container_ship', 's175', {}
# The hull of the table has other main dimensions than the supply vessel of osv.m.
SUPPLY = 'supply_vessel', 'supply', {'size': [82.8, 19.2, 9.0], 'draft': 6.0, 'block_coefficient': 0.651, 'waterplane_coefficient': 0.87,
                                     'longitudinal_inertia_factor': 0.735}


@pytest.mark.parametrize('ship, off_heave, off_pitch', [(CONTAINER, 0.12, 0.13), (SUPPLY, 0.21, 0.29)])
@pytest.mark.parametrize('heading', [0, 90, 180])
def test_heave_and_pitch_like_shipx(ship, off_heave, off_pitch, heading, compare):
    """Waves of at least 1.5 ship lengths. The limits are for the difference of the complex numbers, so they hold for size and phase."""
    name, table, change = ship
    vehicle = load_vehicle(name, **change)
    for wavelength in vehicle.size[0] * np.linspace(1.5, 4.0, 11):
        period = np.sqrt(2.0 * np.pi * wavelength / 9.81)
        mine, theirs = motions(vehicle, period, heading, (1, 2, 3, 4)), shipx(table, period, heading)
        compare(f'{NAMES[name]}: heave in waves of 1.5 ship lengths and more', 'ShipX tables in MSS', mine[0] - theirs[0], off_heave, 'of the wave height')
        if heading != 90:
            compare(f'{NAMES[name]}: pitch in the same waves', 'ShipX tables in MSS', mine[2] - theirs[2], off_pitch, 'of the wave slope')


@pytest.mark.parametrize('name', ['supply_vessel', 'survey_boat', 'otter'])
def test_a_hull_in_very_long_waves_moves_like_the_water(name):
    vehicle = load_vehicle(name)
    period = 40.0 * max(np.sqrt(vehicle.size[0] / 9.81), 0.4)
    heave, roll, _ = motions(vehicle, period, 90)
    assert abs(heave - 1.0) < 0.03
    assert abs(roll + 1j) < 0.05       # the deck stays parallel to the surface
    heave, _, pitch = motions(vehicle, period, 0)
    assert abs(heave - 1.0) < 0.03
    assert abs(abs(pitch) - 1.0) < 0.03 and abs(np.angle(pitch / -1j)) < 0.12
