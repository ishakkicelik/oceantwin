"""The wind turbine: steady values against the report of the NREL 5-MW turbine, forces on the platform, stop, and shape."""
from math import degrees, pi

import numpy as np
import pytest

from oceantwin_core import rig
from oceantwin_core.scenario import build_scenario
from oceantwin_core.turbine import Turbine

# J. Jonkman et al., NREL/TP-500-38060, 2009, table 7-1: wind in m/s and pitch in deg above the rated wind
PITCH = ((12, 3.83), (13, 6.60), (14, 8.70), (15, 10.45), (16, 12.06), (17, 13.54), (18, 14.92), (19, 16.23), (20, 17.47), (21, 18.70), (22, 19.94),
         (23, 21.18), (24, 22.35), (25, 23.47))

# The same report, figure 9-1, read from the graph: wind in m/s and force in the shaft in kN. It has the part of the weight of the rotor along the tilted shaft in it
THRUST = ((5, 272), (8, 474), (10, 695), (11, 787), (11.4, 806), (12, 687), (13, 604), (15, 523), (18, 442), (20, 423), (25, 372))


@pytest.fixture(scope='module')
def turbine():
    return Turbine.from_config('nrel_5mw', 9.80665)


def test_pitch_and_power_above_the_rated_wind(turbine, compare):
    away = []
    for wind, pitch in PITCH:
        turbine.settle(wind)
        away.append(degrees(turbine.pitch) - pitch)
        assert turbine.power() == pytest.approx(5e6, rel=0.002)
        assert turbine.speed * 30.0 / pi == pytest.approx(12.1, rel=0.002)
    compare('Pitch of the blades at 12 to 25 m/s, NREL 5-MW turbine', 'report of NREL', max(away, key=abs), 0.4, 'deg')


def test_force_in_the_shaft(turbine, compare):
    weight = turbine._rotor['mass'] * turbine.g * np.sin(turbine.tilt) / 1e3
    away = []
    for wind, force in THRUST:
        turbine.settle(wind)
        away.append(((turbine.thrust / 1e3 + weight) / force - 1.0) * 100.0)
    compare('Force in the shaft at 5 to 25 m/s, NREL 5-MW turbine', 'report of NREL, read from the graph', max(away, key=abs), 6.0, '%')


def test_best_power_coefficient(turbine, compare):
    """0.482 at a tip speed ratio of 7.55 without pitch, section 7.2 of the report."""
    compare('Largest power coefficient, NREL 5-MW turbine', 'report of NREL', (turbine.coefficients(7.55, 0.0)[0] / 0.482 - 1.0) * 100.0, 3.0, '%')


def test_below_the_rated_wind_the_rotor_keeps_its_best_speed_ratio(turbine):
    turbine.settle(9.0)
    assert turbine.speed * turbine.radius / 9.0 == pytest.approx(7.55, rel=0.03) and turbine.pitch == 0.0


def test_turbine_stops_when_the_scenario_says_so():
    t = Turbine.from_config({'model': 'nrel_5mw', 'stop': 10})
    t.settle(9.0)
    for _ in range(int(120 / 0.05)):
        t.advance(0.05, 9.0, 1.225)
    assert t.speed == 0.0 and t.power() == 0.0 and degrees(t.pitch) == pytest.approx(90.0)


def test_thrust_leans_the_platform_away_from_the_wind():
    """In the wind from the north the thrust goes to the south and the tower with it."""
    cfg = {'dt': 0.05, 'ocean': {'seabed_depth': 200, 'wind': {'speed': 11, 'direction_from': 0}}, 'vehicles': [{'name': 'rig', 'model': 'oc4_semi', 'heading': 0}]}
    a = build_scenario(cfg)[1]['rig']
    assert a.sim.position[0] < -3.0 and abs(a.sim.position[1]) < 0.5
    top = a.sim.R @ np.array([0.0, 0.0, -90.0])
    assert -8.0 < top[0] < -2.0 and abs(top[1]) < 0.5


def test_blades_turn_with_the_clock_for_someone_who_looks_along_the_wind(turbine):
    turbine.angle = 0.0
    first = [m for m, _, _ in turbine.parts()[1][1:5]]
    turbine.angle = 0.3
    tip = turbine.parts()[1][4][0] - first[-1]
    along = -turbine.ahead                      # the way of the wind
    right = np.cross(along, [0.0, 0.0, -1.0])   # hand of someone who looks along it, in forward, starboard, down
    assert tip @ right > 1.0
    turbine.angle = 0.0


def test_drawn_blades_are_where_the_sensors_find_them(turbine):
    """The model files for Gazebo and the boxes for lidar and contact come from the same table."""
    class Sim:
        position, R, vehicle, mooring = np.zeros(3), np.eye(3), type('V', (), {'turbine': turbine}), None
    turbine.angle, turbine.pitch = 0.7, 0.2
    places = {name: (p, R) for name, p, R in rig.moving(Sim)}
    points = rig.blade(turbine).reshape(-1, 3)
    boxes = turbine.parts()[1][1:]
    for k in range(3):
        p, R = places[f'blade_{k + 1}']
        assert np.linalg.det(R) == pytest.approx(1.0) and np.allclose(R.T @ R, np.eye(3))
        q = points @ R.T + p
        away = np.min([np.max(np.abs((q - m) @ A) - half, axis=1) for m, half, A in boxes[4 * k:4 * k + 4]], axis=0)
        assert np.percentile(away, 95) < 1.3 and away.max() < 2.6  # the boxes have one width and one twist for a quarter of the blade
    assert np.linalg.norm(points, axis=1).max() == pytest.approx(63.0, abs=0.1)
    turbine.angle = turbine.pitch = 0.0
