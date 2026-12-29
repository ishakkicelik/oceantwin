"""Current that the wind makes, and the wind behind buildings."""
from types import SimpleNamespace

import numpy as np
import pytest

from oceantwin_core.ocean import Current, Ocean, Wind, wave_number
from oceantwin_core.scenario import build_scenario
from oceantwin_core.shelter import Blocks, buildings
from oceantwin_core.vehicles import load_vehicle
from oceantwin_core.world import World


def test_current_of_the_wind_follows_dnv():
    sea = Ocean.from_config({'wind': {'speed': 15.0, 'direction_from': 270.0}, 'current': {'wind_driven': 0.03}})
    assert np.allclose(sea.current.velocity(0.0), [0.0, 0.45, 0.0], atol=1e-12)
    assert np.allclose(sea.current.velocity(25.0), [0.0, 0.225, 0.0], atol=1e-12)
    assert np.allclose(sea.current.velocity(60.0), 0.0, atol=1e-12)
    slope = (sea.current.velocity(10.01) - sea.current.velocity(9.99)) / 0.02
    assert np.allclose(sea.current.shear(10.0), slope, atol=1e-9)
    # In shallow water it ends at the seabed, and it adds to a tidal current.
    sea = Ocean.from_config({'seabed_depth': 12.0, 'wind': {'speed': 10.0, 'direction_from': 180.0},
                             'current': {'speed': 0.5, 'direction_to': 90.0, 'wind_driven': True}})
    assert np.allclose(sea.current.velocity(6.0), [0.1, 0.5, 0.0], atol=1e-12)
    assert np.allclose(sea.current.velocity(12.0), [0.0, 0.5, 0.0], atol=1e-12)
    with pytest.raises(ValueError):
        Ocean.from_config({'wind': {'speed': 10.0}, 'current': {'wind_driven': 2.0}})


@pytest.mark.parametrize('depth', [8.0, 30.0])
def test_waves_on_a_current_with_shear(depth):
    """A current that falls linearly to the seabed has an exact wave solution: s^2 + s S tanh(kh) = g k tanh(kh)."""
    k = np.array([0.05, 0.2, 0.6, 2.0])
    current = Current(depth=depth)
    current.driven_by(Wind(10.0, 180.0), 0.03)
    assert current.reach == depth
    U, shear, t = 0.3, 0.3 / depth, np.tanh(k * depth)
    exact = k * U + 0.5 * (-shear * t + np.sqrt((shear * t) ** 2 + 4.0 * 9.81 * k * t))
    still = np.sqrt(9.81 * k * t)
    ours = still + k * current.under_waves(k)[:, 0]
    assert np.allclose(ours, exact, rtol=2e-4)
    assert np.abs(still + k * U - exact).max() > 5.0 * np.abs(ours - exact).max()  # better than the surface value


def test_long_and_short_waves_feel_other_depths():
    current = Current(depth=None)
    current.driven_by(Wind(10.0, 180.0), 0.02)
    felt = current.under_waves(wave_number(2.0 * np.pi / np.array([1.0, 6.0, 14.0])))[:, 0]
    assert felt[0] > 0.198 and felt[0] > felt[1] > felt[2] > 0.1
    # The weights of a table of depths: the same linear fall written as a table
    table = Current(0.2, 0.0, profile=[[0.0, 1.0], [50.0, 0.0]], depth=200.0)
    other = Current(depth=200.0)
    other.driven_by(Wind(10.0, 180.0), 0.02)
    k = np.array([0.03, 0.1, 0.5, 3.0])
    assert np.allclose(table.under_waves(k), other.under_waves(k), atol=2e-4)


# ---------------------------------------------------------------- behind buildings

TUNNEL = SimpleNamespace(toward=np.array([1.0, 0.0]), factor=lambda z: (z / 0.2) ** 0.16, roughness=0.001)
# Wind tunnel of Snyder and Lawson (1994), read from the figures of Bagal et al. (2004) and Pardyjak et al. (2004), at 0.1 of the
# height of the building. Distance behind it, its width, then: place across the wind and the wind over the undisturbed wind.
# All lengths in heights of the building.
MEASURED = [
    (0.5, 1, [(0, -.39), (.25, -.21), (.37, .10), (.5, .46), (.75, .82), (1, .94), (1.5, .93)]),
    (1.0, 1, [(0, -.20), (.25, .01), (.37, .24), (.5, .45), (.75, .71), (1, .79), (1.5, .86), (2, .94)]),
    (1.5, 1, [(0, .10), (.25, .23), (.37, .35), (.5, .49), (.75, .70), (1, .77), (1.5, .88), (2, .96)]),
    (4.0, 1, [(0, .64), (.5, .70), (1, .77), (1.5, .83), (2, .88)]),
    (6.0, 1, [(0, .77), (.5, .79), (1, .87), (1.5, .85), (2, .87)]),
    (8.0, 1, [(0, .84), (.5, .85), (1, .86), (1.5, .88), (2, .90)]),
    (1.5, 2, [(0, -.29), (.25, -.25), (.5, -.08), (.75, .11), (1, .36), (1.25, .55), (1.5, .69), (2, .82), (2.5, .92)])]


def test_wind_behind_a_building_against_the_wind_tunnel(compare):
    errors = []
    for x, width, rows in MEASURED:
        y, m = np.array(rows).T
        block = Blocks([[0.0, 0.0, 0.0, 0.2, 0.2 * width, 0.2]], TUNNEL)
        errors.append(block.part(np.full(y.size, (0.5 + x) * 0.2), 0.2 * y, 0.02) - m)
        assert np.sqrt(np.mean(errors[-1] ** 2)) < 0.21, (x, width)
    errors = np.concatenate(errors)
    compare('Wind behind a building, rms', 'wind tunnel, Snyder and Lawson (1994)', np.sqrt(np.mean(errors ** 2)), 0.12, 'of the free wind')
    assert abs(errors.mean()) < 0.03
    # A building does nothing in front of it and far beside it, and little far behind it.
    block = Blocks([[0.0, 0.0, 0.0, 0.2, 0.2, 0.2]], TUNNEL)
    assert np.allclose(block.part(np.array([-0.2, 0.0, 0.4]), np.array([0.0, 0.5, 2.0]), 0.02), 1.0, atol=1e-3)
    assert 0.97 < block.part(np.array([8.0]), np.array([0.0]), 0.02)[0] < 1.0


def test_length_of_the_calm_zone():
    """The wind turns at the length of Fackrell, from every side of a turned building the same."""
    wind = Wind(10.0, 180.0)
    b = Blocks([[0.0, 0.0, 0.0, 12.0, 30.0, 10.0]], wind)
    length = 1.8 * 30.0 / (1.2 ** 0.3 * (1.0 + 0.24 * 3.0))
    x = 6.0 + length * np.array([0.98, 1.02])
    before, after = b.part(x, np.zeros(2), 0.05)
    assert before < -1e-5 and after >= 0.0
    for turn in (0.3, 1.0, 2.0):  # the same building and wind, both turned
        w = Wind(10.0, 180.0 + np.degrees(turn))
        c = Blocks([[0.0, 0.0, turn, 12.0, 30.0, 10.0]], w)
        p, q = np.array([9.0, 25.0, 60.0]), np.array([3.0, -8.0, 18.0])
        assert np.allclose(c.part(p * np.cos(turn) - q * np.sin(turn), p * np.sin(turn) + q * np.cos(turn), 1.0), b.part(p, q, 1.0), atol=1e-6)


def test_buildings_of_a_port():
    world = World.from_config({'structures': [{'type': 'port', 'from': [0, 0], 'to': [300, 0]}, {'type': 'warehouse', 'at': [400, 60], 'base': 0.0}]}, 12.0)
    rows = np.array(buildings(world))
    assert 20 < len(rows) < 80 and rows[:, 5].min() > 2.0
    hall = rows[np.argmin(np.hypot(rows[:, 0] - 400.0, rows[:, 1] - 60.0))]
    assert np.allclose(hall[3:], [60.0, 28.0, 10.0], atol=1.0)
    # The quay itself is ground, and the crane is too thin.
    assert (rows[:, 3] < 200.0).all()


def test_a_boat_behind_a_hall_and_a_ship_beside_it():
    cfg = {'dt': 0.02, 'duration': 4.0, 'ocean': {'seabed_depth': 15.0, 'wind': {'speed': 12.0, 'direction_from': 90.0}},
           'world': {'structures': [{'type': 'warehouse', 'at': [0.0, 40.0], 'base': 0.0}]},
           'vehicles': [{'name': 'lee', 'model': 'otter', 'start': [0.0, 10.0, 0.0]}, {'name': 'free', 'model': 'otter', 'start': [150.0, 10.0, 0.0]}]}
    _, agents, _ = build_scenario(cfg)
    force = {}
    for n, a in agents.items():
        s = a.sim
        force[n] = s.vehicle.wind_force(np.zeros(6), np.eye(3), s.ocean, s.position)
    assert abs(force['lee'][1]) < 0.25 * abs(force['free'][1])
    # The wind at a place is the one that a sensor measures there, too.
    assert np.hypot(*agents['lee'].sim.ocean.wind.at(0.0, 10.0, 1.0)) < 0.5 * np.hypot(*agents['free'].sim.ocean.wind.at(150.0, 10.0, 1.0))
    # A long ship with only its bow in the lee is turned.
    ship = load_vehicle('supply_vessel')
    ocean = agents['free'].sim.ocean
    inside = ship.wind_force(np.zeros(6), np.eye(3), ocean, np.array([-35.0, 10.0, 0.0]))
    outside = ship.wind_force(np.zeros(6), np.eye(3), ocean, np.array([-300.0, 10.0, 0.0]))
    assert abs(inside[1]) < 0.9 * abs(outside[1]) and abs(inside[5] - outside[5]) > 0.05 * abs(outside[1]) * ship.size[0]


def test_a_boat_in_the_lee_of_a_ship():
    cfg = {'dt': 0.02, 'ocean': {'wind': {'speed': 12.0, 'direction_from': 90.0}},
           'vehicles': [{'name': 'boat', 'model': 'otter', 'start': [0.0, 0.0, 0.0]},
                        {'name': 'ship', 'model': 'container_ship', 'start': [0.0, 40.0, 0.0]}]}
    _, agents, _ = build_scenario(cfg)
    for _ in range(3):
        for a in agents.values():
            a.step(agents)
    wind = agents['boat'].sim.ocean.wind
    assert abs(wind.at(0.0, 0.0, 0.3)[1]) < 0.4 * abs(wind.at(200.0, 0.0, 0.3)[1])
    assert not agents['ship'].sim.ocean.wind.shelter  # the small boat gives no lee
