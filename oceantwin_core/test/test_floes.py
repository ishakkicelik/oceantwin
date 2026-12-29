"""Pieces of broken ice, and the water below the ice."""
from math import pi, sqrt

import numpy as np
import pytest

from oceantwin_core.floes import Floes, HullInFloes, floe_resistance, tile
from oceantwin_core.ice import Ice
from oceantwin_core.ocean import Ocean
from oceantwin_core.scenario import build_scenario
from oceantwin_core.simulator import Simulator
from oceantwin_core.vehicles import load_vehicle
from oceantwin_core.water import Water, freezing_point, viscosity

FIELD = [[0, -60], [300, -60], [300, 60], [0, 60]]
BOX = np.array([[2.0, -1.0], [2.0, 1.0], [-2.0, 1.0], [-2.0, -1.0]])


def broken(thickness=0.5, area=FIELD, cell=1.0, rho=1025.0, **floes):
    return Ice([area], thickness, broken=True, cell=cell, rho=rho, floes=floes or None)


# ---------------------------------------------------------------- the resistance of a large ship
@pytest.mark.parametrize('name, length, beam, buttock, waterline, printed', [
    ('KCS', 230.0, 32.2, 58.0, 18.0, 7.64), ('JBC', 280.0, 45.0, 61.0, 50.0, 5.5), ('AIV', 186.4, 28.5, 90.0, 30.0, 11.0)])
def test_equation_4_gives_its_own_table(name, length, beam, buttock, waterline, printed, compare):
    """Table 4 of Huang et al. (2021) has the factor A of R = A rho h D U^2 C^1.5 Fr^-0.8 for three ships, rounded to 2 or 3 digits."""
    rho, h, d, u, c = 900.0, 1.0, 10.0, 4.0, 0.7
    factor = floe_resistance(h, d, c, u, length, beam, buttock, waterline, rho) / (rho * h * d * u * u * beam / length * c ** 1.5) \
        * (u / sqrt(9.81 * length)) ** 0.8
    compare('Factor of the resistance in floes', 'Huang et al. (2021), table 4', factor / printed - 1.0, 0.035, 'relative')


def test_equation_4_at_rest_and_in_open_water():
    assert floe_resistance(0.7, 3.0, 0.6, 0.0, 120.0, 24.0) == 0.0 == floe_resistance(0.0, 3.0, 0.6, 3.0, 120.0, 24.0)
    assert floe_resistance(0.7, 3.0, 0.6, -3.0, 120.0, 24.0) == floe_resistance(0.7, 3.0, 0.6, 3.0, 120.0, 24.0) > 0.0


# ---------------------------------------------------------------- the pieces
@pytest.mark.parametrize('size, cover', [(3.0, 0.6), (0.2, 0.7), (1.5, 0.4), (3.0, 0.8)])
def test_tile_has_the_size_and_the_cover(size, cover):
    p, r, _, shape, sides = tile(size, cover)
    assert pi * np.sum(r * r) / np.prod(sides) == pytest.approx(cover, rel=1e-9)
    assert 2.0 * sqrt(np.mean(r * r)) == pytest.approx(size) and set(shape) == set(range(6))
    d = p[None] - p[:, None]
    d -= sides * np.round(d / sides)
    gap = np.hypot(d[..., 0], d[..., 1]) - r - r[:, None] + 1e9 * np.eye(len(r))
    assert gap.min() > -0.03 * size  # no piece lies on another one, also not across the sides


def test_size_of_the_pieces_follows_the_thickness():
    thin, thick = broken(0.3).floes.size, broken(0.7).floes.size
    assert thick / thin == pytest.approx((0.7 / 0.3) ** 0.75) and 1.0 < thin < thick < 3.1  # Araon in 2017: about 1 to 3 m


def alone(ice, places, speeds, outline=BOX):
    """A hull with these pieces around it, and nothing else."""
    hull = HullInFloes(ice.floes, None, outline)
    keys = [(0, 0, k) for k in range(len(places))]
    n = len(keys)
    at = np.column_stack([places, np.zeros(n)])
    first = np.column_stack([at, speeds, np.zeros((n, 2))])

    def around(north, east, reach):
        now = np.array([ice.floes.state.get(k, f) for k, f in zip(keys, first)])
        return keys, now[:, :3].copy(), now[:, 3:].copy(), np.full(n, ice.level)
    ice.floes.around = around
    return hull


@pytest.mark.parametrize('e', [0.2, 0.5, 0.9])
def test_a_single_hit_keeps_the_momentum(e, monkeypatch):
    """A hull of 2 t meets one piece head on. After the hit the speeds are those of two bodies with the restitution e."""
    monkeypatch.setattr('oceantwin_core.floes.FORM', 0.0)
    monkeypatch.setattr('oceantwin_core.floes.SKIN', 0.0)
    ice = broken(0.5, restitution=e, size=1.5)
    hull, m, inertia = alone(ice, [[54.0, 0.0]], [[0.0, 0.0]]), 2000.0, 3000.0
    gain, nu, p, h, t = np.diag([1 / m, 1 / m, 1 / inertia]), np.array([1.5, 0.0, 0.0]), np.array([50.0, 0.0]), 0.005, 0.0
    for _ in range(480):
        nu = nu + h * gain @ hull.push(p, 0.0, nu, gain, np.zeros(3), t, h)
        p, t = p + h * nu[:2], t + h
    piece, v = float(hull.m[0]), float(hull.rate[0, 0])
    assert m * nu[0] + piece * v == pytest.approx(m * 1.5, rel=1e-9)
    assert (v - nu[0]) / 1.5 == pytest.approx(e, abs=0.03)
    assert piece == pytest.approx(900.0 * 0.5 * pi * hull.r[0] ** 2)


def test_water_stops_a_piece():
    """dv/dt = -k v^2, so v = v0 / (1 + k v0 t)."""
    ice = broken(0.5, size=1.5)
    hull = alone(ice, [[60.0, 0.0]], [[1.0, 0.0]])
    for k in range(250):
        hull.push([50.0, 0.0], 0.0, np.zeros(3), np.zeros((3, 3)), np.zeros(3), 0.02 * k, 0.02)
    assert float(hull.rate[0, 0]) == pytest.approx(1.0 / (1.0 + float(hull.slow[0]) * 5.0), rel=0.01)


def test_no_piece_gets_faster_than_the_boat():
    """With a restitution of 0.2 a heavy hull gives a piece at most 1.2 times its own speed. Squeezed pieces may slip away a little faster."""
    ice = broken(0.5, restitution=0.2, size=1.5)
    hull, u, p, fastest, force = HullInFloes(ice.floes, None, BOX), 2.0, np.array([20.0, 0.0]), 0.0, []
    for k in range(1500):
        force.append(hull.push(p, 0.0, (u, 0.0, 0.0), np.zeros((3, 3)), np.zeros(3), 0.02 * k, 0.02)[0])
        p = p + [0.02 * u, 0.0]
        fastest = max(fastest, float(np.hypot(*hull.rate[:, :2].T).max()))
    assert 1.0 < fastest < 2.0 * u and np.mean(force) < 0.0 and hull.contacts > 5.0
    home = {k: ice.origin + ice.floes.places[k[2]] + ice.floes.sides * k[:2] for k in ice.floes.state}
    far = [np.hypot(*(np.array(s[:2]) - home[k])) for k, s in ice.floes.state.items()]
    assert len(far) > 20 and max(far) < 40.0


def test_whole_ice_stops_the_pieces():
    ice = Ice([FIELD], 0.5, cell=0.25, channels=[{'points': [[0, 0], [100, 0]], 'width': 10}], floes={'size': 1.5})
    hull = alone(ice, [[50.0, 0.0]], [[0.0, 3.0]])
    for k in range(400):
        hull.push([42.0, 0.0], 0.0, np.zeros(3), np.zeros((3, 3)), np.zeros(3), 0.02 * k, 0.02)
    assert 5.0 - hull.r[0] - 0.3 < float(hull.at[0, 1]) < 5.0 - hull.r[0] + 0.3 and abs(hull.rate[0, 1]) < 0.01


# Resistance of a model of the container ship KCS in floes, scale 1:52.667, in N. Read from figure 19 of Huang et al. (2021)
TANK = [(0.6, 0.12, 4.2), (0.6, 0.18, 10.3), (0.7, 0.12, 6.8), (0.7, 0.18, 14.4)]


@pytest.mark.parametrize('cover, froude, measured', TANK)
def test_single_pieces_against_tank_tests(cover, froude, measured, compare):
    """The model is 4.4 m long, the pieces are about 0.2 m wide and 0.02 m thick. Only the outline of the waterline is taken from the ship."""
    length, beam = 4.367, 0.611
    ice = broken(0.02, [[0, -3], [40, -3], [40, 3], [0, 3]], cell=0.05, rho=1000.0, size=0.2, cover=cover)
    x = np.array([-0.5, -0.42, -0.30, 0.10, 0.22, 0.34, 0.44, 0.5]) * length
    y = np.array([0.30, 0.42, 0.5, 0.5, 0.46, 0.30, 0.09, 0.0]) * beam
    hull = HullInFloes(ice.floes, None, np.vstack([np.column_stack([x, y]), np.column_stack([x, -y])[::-1]]))
    u, h, p, t, force = froude * sqrt(9.81 * length), 0.02, np.array([-2.2, 0.0]), 0.0, []
    while p[0] < 12.0:
        f = hull.push(p, 0.0, (u, 0.0, 0.0), np.zeros((3, 3)), np.zeros(3), t, h)
        if p[0] > 4.0:
            force.append(-f[0])
        p, t = p + [u * h, 0.0], t + h
    compare('Resistance of a ship model in floes, Froude number 0.12 and 0.18', 'tank tests in Huang et al. (2021)',
            np.mean(force) / measured - 1.0, 0.35, 'relative')


def test_boats_in_a_field_of_pieces():
    """The light boat is slowed down more than the ship, and both are slower than in open water."""
    speed = {}
    for model, want in (('survey_boat', 2.0), ('container_ship', 7.0)):
        cfg = {'dt': 0.05, 'ocean': {'ice': {'areas': [[[-200, -200], [1500, -200], [1500, 200], [-200, 200]]], 'thickness': 0.5, 'broken': True}},
               'vehicles': [{'name': 'a', 'model': model, 'start': [0, 0, 0], 'initial_speed': want, 'mission': {'type': 'heading', 'heading': 0, 'speed': want}}]}
        _, agents, _ = build_scenario(cfg)
        for _ in range(1000):
            agents['a'].step()
        speed[model] = agents['a'].sim.position[0] / 50.0 / want
        assert np.isfinite(agents['a'].sim.nu).all()
    assert 0.1 < speed['survey_boat'] < 0.8 < speed['container_ship'] < 1.0


def test_entries_of_the_floes():
    for bad in ({'cover': 0.95}, {'cover': 0.0}, {'size': -1.0}, {'restitution': 1.5}, {'number': 3}):
        with pytest.raises(ValueError):
            broken(0.5, **bad)
    assert isinstance(broken().floes, Floes)


# ---------------------------------------------------------------- icy water
def test_freezing_point_and_viscosity(compare):
    """Check values: UNESCO Technical Papers in Marine Science 44 (1983), and tables of ITTC procedure 7.5-02-01-03 (2011)."""
    compare('Freezing point of sea water', 'UNESCO (1983), check value', freezing_point(40.0, 500.0) + 2.588567, 1e-6, 'deg C')
    salt = [(1.0, 1.843e-3), (2.0, 1.783e-3), (3.0, 1.726e-3)]
    fresh = [(10.0, 1.306e-3), (11.0, 1.269e-3), (12.0, 1.234e-3), (13.0, 1.200e-3)]
    error = [viscosity(35.0, t) / v - 1.0 for t, v in salt] + [viscosity(0.0, t) / v - 1.0 for t, v in fresh]
    compare('Viscosity of fresh water and sea water', 'ITTC procedure 7.5-02-01-03 (2011)', np.array(error), 1e-3, 'relative')


def test_water_under_ice_is_at_its_freezing_point():
    sea = Ocean.from_config({'ice': {'areas': [FIELD], 'thickness': 0.5}})
    assert sea.water.salinity(0.0) == 32.0 and sea.water.temperature(0.0) == pytest.approx(-1.751, abs=0.002)
    cold = sea.loading()
    assert cold['rho'] == pytest.approx(1025.7, abs=0.1) and cold['viscosity'] == pytest.approx(1.96e-6, rel=0.01)
    assert Ocean().loading() == {}  # nothing changes without ice
    assert Water('freezing', 0.0).temperature(0.0) == pytest.approx(0.0, abs=1e-9)
    warm = Ocean.from_config({'ice': {'areas': [FIELD], 'thickness': 0.5}, 'water': {'temperature': 2.0, 'salinity': 34.0}})
    assert warm.water.temperature(0.0) == 2.0
    with pytest.raises(ValueError):
        Water('cold')


def test_cold_water_slows_a_ship():
    """The friction of the hull grows with the viscosity: NIVALIS has more resistance in icy water than at 15 deg C."""
    cold, warm = (load_vehicle('nivalis', viscosity=float(viscosity(35.0, t)) / 1026.0) for t in (-1.8, 15.0))
    ratio = cold.curve[50] / warm.curve[50]
    assert 1.01 < ratio < 1.10


def test_a_vehicle_gets_heavier_in_lighter_water():
    """Loaded to hang in the lower layer, a vehicle has too little buoyancy in the light water above it."""
    sea = Ocean.from_config({'water': {'depth': [0, 10, 12, 40], 'temperature': [5, 5, 5, 5], 'salinity': [20, 20, 35, 35]}})

    def sinks(depth, start):
        v = load_vehicle('bluerov2', **sea.loading(start))
        sim = Simulator(v, sea, 0.02, position=[0, 0, depth])
        for _ in range(250):
            sim.step(np.zeros(v.command.size))
        return sim.position[2] - depth

    lower, upper = sinks(20.0, 20.0), sinks(5.0, 20.0)
    assert upper > lower + 0.2
