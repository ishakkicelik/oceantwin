"""Ice, ships with rudders, the drawing of a hull and the resistance of a ship."""
import warnings
from math import atan, cos, degrees, pi, radians, sin, sqrt, tan

import numpy as np
import pytest

from oceantwin_core.agent import Agent
from oceantwin_core.guidance import distance_to_path
from oceantwin_core.hullform import Hullform, entries, is_closed, read_stl, write_stl
from oceantwin_core.ice import HullInIce, Ice, channel, lindqvist
from oceantwin_core.ocean import Ocean
from oceantwin_core.resistance import holtrop
from oceantwin_core.scenario import build_scenario
from oceantwin_core.simulator import Simulator
from oceantwin_core.stability import HEEL
from oceantwin_core.vehicles import load_vehicle

FIELD = [[0, -400], [3000, -400], [3000, 400], [0, 400]]

# Fan, Yu and Jiang (2019), tables 2 and 3: speed, ice thickness, strength of the ice of the model in kPa, modulus in GPa, then the
# resistance in kN measured in the tank and the one that they calculated. The scale is 1:22.764
AHEAD = [(1.92, 1.59, 22.3, 9.76975, 1622, 1599.1), (1.45, 1.62, 20.3, 9.76687, 1445, 1429.0), (0.72, 1.65, 19.8, 9.7661, 1198, 1223.9),
         (3.77, 0.95, 27.3, 9.7759, 1270, 1250.6), (3.21, 0.95, 27.3, 9.7759, 1141, 1145.7), (2.51, 0.95, 27.3, 9.7759, 926, 1014.5)]
ASTERN = [(1.15, 1.71, 25.3, 9.7736, 1311, 1567.3), (0.86, 1.68, 23.0, 9.7707, 1217, 1370.2), (0.55, 1.75, 23.1, 9.77083, 1061, 1343.3),
          (3.58, 0.91, 29.75, 9.77848, 1107, 1155.7), (3.21, 0.89, 23.3, 9.77109, 1011, 967.3), (2.01, 0.91, 23.3, 9.77109, 819, 807.9)]


def of_fan(row, stem, entrance, **more):
    v, h, strength, modulus = row[:4]
    return sum(lindqvist(h, v, 118.0, 21.5, 7.5, stem, entrance, 22.764e3 * strength, 1e9 * modulus, 900.0, 0.1, 0.3, 1026.0, **more)) / 1e3


def test_level_ice_against_a_published_calculation(compare):
    """The 12 values that Fan et al. calculated. Their factor of the bending part is 37/64. They print the thickness with two digits."""
    for rows, stem, entrance in ((AHEAD, 22.0, 33.0), (ASTERN, 23.0, 59.0)):
        for row in rows:
            compare('resistance in level ice', 'Fan et al. (2019), 12 values', of_fan(row, stem, entrance, bending_factor=37 / 64) / row[5] - 1, 0.01)


def test_level_ice_against_the_towing_tank(compare):
    """The same ship in the ice tank, now with the usual factor 27/64."""
    error = np.array([of_fan(row, 22.0, 33.0) / row[4] - 1 for row in AHEAD])
    compare('resistance in level ice, bow first', 'ice tank, Fan et al. (2019), 6 runs', error, 0.09)
    assert abs(error.mean()) < 0.03
    assert max(abs(of_fan(row, 23.0, 59.0) / row[4] - 1) for row in ASTERN) < 0.3


def test_level_ice_is_too_strong_for_mt_uikku():
    """Zhou et al. (2013) measured a tanker with the friction of 0.04. Here the formula gives about a quarter too much."""
    runs = [(0.77, 724e3, 929e6, 0.2, 470), (0.76, 844e3, 984e6, 0.5, 560), (0.96, 920e3, 1685e6, 0.2, 670), (0.95, 912e3, 1701e6, 0.5, 720)]
    ratio = [sum(lindqvist(h, v, 150.0, 21.3, 9.5, 30.0, 21.0, s, e, 906.0, 0.04, 0.33, 989.0)) / 1e3 / r for h, s, e, v, r in runs]
    assert all(1.2 < x < 1.3 for x in ratio)


def test_channel_of_the_ice_class_rules():
    """The constants of the rules: passive and resting pressure and the slope of the broken ice, as printed by Karulina et al. (2019)."""
    assert tan(radians(45 + 23.5)) ** 2 == pytest.approx(6.44, abs=0.01)
    assert 1 - sin(radians(47)) == pytest.approx(0.269, abs=0.001)
    L, B, T, h, phi, alpha, par, area = 150.0, 21.3, 9.5, 1.0, radians(30), radians(21), 65.0, 700.0
    psi, d, weight = atan(tan(phi) / sin(alpha)), radians(22.6), 0.8 * 125 * 9.81
    bow = 0.5 * weight * h ** 2 * 6.44 * (B + 2 * h * (cos(d) - 1 / tan(psi))) * (0.15 * cos(phi) + sin(psi) * sin(alpha))
    want = bow + weight * h ** 2 * 0.269 * par * 0.15 + 125 * 9.81 * min((L * T / B ** 2) ** 3, 20.0) * h * area * 2.5 ** 2 / (9.81 * L)
    assert channel(h, 2.5, L, B, T, 30.0, 21.0, par, area) == pytest.approx(want, rel=2e-3)


def test_ship_keeps_the_speed_of_the_balance():
    """Straight ahead the elements of the hull give together the resistance of Lindqvist."""
    for h in (0.5, 1.0, 1.5):
        v = load_vehicle('nivalis')
        d = v.cfg['ice']
        sim = Simulator(v, Ocean.from_config({'ice': {'areas': [FIELD], 'thickness': h}}), 0.1, (-100, 0, 0), velocity=(5, 0, 0, 0, 0, 0))
        v.lag.state = np.full(2, 150.0)
        for _ in range(4000):
            sim.step([150, 150, 0])
        low, high = 0.0, 12.0
        for _ in range(50):
            u = 0.5 * (low + high)
            free = v.thrust(1.0, u) * v.pull - v.surge_resistance(u) - sum(lindqvist(h, u, 120.0, 23.8, 8.5, d['stem_angle'], d['entrance_angle']))
            low, high = (u, high) if free > 0 else (low, u)
        assert sim.nu[0] == pytest.approx(low, rel=0.015), h
        assert abs(sim.position[1]) < 0.1
        i = int((sim.position[0] - 100) / sim.ocean.ice.cell)
        assert 23.0 <= np.isfinite(sim.ocean.ice.time[i]).sum() * sim.ocean.ice.cell <= 26.0  # the channel is as wide as the ship


def test_thick_ice_stops_the_ship():
    v = load_vehicle('nivalis')
    sim = Simulator(v, Ocean.from_config({'ice': {'areas': [FIELD], 'thickness': 2.4}}), 0.1, (-70, 0, 0), velocity=(3, 0, 0, 0, 0, 0))
    for _ in range(3000):
        sim.step([150, 150, 0])
    assert 0.0 <= sim.nu[0] < 0.003 and sim.position[0] < 60
    here = sim.position[0]
    for _ in range(2000):  # it can go back
        sim.step([-150, -150, 0])
    assert sim.position[0] < here - 30


def turn(thickness, cell=1.0, dt=0.1):
    """Diameter of the circle with full rudder and full power, divided by the length."""
    ocean = Ocean.from_config({'ice': {'areas': [[[-400, -400], [1400, -400], [1400, 1500], [-400, 1500]]], 'thickness': thickness, 'cell': cell}})
    sim = Simulator(load_vehicle('nivalis'), ocean, dt, velocity=(3, 0, 0, 0, 0, 0))
    ocean.ice.start[ocean.ice._range(-70, 70, 0), ocean.ice._range(-13, 13, 1)] = -1.0
    sim.reset()
    sim.vehicle.lag.state = np.full(2, 150.0)
    way = []
    while sim.euler[2] >= 0.0 and sim.t < 1500:
        sim.step([150, 150, radians(35)])
        if sim.euler[2] > radians(70):
            way.append(sim.position[:2].copy())
        if sim.euler[2] > radians(150):
            break
    p = np.array(way)
    a, b, c = np.linalg.lstsq(np.column_stack([p, np.ones(len(p))]), -(p ** 2).sum(1), rcond=None)[0]
    return 2 * sqrt(a * a / 4 + b * b / 4 - c) / 120.0


def test_turning_circle_in_ice():
    """Riska (EOLSS E6-178-45, figure 9) shows full-scale turns of two icebreakers: 4 to 9 lengths in ice of 0.7 m, 11 to 12 in 0.95 m."""
    thin, thick = turn(0.7), turn(1.0)
    assert 4.0 < thin < 9.0 and thin < thick < 13.0
    assert turn(0.7, dt=0.05) == pytest.approx(thin, rel=0.08)


def test_a_channel_is_shared_and_boats_cannot_break_ice():
    cfg = {'dt': 0.05, 'ocean': {'ice': {'areas': [FIELD], 'thickness': 0.5}}, 'vehicles': [
        {'name': 'ship', 'model': 'nivalis', 'start': [-80, 0, 0], 'initial_speed': 6, 'mission': {'type': 'heading', 'heading': 0, 'speed': 7}},
        {'name': 'behind', 'model': 'survey_boat', 'start': [-200, 0, 0], 'initial_speed': 3, 'mission': {'type': 'heading', 'heading': 0, 'speed': 4}},
        {'name': 'beside', 'model': 'survey_boat', 'start': [-60, 80, 0], 'initial_speed': 3, 'mission': {'type': 'heading', 'heading': 0, 'speed': 4}}]}
    _, agents, _ = build_scenario(cfg)
    assert agents['ship'].sim.ocean.ice is agents['beside'].sim.ocean.ice
    for k in range(2400):
        for a in agents.values():
            a.step()
    beside, behind = agents['beside'].sim, agents['behind'].sim
    # The boat of 400 kg goes into the channel and has to push the pieces of 0.5 m, so it gets slow. It cannot leave the channel
    assert behind.position[0] > 15 and 0.2 < behind.nu[0] < 2.0 and abs(behind.position[1]) < 12
    assert behind.ice.single.contacts > 5.0 and beside.ice.single.contacts == 0.0
    assert abs(beside.nu[0]) < 0.05 and -8 < beside.position[0] < 1  # half of its length before the edge
    assert agents['ship'].sim.ice.broken > 5000


def test_underwater_vehicle_stays_below_the_ice():
    agent = Agent({'name': 'rov', 'model': 'bluerov2', 'start': [5, 0, 3], 'mission': {'type': 'go_to', 'point': [30, 0, 0.3]}},
                  {'ice': {'areas': [[[10, -50], [100, -50], [100, 50], [10, 50]]], 'thickness': 1.5}}, dt=0.02)
    top = 1.5 * 900 / 1025 + 0.5 * agent.sim.vehicle.size[2]
    for _ in range(4000):
        agent.step()
    assert agent.sim.position[0] > 24 and agent.sim.position[2] == pytest.approx(top, abs=0.02)


def test_waves_lose_height_in_the_ice():
    """exp(-k x) with k = 1.06e-3 f^2 + 2.3e-2 f^4, the fit of Meylan et al. (2014) in the manual of SWAN."""
    ocean = Ocean.from_config({'waves': {'hs': 1.0, 'tp': 5.0, 'direction_from': 180, 'spreading': 0, 'components': 1},
                               'ice': {'areas': [[[100, -5000], [2100, -5000], [2100, 5000], [100, 5000]]], 'thickness': 1.0, 'broken': True}})
    w = ocean.waves
    w.omega[:] = 2 * pi * 0.2
    k = 1.06e-3 * 0.04 + 2.3e-2 * 0.0016
    for north, way in ((0, 0), (99, 0), (600, 500), (2100.1, 2000), (4000, 2000)):
        assert w.at(north, 0.0, 0.0)[0][0] == pytest.approx(w.a[0] * np.exp(-k * way), rel=1e-6)
    a = [w.elevation(600.0, 0.0, t) for t in (0.0, 1.0)]
    assert a == pytest.approx([float(w.elevation(np.array([600.0]), np.array([0.0]), t)[0]) for t in (0.0, 1.0)])


def test_whole_ice_stops_short_waves_and_long_waves_break_it():
    field = [[100, -5000], [2100, -5000], [2100, 5000], [100, 5000]]
    ice = Ice([field], 0.7)
    D = 2e9 * 0.7 ** 3 / 12 / 0.91
    assert ice.stiff == pytest.approx((D / 1025 / 9.81) ** 0.25) == pytest.approx(8.9, abs=0.05)
    period = 2 * pi / sqrt(9.81 / ice.stiff)  # of waves with the length 2 pi l
    omega = 2 * pi / np.array([0.99 * period, 1.01 * period])
    short, long = ice.sheet.factor(400.0, 0.0, omega, np.ones(2), np.zeros(2))
    assert short < 1e-9 and long == pytest.approx(np.exp(-300 * ice.sheet.damping(omega[1])))
    # The stress of one long wave. Very long waves have the length of open water, and the sheet only follows them
    for T in (8.0, 20.0):
        w = 2 * pi / T
        k = max(np.roots([D, 0, 0, 0, 1025 * 9.81, -1025 * w * w]), key=lambda z: z.real if abs(z.imag) < 1e-12 else -1).real
        assert ice.bending(0.1, w) == pytest.approx(sqrt(2) * 2e9 * 0.7 * k * k * 0.1 / 2 / 0.91, rel=1e-6)
        assert k * 9.81 / w ** 2 == pytest.approx(1.0, abs=0.25 if T < 10 else 0.002)
    assert ice.bending(1.0, 2 * pi / 3) == 0.0
    sea = {'ice': {'areas': [field], 'thickness': 0.7}}
    with pytest.warns(UserWarning, match='would break the whole ice'):
        Ocean.from_config({'waves': {'hs': 1.2, 'tp': 6.0}, **sea})
    with warnings.catch_warnings():
        warnings.simplefilter('error')
        calm = Ocean.from_config({'waves': {'hs': 0.4, 'tp': 2.7, 'direction_from': 180}, **sea})
        Ocean.from_config({'waves': {'hs': 1.2, 'tp': 6.0}, 'ice': {**sea['ice'], 'broken': True}})
    height = [4 * np.std([calm.elevation(n, 0.0, t) for t in np.arange(0, 300, 0.4)]) for n in (0.0, 200.0)]
    assert height[0] == pytest.approx(0.4, abs=0.05) and height[1] < 1e-3


def test_way_through_two_pieces_of_ice():
    ice = Ice([[[0, 0], [100, 0], [100, 100], [0, 100]], [[200, 0], [260, 0], [260, 100], [200, 100]]], 0.5)
    c = np.array([1.0, -1.0, 0.0, sqrt(0.5)])
    s = np.array([0.0, 0.0, 1.0, sqrt(0.5)])
    np.testing.assert_allclose(ice.sheet.way(300.0, 50.0, c, s), [160, 0, 0, 10 * sqrt(2)], atol=1e-9)
    np.testing.assert_allclose(ice.sheet.way(50.0, 50.0, c, s), [50, 110, 50, 50 * sqrt(2)], atol=1e-9)
    np.testing.assert_allclose(ice.sheet.way(np.array([300.0, 50.0]), np.array([50.0, 50.0]), c, s)[0], [160, 0, 0, 10 * sqrt(2)], atol=1e-9)


def test_wrong_entries_are_refused():
    with pytest.raises(ValueError, match='thickness'):
        Ice.from_config({'areas': [FIELD]})
    with pytest.raises(ValueError, match='three or more corners'):
        Ice.from_config({'areas': FIELD, 'thickness': 1})
    with pytest.raises(ValueError, match="Did you mean 'thickness'"):
        Ice.from_config({'areas': [FIELD], 'thicknes': 1})
    with pytest.raises(ValueError, match='above zero'):
        Ice.from_config({'areas': [FIELD], 'thickness': -1})


def test_old_channel_costs_less_than_level_ice():
    ice = {'areas': [FIELD], 'thickness': 0.8, 'channels': [{'points': [[0, 0], [3000, 0]], 'width': 40, 'thickness': 1.0}]}
    ocean = Ocean.from_config({'ice': ice})
    assert ocean.ice.at(500.0, 0.0) == (0.0, 1.0) and ocean.ice.at(500.0, 30.0)[0] == pytest.approx(0.8)
    speed = []
    for old in (True, False):
        o = Ocean.from_config({'ice': ice if old else {k: v for k, v in ice.items() if k != 'channels'}})
        sim = Simulator(load_vehicle('nivalis'), o, 0.1, (200, 0, 0), velocity=(4, 0, 0, 0, 0, 0))
        for _ in range(2500):
            sim.step([150, 150, 0])
        speed.append(sim.nu[0])
    assert speed[0] > speed[1] + 0.5


# ---------------------------------------------------------------- the ship in open water

def test_resistance_of_the_example_of_holtrop(compare):
    """The example of Holtrop and Mennen (1982). The form factor is the newer one of 1984, so the sum is not exactly theirs."""
    r = holtrop(25 * 0.5144, 205.0, 32.0, 10.0, 37500.0, 0.98, 0.75, -0.7512, 16.0, None, None, 10.0, (20.0, 4.0), 1025.0, parts=True)
    assert r['wetted'] == pytest.approx(7381.45, abs=0.1)
    assert r['entrance'] == pytest.approx(12.08, abs=0.01)
    assert r['friction'] / 1e3 == pytest.approx(869.63, rel=1e-3)
    assert r['bulb'] / 1e3 == pytest.approx(0.049, abs=0.001)
    compare('resistance of a ship in calm water', 'example of Holtrop and Mennen (1982)', r['total'] / 1e3 / (1793.26 - 8.83) - 1, 0.015)


def test_turning_circle_meets_the_standard_of_the_imo(compare):
    """MSC.137(76): advance below 4.5 and tactical diameter below 5 lengths with 35 degrees of rudder."""
    v = load_vehicle('nivalis')
    sim = Simulator(v, None, 0.1, velocity=(9.69, 0, 0, 0, 0, 0))
    v.lag.state = np.full(2, 150.0)
    way = []
    while sim.t < 400 and (not way or way[-1][2] >= 0.0):
        sim.step([150, 150, radians(35)])
        way.append([*sim.position[:2], sim.euler[2]])
    way = np.array(way[:-1])
    advance, tactical = way[np.argmax(way[:, 2] > pi / 2), 0] / 120, way[-1, 1] / 120
    compare('advance of NIVALIS in lengths', 'IMO MSC.137(76), at most 4.5', advance, 4.5)
    compare('tactical diameter of NIVALIS in lengths', 'IMO MSC.137(76), at most 5', tactical, 5.0)
    assert advance > 2 and tactical > 1.5 and sim.euler[0] < radians(3)


def test_thrust_falls_with_the_speed():
    v = load_vehicle('nivalis')
    assert v.thrust(1.0, v.max_speed) * v.pull == pytest.approx(v.surge_resistance(v.max_speed), rel=1e-9)
    for u in (0.0, 3.0, 8.0):
        x = u / v.max_speed
        net = v.thrust(1.0, u) * v.pull - v.pull * x ** 2 * v.surge_resistance(v.max_speed) / v.pull
        assert net == pytest.approx(v.pull * (1 - x / 3 - 2 / 3 * x ** 2), rel=1e-9)  # the curve of Juva and Riska
        for share in (0.3, 1.0):
            assert v.share_for(v.thrust(share, u), u) == pytest.approx(share if v.thrust(share, u) > 0 else 0, abs=1e-6) or v.thrust(share, u) < 0
    assert v.pull / 1e3 == pytest.approx(0.98 * (16000 * 4.2) ** (2 / 3), rel=0.002)


def test_ship_follows_a_path_and_stays():
    agent = Agent({'name': 'n', 'model': 'nivalis', 'initial_speed': 6.0, 'mission': {'type': 'follow', 'points': [[1500, 0, 0], [1500, 1500, 0]]}},
                  {'current': {'speed': 0.5, 'direction_to': 90}}, dt=0.1)
    track = []
    while not agent.pilot.status.finished and agent.sim.t < 700:
        agent.step()
        track.append([*agent.sim.position[:2], 0.0])
    away = distance_to_path(agent.path, np.array(track), 2)
    assert agent.pilot.status.finished and np.sqrt(np.mean(away ** 2)) < 35 and np.abs(away).max() < 0.7 * 120
    for _ in range(3000):
        agent.step()
    assert np.hypot(*(agent.sim.position[:2] - [1500, 1500])) < 500 and abs(agent.sim.nu[0]) < 3


# ---------------------------------------------------------------- the drawing

def wigley(length=100.0, beam=10.0, draft=6.25, depth=9.0, n=60):
    """A closed hull with a parabolic waterline and parabolic sections, known exactly. Above the draft its sides are vertical."""
    x = np.linspace(-0.5, 0.5, n + 1) * length
    z = np.concatenate([np.linspace(0.0, draft, n // 2 + 1), [depth]])
    y = 0.5 * beam * (1 - (2 * x[:, None] / length) ** 2) * (1 - (1 - np.minimum(z / draft, 1.0))[None, :] ** 2)
    P = np.stack([np.broadcast_to(x[:, None], y.shape), y, np.broadcast_to(z, y.shape)], 2)
    q = np.stack([P[:-1, :-1], P[1:, :-1], P[1:, 1:], P[:-1, 1:]], 2).reshape(-1, 4, 3)
    side = np.concatenate([q[:, [0, 2, 1]], q[:, [0, 3, 2]]])
    other = side[:, ::-1] * [1, -1, 1]
    top = P[:, -1]
    deck = np.concatenate([np.stack([top[:-1], top[:-1] * [1, -1, 1], top[1:]], 1), np.stack([top[1:], top[:-1] * [1, -1, 1], top[1:] * [1, -1, 1]], 1)])
    return np.concatenate([side, other, deck])


def test_drawing_of_a_known_hull(tmp_path, compare):
    write_stl(tmp_path / 'hull.stl', wigley())
    t = read_stl(tmp_path / 'hull.stl')
    assert is_closed(t) and not is_closed(t[:-60])
    h = Hullform(t, 6.25)
    L, B, T = 100.0, 10.0, 6.25
    exact = {'volume': 4 / 9 * L * B * T, 'waterplane': 2 / 3 * L * B, 'midship': 2 / 3, 'bm': 4 / 105 * L * B ** 3 / (4 / 9 * L * B * T),
             'bm_long': L ** 3 * B / 30 / (4 / 9 * L * B * T)}
    for name, value in exact.items():
        compare(f'{name} of a hull from its drawing', 'exact values of a Wigley hull', getattr(h, name) / value - 1, 0.003)
    assert h.buoyancy[2] == pytest.approx(5 / 8 * T, rel=0.002)
    assert degrees(np.arctan2(4 * B / L, 2 * sqrt(0.5))) > 0  # the outline of the waterline
    o = h.outline(11)
    np.testing.assert_allclose(o[:, 1], 5 * (1 - (o[:, 0] / 50) ** 2), atol=0.02)
    assert o[5, 2] == pytest.approx(degrees(np.arctan2(1.0, 0.03 * B / T)), abs=1.5)


def test_righting_arm_from_a_drawing():
    """A box. Its righting arm is known from geometry."""
    L, B, D, T = 60.0, 12.0, 8.0, 4.0
    c = np.array([[x, y, z] for x in (-L / 2, L / 2) for y in (-B / 2, B / 2) for z in (0, D)])
    f = [(0, 1, 3), (0, 3, 2), (4, 6, 7), (4, 7, 5), (0, 4, 5), (0, 5, 1), (2, 3, 7), (2, 7, 6), (0, 2, 6), (0, 6, 4), (1, 5, 7), (1, 7, 3)]
    h = Hullform(c[np.array(f)], T)
    a = np.array([0.0, 10.0, 25.0, 30.0])
    s = np.radians(a)
    np.testing.assert_allclose(h.arms(a), B ** 2 / (24 * T) * np.sin(s) * np.tan(s) ** 2, atol=1e-6)
    assert h.bm == pytest.approx(B ** 2 / (12 * T)) and h.volume == pytest.approx(L * B * T)
    assert entries(h)['righting_form'][-1] == pytest.approx(0.0, abs=1e-9)


def test_righting_arm_of_nivalis():
    """The arm comes from the drawing: 1.86 m at 35 degrees, zero at 85 degrees, and the slope at the start is the metacentric height."""
    v = load_vehicle('nivalis')
    assert v.gm == pytest.approx(3.603, abs=0.01)
    assert v.righting.largest == pytest.approx(1.86, abs=0.02)
    assert degrees(v.righting.vanishing) == pytest.approx(85.4, abs=0.6)
    assert v.righting(0.01) / 0.01 == pytest.approx(v.gm, rel=0.01)
    assert HEEL.size == 73
    with pytest.raises(ValueError, match='37 numbers'):
        load_vehicle('nivalis', righting_form=[0, 1])


def test_forces_of_the_ice_never_drive_a_ship():
    """In any motion the ice takes energy."""
    rng = np.random.default_rng(1)
    ocean = Ocean.from_config({'ice': {'areas': [[[-500, -500], [500, -500], [500, 500], [-500, 500]]], 'thickness': 0.8}})
    v = load_vehicle('nivalis')
    for _ in range(40):
        nu = np.array([*rng.uniform(-3, 3, 2), 0, 0, 0, rng.uniform(-0.02, 0.02)])
        sim = Simulator(v, ocean, 0.1, attitude=(0, 0, rng.uniform(-3, 3)), velocity=nu)
        hull = HullInIce(ocean.ice, v)
        hull.marked = None
        hull.under = 0.5
        assert hull.push(sim) @ nu <= 0.0
