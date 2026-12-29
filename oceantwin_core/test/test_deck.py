"""Water on deck: the flow over the edge, the motion of the water and its force on the ship."""
import numpy as np
import pytest

from oceantwin_core.deck import DISCHARGE, Well, through
from oceantwin_core.ocean import Ocean
from oceantwin_core.simulator import Simulator
from oceantwin_core.vehicles import load_vehicle
from oceantwin_core.scenario import run_scenario

G = 9.81
CLOSED = {'bulwark': 100.0, 'stern': 100.0, 'bow': 100.0}


def flat(length=20.0, half=5.0, height=2.0, **more):
    return Well({'stations': [[-0.5 * length, half, height], [0.5 * length, half, height]], **{**CLOSED, **more}})


def free(well, x=0.0, y=0.0, down=G):
    one = np.ones(well.shape)
    return x * one, y * one, down * one


def nothing(well):
    return np.full(len(well.edge), -5.0), np.zeros((len(well.edge), 2))


def test_flow_through_an_opening():
    """The closed form against the integral of the law of Bernoulli over the height."""
    z = (np.arange(200000) + 0.5) * 5.0 / 200000
    for a, b, v, top, below in ((1.0, 0.0, 0.0, np.inf, 0.0), (1.2, 0.4, 0.0, np.inf, 0.3), (0.3, 0.9, 2.0, 0.25, 0.0), (2.0, 0.1, 3.0, 0.5, 0.0), (1.5, 1.2, 1.0, 1.3, 0.2)):
        u = np.sqrt(np.maximum(2 * G * (np.maximum(a - z, 0) - np.maximum(b - z, 0)) * (1 if a > b else -1), 0) + (v * v if a > b else 0))
        inside = (z > below) & (z < top) & (z < max(a, b))
        assert through(a, b, (v, 0.0), top, G, below) == pytest.approx((1 if a > b else -1) * DISCHARGE * np.sum(u[inside]) * 5.0 / 200000, rel=1e-3)
    # A free edge: close to the critical flow of hydraulics, (2/3)^1.5 g^0.5 h^1.5
    assert -through(-1.0, 0.5, (0.0, 0.0), np.inf, G) == pytest.approx((2 / 3) ** 1.5 * np.sqrt(G) * 0.5 ** 1.5, rel=0.05)


def test_dam_break(compare):
    """A dam breaks on a long deck: the solution of Ritter (dry) for the depth."""
    w = flat(200.0, 5.0, cells=[400, 2])
    w.h[:200] = 1.0
    for _ in range(100):
        w.step(0.1, *nothing(w), free(w))
    t, c = 10.0, np.sqrt(G)
    x = w.x[:, 0]
    exact = np.where(x < -c * t, 1.0, np.where(x > 2 * c * t, 0.0, (2 * c - x / t) ** 2 / (9 * G)))
    assert np.sum(w.h * w.area) == pytest.approx(1000.0, rel=1e-9)
    compare('Break of a dam of 1 m, mean depth', 'solution of Ritter', np.mean(np.abs(w.h[:, 0] - exact)), 0.012, 'm')


def test_water_at_rest():
    """On a deck with sheer, narrow at the bow and heeled over, still water stays still and pushes with its weight."""
    w = Well({'stations': [[-10, 4, 2.0], [0, 4, 2.0], [10, 1, 2.6]], 'house': [-6, -2, 1.5], **CLOSED})
    pull = 0.4, -0.3
    level = 0.5 + (pull[0] * w.x + pull[1] * w.y) / G - (w.z - 2.0)
    w.h = np.maximum(level, 0.0) * w.open
    before = w.h.copy()
    for _ in range(50):
        side = w.step(0.05, *nothing(w), free(w, *pull))
    assert np.max(np.abs(w.h - before)) < 1e-3 and np.max(np.abs(w.q)) < 0.01
    assert side[0].sum() == pytest.approx(pull[0] * w.volume, rel=0.02)
    assert side[1].sum() == pytest.approx(pull[1] * w.volume, rel=0.02)


def test_period_of_the_sloshing():
    """The water swings with the period 2 B / sqrt(g h), and all forces on the deck follow from its momentum."""
    w = flat(4.0, 5.0, cells=[4, 60])
    w.h = 1.0 + 0.02 * np.sin(np.pi * w.y / 10.0)
    volume, record, momentum, given = w.volume, [], [], 0.0
    for _ in range(400):
        side = w.step(0.05, *nothing(w), free(w))
        given += side[1].sum() * 0.05
        record.append(np.sum(w.h * w.y * w.area))
        momentum.append(np.sum(w.q[1] * w.area) + given)
    assert w.volume == pytest.approx(volume, rel=1e-12)
    assert np.ptp(momentum) < 1e-9
    r = np.array(record)
    cross = np.flatnonzero((r[1:] < 0) != (r[:-1] < 0))
    assert 2 * np.mean(np.diff(cross)) * 0.05 == pytest.approx(2 * 10.0 / np.sqrt(G), rel=0.03)


def test_filling_and_emptying():
    """A deck below the sea fills to the level of the sea. Above the sea it empties through the ports as Torricelli says."""
    w = flat(10.0, 3.0, bulwark=0.5, cells=[10, 6])
    level = np.full(len(w.edge), 0.9)
    for _ in range(300):
        w.step(0.2, level, np.zeros((len(level), 2)), free(w))
    assert np.allclose(w.h, 0.9, atol=0.01)
    w = flat(10.0, 3.0, bulwark=3.0, ports=0.02, port_height=0.05, cells=[10, 6])
    w.h[:] = 1.0
    t = 0.0
    while w.h.mean() > 0.5:
        w.step(0.5, *nothing(w), free(w))
        t += 0.5
    # dh/dt = - Cd A sqrt(2 g h) / S with the head over the middle of the ports
    area = 2 * 0.02
    exact = 2 * 60.0 / (DISCHARGE * area * np.sqrt(2 * G)) * (np.sqrt(1.0 - 0.025) - np.sqrt(0.5 - 0.025))
    assert t == pytest.approx(exact, rel=0.03)


def test_weight_and_free_surface():
    """A ship with water that cannot leave: sinkage, trim, and the larger heel because the water runs to the lower side."""
    v = load_vehicle('supply_vessel')
    v.cfg['deck'] = [{'stations': [[-41.5, 4.0, 3.0], [8.3, 4.0, 3.0]], 'cells': [24, 12], **CLOSED}]
    s = Simulator(v, Ocean(), 0.1)
    w = s.deck.wells[0]
    w.h[:] = 0.6
    v.impact = np.array([0.0, 0.0, 0.0, 4e6, 0.0, 0.0])
    volume = w.volume
    for _ in range(2500):
        s.step()
    assert w.volume == pytest.approx(volume, rel=1e-9)
    weight, long, wide = 1025.0 * 9.81 * volume, 49.8, 8.0
    G = v.G[2:5, 2:5].copy()
    G[1, 1] -= 1025.0 * 9.81 * long * wide ** 3 / 12.0 + weight * 3.3
    G[2, 2] -= 1025.0 * 9.81 * wide * long ** 3 / 12.0 + weight * 3.3
    eta = np.linalg.solve(G, [weight, 4e6, 16.6 * weight])
    assert s.position[2] == pytest.approx(eta[0], rel=0.02)
    assert s.euler[1] == pytest.approx(eta[2], rel=0.05) and s.euler[1] > 0.005
    assert s.euler[0] == pytest.approx(eta[1], rel=0.05) and eta[1] > 1.1 * 4e6 / v.G[3, 3]
    # The weight itself points down and does not push the ship along.
    force = s.R @ s.deck.force[:3]
    assert np.hypot(*force[:2]) < 2e-3 * weight and force[2] == pytest.approx(weight, rel=0.01)
    assert np.hypot(*s.velocity_ned[:2]) < 0.01


def test_ships_in_high_waves():
    """Water comes on deck in high waves only."""
    most = {}
    for hs in (1.0, 6.0):
        o = Ocean.from_config({'waves': {'hs': hs, 'tp': 10.0, 'direction_from': 90.0}}, 2)
        s = Simulator(load_vehicle('supply_vessel'), o, 0.1)
        record = []
        for _ in range(900):
            s.step()
            record.append(s.deck.mass)
        most[hs] = np.max(record)
        assert np.max(np.abs(np.degrees(s.euler[:2]))) < 40.0
    assert most[1.0] == 0.0 and 1e3 < most[6.0] < 1e6


def test_water_on_deck_is_in_the_records(tmp_path):
    """The mass is in the log, in the metrics and in the CSV file. A dry vehicle without a deck has no entry."""
    cfg = {'name': 'deck', 'duration': 60, 'seed': 2, 'ocean': {'waves': {'hs': 7.0, 'tp': 10.0, 'direction_from': 90}},
           'vehicles': [{'name': 'ship', 'model': 'supply_vessel', 'start': [0, 0, 0], 'heading': 0, 'mission': {'type': 'hold'}},
                        {'name': 'boat', 'model': 'otter', 'start': [400, 0, 0], 'mission': {'type': 'hold'}}]}
    r = run_scenario(cfg)
    r.save(tmp_path)
    mass = r.vehicles['ship']['deck'][:, 0]
    assert r.metrics['ship']['water_on_deck_max_kg'] == pytest.approx(mass.max()) and mass.max() > 100.0
    assert 'water_on_deck_max_kg' not in r.metrics['boat'] and r.vehicles['boat'].get('deck') is None
    with open(tmp_path / 'ship.csv', encoding='utf-8') as f:
        head = f.readline().strip().split(',')
    table = np.loadtxt(tmp_path / 'ship.csv', delimiter=',', skiprows=1)
    np.testing.assert_allclose(table[:, head.index('water_on_deck_kg')], mass, rtol=1e-4)


def test_boat_that_capsizes_is_reported():
    """A breaking wave of a 3 m sea throws the survey boat of 4.2 m on its side. The run goes on and says so."""
    r = run_scenario({'name': 'storm', 'duration': 23, 'seed': 1, 'vehicles': [{'name': 'boat', 'model': 'survey_boat', 'mission': {'type': 'hold'}}],
                      'ocean': {'seabed_depth': 60, 'waves': {'hs': 3.0, 'tp': 7.2, 'direction_from': 320, 'spreading': 8},
                                'wind': {'speed': 17.0, 'direction_from': 320, 'gust': 'natural'}, 'surface_effects': True}})
    d, t = r.vehicles['boat'], r.metrics['boat']['capsized_at_s']
    assert 15.0 < t < 21.0
    assert np.all(np.isfinite(d['position'])) and np.all(np.isfinite(d['nu']))
    assert np.abs(d['euler'][-1, 0]) > np.radians(150.0) and np.hypot(*d['nu'][-1, :2]) < 2.0
    assert d['deck'][-1, 0] == 0.0


def test_boat_that_carries_more_water_than_it_weighs(compare):
    """A boat that starts 1.5 m under water. Its deck takes several tons at once, and the run must not depend on the time step."""
    z = []
    for dt in (0.02, 0.01, 0.0025):
        v = load_vehicle('survey_boat', windage=None)
        s = Simulator(v, Ocean(), dt=dt, position=(0.0, 0.0, 1.5))
        track, most = [], 0.0
        for k in range(round(4.0 / dt)):
            s.step()
            most = max(most, s.deck.mass)
            if (k + 1) % round(0.1 / dt) == 0:
                track.append(s.position[2])
        assert most > 1.5 * v.mass and s.capsized is None
        z.append(np.array(track))
    compare('Heave of a flooded boat', 'the same run with a quarter of the time step', z[1] - z[2], 0.05, 'm')
    assert np.abs(z[0] - z[2]).max() < 0.1
