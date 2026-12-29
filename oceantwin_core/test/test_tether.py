"""The cable of an ROV, see tether.py."""
from math import cosh, sinh

import numpy as np
import pytest

from oceantwin_core.scenario import build_scenario, run_scenario
from oceantwin_core.tether import Tether

STILL = np.zeros(3)


def solve(f, a, b):
    for _ in range(100):
        m = 0.5 * (a + b)
        a, b = (m, b) if (f(m) > 0.0) == (f(a) > 0.0) else (a, m)
    return 0.5 * (a + b)


def test_heavy_cable_like_the_catenary(compare):
    """60 m between two points with a distance of 40 m."""
    t = Tether({'to': [0, 0, 5], 'length': 60.0, 'mass': 1.0, 'diameter': 0.01, 'parts': 30})
    a, b = np.array([0.0, 0.0, 5.0]), np.array([40.0, 0.0, 5.0])
    t.lay(a, b)
    for _ in range(3000):
        ends = t.step(0.02, a, STILL, b, STILL)
    c, w = solve(lambda c: 2.0 * c * sinh(20.0 / c) - 60.0, 5.0, 100.0), (t.heavy - t.light) / t.l0
    compare('Cable between two points: sag of 20 m', 'catenary', t.positions[:, 2].max() - 5.0 - c * (cosh(20.0 / c) - 1.0), 0.03, 'm')
    compare('Cable between two points: force at its end', 'catenary', (ends[0] - [w * c, 0.0, 30.0 * w]) / (30.0 * w), 0.005, 'relative')


def test_towed_cable_like_the_critical_angle(compare):
    """A heavy cable with a free end in a stream is straight. Its weight across the cable is as large as its drag."""
    t = Tether({'to': [0, 0, 5], 'length': 40.0, 'mass': 0.2, 'diameter': 0.01, 'friction': 0.0})
    a, speed, m = np.array([0.0, 0.0, 5.0]), 1.5, 0.5 * (t.mass + t.added)
    t.lay(a, a + [-39.9, 0.0, 1.0])
    b, vb = t.positions[-1].copy(), np.zeros(3)
    for _ in range(4000):
        force = t.step(0.02, a, STILL, b, vb, (0.0, 1.0 / m), lambda z: np.tile([-speed, 0.0, 0.0], (len(z), 1)))[1]
        vb = vb + 0.02 * force / m
        b = b + 0.02 * vb
    w, q = (t.heavy - t.light) / t.l0, t.across * speed ** 2
    want = np.degrees(np.arcsin(solve(lambda s: w * np.sqrt(1.0 - s * s) - q * s * s, 0.0, 1.0)))
    d = t.positions[-1] - t.positions[0]
    compare('Towed cable: angle to the stream', 'balance of weight and drag', np.degrees(np.arctan2(d[2], -d[0])) - want, 0.05, 'deg')


def scene(tether, duration=30, current=None, **rov):
    v = [{'name': 'boat', 'model': 'survey_boat', 'start': [0, 0, 0], 'actuator_faults': [{'actuator': k, 'loss': 1.0} for k in (0, 1)]},  # adrift
         {'name': 'rov', 'model': 'bluerov2_heavy', 'start': [12, 0, 8], 'tether': tether, **rov}]
    return {'name': 'cable', 'seed': 1, 'duration': duration, 'ocean': {'seabed_depth': 12, **({'current': current} if current else {})}, 'vehicles': v}


def test_tight_cable_stops_the_rov_and_pulls_the_boat():
    far = {'type': 'follow', 'points': [[12, 0, 8], [60, 0, 8]], 'speed': 0.8}
    _, agents, _ = build_scenario(scene({'to': 'boat', 'at': [-1.9, 0, 0], 'length': 20}, mission=far))
    boat, rov = agents['boat'], agents['rov']
    way, most = [], 0.0
    for _ in range(int(40 / rov.sim.dt)):
        for a in (boat, rov):
            a.step()
        ends = rov.tether.positions[[0, -1]]
        way.append(np.linalg.norm(ends[1] - ends[0]))
        most = max(most, rov.tether.tension.max())
    assert max(way) < 20.05 and way[-1] > 19.8     # the cable is tight
    assert boat.sim.position[0] > 2.0              # and the ROV tows the boat
    assert 20.0 < most < 1000.0 and rov.tether.broken is None


def test_weak_cable_breaks_and_pulls_no_more():
    far = {'type': 'follow', 'points': [[12, 0, 8], [60, 0, 8]], 'speed': 0.8}
    r = run_scenario(scene({'to': [0, 0, 0], 'length': 20, 'strength': 15.0}, 40, mission=far))
    m, d = r.metrics['rov'], r.vehicles['rov']
    broken = m['tether_broken_at_s']
    assert 5.0 < broken < 35.0 and d['position'][-1, 0] > 22.0
    assert np.all(d['tether'][d['time'] > broken + 0.1] == 0.0) and np.all(np.isnan(d['tether_points'][-1]))


def bow(length, span, load):
    """Tension of a cable without weight across a stream, with drag across the cable only.

    The drag of a piece is load cos^2(angle), so the tension T is the same everywhere and T tan(angle) = load s. This gives
    span / 2 = T / load asinh(load length / (2 T)).
    """
    return load * solve(lambda c: c * np.arcsinh(0.5 * length / c) - 0.5 * span, 1e-3 * length, 100.0 * length)


def test_cable_across_a_stream(compare):
    t = Tether({'to': [0, 0, 5], 'length': 22.0, 'mass': 1025.0 * 0.25 * np.pi * 0.0076 ** 2, 'friction': 0.0, 'parts': 30})
    a, b = np.array([0.0, 0.0, 5.0]), np.array([14.0, 0.0, 5.0])
    t.lay(a, b, np.array([0.0, 1.0, 0.0]))
    for _ in range(1500):
        t.step(0.02, a, STILL, b, STILL, current=lambda z: np.tile([0.0, 0.5, 0.0], (len(z), 1)))
    compare('Cable across a stream of 0.5 m/s: tension', 'exact solution without weight', t.tension / bow(22.0, 14.0, 0.25 * t.across) - 1.0, 0.01, 'relative')


def test_current_on_the_cable_pulls_the_rov():
    """The same in a scenario, with the small weight and the friction of the real cable. The ROV holds its place."""
    r = run_scenario(scene({'to': [0, 0, 1], 'length': 22}, 40, {'speed': 0.5, 'direction_to': 90}, mission={'type': 'hold'}))
    d = r.vehicles['rov']
    span = np.linalg.norm(d['position'][-1] - [0, 0, 1])
    assert d['tether'][-100:, 0].mean() == pytest.approx(bow(22.0, span, 0.5 * 1025.0 * 1.2 * 0.0076 * 0.5 ** 2), rel=0.12)
    assert d['tether_points'][-1, :, 1].max() > 4.0 and np.linalg.norm(d['position'][-1] - [12, 0, 8]) < 0.3


def test_cable_lies_on_the_seabed():
    r = run_scenario(scene({'to': [0, 0, 11.5], 'length': 25, 'mass': 0.3}, 20, mission={'type': 'hold'}))
    z = r.vehicles['rov']['tether_points'][-1, :, 2]
    assert z.max() < 12.001 and np.sum(z > 11.99) > 5


def test_mistakes_are_reported():
    for tether, text in (({'length': 20}, 'needs the entry to'), ({'to': [0, 0, 0], 'lenght': 20}, 'lenght'), ({'to': 'ship', 'length': 20}, 'no other vehicle'),
                         ({'to': 'rov', 'length': 20}, 'no other vehicle'), ({'to': 'boat', 'length': 5}, 'shorter than')):
        with pytest.raises(ValueError, match=text):
            build_scenario(scene(tether, mission={'type': 'hold'}))
    wrong = scene({'to': [0, 0, 0]}, mission={'type': 'hold'})
    wrong['vehicles'][0]['tether'] = {'to': 'rov'}
    with pytest.raises(ValueError, match='under water'):
        build_scenario(wrong)
