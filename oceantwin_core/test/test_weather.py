"""Waves made by the wind, the statistics of the sea, gusts, and the slow push of the waves."""
from pathlib import Path

import numpy as np
import pytest

from oceantwin_core.drift import WaveDrift, thrown_back, waterline
from oceantwin_core.ocean import Ocean, SeaState, WaveField, Wind, gust_spectrum, wind_sea
from oceantwin_core.simulator import Simulator
from oceantwin_core.vehicles import load_vehicle

SHIPS = Path(__file__).parent / 'data' / 'drift_beam.npz'


def test_waves_grow_with_the_wind():
    heights = [wind_sea(u, 50e3)[0] for u in (3, 6, 9, 12, 15, 20)]
    assert np.all(np.diff(heights) > 0)
    hs, tp = wind_sea(15.0, 50e3)
    assert hs == pytest.approx(4 * np.sqrt(1.67e-7 * 15 ** 2 / 9.81 * 50e3), rel=1e-12)
    assert tp == pytest.approx(2 * np.pi / (22 * (9.81 ** 2 / (15 * 50e3)) ** (1 / 3)), rel=1e-12)
    # A second law, from the Coastal Engineering Manual (II-2-36), gives nearly the same height.
    friction2 = 15 ** 2 * 0.001 * (1.1 + 0.035 * 15)
    assert hs == pytest.approx(4.13e-2 * np.sqrt(9.81 * 50e3 / friction2) * friction2 / 9.81, rel=0.03)


def test_limits_of_the_growth():
    full = wind_sea(10.0, 5e6)
    assert full[0] == pytest.approx(0.22 * 100 / 9.81) and full[1] == pytest.approx(2 * np.pi * 10.26 / (0.877 * 9.81))
    # Both limits are reached at nearly the same fetch, although height and period come from different measurements.
    x = np.geomspace(1e4, 1e6, 4000)
    sea = np.array([wind_sea(10.0, f) for f in x])
    a, b = x[np.argmax(sea[:, 0] >= full[0] * (1 - 1e-9))], x[np.argmax(sea[:, 1] >= full[1] * (1 - 1e-9))]
    assert a == pytest.approx(b, rel=0.12)
    short, long_ = wind_sea(12.0, 200e3, 3600.0), wind_sea(12.0, 200e3, 86400.0)
    assert short[0] < 0.5 * long_[0] and long_ == wind_sea(12.0, 200e3)
    shallow, deep = wind_sea(15.0, 100e3, depth=4.0), wind_sea(15.0, 100e3)
    assert shallow[1] == pytest.approx(9.78 * np.sqrt(4 / 9.81)) and shallow[0] <= 2.4
    # the height belongs to the fetch that gives the limited period in deep water
    assert shallow[0] == pytest.approx(deep[0] * (shallow[1] / deep[1]) ** 1.5)
    assert wind_sea(0.0, 1e4)[0] == 0.0


def test_scenario_entry_with_a_fetch():
    o = Ocean.from_config({'wind': {'speed': 10, 'direction_from': 200}, 'waves': {'fetch': 30e3}, 'seabed_depth': 40}, 1)
    s = o.waves.states[0]
    assert (s.hs, s.tp) == wind_sea(10, 30e3, None, 40) and s.direction_from == 200
    t = np.arange(0, 1800, 0.4)
    z = np.array([o.elevation(0.0, 0.0, x) for x in t])
    assert 4 * z.std() == pytest.approx(s.hs, rel=0.1)
    with pytest.raises(ValueError, match='not both'):
        Ocean.from_config({'wind': {'speed': 10}, 'waves': {'fetch': 30e3, 'hs': 1, 'tp': 4}})
    with pytest.raises(ValueError, match='need a wind'):
        Ocean.from_config({'waves': {'fetch': 30e3}})
    with pytest.warns(UserWarning, match='too steep'):
        WaveField([SeaState(2.0, 3.0)])


def test_statistics_of_the_sea():
    """The highest wave in three hours, the shape of the distribution, the mean direction and the spread."""
    t, top, fourth, direction, spread = np.arange(0, 3 * 3600, 0.5), [], [], [], []
    for seed in range(12):
        w = WaveField([SeaState(2.0, 8.0, 250.0)], seed=seed)
        z = sum(a * np.cos(p - o * t) for a, o, p in zip(w.a, w.omega, w.phase))
        up = np.flatnonzero((z[:-1] < 0) & (z[1:] >= 0))
        heights = [z[i:j].max() - z[i:j].min() for i, j in zip(up[:-1], up[1:])]
        assert 4 * z.std() == pytest.approx(2.0, rel=0.01)
        top.append(max(heights) / 2.0 / np.sqrt(0.5 * np.log(len(heights))))
        fourth.append(np.mean(z ** 4) / np.mean(z ** 2) ** 2)
        c = np.sum(w.a ** 2 * np.exp(1j * w.beta)) / np.sum(w.a ** 2)
        direction.append(np.degrees(np.angle(-c)) % 360)
        spread.append(np.degrees(np.sqrt(2 * (1 - abs(c)))))
    # Measured wave heights lie a few percent below the distribution of Rayleigh, because the sea has a bandwidth.
    assert 0.87 < np.mean(top) < 1.0
    assert np.mean(fourth) == pytest.approx(3.0, abs=0.08)
    assert np.mean(direction) == pytest.approx(250.0, abs=1.0) and np.std(direction) < 3.0
    mu = np.linspace(-np.pi / 2, np.pi / 2, 2001)
    exact = np.degrees(np.sqrt(2 * (1 - np.sum(np.cos(mu) ** 3) / np.sum(np.cos(mu) ** 2))))
    assert np.mean(spread) == pytest.approx(exact, rel=0.05)


def test_wind_profile_and_gusts():
    w = Wind(12.0, 270.0, 'natural', seed=3)
    assert w.factor(10.0) == 1.0 and w.factor(30.0) > 1.0 and 0.55 < w.factor(0.3) < 0.8
    calm = Wind(12.0, 270.0)
    np.testing.assert_allclose(calm.at(0, 0), [0.0, 12.0], atol=1e-12)
    values = []
    for _ in range(24000):
        w.update(0.25)
        values.append(w.velocity)
    values = np.array(values)
    along, across = values[:, 1], values[:, 0]
    # Turbulence of ISO 19901-1: 0.06 (1 + 0.043 U). The band of the model leaves out changes slower than 10 minutes.
    assert along.mean() == pytest.approx(12.0, rel=0.01) and across.mean() == pytest.approx(0.0, abs=0.1)
    f = np.geomspace(1 / 3600, 0.5, 20001)
    whole = np.sqrt(np.trapezoid(gust_spectrum(f, 12.0), f))
    assert whole == pytest.approx(0.06 * (1 + 0.043 * 12) * 12, rel=0.12)
    assert 0.75 * whole < along.std() < whole and across.std() == pytest.approx(0.8 * along.std(), rel=0.05)
    f, S = np.fft.rfftfreq(24000, 0.25), np.abs(np.fft.rfft(along - along.mean())) ** 2 * 2 * 0.25 / 24000
    for low, high in ((0.005, 0.02), (0.02, 0.1), (0.1, 0.4)):
        inside = (f > low) & (f < high)
        assert np.trapezoid(S[inside], f[inside]) == pytest.approx(np.trapezoid(gust_spectrum(f[inside], 12.0), f[inside]), rel=0.3)
    # A gust arrives 120 m downwind after 10 s.
    a, b = Wind(12.0, 270.0, 2.0, seed=1), Wind(12.0, 270.0, 2.0, seed=1)
    a.update(50.0), b.update(60.0)
    np.testing.assert_allclose(a.at(0.0, 0.0), b.at(0.0, 120.0), atol=1e-9)


def test_part_of_the_wave_that_is_thrown_back():
    from scipy.special import i1, k1
    x = np.array([0.02, 0.3, 1.0, 2.5, 6.0])
    np.testing.assert_allclose(thrown_back(x), np.pi ** 2 * i1(x) ** 2 / (np.pi ** 2 * i1(x) ** 2 + k1(x) ** 2), rtol=1e-6)
    np.testing.assert_allclose(waterline(1e-6, np.pi / 2), [0.0, 1.0], atol=1e-9)  # a flat wall
    np.testing.assert_allclose(waterline(1e-6, np.pi / 4)[1], 0.5, atol=1e-6)


def test_drift_formula_against_four_ships(compare):
    """Beam-sea drift force from ShipX (S175, supply vessel) and WAMIT (tanker, FPSO), all from MSS."""
    with np.load(SHIPS) as f:
        for name in ('s175', 'supply', 'tanker', 'fpso'):
            L, B, T = f[f'{name}_size']
            k, want = f[f'{name}_k'], f[f'{name}_y']
            got = WaveDrift(L, B, T).mean(k, np.full(k.size, np.pi / 2))[:, 1]
            for tp in (6.0, 8.0, 10.0):
                a = WaveField([SeaState(2.0, tp, spreading=0)]).a
                w = WaveField([SeaState(2.0, tp, spreading=0)])
                force = [np.sum(a ** 2 * np.interp(w.k, k, y)) for y in (got, want)]
                compare('Slow push of the waves from the side, four ships', 'ShipX and WAMIT tables in MSS', force[0] / force[1] - 1.0, 0.35, 'relative')


def test_drift_follows_the_wave_groups():
    w, d = WaveField([SeaState(2.0, 7.0, 270.0)], seed=1), WaveDrift(175.0, 25.4, 8.5, 's175')
    F = np.array([d.force(w, np.zeros(3), 0.0, 0.0, t) for t in np.arange(0, 5400, 1.0)])
    mean = np.sum(d.mean(w.k, w.beta) * w.a[:, None] ** 2, 0)
    assert F[:, 1].mean() == pytest.approx(mean[1], rel=0.05) and F[:, 1].min() >= 0.0  # waves from the west push east
    quick = np.abs(np.fft.rfft(F[:, 1] - F[:, 1].mean())) ** 2
    f = np.fft.rfftfreq(5400, 1.0)
    assert np.sum(f * quick) / np.sum(quick) < 0.35 / 7.0  # much slower than the waves of 7 s
    # Waves from ahead slow the ship. The loss is largest for waves as long as the ship, and it grows with the speed.
    along = lambda ratio, speed: d.mean(np.array([2 * np.pi / (175.0 * ratio)]), np.array([np.pi]), speed)[0, 0]
    assert along(1.0, 0.2) < 3.0 * along(1.0, 0.0) < 0.0 and along(1.0, 0.2) < 2.0 * along(2.0, 0.2)


def test_short_waves_push_small_boats():
    """Waves beyond the end of the simulated field: energy by an exact integral, and more push in stronger wind."""
    w = WaveField([SeaState(1.0, 5.0)])
    top = 4 * 2 * np.pi / 5
    from oceantwin_core.ocean import jonswap
    f = np.geomspace(top, 8 * top, 4001)
    assert w.tail[1].sum() == pytest.approx(2 * np.trapezoid(jonswap(f, 1.0, 5.0), f), rel=0.02)
    push = []
    for u in (4, 9, 16):
        sea = Ocean.from_config({'wind': {'speed': u, 'direction_from': 270}, 'waves': {'fetch': 60e3}}, 1)
        boat = load_vehicle('otter')
        push.append(np.mean([boat.drift_force(np.zeros(6), np.zeros(3), np.eye(3), sea, t)[1] for t in np.arange(0, 900, 0.5)]))
    assert 0 < push[0] < push[1] < push[2]


@pytest.mark.parametrize('name', ['otter', 'survey_boat', 'supply_vessel', 'container_ship'])
def test_every_hull_feels_wind_and_waves(name):
    v = load_vehicle(name)
    sea = Ocean.from_config({'wind': {'speed': 10, 'direction_from': 270}, 'waves': {'hs': 1.0, 'tp': 3.5, 'direction_from': 270}}, 2)
    wind = v.wind_force(np.zeros(6), np.eye(3), sea, np.zeros(3))
    q = 0.5 * 1.224 * (10 * sea.wind.factor(v.windage['height'])) ** 2
    assert wind[1] == pytest.approx(q * v.windage['lateral_area'] * 0.9, rel=1e-6)
    sim = Simulator(v, sea, 0.02)
    push = np.mean([v.drift_force(np.zeros(6), np.zeros(3), np.eye(3), sea, t) for t in np.arange(0, 600, 0.5)], 0)
    assert push[1] > 0.0 and sim.ocean is sea
