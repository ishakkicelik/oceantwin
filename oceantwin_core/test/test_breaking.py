"""Effects of breaking waves: published formulas, foam area and forces on the vehicles."""
import numpy as np
import pytest

from oceantwin_core.breaking import (Breaking, absorption, acoustic_range, immersion_factor, whitecap_coverage, wind_noise)
from oceantwin_core.ocean import Ocean
from oceantwin_core.simulator import Simulator
from oceantwin_core.vehicles import load_vehicle

ROUGH = {'seabed_depth': 60, 'waves': {'hs': 1.0, 'tp': 4.5, 'direction_from': 270}, 'wind': {'speed': 12, 'direction_from': 270}}


def test_published_formulas():
    assert whitecap_coverage(10.0) == pytest.approx(3.84e-6 * 10 ** 3.41)
    assert immersion_factor(1.3) == pytest.approx(1.0, abs=2e-3) and immersion_factor(2.0) == 1.0
    assert immersion_factor(0.0) == pytest.approx(0.325) and immersion_factor(-0.5) == 0.0
    assert np.all(np.diff(immersion_factor(np.linspace(-1, 2, 50))) >= -1e-12)
    assert wind_noise(16.0) == 30.0 and 5.0 < absorption(25.0) < 7.0  # Thorp: about 6 dB/km at 25 kHz


def test_wind_shortens_the_acoustic_range():
    r = [acoustic_range(1000.0, w) for w in (0.0, 5.0, 10.0, 20.0)]
    assert r[1] == pytest.approx(1000.0, rel=1e-6) and r[0] > r[1] > r[2] > r[3] > 100.0


def test_one_wave_has_the_exact_crest_speed_and_height():
    o = Ocean.from_config(ROUGH, 1)
    w = o.waves
    w.a, w.omega, w.k = np.array([0.3]), np.array([2.0]), np.array([4.0 / 9.81])
    w.cn, w.ce, w.phase, w.omega_e = np.array([0.6]), np.array([0.8]), np.zeros(1), w.omega
    b = Breaking(None, 0.0)
    b.waves, b.steep, b.limit = w, w.a * w.k, 0.05
    s, c, h = b.at(0.0, 0.0, 0.0)
    assert s[0] == 1.0
    np.testing.assert_allclose(c[0], 9.81 / 2.0 * np.array([0.6, 0.8]), rtol=1e-9)
    assert h[0] == pytest.approx(0.6, rel=1e-9)


@pytest.mark.parametrize('wind', [8.0, 12.0])
def test_foam_covers_the_measured_area(wind):
    """New points and times, not those that were used to find the limit."""
    o = Ocean.from_config({**ROUGH, 'wind': {'speed': wind}, 'surface_effects': True}, 1)
    b, rng = o.breaking, np.random.default_rng(99)
    p, foam, total, dt = rng.uniform(-3000, 3000, (4000, 2)), np.zeros(4000), [], 0.5
    for k in range(120):
        foam = np.maximum(foam * np.exp(-dt / b.s['foam_time']), b.at(p[:, 0], p[:, 1], 500.0 + k * dt)[0])
        total.append(foam.mean())
    assert np.mean(total[24:]) == pytest.approx(whitecap_coverage(wind), rel=0.35)


def run(name, ocean, seconds=60.0, seed=1, **k):
    v = load_vehicle(name)
    s, log = Simulator(v, Ocean.from_config(ocean, seed), 0.02, **k), []
    for _ in range(int(seconds / 0.02)):
        s.step()
        log.append([v.breaker, *(np.zeros(6) if v.impact is None else v.impact), *s.position, *s.nu])
    return s, np.array(log)


def test_breaker_pushes_a_boat_along_with_the_waves():
    """Four different seas, because a boat does not meet a large breaker in every minute."""
    hits, ahead = 0, []
    for seed in range(1, 5):
        calm, a = run('otter', ROUGH, seed=seed)
        rough, b = run('otter', {**ROUGH, 'surface_effects': True}, seed=seed)
        hits += np.sum(b[:, 0] > 0.5)
        ahead.append(rough.position[1] - calm.position[1])  # the waves run to the east
        assert np.all(a[:, 0] == 0.0)
        assert np.abs(b[:, 1:7]).max() < 5.0 * rough.vehicle.mass * 9.81
        # The boat never becomes faster than the crest that pushes it.
        assert np.hypot(b[:, 10], b[:, 11]).max() < 7.0
    assert hits > 5 and np.mean(ahead) > 0.0


def test_no_effect_in_a_gentle_sea():
    gentle = {'waves': {'hs': 0.2, 'tp': 5.0}, 'wind': {'speed': 3.0}, 'seabed_depth': 30}
    _, a = run('otter', gentle, 20.0)
    s, b = run('otter', {**gentle, 'surface_effects': True}, 20.0)
    np.testing.assert_allclose(a, b, atol=1e-12)
    assert np.all(s.vehicle.immersion == 1.0)


def test_propeller_loses_thrust_near_the_surface_only():
    def lowest(name, depth):
        s = Simulator(load_vehicle(name), Ocean.from_config({**ROUGH, 'surface_effects': True}, 1), 0.02, (0, 0, depth))
        out = 1.0
        for _ in range(4500):  # 90 s, in 30 s the highest waves may miss the boat
            s.step()
            out = min(out, s.vehicle.immersion.min())
        return out
    assert lowest('bluerov2_heavy', 8.0) == 1.0
    assert 0.0 <= lowest('otter', 0.0) < 0.9  # the stern comes out of the steep waves
