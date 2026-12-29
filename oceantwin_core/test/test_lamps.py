"""Lamps of the vehicles and the light of the sea that Gazebo shows to cameras under water."""
import numpy as np
import pytest

from oceantwin_core.camera import lamps
from oceantwin_core.gazebo import _spectrum, caustics, optics, ray_offset, sun_lux
from oceantwin_core.vehicles import load_vehicle


def test_light_of_a_lamp_in_all_directions():
    found = lamps(None, load_vehicle('bluerov2_heavy'))
    assert len(found) == 4 and all(q['position'][0] > 0.15 for q in found)
    q = found[0]
    a = np.linspace(0.0, np.pi / 2, 20001)
    strength = q['candela'] * np.cos(a) ** q['width']
    total = np.sum(0.5 * (strength[1:] * np.sin(a[1:]) + strength[:-1] * np.sin(a[:-1])) * np.diff(a)) * 2.0 * np.pi
    assert total == pytest.approx(1500.0, rel=1e-4)  # lumen of the data sheet
    assert np.cos(np.radians(0.5 * 135.0)) ** q['width'] == pytest.approx(0.5)  # half as strong at the edge of the beam


def test_entries_of_the_lamps():
    rov, boat = load_vehicle('bluerov2_heavy'), load_vehicle('otter')
    assert lamps(False, rov) == [] and lamps({'lumens': 0}, rov) == [] and lamps(None, boat) == []
    assert lamps({'lumens': 3000}, rov)[0]['candela'] == pytest.approx(2.0 * lamps(None, rov)[0]['candela'])
    down = lamps({'points': [[0, 0, 0.2]], 'tilt': 90, 'beam': 30}, boat)
    assert len(down) == 1 and np.allclose(down[0]['direction'], [0, 0, 1])
    with pytest.raises(ValueError, match='unknown entries'):
        lamps({'colour': 'red'}, rov)
    with pytest.raises(ValueError, match='beam'):
        lamps({'beam': 200}, rov)


def test_sun_of_the_report():
    # NBS BSS 152, section 3.5, compares its formula with the sun in the zenith of others: 104.9 and 108.1 klx
    assert sun_lux(90.0) == pytest.approx(105.3e3, rel=0.03)
    assert sun_lux(20.0) < sun_lux(40.0) < sun_lux(90.0)


def test_rays_follow_the_law_of_snell():
    # Sun in the zenith, surface with a slope of 30 deg: the ray turns by 30 deg - asin(sin(30 deg) / 1.34)
    # towards the higher side, which is why light meets below a crest
    turn = np.radians(30.0) - np.arcsin(0.5 / 1.34)
    x, y = ray_offset(np.tan(np.radians(30.0)), 0.0, [0, 0, 1], 5.0)
    assert x == pytest.approx(5.0 * np.tan(turn)) and y == pytest.approx(0.0)
    # Flat surface, sun 40 deg above the horizon in the east: the light goes to the west
    x, _ = ray_offset(0.0, 0.0, [np.cos(np.radians(40.0)), 0, np.sin(np.radians(40.0))], 1.0)
    assert x == pytest.approx(-np.tan(np.arcsin(np.cos(np.radians(40.0)) / 1.34)))


def test_one_wave_focuses_the_light():
    # Below a crest of the wave a cos(k x) the light is 1 / (1 - f) times as strong, below a trough 1 / (1 + f), with
    # f = d a k^2 (1 - 1/n), and the rays meet where f = 1
    tile, n, k = 2.6, 512, 2.0 * np.pi / 2.6
    x = np.arange(n) * tile / n
    a = 0.04
    gx = np.tile(-a * k * np.sin(k * x), (n, 1))
    focus = 1.0 / (a * k * k * (1.0 - 1.0 / 1.34))
    half, deep = caustics([0.5 * focus, focus], tile, [0, 0, 1], (gx, 0.0 * gx), 0.0, 256)
    row = half.mean(0)
    assert row[0] == pytest.approx(2.0, rel=0.02) and row[128] == pytest.approx(1.0 / 1.5, rel=0.02)
    assert half.mean() == pytest.approx(1.0) and deep.max() > 5.0


def test_light_maps_lose_no_light_and_become_soft():
    rng = np.random.default_rng(1)
    tile, n = 12.0, 256
    kx, ky, k, power = _spectrum(tile, n, 6.0, np.array([1.0, 0.0]), 0.3)
    h = np.sqrt(power) * (rng.normal(size=(n, n)) + 1j * rng.normal(size=(n, n))) * n * n
    slopes = [np.real(np.fft.ifft2(1j * q * h)) for q in (kx, ky)]
    clear = caustics([1.0, 3.2, 12.8], tile, [0.3, 0.2, 0.9], slopes, 0.0, 128)
    murky = caustics([1.0, 3.2, 12.8], tile, [0.3, 0.2, 0.9], slopes, 0.3, 128)
    assert np.allclose(clear.mean((1, 2)), 1.0) and np.allclose(murky.mean((1, 2)), 1.0)
    assert np.all(murky.std((1, 2)) < clear.std((1, 2))) and murky[2].std() < 0.3 * murky[1].std()


def test_red_light_is_lost_first():
    absorb, scatter, back = optics(20.0)
    assert absorb[0] > absorb[1] and absorb[0] > absorb[2] and np.all(back < 0.05 * scatter + 0.003)
    # Zaneveld and Pegau 2003: a black disk disappears where 4.8 = c V
    assert (absorb + scatter)[1] == pytest.approx(4.8 / 20.0, rel=0.02)
