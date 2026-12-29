"""Noise of ships and of the sea, and the spreading of sound against exact solutions."""
import numpy as np
import pytest

from oceantwin_core import noise


def test_bands():
    f = noise.bands(20.0, 20000.0)
    assert f.size == 31 and f[0] == pytest.approx(19.95, abs=0.01) and np.any(np.isclose(f, 1000.0))
    assert np.allclose(noise.width(f), 0.231 * f, rtol=2e-3)  # as in the paper


def test_ship_levels():
    """Hand calculation with equations (9) to (11) of MacGillivray and de Jong for a tanker and a tug."""
    f1, d = 480.0 / 12.4, 3.0
    level = 191 - 20 * np.log10(f1) - 10 * np.log10((1 - 1000.0 / f1) ** 2 + d ** 2) + 60 * np.log10(10.0 / 12.4) \
        + 20 * np.log10(180.0 / 91.44) + 10 * np.log10(0.231 * 1000.0)
    assert noise.ship_source_level(1000.0, 10.0 * noise.KNOT, 180.0, 'tanker') == pytest.approx(level, abs=0.02)
    f1 = 600.0 / 12.4
    level = 208 - 40 * np.log10(f1) + 10 * np.log10(50.0) - 10 * np.log10((1 - (50.0 / f1) ** 2) ** 2 + 1.0) + 60 * np.log10(10.0 / 12.4) \
        + 20 * np.log10(180.0 / 91.44) + 10 * np.log10(0.231 * 50.0)
    assert noise.ship_source_level(50.0, 10.0 * noise.KNOT, 180.0, 'tanker') == pytest.approx(level, abs=0.02)
    # Twice the speed is 18 dB louder, twice the length 6 dB
    a, b, c = (noise.ship_source_level(200.0, v, l, 'tug') for v, l in ((2.0, 30.0), (4.0, 30.0), (2.0, 60.0)))
    assert b - a == pytest.approx(18.06, abs=0.01) and c - a == pytest.approx(6.02, abs=0.01)
    with pytest.raises(ValueError):
        noise.ship_source_level(100.0, 5.0, 50.0, 'spaceship')


def test_ship_levels_are_continuous_at_the_limit_of_the_cargo_peak():
    """The two formulas for cargo ships meet at 100 Hz without a step that matters."""
    a, b = noise.ship_source_level(np.array([99.99, 100.01]), 16.0 * noise.KNOT, 250.0, 'container')
    assert abs(a - b) < 3.0


def test_noise_of_the_sea():
    """At 1 kHz the wind rules: 50 + 7.5 sqrt(w) - 40 log 1.4 dB per Hz. At 300 kHz the heat does."""
    per_hz = noise.sea_noise(1000.0, 10.0) - 10 * np.log10(noise.width(1000.0))
    assert per_hz == pytest.approx(50 + 7.5 * np.sqrt(10) - 40 * np.log10(1.4), abs=0.2)
    per_hz = noise.sea_noise(300000.0, 0.0) - 10 * np.log10(noise.width(300000.0))
    assert per_hz == pytest.approx(-15 + 20 * np.log10(300.0), abs=0.5)
    assert noise.sea_noise(1000.0, 15.0) > noise.sea_noise(1000.0, 3.0) + 10.0


def test_mirror_of_the_surface():
    """Deep water: the image of the source cancels the sound, |p|^2 = 4 sin^2(k zs zr / r) / r^2 far away."""
    f, r, zs, zr = 100.0, 3000.0, 6.0, 20.0
    fine = f * 10.0 ** (0.1 * ((np.arange(64) + 0.5) / 64 - 0.5))
    exact = np.mean(4.0 * np.sin(2 * np.pi * fine / 1500.0 * zs * zr / r) ** 2) / r ** 2
    assert noise.transmission_loss(f, r, zs, zr, samples=64)[0] == pytest.approx(-10 * np.log10(exact), abs=0.02)
    # High frequencies: the direct and the reflected sound add up without a pattern
    high, near = noise.bands(8000, 20000), np.hypot(30.0, 14.0)
    both = -10 * np.log10(1 / near ** 2 + 1 / np.hypot(30.0, 26.0) ** 2)
    assert np.allclose(noise.transmission_loss(high, 30.0, 6.0, 20.0, samples=800), both, atol=0.3)
    # A rough surface takes the reflected sound away
    assert np.allclose(noise.transmission_loss(high, 30.0, 6.0, 20.0, roughness=1.0, samples=100), 20 * np.log10(near), atol=0.01)


def test_images_against_normal_modes():
    """A channel with a hard bottom and a little absorption: the sum of the images is the sum of the modes.

    p = (2 pi i / D) sum sin(k_n zs) sin(k_n zr) H0(kr r), Jensen et al., Computational Ocean Acoustics, chapter 2.
    """
    depth, zs, zr, r, c = 50.0, 12.0, 31.0, 800.0, 1500.0
    loss = 0.02  # dB per m, so that both sums converge
    hard = {'density': 1e9, 'sound_speed': 1500.0, 'loss': 0.0}
    for f in (63.0, 100.0, 160.0):
        fine = f * 10.0 ** (0.1 * ((np.arange(8) + 0.5) / 8 - 0.5))
        k = 2 * np.pi * fine / c + 1j * loss / (20 * np.log10(np.e))
        n = np.arange(1, 60)[:, None]
        kz = (n - 0.5) * np.pi / depth
        kr = np.sqrt(k ** 2 - kz ** 2)
        hankel = np.sqrt(2 / (np.pi * kr * r)) * np.exp(1j * (kr * r - np.pi / 4)) * (1 - 1j / (8 * kr * r))
        p = 2j * np.pi / depth * np.sum(np.sin(kz * zs) * np.sin(kz * zr) * hankel, axis=0)
        modes = -10 * np.log10(np.mean(np.abs(p) ** 2))
        images = noise.transmission_loss(f, r, zs, zr, depth, c, absorption=loss, bottom=hard, samples=8, most=80)[0]
        assert images == pytest.approx(modes, abs=0.1)


def test_bottom():
    """Below the critical angle sand without loss reflects everything, straight down only the difference of the impedance counts."""
    clear = {'loss': 0.0}
    critical = np.sqrt(1 - (1500.0 / 1650.0) ** 2)
    assert np.allclose(np.abs(noise.bottom_reflection(np.array([0.05, 0.9 * critical]), 1500.0, clear)), 1.0)
    z = 1.9 * 1650.0 / 1500.0
    assert noise.bottom_reflection(1.0, 1500.0, clear) == pytest.approx((z - 1) / (z + 1))
    assert abs(noise.bottom_reflection(0.2, 1500.0)) < 1.0
