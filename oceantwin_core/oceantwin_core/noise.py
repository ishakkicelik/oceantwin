"""Underwater sound: noise of ships, noise of the sea and how sound spreads.

1. A ship radiates the source level of the model JOMOPANS-ECHO (MacGillivray and de Jong, J. Mar. Sci. Eng. 9, 369, 2021), which
   was fitted to 1862 measured passages. It needs the class, the speed and the length of the ship. Single ships differ from it by
   about 6 dB (standard deviation). The sound comes from a point 6 m below the surface. Small electric vehicles are not in the
   data, so they are silent here unless the user gives their levels.
2. The noise of the sea has the four parts of Coates (1990) as given in equations (4) to (7) of Lucani, Medard and Stojanovic,
   arXiv:0801.0426: turbulence, distant shipping, wind and thermal noise.
3. Sound spreads in water of constant depth and constant sound speed. The surface and the bottom act as mirrors, so the exact
   solution is a sum over image sources. The surface turns the sign of the pressure and a rough surface scatters a part away. The
   bottom reflects like a fluid (Rayleigh). The bottom of DEFAULTS is sand: 1.9 times the density of water, 1650 m/s, 0.8 dB per
   wavelength. test_noise.py compares the sum with the normal modes of the same channel.

Bands are decidecades (nearly one-third octaves). Levels are in dB re 1 uPa, source levels at 1 m.
"""
from math import log10, pi

import numpy as np

SOURCE_DEPTH = 6.0  # m
# Speed in knots that belongs to each class, table 1 of MacGillivray and de Jong
CLASSES = {'fishing': 6.4, 'tug': 3.7, 'naval': 11.1, 'recreational': 10.6, 'research': 8.0, 'cruise': 17.1, 'passenger': 9.7,
           'bulker': 13.9, 'container': 18.0, 'vehicle_carrier': 15.8, 'tanker': 12.4, 'dredger': 9.5, 'other': 7.4}
CARGO = {'container': 0.8, 'bulker': 0.8, 'vehicle_carrier': 1.0, 'tanker': 1.0}
BOTTOM = {'density': 1.9, 'sound_speed': 1650.0, 'loss': 0.8}  # relative to water, m/s, dB per wavelength
KNOT = 1852.0 / 3600.0


def bands(low=20.0, high=20000.0):
    """Center frequencies in Hz of the decidecade bands from low to high."""
    return 10.0 ** (np.arange(round(10 * log10(low)), round(10 * log10(high)) + 1) / 10.0)


def width(frequency):
    """Width of the decidecade band in Hz."""
    return np.asarray(frequency) * (10.0 ** 0.05 - 10.0 ** -0.05)


def ship_source_level(frequency, speed, length, kind):
    """Source level of a ship in the decidecade bands. frequency in Hz, speed through the water in m/s, length in m."""
    if kind not in CLASSES:
        raise ValueError(f"no noise data for ships of the class '{kind}', available: {sorted(CLASSES)}")
    f, v, ref = np.asarray(frequency, float), max(speed / KNOT, 1e-3), CLASSES[kind]
    peak, damping = 480.0 / ref, 4.0 if kind == 'cruise' else 3.0
    level = 191.0 - 20.0 * log10(peak) - 10.0 * np.log10((1.0 - f / peak) ** 2 + damping ** 2)
    if kind in CARGO:
        low = 600.0 / ref
        cargo = 208.0 - 40.0 * log10(low) + 10.0 * np.log10(f) - 10.0 * np.log10((1.0 - (f / low) ** 2) ** 2 + CARGO[kind] ** 2)
        level = np.where(f < 100.0, cargo, level)
    return level + 60.0 * log10(v / ref) + 20.0 * log10(length / (300.0 * 0.3048)) + 10.0 * np.log10(width(f))


def source_level(vehicle, frequency, speed):
    """Source level of a vehicle in the decidecade bands, None if nothing is known about it.

    Its file has noise: {class: container}, or measured levels noise: {frequency: [...], level: [...]} in the bands.
    """
    entry = vehicle.cfg.get('noise')
    if not entry:
        return None
    if 'class' in entry:
        return ship_source_level(frequency, speed, float(vehicle.size[0]), entry['class'])
    return np.interp(np.log10(frequency), np.log10(entry['frequency']), entry['level'], -np.inf, -np.inf)


def sea_noise(frequency, wind=5.0, shipping=0.5):
    """Noise of the sea in the decidecade bands. wind in m/s, shipping from 0 (none) to 1 (busy)."""
    f = np.asarray(frequency, float) / 1000.0
    parts = [17.0 - 30.0 * np.log10(f), 40.0 + 20.0 * (shipping - 0.5) + 26.0 * np.log10(f) - 60.0 * np.log10(f + 0.03),
             50.0 + 7.5 * np.sqrt(max(wind, 0.0)) + 20.0 * np.log10(f) - 40.0 * np.log10(f + 0.4), -15.0 + 20.0 * np.log10(f)]
    return total(parts) + 10.0 * np.log10(width(1000.0 * f))


def total(levels):
    """Sum of levels of independent sounds, over the first axis."""
    return 10.0 * np.log10(np.sum(10.0 ** (np.asarray(levels, float) / 10.0), axis=0))


def bottom_reflection(sine, c, bottom=None):
    """Complex reflection coefficient of a fluid bottom for the sine of the grazing angle (Rayleigh)."""
    b = {**BOTTOM, **(bottom or {})}
    c2 = b['sound_speed'] / (1.0 + 1j * b['loss'] / (40.0 * pi * log10(np.e)))
    cosine2 = (1.0 - np.asarray(sine) ** 2) * (c2 / c) ** 2
    s2 = np.sqrt(1.0 - cosine2 + 0j)
    s2 = np.where(s2.imag < 0, -s2, s2)  # the sound in the bottom fades with the depth
    a = b['density'] * c2 * np.asarray(sine)
    return (a - c * s2) / (a + c * s2)


def transmission_loss(frequency, distance, source, receiver, depth=None, c=1500.0, absorption=0.0, roughness=0.0, bottom=None,
                      samples=16, most=None):
    """Mean loss in dB in every decidecade band between two points, a horizontal distance in m apart.

    source and receiver are depths in m, depth is that of the water (None: no bottom), absorption is in dB per m for every
    band, and roughness is the standard deviation of the surface in m, a quarter of the significant wave height.
    """
    f = np.atleast_1d(np.asarray(frequency, float))
    fine = f[:, None] * 10.0 ** (0.1 * ((np.arange(samples) + 0.5) / samples - 0.5))  # equal steps of log f in the band
    k = 2.0 * pi * fine / c
    p = np.zeros(fine.shape, complex)
    if depth is None or not np.isfinite(depth):
        orders = [0]
    else:  # steep paths far away have lost their sound at the bottom
        most = most or int(min(max(6.0, distance / depth + 4.0), 60.0))
        orders = range(-most, most + 1)
    for m in orders:
        for sign in (1, -1):
            surfaces = abs(m) if sign > 0 else (m - 1 if m > 0 else 1 - m)
            z = (2.0 * m * depth if m else 0.0) + sign * source - receiver
            r = max(np.hypot(distance, z), 1.0)
            sine = abs(z) / r
            a = np.exp(1j * k * r) / r
            if surfaces:
                a = a * (-np.exp(-2.0 * (k * roughness * sine) ** 2)) ** surfaces
            if m:
                a = a * bottom_reflection(sine, c, bottom) ** abs(m)
            p += a * 10.0 ** (-np.atleast_1d(absorption)[:, None] * r / 20.0)
    return -10.0 * np.log10(np.maximum(np.mean(np.abs(p) ** 2, axis=1), 1e-30))
