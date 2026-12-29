"""Resistance of a displacement ship in calm water from its main dimensions.

J. Holtrop, A statistical re-analysis of resistance and propulsion data, International Shipbuilding Progress 31(363), 1984, for Froude
numbers up to 0.4, with the friction line of the ITTC of 1957 and the other formulas of J. Holtrop and G.G.J. Mennen, An approximate
power prediction method, International Shipbuilding Progress 29(335), 1982. The method is a regression over model tests and trials of merchant ships,
tugs, trawlers and similar hulls. It does not know the details of a hull.
"""
from math import cos, exp, log10, sqrt

import numpy as np


def friction(speed, length, rho=1025.0, viscosity=1.188e-6):
    """Friction coefficient of the ITTC-1957 line."""
    return 0.075 / (log10(max(speed * length / viscosity, 1e5)) - 2.0) ** 2


def holtrop(speed, length, beam, draft, volume, midship, waterplane, lcb=0.0, transom=0.0, entrance=None, wetted=None, stern=0.0,
            bulb=None, rho=1025.0, g=9.81, viscosity=1.188e-6, parts=False):
    """Resistance in N at a speed in m/s, bare hull.

    length: of the waterline in m. midship, waterplane: coefficients. lcb: center of buoyancy in percent of the length before its middle.
    transom: area of the transom under water in m^2 at rest. entrance: half angle of the waterline at the bow in degrees.
    wetted: wetted surface in m^2. stern: -10 for V-shaped, 10 for U-shaped sections of the stern. bulb: area of a bulb at the bow in
    m^2 and the height of its center above the keel. parts: also give each part.
    """
    L, B, T, V = length, beam, draft, max(float(speed), 1e-3)
    cb = volume / (L * B * T)
    cp, fn = cb / midship, V / sqrt(g * L)
    run = L * (1.0 - cp + 0.06 * cp * lcb / (4.0 * cp - 1.0))
    nose, height = bulb or (0.0, 0.0)
    height = min(height, 0.6 * T)
    S = wetted or L * (2.0 * T + B) * sqrt(midship) * (0.453 + 0.4425 * cb - 0.2862 * midship - 0.003467 * B / T + 0.3696 * waterplane) + 2.38 * nose / cb
    c2 = exp(-1.89 * sqrt(0.56 * nose ** 1.5 / (B * T * (0.31 * sqrt(nose) + T - height))))
    form = 0.93 + 0.487118 * (1.0 + 0.011 * stern) * (B / L) ** 1.06806 * (T / L) ** 0.46106 * (L / run) ** 0.121563 \
        * (L ** 3 / volume) ** 0.36486 * (1.0 - cp) ** -0.604247
    if entrance is None:
        entrance = 1.0 + 89.0 * exp(-(L / B) ** 0.80856 * (1.0 - waterplane) ** 0.30484 * (1.0 - cp - 0.0225 * lcb) ** 0.6367
                                    * (run / B) ** 0.34574 * (100.0 * volume / L ** 3) ** 0.16302)
    c7 = 0.229577 * (B / L) ** (1.0 / 3.0) if B / L < 0.11 else B / L if B / L < 0.25 else 0.5 - 0.0625 * L / B
    c1 = 2223105.0 * c7 ** 3.78613 * (T / B) ** 1.07961 * (90.0 - entrance) ** -1.37565
    c5 = 1.0 - 0.8 * transom / (B * T * midship)
    c16 = 8.07981 * cp - 13.8673 * cp ** 2 + 6.984388 * cp ** 3 if cp < 0.8 else 1.73014 - 0.7067 * cp
    m1 = 0.0140407 * L / T - 1.75254 * volume ** (1.0 / 3.0) / L - 4.79323 * B / L - c16
    slender = L ** 3 / volume
    c15 = -1.69385 if slender < 512.0 else 0.0 if slender > 1726.91 else -1.69385 + (L / volume ** (1.0 / 3.0) - 8.0) / 2.36
    wavy = 1.446 * cp - 0.03 * min(L / B, 12.0) if L / B < 12.0 else 1.446 * cp - 0.36
    m4 = c15 * 0.4 * exp(-0.034 * fn ** -3.29)
    wave = c1 * c2 * c5 * volume * rho * g * exp(m1 * fn ** -0.9 + m4 * cos(wavy / fn ** 2))
    q = 0.5 * rho * V * V
    skin = q * S * friction(V, L, rho, viscosity)
    ft = V / sqrt(2.0 * g * transom / (B + B * waterplane)) if transom > 0.0 else np.inf
    back = q * transom * 0.2 * max(1.0 - 0.2 * ft, 0.0)
    rough = 0.006 * (L + 100.0) ** -0.16 - 0.00205 + 0.003 * sqrt(L / 7.5) * cb ** 4 * c2 * (0.04 - min(T / L, 0.04))
    allowance = q * S * max(rough, 0.0)
    depth = 0.56 * sqrt(nose) / (T - 1.5 * height) if nose else 0.0  # pressure of the bulb near the surface
    fni = V / sqrt(g * (T - height - 0.25 * sqrt(nose)) + 0.15 * V * V)
    swell = 0.11 * exp(-3.0 * depth ** -2) * fni ** 3 * nose ** 1.5 * rho * g / (1.0 + fni ** 2) if nose else 0.0
    total = skin * form + wave + swell + back + allowance
    if not parts:
        return total
    return {'total': total, 'friction': skin, 'form': form, 'wave': wave, 'bulb': swell, 'transom': back, 'allowance': allowance, 'entrance': entrance, 'wetted': S}

