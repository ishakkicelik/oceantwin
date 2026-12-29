"""Waves that turn in shallow water against the law of Snell, a table of the Coastal Engineering Manual and an exact solution."""
from types import SimpleNamespace

import numpy as np
import pytest

from oceantwin_core.coastal import WaveMap
from oceantwin_core.ocean import SeaState, WaveField, wave_number
from oceantwin_core.refraction import Refraction, flux, phase, sides
from oceantwin_core.scenario import run_scenario
from oceantwin_core.world import World


def plane(periods, directions):
    """Waves of 1 m amplitude that come from deep water. directions: where they run to, in rad from north to east."""
    omega, beta = 2.0 * np.pi / np.asarray(periods, float), np.asarray(directions, float)
    return SimpleNamespace(omega=omega, k=omega ** 2 / 9.81, beta=beta, cn=np.cos(beta), ce=np.sin(beta), a=np.ones(omega.size))


def beach(slope=0.12, deep=110.0, spacing=6.0, turned=0.0, size=(120, 160)):
    """A straight beach. turned: angle in rad between the lines of the same depth and the grid."""
    n, e = np.meshgrid(spacing * np.arange(size[0]), spacing * np.arange(size[1]), indexing='ij')
    across = e * np.cos(turned) + n * np.sin(turned)
    return n, e, np.minimum(slope * across - deep, 3.0)


# Coastal Engineering Manual, EM 1110-2-1100, part II, chapter 3, table II-3-1: waves of 15 s and 1 m on a straight coast.
# Depth in m, then angle in deg and height in m for the angles 0, 15 and 45 deg in deep water
MANUAL = {100: (0.0, 0.94, 14.3, 0.94, 42.4, 0.92), 50: (0.0, 0.91, 12.0, 0.91, 34.5, 0.85), 20: (0.0, 1.00, 8.4, 0.99, 23.4, 0.88),
          10: (0.0, 1.14, 6.1, 1.12, 16.8, 0.98), 4: (0.0, 1.39, 3.9, 1.37, 10.8, 1.18)}


def test_table_of_the_coastal_engineering_manual(compare):
    angles = np.radians([0.0, 15.0, 45.0])
    waves = plane([15.0] * 3, 0.5 * np.pi - angles)
    _, _, ground = beach()
    r = Refraction(waves, ground, (0.0, 0.0), 6.0)
    for depth, row in MANUAL.items():
        _, kr, k, cn, ce = r.at(360.0, (110.0 - depth) / 0.12)
        q = 2.0 * k * depth
        group = 0.5 * waves.omega / k * (1.0 + q / np.sinh(q))
        height = kr * np.sqrt(0.5 * 9.81 / waves.omega / group)
        source = 'table II-3-1, Coastal Engineering Manual'
        compare('Waves on a beach: direction', source, np.degrees(np.arctan2(cn, ce)) - row[::2], 0.7, 'deg')
        compare('Waves on a beach: height', source, height - row[1::2], 0.025, 'of the wave height')


@pytest.mark.parametrize('turned', [0.0, 25.0, 60.0])
def test_law_of_snell_on_a_slanting_coast(turned):
    """k sin(theta) stays the same and the energy flux between two rays, too, also when the coast is not along the grid."""
    turned = np.radians(turned)
    angles = np.radians([-40.0, -10.0, 20.0, 40.0])
    # The waves run toward the shore, the direction across the lines of the same depth is (sin, cos) of turned.
    waves = plane([9.0, 7.0, 8.0, 10.0], 0.5 * np.pi - turned - angles)
    n, e, ground = beach(0.05, 40.0, 5.0, turned, (170, 170))
    r = Refraction(waves, ground, (0.0, 0.0), 5.0)
    checked = 0
    for north, east in np.random.default_rng(1).uniform(60.0, 780.0, (60, 2)):
        depth = 40.0 - 0.05 * (east * np.cos(turned) + north * np.sin(turned))
        if depth < 4.0:
            continue
        checked += 1
        _, kr, k, cn, ce = r.at(north, east)
        np.testing.assert_allclose(k, wave_number(waves.omega, depth), rtol=0.02)
        side = cn * np.cos(turned) - ce * np.sin(turned)
        np.testing.assert_allclose(k * side, waves.k * np.sin(angles), atol=0.02 * waves.k.max())
        exact = np.sqrt(np.cos(angles) / np.sqrt(1.0 - (waves.k * np.sin(angles) / k) ** 2))
        np.testing.assert_allclose(kr, exact, atol=0.03)
    assert checked > 15


def test_round_shoal_against_the_exact_rays(compare):
    """Where the speed falls linearly to the middle, the rays are logarithmic spirals.

    With k = k0 R / r, k r is constant, so (law of Snell for circles) a ray keeps its angle to the radius. It enters the circle
    at the angle psi from the front, turns by tan(psi) ln(R / r) and has the phase k0 R (ln(R / r) / cos(psi) - cos(psi)).
    """
    R, h = 100.0, 1.0
    x = np.arange(-130.0, 131.0, h)
    n, e = np.meshgrid(x, x, indexing='ij')
    radius = np.maximum(np.hypot(n, e), 5.0)
    k0 = np.array([0.1])  # the wave runs to the east
    k = (k0 * np.maximum(R / radius, 1.0))[..., None]
    fixed = np.zeros(k.shape, bool)
    fixed[:, 0] = True
    S = phase(k, h, np.zeros(k.shape), fixed)
    G = flux(S, fixed, np.ones(k.shape))
    ours, exact, height = [], [], []
    for part in (0.8, 0.6, 0.45):
        for psi in np.radians([-45.0, -20.0, 0.0, 20.0, 45.0]):
            log = np.log(1.0 / part)
            angle = np.pi - psi - np.tan(psi) * log
            i, j = (int(round(v + 130.0)) for v in (part * R * np.sin(angle), part * R * np.cos(angle)))
            north, east = x[i], x[j]
            ours.append(S[i, j, 0] - S[130, 0, 0] - k0[0] * 130.0)
            # to the point of the grid that is next to the exact one
            step = np.array([north - part * R * np.sin(angle), east - part * R * np.cos(angle)])
            way = angle + np.pi + psi  # direction of the ray: psi beside the one to the middle
            way = np.array([np.sin(way), np.cos(way)])
            exact.append(k0[0] * R * (log / np.cos(psi) - np.cos(psi)) + k0[0] / part * float(way @ step))
            height.append((np.sqrt(G[i, j, 0]), np.sqrt(1.0 / part / (1.0 + log / np.cos(psi) ** 2))))
    # the waves have turned through more than 15 rad
    compare('Waves on a round shoal: phase', 'exact rays, logarithmic spirals', np.subtract(ours, exact), 0.12, 'rad')
    height = np.array(height)
    np.testing.assert_allclose(height[:, 0], height[:, 1], rtol=0.06)


def coast(line, **ocean):
    world = World.from_config({'coast': {'line': line, 'land': 'right', 'slope': 0.05, 'roughness': 0.0}, 'area': [-350, -400, 350, 250]}, 14.0)
    states = [SeaState(1.0, 7.0, 270.0, spreading=0, components=20)]
    field = WaveField(states, 14.0, **ocean)
    field.local = WaveMap(field, world, states)
    return world, field


def test_headland_gathers_the_waves_and_a_bay_spreads_them():
    def height(line):
        world, field = coast(line)
        east = np.linspace(-100.0, 200.0, 400)
        at = east[np.argmin(np.abs(world.height(0 * east, east) + 3.0))]  # 3 m of water in the middle of the coast
        return float(np.sqrt(np.sum((field.a * field.bend.phase(0.0, at)[1]) ** 2)))
    north = np.linspace(-300.0, 300.0, 41)
    straight, bay, headland = (height(np.column_stack([north, 100.0 + a * np.cos(2.0 * np.pi * north / 600.0)]).tolist()) for a in (0.0, 50.0, -50.0))
    assert 0.4 * straight < bay < 0.85 * straight and headland > 1.05 * straight


def test_flow_belongs_to_the_surface():
    """The turned surface, its slope and the flow below it agree, and the waves have the length of the local depth."""
    world, field = coast([[-300, 60], [-100, 80], [0, 160], [100, 90], [300, 60]])
    d, rows = 0.05, []
    for north, east in ((-60.0, -40.0), (20.0, 20.0), (90.0, -100.0), (0.0, 60.0)):
        a, k, cn, ce, angle, depth = field.at(north, east, 12.0)
        slope = [(field.elevation(north + p, east + q, 12.0) - field.elevation(north - p, east - q, 12.0)) / (2.0 * d) for p, q in ((d, 0.0), (0.0, d))]
        rows += [(s, float(-(a * k * c) @ np.sin(angle))) for s, c in zip(slope, (cn, ce))]
        assert depth == pytest.approx(-float(world.height(north, east)), abs=0.4)
        big = field.a > 0.3 * field.a.max()
        np.testing.assert_allclose(k[big], wave_number(field.omega[big], depth), rtol=0.05)
        # the surface rises as fast as the water in it
        rise = (field.elevation(north, east, 12.0 + d) - field.elevation(north, east, 12.0 - d)) / (2.0 * d)
        assert field.flow(np.array([north, east, 0.0]), 12.0)[0][2] == pytest.approx(-rise, abs=0.02)
    rows = np.array(rows)
    np.testing.assert_allclose(rows[:, 0], rows[:, 1], atol=0.012)


def test_deep_water_does_not_turn_the_waves():
    ground = np.full((40, 40), -200.0)
    ground[:, 20:] = -150.0
    assert not Refraction(plane([6.0], [0.3]), ground, (0.0, 0.0), 5.0).active


def test_boat_feels_the_turned_waves():
    """Waves along a beach turn toward it, so a boat that lies parallel to them in deep water rolls near the beach."""
    def roll(east):
        cfg = {'duration': 60, 'ocean': {'seabed_depth': 14, 'waves': {'hs': 0.6, 'tp': 7.0, 'direction_from': 200, 'spreading': 0}},
               'world': {'coast': {'line': [[-400, 100], [400, 100]], 'land': 'right', 'slope': 0.05, 'roughness': 0}, 'area': [-350, -400, 350, 250]},
               'vehicles': [{'name': 'boat', 'model': 'survey_boat', 'start': [0, east, 0], 'heading': 20.0, 'mission': {'type': 'hold'}}]}
        d = run_scenario(cfg).vehicles['boat']
        sim = np.array(d['euler'])[200:]
        return np.std(sim[:, 0]) / max(np.std(sim[:, 1]), 1e-6)
    assert roll(45.0) > 1.5 * roll(-350.0)


@pytest.mark.parametrize('direction', [0.0, 30.0, 90.0, 200.0])
def test_exactly_flat_ground_keeps_the_phase_at_the_sides(direction):
    w, h, k = 2.0 * np.pi / 7.0, 14.0, 0.1
    for _ in range(200):
        k = w * w / (9.81 * np.tanh(k * h))
    cn, ce = np.array([np.cos(np.radians(direction))]), np.array([np.sin(np.radians(direction))])
    start, fixed, height = sides(np.full((60, 60), h), np.full((60, 60, 1), k), np.array([k]), cn, ce, 8.0)
    n, e = np.meshgrid(8.0 * np.arange(60), 8.0 * np.arange(60), indexing='ij')
    assert fixed.sum() >= 60
    assert np.abs((start[..., 0] - k * (n * cn + e * ce))[fixed[..., 0]]).max() < 1e-6 and np.allclose(height, 1.0)
