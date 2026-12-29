"""Waves near the coast against the exact solution for a thin breakwater and against measured limits."""
import numpy as np
import pytest

from oceantwin_core.coastal import SATURATED, WaveMap, edge
from oceantwin_core.ocean import SeaState, WaveField, wave_number
from oceantwin_core.scenario import run_scenario
from oceantwin_core.world import Terrain, World


def flat(depth, north=400.0, east=400.0, spacing=4.0):
    n, e = np.arange(-north, north + 1, spacing), np.arange(-east, east + 1, spacing)
    return n, e, np.full((n.size, e.size), -float(depth))


def sommerfeld(k, r, angle, wave):
    """Wave height at a thin breakwater that reflects. Angles from the breakwater, the wave runs to wave + 180."""
    s = np.linspace(0.0, 1.0, 20001)

    def f(sigma):
        u = s * sigma
        inner = np.trapezoid(np.exp(-0.5j * np.pi * u ** 2), u) if hasattr(np, 'trapezoid') else np.trapz(np.exp(-0.5j * np.pi * u ** 2), u)
        return 0.5 * (1.0 + 1.0j) * (inner + 0.5 - 0.5j)
    a = 2.0 * np.sqrt(k * r / np.pi)
    # Penney and Price: the angle of the wave is measured from the shadow side.
    one = f(a * np.sin(0.5 * (angle - wave))) * np.exp(-1j * k * r * np.cos(angle - wave))
    two = f(-a * np.sin(0.5 * (angle + wave))) * np.exp(-1j * k * r * np.cos(angle + wave))
    return abs(one + two)


def test_edge_function():
    np.testing.assert_allclose(edge([-1e6, 0.0, 1e6]), [0.0, 0.5, 1.0], atol=1e-6)
    s = np.linspace(-3.0, 0.0, 50)
    assert np.all(np.diff(edge(s)) > 0)


def test_shelter_behind_a_breakwater(compare):
    """Waves from the north meet a breakwater that runs from the origin to the west."""
    n, e, h = flat(15.0)
    h[np.abs(n) < 3.0, :101] = 3.0
    states = [SeaState(1.0, 6.0, 0.0, spreading=0, components=20)]
    m = WaveMap(WaveField(states, 15.0), World(15.0, Terrain((n[0], e[0]), 4.0, h)), states)
    k = float(wave_number(np.array([2 * np.pi / 6.0]), 15.0)[0])
    ours, exact = [], []
    for r in (60.0, 120.0, 200.0, 300.0):
        for a in (30.0, 50.0, 70.0, 90.0, 110.0):  # 90 degrees is the line of the shadow
            t = np.radians(a)
            ours.append(float(m(-r * np.sin(t), -r * np.cos(t))))
            exact.append(sommerfeld(k, r, t, np.pi / 2))
    compare('Shelter behind a breakwater, rms', 'solution of Sommerfeld', np.sqrt(np.mean((np.array(ours) - exact) ** 2)), 0.08, 'of the wave height')
    assert float(m(300.0, 200.0)) == pytest.approx(1.0, abs=0.06)  # the open sea does not change


def test_height_follows_the_depth():
    """On a long beach the height first changes with the group velocity and then breaks."""
    n, e, h = flat(20.0)
    h[:] = np.minimum(-20.0 + 0.05 * (e + 400.0), 5.0)[None, :]
    states = [SeaState(2.0, 9.0, 270.0, spreading=0)]
    m = WaveMap(WaveField(states, 20.0), World(20.0, Terrain((n[0], e[0]), 4.0, h)), states)
    depth = -h[0]
    wet = depth > 0.4
    height = 2.0 * m(0.0, e[wet])
    assert np.all(height <= SATURATED * depth[wet] * 1.05 + 0.02)
    assert float(m(0.0, -390.0)) == pytest.approx(1.0, abs=0.02)
    assert np.all(m(0.0, e[depth < -0.5]) == 0.0)


def test_harbor_is_calm_for_the_boats():
    """The same boat moves much less behind the breakwater, in the simulation and not only in the picture."""
    def heave(effects):
        r = run_scenario({'name': 'x', 'duration': 60, 'seed': 3,
                          'ocean': {'seabed_depth': 12, 'waves': {'hs': 0.8, 'tp': 4, 'direction_from': 180}, 'coast_effects': effects},
                          'world': {'area': [-250, -250, 250, 250], 'structures': [
                              {'type': 'breakwater', 'points': [[-60, -230], [-60, 230]], 'width': 8, 'height': 4}]},
                          'vehicles': [{'name': 'boat', 'model': 'otter', 'start': [0, 0, 0]}]})
        return r.vehicles['boat']['position'][:, 2].std()
    assert heave(True) < 0.35 * heave(False)
