"""The ship models must give the same numbers as osv.m, container.m and clarke83.m of MSS.

osv.m is the file of November 2025. The newer one has other equations, see the book.
"""
from pathlib import Path

import numpy as np

from oceantwin_core import hydrodynamics as hd
from oceantwin_core import load_vehicle, ocean
from oceantwin_core.frames import rotation_from_euler
from oceantwin_core.simulator import Simulator
from test_maneuvers import ship_of_2025

D = dict(np.load(Path(__file__).parent / 'data' / 'ships.npz'))
MSS = {'coefficients': 'mss', 'max_rudder_deg': 10.0, 'max_rudder_rate_deg': 5.0, 'rudder_time_constant': 1.0}


def close(a, b, tol):
    assert np.max(np.abs(a - b) / np.maximum(1.0, np.abs(b))) < tol


def test_supply_vessel(compare):
    """200 random states with a current."""
    ship = ship_of_2025()
    close(ship.mass_matrix, D['osv_M'], 1e-12)
    for k in range(D['osv_x'].shape[1]):
        x, sea = D['osv_x'][:, k], ocean.Ocean()
        sea.current.mean = D['osv_V'][k] * np.array([np.cos(D['osv_b'][k]), np.sin(D['osv_b'][k])])
        R = rotation_from_euler(*x[9:])
        ship.apply(D['osv_u'][:4, k], D['osv_u'][4:, k])
        got = ship.acceleration(0.0, x[:6], x[6:9], R, sea)
        want = D['osv_dx'][:6, k]
        compare('Supply vessel: acceleration at 200 random states', 'osv.m of MSS, November 2025', (got - want) / np.maximum(1.0, np.abs(want)), 1e-9, 'relative')


def test_supply_vessel_turn():
    """A turn of 200 s with fixed thrusters."""
    ship = ship_of_2025()
    u = D['osv_traj_u']
    ship.actuate = lambda step, dt: ship.apply(u[:4], u[4:])
    sim = Simulator(ship, dt=0.02, velocity=(4, 0, 0, 0, 0, 0))
    for k in range(1, 201):
        for _ in range(50):
            sim.step()
        close(sim.position, D['osv_traj'][6:9, k], 1e-5)
        close(sim.nu, D['osv_traj'][:6, k], 1e-6)


def test_container_ship(compare):
    """200 random states: horizontal motion, roll, rudder and shaft."""
    ship = load_vehicle('container_ship', stability='linear', **MSS)
    for k in range(D['con_x'].shape[1]):
        u, v, r, _, _, _, p, phi, delta, n = D['con_x'][:, k]
        dx = D['con_dx'][:, k]
        got = ship.horizontal(u, v, r, p, phi, delta, n)
        want = np.array([dx[0], dx[1], dx[2], dx[6]])
        np.testing.assert_allclose(got, want, rtol=1e-10, atol=1e-14)
        compare('Container ship: acceleration at 200 random states', 'container.m of MSS', (got - want) / np.maximum(1e-4, np.abs(want)), 1e-9, 'relative')
        np.testing.assert_allclose(ship.actuator_rates(delta, n, D['con_u'][:, k]), dx[8:], rtol=1e-10, atol=1e-14)


def test_added_mass_estimate():
    """Sway and yaw after Clarke et al. (1983)."""
    L, B, T, block = D['clarke_dim']
    rho = 1025.0
    m = rho * block * L * B * T
    M = hd.ship_added_mass(L, B, T, block, m, m * np.array([9.0, 40.0, 40.0]) ** 2, rho)
    want = D['clarke_M'] - np.diag([m, m, m * 40.0 ** 2])
    np.testing.assert_allclose(M[np.ix_([0, 1, 5], [0, 1, 5])], 0.5 * (want + want.T), rtol=1e-9, atol=1e-3)
    # clarke83.m adds 1 mm/s to the speed of 7 m/s.
    np.testing.assert_allclose(7.001 * hd.clarke_damping(L, B, T, block), D['clarke_N'][1:, 1:], rtol=1e-9)


def test_long_waves_carry_the_hull_and_short_waves_cancel():
    sea = ocean.WaveField([ocean.SeaState(hs=2.0, tp=30.0, spreading=0, components=1)], seed=1)
    x, t = np.array([40.0, 7.0, 0.0]), 3.0
    _, _, _, pose, _ = sea.hull(x, 0.3, np.zeros(3), (4.0, 1.2, 0.3), t)
    assert abs(pose[0] + sea.elevation(x[0], x[1], t)) < 0.01
    ahead = x[:2] + 0.5 * np.array([np.cos(0.3), np.sin(0.3)])
    slope = 2.0 * (sea.elevation(*ahead, t) - sea.elevation(x[0], x[1], t))
    assert abs(pose[2] - slope) < 2e-4
    short = ocean.WaveField([ocean.SeaState(hs=2.0, tp=4.0, spreading=0, components=1)], seed=1)
    _, _, _, pose, _ = short.hull(x, short.beta[0], np.zeros(3), (175.0, 25.0, 8.5), t)
    assert np.all(np.abs(pose) < 0.03)
