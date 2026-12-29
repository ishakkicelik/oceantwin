"""Waves and flow that the vehicles make: theory, conservation of energy and the effect on other vehicles."""
import numpy as np
import pytest

from oceantwin_core.agent import Agent
from oceantwin_core.ocean import Ocean
from oceantwin_core.simulator import Simulator
from oceantwin_core.vehicles import load_vehicle
from oceantwin_core.wake import measured_height, Hull, Neighbors, WaveTable, bow_wave, critical_froude, induced, shallow_resistance, sinkage
from oceantwin_core.world import World

G = 9.81


def test_wake_angle():
    """19.47 deg in deep water, wider near the critical speed, arcsin(1/Fh) above it."""
    deep = WaveTable(5.0, np.inf, 20.0, 5.0, 1.5)
    assert np.degrees(np.arctan(deep.edge)) == pytest.approx(np.degrees(np.arcsin(1 / 3)), abs=0.01)
    angle = [np.degrees(np.arctan(WaveTable(f * np.sqrt(G * 5.0), 5.0, 20.0, 5.0, 1.5).edge)) for f in (0.4, 0.7, 0.9, 0.97)]
    assert angle[0] == pytest.approx(19.47, abs=0.2) and np.all(np.diff(angle) > 0.5) and angle[-1] > 35.0
    for f in (1.3, 2.0):
        fast = WaveTable(f * np.sqrt(G * 5.0), 5.0, 20.0, 5.0, 1.5)
        assert np.degrees(np.arctan(fast.edge)) == pytest.approx(np.degrees(np.arcsin(1 / f)), abs=0.6)
        assert np.all(fast.rows[:, 2:4] == 0.0)  # no transverse waves


@pytest.mark.parametrize('froude', [0.25, 0.32, 0.45])
def test_wave_energy_equals_the_resistance_of_michell(froude, compare):
    """The energy of the waves behind a parabolic hull against the integral of Michell (1898)."""
    L, B, T = 30.0, 3.0, 1.5
    U = froude * np.sqrt(G * L)
    table = WaveTable(U, np.inf, L, 2.0 / 3.0 * B * T, T)
    psi = np.linspace(0.0, 1.5, 20001)
    waves = np.pi / 2 * 1025 * U ** 2 * 2 * np.trapezoid(table.amplitude(psi) ** 2 * np.cos(psi) ** 3, psi)
    # Independent: P and Q by quadrature of the slope of the hull
    x, wx = np.polynomial.legendre.leggauss(80)
    z, wz = np.polynomial.legendre.leggauss(40)
    x, wx, z, wz = 0.5 * L * x, 0.5 * L * wx, -0.5 * T * (1 - z), 0.5 * T * wz
    lam = np.cosh(np.linspace(0.0, 3.2, 3000))
    K = G / U ** 2
    slope, depth = -4.0 * B / L ** 2 * x, 1.0 - (z / T) ** 2
    J = (np.exp(1j * K * np.outer(lam, x)) @ (wx * slope)) * (np.exp(K * np.outer(lam ** 2, z)) @ (wz * depth))
    s = np.linspace(0.0, 3.2, 3000)  # lambda = cosh(s) removes the root in the denominator
    michell = 4 * 1025 * G ** 2 / (np.pi * U ** 2) * np.trapezoid(np.abs(J) ** 2 * lam ** 2, s)
    compare('Energy of the ship waves before the scaling', 'wave resistance integral of Michell', waves / michell - 1.0, 0.01, 'relative')


@pytest.mark.parametrize('speed, depth, length, area, draft', [(9.0, 60.0, 83.0, 88.0, 5.0), (6.0, np.inf, 83.0, 88.0, 5.0),
                                                               (5.0, np.inf, 12.0, 1.2, 0.8), (5.0, 4.0, 12.0, 1.2, 0.8)])
def test_waves_against_the_full_integral(speed, depth, length, area, draft, monkeypatch, compare):
    """Along lines beside the track, through the edge of the wake, where the first waves of a ship arrive."""
    monkeypatch.setattr('oceantwin_core.wake.STEEPEST', np.inf)
    t = WaveTable(speed, depth, length, area, draft)
    assert t.split
    psi = np.linspace(-1.32, 1.32, 20001)
    k = t.wave_number(psi)
    A = t.amplitude(np.abs(psi)) * np.clip((14.0 - 1.0 / np.cos(psi) ** 2) / 4.0, 0.0, 1.0)  # the shortest waves are left out
    for beside, error in ((0.18, 0.2), (0.5, 0.13), (1.0, 0.13), (2.0, 0.12)):
        y = beside * length
        x = np.linspace(0.5 * length + 2.0 * speed ** 2 / G, 1.6 * y / t.edge + 2.0 * length, 70)
        exact = np.array([np.trapezoid(A * np.sin(k * (a * np.cos(psi) - y * np.sin(psi))), psi) for a in x])
        near = np.array([sum(w * np.sin(p) for w, _, _, p in t.at(a, y)) for a in x])
        many = sum(w * np.sin(p) for w, _, _, p in t.many(x, np.full(x.size, y)))
        np.testing.assert_allclose(near, many, atol=1e-6)
        rms = np.sqrt(np.mean((near - exact) ** 2) / np.mean(exact ** 2))
        assert rms < error, beside
        compare('Ship waves beside the track, rms', 'direct integration of the wave integral', rms, 0.2, 'of the rms wave')
        assert abs(np.ptp(near) - np.ptp(exact)) < 0.08 * np.ptp(exact)


def test_height_formula_against_the_printed_example(compare):
    """Table 7 of ERDC/CHL CHETN-IX-46: a container ship of 611 ft in Charleston at 10 knots makes 1.8 inches at 975 ft.

    The report does not print its block coefficient and entrance length, so typical values stand here.
    """
    foot = 0.3048
    h = measured_height((10.0 * 1.688 + 1.7) * foot, 611.4 * foot, 30.1 * foot, 0.7, 0.42 * 611.4 * foot, 45.0 * foot)
    ours = h * (975.0 / 611.4) ** (-1.0 / 3.0) / (foot / 12.0)
    compare('Height of the waves of a container ship', 'printed example, ERDC/CHL CHETN-IX-46', ours / 1.78 - 1.0, 0.25, 'relative')


@pytest.mark.parametrize('name, speed', [('supply_vessel', 3.0), ('supply_vessel', 5.0), ('container_ship', 4.5), ('container_ship', 7.0),
                                         ('container_ship', 11.0), ('survey_boat', 2.0), ('survey_boat', 3.0), ('otter', 2.0)])
def test_ship_waves_are_not_higher_than_measured(name, speed):
    """The surface one ship length beside the track, crest to trough, against Kriebel and Seelig (2005)."""
    h = moving(name, speed)
    L, most = h.length, measured_height(speed, h.length, h.draft, h.block, h.entrance)
    x = np.linspace(-7.0 * L, -0.5 * L, 2500)
    z = np.array([sum(w[0] * np.cos(w[4]) for w in h.waves(a, L, 0.0)) for a in x])
    n = max(int(0.7 * 2 * np.pi * speed ** 2 / G / (x[1] - x[0])), 3)
    height = max(np.ptp(z[i:i + n]) for i in range(0, len(z) - n, max(n // 6, 1)))
    assert height < 1.1 * most + 0.005
    if name != 'otter':  # the theory alone gives more, so the waves have exactly the measured height
        assert height > 0.8 * most - 0.005


def moving(name, speed=None, position=(0.0, 0.0, 0.0), depth=np.inf, run=2000.0):
    h = Hull(load_vehicle(name))
    v = np.array([speed, 0.0])
    h.update(position, v, np.zeros(2), 0.0, depth, 0.0)
    h.run = run
    return h


@pytest.mark.parametrize('name', ['otter', 'survey_boat', 'supply_vessel', 'container_ship', 'remus100', 'bluerov2_heavy'])
def test_every_vehicle_makes_waves(name):
    v = load_vehicle(name)
    speed = {'otter': 1.5, 'survey_boat': 3.0, 'supply_vessel': 6.0, 'container_ship': 8.0}.get(name, 1.5)
    h = moving(name, speed, (0.0, 0.0, 0.0 if v.on_surface else 0.35))
    x = np.linspace(-6.0, -0.7, 200) * max(h.length, 2 * np.pi * speed ** 2 / G)
    o = Ocean()
    o.neighbors = Neighbors(load_vehicle('otter'))
    o.neighbors.others = [h]
    z = o.elevation(x, 0.0 * x + 0.1, 0.0)
    assert 1e-4 < np.abs(z).max() < 0.08 * speed ** 2
    assert np.abs(o.elevation(np.array([5.0 + h.length, -h.length]), np.array([0.0, 3.0 * h.length]), 0.0)).max() == 0.0


def test_bow_wave_lifts_the_boat_beside_the_ship():
    """The surface has the height of bow_wave() at the hull and falls outwards. A boat beside the bow rises and is pushed away."""
    h = moving('supply_vessel', 8.0)
    z, crest, _ = h.bow
    x = np.linspace(0.0, 45.0, 400)
    nose = np.clip(2.0 * x / h.length, 0.0, 1.0)
    assert h.bow_surface(x, 0.5 * h.beam * (1.0 - nose ** 2), 0.0).max() == pytest.approx(z, rel=0.01)
    height = [h.bow_surface(x, 0.0 * x + y, 0.0).max() for y in (9.0, 14.0, 19.0, 40.0)]
    assert np.all(np.diff(height) < 0.0) and height[2] < 0.25 * z and height[-1] == 0.0
    boat = Neighbors(load_vehicle('survey_boat'))
    boat.others = [h]
    boat._bow_waves(np.array([25.0, 12.0, 0.0]), 1.0, 0.0, 0.0, 658.0)
    assert boat.pose[0] < -0.3 and boat.pose[1] > 0.0 and boat.force[1] > 0.0  # up, the side to the ship up, away from the ship


def test_velocity_of_the_waves_belongs_to_their_surface():
    o = Ocean()
    o.neighbors = Neighbors(load_vehicle('otter'), {'suction': False})
    o.neighbors.others = [moving('survey_boat', 2.6)]  # its waves have a smooth height across the wake
    p, e = np.array([-14.0, 3.5, 0.0]), 1e-3
    v, local, g = o.flow(p, 2.0)
    ship, times = o.neighbors.others[0], np.linspace(0.0, 4.0, 41)
    up = np.array([-o.flow(p, t)[0][2] for t in times])
    rate = []
    for t in times:  # the height of a wave changes slowly along its way, this belongs not to the motion of the water
        before, now, after = (np.array(ship.waves(p[0], p[1], t + x)) for x in (-e, 0.0, e))
        seen = now[:, 0] > 0.1 * now[:, 0].max()  # the shortest waves fade out where the table of the angles ends
        np.testing.assert_allclose((before[seen, 4] - after[seen, 4]) / (2 * e), now[seen, 2], rtol=2e-2)  # frequency
        rate.append(now[:, 0] @ (np.cos(after[:, 4]) - np.cos(before[:, 4])) / (2 * e))
    assert np.ptp(rate) > 0.05
    np.testing.assert_allclose(up, rate, atol=0.01 * np.ptp(rate))
    d = np.array([1.0, 1.0, 0.0]) * e
    np.testing.assert_allclose(local, (o.flow(p, 2.0 + e)[0] - o.flow(p, 2.0 - e)[0]) / (2 * e), atol=0.05 * np.abs(local).max())
    np.testing.assert_allclose(g @ d / e, (o.flow(p + d, 2.0)[0] - o.flow(p - d, 2.0)[0]) / (2 * e), atol=0.2 * np.abs(g).max())  # the waves are plane near a point
    assert np.linalg.norm(o.flow([-14.0, 3.5, 1.0], 2.0)[0]) < 0.35 * np.linalg.norm(v)


def test_flow_around_a_hull_conserves_water():
    h = moving('container_ship', 7.0)
    p, q = h.sources(0.0)
    assert abs(q.sum()) < 1e-9 * np.abs(q).sum()
    v, g = induced(np.array([[30.0, 60.0, 5.0]]), p, q, 0.0, True)
    assert abs(np.trace(g[0])) < 1e-9 * np.abs(g).max() and np.allclose(g[0], g[0].T)
    # Far away it is the flow of a dipole of twice (double body) speed times volume
    far = np.array([[0.0, 3000.0, 0.0]])
    assert induced(far, p, q, 0.0)[0, 0] == pytest.approx(-2 * 7.0 * h.volume / (4 * np.pi * 3000.0 ** 3), rel=0.01)


def test_wall_pulls_a_moving_hull():
    """Far from the wall the force is that between two equal dipoles, and it grows towards the wall."""
    v = load_vehicle('container_ship')
    near = Neighbors(v)
    h = near.hull
    sim = Simulator(v, Ocean(), 0.02, velocity=(7.0, 0, 0, 0, 0, 0))
    sim.ocean.world = World(None, None, [{'type': 'quay', 'from': [-9000, 900], 'to': [9000, 900], 'width': 30, 'land': 'right'}])
    force = []
    for d in (900.0, 120.0, 60.0, 30.0):
        near.reset()
        near._find_walls = lambda *a, d=d: np.array([np.full(h.x.size, np.inf), np.full(h.x.size, d)])
        near.s = {**near.s, 'shallow': False, 'slamming': False}
        near.update(sim)
        force.append(near.force.copy())
    dipole = 3 * 1025 * (7.0 * h.volume) ** 2 / (4 * np.pi * (2 * 900.0) ** 4) * 2.0  # the image is a double body
    assert force[0][1] == pytest.approx(dipole, rel=0.03)
    y = [f[1] for f in force]
    assert np.all(np.diff(y) > 0) and abs(force[2][5]) < 1e-6 * y[2] * h.length
    print('suction at 60 m and 30 m from a wall in kN', y[2] / 1e3, y[3] / 1e3)


def test_squat_and_critical_speed():
    # Container ship at 7 m/s in 11 m of water, worked by hand from eqs. (1) to (4) of Ha and Gourlay
    f2 = 49.0 / (G * 11.0)
    expected = 1.562 * 21222.0 / 175.0 ** 2 * f2 / np.sqrt(1 - f2)
    bow, stern = sinkage(7.0, 11.0, 175.0, 21222.0, 0.56)
    assert bow == pytest.approx(expected) and 0.4 < bow < 0.8 and stern < bow
    assert sinkage(7.0, 11.0, 175.0, 21222.0, 0.56, 0.15)[0] > 1.3 * bow  # deeper in a channel
    assert critical_froude(0.0) == pytest.approx(1.0)
    assert shallow_resistance(1.0, 1e6) < 1e-6 and shallow_resistance(1.0, 1.2) == pytest.approx(0.57 / 1.2 ** 1.79)


def test_bow_wave():
    z, x, unsteady = bow_wave(3.0, 0.3, np.tan(np.radians(15)))
    F = 3.0 / np.sqrt(G * 0.3)
    assert z == pytest.approx(9.0 / G * 2.2 / (1 + F) * np.tan(np.radians(15)) / np.cos(np.radians(15)))
    assert x > 0 and not unsteady
    assert bow_wave(0.5, 0.3, 0.9)[2] and bow_wave(0.5, 0.3, 0.9)[0] == pytest.approx(0.125 / G)  # a blunt bow at low speed


def pair(first, second, ocean=None, seconds=20.0, world=None, dt=0.02):
    a = {c['name']: Agent(c, ocean or {}, 0, dt, world) for c in (first, second)}
    log = []
    for _ in range(int(seconds / dt)):
        for v in a.values():
            v.step(a)
        s = a[second['name']].sim
        log.append([*s.position, *s.euler, *s.nu, *(s.ocean.neighbors.force if s.ocean.neighbors else np.zeros(6))])
    return a, np.array(log)


@pytest.mark.parametrize('model,at', [('otter', [-90.0, 28.0, 0.0]), ('survey_boat', [-90.0, 28.0, 0.0]), ('bluerov2_heavy', [-90.0, 28.0, 2.0])])
def test_ship_waves_shake_other_vehicles(model, at):
    ship = {'name': 'ship', 'model': 'supply_vessel', 'start': [-180, 0, 0], 'heading': 0, 'initial_speed': 6.0,
            'mission': {'type': 'follow', 'points': [[-180, 0, 0], [900, 0, 0]], 'speed': 6.0}}
    boat = {'name': 'boat', 'model': model, 'start': at, 'mission': {'type': 'hold'}}
    moves = [np.std(pair(ship, boat, {'vehicle_effects': on}, 55.0)[1][1000:, 2]) for on in (True, False)]
    assert moves[0] > (0.002 if model == 'bluerov2_heavy' else 0.005)  # the waves fade with depth
    assert moves[1] < 0.1 * moves[0]


def test_two_ships_attract_each_other():
    ships = [{'name': n, 'model': 'supply_vessel', 'start': [0, y, 0], 'heading': 0, 'initial_speed': 6.0,
              'mission': {'type': 'heading', 'heading': 0, 'speed': 6.0}} for n, y in (('a', 0.0), ('b', 40.0))]
    _, log = pair(*ships, {'vehicle_effects': {'waves': False}}, 6.0)
    assert np.all(log[20:, 13] < 0.0)  # b is to starboard and is pulled to port


def test_slam_only_when_the_bow_falls_into_the_water():
    v = load_vehicle('survey_boat')
    for height, hit in ((0.0, False), (-0.7, True)):
        s = Simulator(v, Ocean(), 0.005, position=(0.0, 0.0, height), attitude=(0.0, 0.05, 0.0))
        s.ocean.neighbors = Neighbors(v)
        s.reset()
        force = []
        for _ in range(300):
            s.step()
            force.append(s.ocean.neighbors.slam)
        assert (max(force) > 0.2 * v.mass * G) == hit


@pytest.mark.parametrize('depth', [np.inf, 12.0])
def test_pattern_does_not_jump_when_the_speed_changes(depth):
    """The surface two ship lengths behind a ship that slowly gains speed, although the table changes in steps."""
    h, z = Hull(load_vehicle('supply_vessel')), []
    for U in np.linspace(6.0, 7.0, 401):
        h.update((0.0, 0.0, 0.0), np.array([U, 0.0]), np.zeros(2), 0.0, depth, 0.0)
        h.velocity = np.array([U, 0.0])
        h.run = 2000.0
        z.append(sum(w[0] * np.cos(w[4]) for w in h.waves(-2.0 * h.length, 0.15 * h.length, 0.0)))
    assert len(h.tables) > 10 and np.ptp(z) > 0.05
    assert np.abs(np.diff(z)).max() < 0.05 * np.ptp(z)


def test_same_seed_same_result():
    ship = {'name': 'ship', 'model': 'supply_vessel', 'start': [-60, 0, 0], 'heading': 0, 'initial_speed': 6.0,
            'mission': {'type': 'heading', 'heading': 0, 'speed': 6.0}}
    boat = {'name': 'boat', 'model': 'otter', 'start': [0, 25, 0], 'mission': {'type': 'hold'}}
    a, b = (pair(ship, boat, {'seabed_depth': 12.0}, 8.0)[1] for _ in range(2))
    np.testing.assert_array_equal(a, b)


def test_narrow_channel_scenario():
    """The log shows squat, clearance and suction, and Gazebo gets the waves of every ship."""
    from oceantwin_core.gazebo import WAKE, wake_values
    from oceantwin_core.scenario import load_scenario, run_scenario
    cfg = load_scenario('narrow_channel')
    cfg['vehicles'][0]['start'], cfg['vehicles'][0]['initial_speed'] = [-100, -22, 0], 4.5
    cfg['vehicles'][1]['start'] = [60, 34, 0]
    r = run_scenario(cfg, duration=4)
    m = r.metrics['cargo']
    assert 0.3 < m['squat_max_m'] < 0.6
    assert m['clearance_min_m'] == pytest.approx(11.5 - r.agents['cargo'].sim.vehicle.draft - m['squat_max_m'], abs=0.02)
    assert m['suction_max_kN'] > 5
    assert r.vehicles['cargo']['near'].shape == (len(r.vehicles['cargo']['time']), 4)
    v = np.reshape(wake_values(r.agents.values()), (3, WAKE))  # cargo, supply and otter, the ROV has no waves
    speed = np.hypot(*(np.array(r.agents['cargo'].sim.nu[:2])))
    assert v[0, 4] == pytest.approx(speed, rel=0.1) and v[0, 6] == pytest.approx(11.5)
    assert v[0, 9] > 0.0 and v[2, 4] == 0.0  # the Otter waits at the side, so it has no wake
