"""Roll of a boat: damping, decay test, and the way to a capsize. Compared with exact solutions and with the simulator."""
from math import pi, sinh, sqrt

import numpy as np
import pytest

from oceantwin_core.cli import main
from oceantwin_core.frames import quaternion_from_euler
from oceantwin_core.ocean import Ocean, SeaState, WaveField
from oceantwin_core.roll import RollMotion, decay_test, equivalent_damping, equivalent_damping_irregular, fit_decay, report
from oceantwin_core.simulator import Simulator
from oceantwin_core.vehicles import load_vehicle

X = np.linspace(0.0, 2.0, 4001)


def cubic(a=0.0, b=0.0, c=0.0):
    """x'' + 2 a x' + b |x'| x' + c x'^3 + x - x^3, the equation with known solutions."""
    return RollMotion(1.0, (a, b, c), X, X - X ** 3)


def regular(height, period):
    """Ocean with one wave from the side."""
    field = WaveField([SeaState(hs=1.0, tp=period, direction_from=90.0, spreading=0, components=1)], seed=1)
    field.a[:], field.omega[:], field.phase[:] = 0.5 * height, 2.0 * pi / period, 0.0
    field.k = field.omega ** 2 / 9.81
    field.omega_e, field.tail = field.omega.copy(), np.zeros((3, 0))
    return Ocean(waves=field)


def test_equivalent_damping_takes_the_same_energy(compare):
    a, b, c = 0.05, 0.4, 0.7
    t = np.linspace(0.0, 2.0 * pi, 20001)
    for rate in (0.1, 0.5, 1.2):
        v = rate * np.cos(t)
        lost = np.trapezoid((2.0 * a + b * np.abs(v) + c * v * v) * v * v, t)
        compare('Equivalent roll damping, regular roll', 'energy lost in one period', equivalent_damping(a, b, c, rate) / (0.5 * lost / np.trapezoid(v * v, t)) - 1.0, 1e-6)
    v = np.linspace(-8.0, 8.0, 40001) * 0.3
    p = np.exp(-0.5 * (v / 0.3) ** 2)
    lost = np.trapezoid((2.0 * a + b * np.abs(v) + c * v * v) * v * v * p, v)
    compare('Equivalent roll damping, irregular roll', 'mean over a normal distribution',
            equivalent_damping_irregular(a, b, c, 0.3) / (0.5 * lost / np.trapezoid(v * v * p, v)) - 1.0, 1e-6)


def test_edge_of_the_safe_region_is_the_exact_one(compare):
    r = cubic()
    assert r.vanishing == pytest.approx(1.0, abs=1e-6)
    t, x, v = r.curve()
    compare('Edge of the safe region', 'tanh, the exact solution for GZ = x - x^3', x - np.tanh(t / sqrt(2.0)), 1e-5)
    compare('Edge of the safe region', 'tanh, the exact solution for GZ = x - x^3', v - 1.0 / sqrt(2.0) / np.cosh(t / sqrt(2.0)) ** 2, 1e-5)
    # The same with a steady moment
    m = 0.1
    xs = r.edge(m)
    assert xs - xs ** 3 == pytest.approx(m, abs=1e-6) and xs > 0.6
    t, x, v = r.curve(m)
    k = 3.0 * xs * xs - 1.0
    exact = xs - k / (xs + sqrt(xs * xs - 0.5 * k) * np.cosh(sqrt(k) * t))
    compare('Edge of the safe region in a steady wind', 'exact solution for GZ = x - x^3', x - exact, 1e-4)


def test_melnikov_function(compare):
    a, b, c = 0.03, 0.05, 0.08
    r = cubic(a, b, c)
    for W in (0.5, 0.9, 1.5):
        lost = 2.0 * a * 2.0 * sqrt(2.0) / 3.0 + b * 8.0 / 15.0 + c * 8.0 * sqrt(2.0) / 35.0
        exact = lost * sinh(pi * W / sqrt(2.0)) / (sqrt(2.0) * pi * W)
        compare('Critical wave of Melnikov', 'closed form for GZ = x - x^3', r.melnikov(2.0 * pi / W) / exact - 1.0, 1e-4)


def test_area_of_the_safe_region_in_calm_water(compare):
    angles, rates, safe = cubic().safe_map(0.0, 6.0, points=201, cycles=6)
    area = safe.mean() * (angles[-1] - angles[0]) * (rates[-1] - rates[0]) * (200.0 / 201.0) ** -2
    compare('Area of the safe region in calm water', '4 sqrt(2) / 3, the exact one', area / (4.0 * sqrt(2.0) / 3.0) - 1.0, 0.02)


def test_safe_region_breaks_up_beyond_the_critical_wave():
    r = cubic(0.05)
    T = 2.0 * pi / 0.85
    height = r.critical_height(T)
    share = r.safe_share([0.5 * height, 1.0 * height, 3.0 * height], T, points=41)
    assert share[0] > 0.99 and share[1] > 0.98 and share[2] < 0.7
    more = cubic(0.05, 0.3)
    assert more.critical_height(T) > 1.5 * height
    assert more.safe_share([3.0 * height], T, points=41)[0] > share[2] + 0.1  # the damping saves the boat


def test_decay_test_gives_back_the_damping():
    rng = np.random.default_rng(4)
    r = load_vehicle('supply_vessel')
    m = RollMotion.of(r)
    true = RollMotion(m.w, (0.03, 0.25, 0.0), m.heel[m.heel >= 0.0], m.arm[m.heel >= 0.0])
    x, v, t, roll = np.array([np.radians(25.0)]), np.zeros(1), np.arange(0.0, 120.0, 0.1), []
    for _ in t:
        roll.append(x[0])
        x, v = true.follow(x, v, 0.0, 0.1, 1, steps=8)
    d = fit_decay(t + 7.0, np.array(roll) + np.radians(0.4) + np.radians(0.2) * rng.standard_normal(t.size), m.heel[m.heel >= 0.0], m.arm[m.heel >= 0.0])
    assert d.values[0] == pytest.approx(m.w, rel=2e-3)
    assert d.values[1] == pytest.approx(0.03, abs=0.004) and d.values[2] == pytest.approx(0.25, abs=0.04)
    assert np.all(np.abs(d.values[:3] - [m.w, 0.03, 0.25]) < 4.0 * d.sigma[:3]) and np.degrees(d.error) < 0.25
    with pytest.raises(ValueError, match='two full rolls'):
        fit_decay(t[:60], roll[:60])


@pytest.mark.parametrize('name, damping', [('survey_boat', {'linear': 0.2, 'quadratic': 0.5}), ('supply_vessel', {'linear': 0.02, 'cubic': 1.5}),
                                           ('otter', {'linear': 0.6, 'quadratic': 0.4}), ('container_ship', {'linear': 0.01, 'quadratic': 0.3})])
def test_vehicle_file_and_decay_test_in_the_simulator_agree(name, damping, compare):
    v = load_vehicle(name, roll_damping=damping)
    r = RollMotion.of(v)
    assert (r.a, r.b, r.c) == pytest.approx([damping.get(k, 0.0) for k in ('linear', 'quadratic', 'cubic')], rel=1e-9)
    t, roll = decay_test(v, 15.0, 8.0 * r.period, 0.02 if name in ('otter', 'survey_boat') else 0.1)
    half = r.heel >= 0.0
    d = fit_decay(t, roll, r.heel[half], r.arm[half], cubic='cubic' in damping)
    # In the simulator the boat also moves sideways and takes water along, so the values differ a little
    assert d.values[0] == pytest.approx(r.w, rel=0.03)
    for angle in np.radians([5.0, 10.0]):
        found, wanted = (equivalent_damping(*x, angle * r.w) for x in (d.values[1:], (r.a, r.b, r.c)))
        compare('Damping that a roll test in the simulator finds', 'damping in the file of the boat', found / wanted - 1.0, 0.12)


@pytest.mark.parametrize('name, factor', [('survey_boat', 1.0), ('supply_vessel', 0.85), ('supply_vessel', 1.3), ('otter', 1.3)])
def test_roll_in_waves_is_the_same_in_the_simulator(name, factor, compare):
    """The boat is held with its side to the wave. No drift, because the equation has none."""
    v = load_vehicle(name, windage=None)
    v.drift_force = lambda *a: np.zeros(6)
    r = RollMotion.of(v)
    T = factor * r.period
    H = 0.006 * 9.81 * T * T / (2.0 * pi)
    sim = Simulator(v, regular(H, T), dt=T / 60.0)
    top, big = sim.ocean.waves.a.copy(), 0.0
    for i in range(60 * 32):
        sim.ocean.waves.a = top * min(1.0, i / 600.0)
        sim.step()
        roll, pitch, _ = sim.euler
        sim.quaternion = quaternion_from_euler(roll, pitch, 0.0)
        sim.nu[5] = 0.0
        if i > 60 * 25:
            pose = v.surface(sim.position, sim.R, sim.ocean, sim.t) if name == 'otter' else sim.ocean.waves.hull(sim.position, 0.0, np.zeros(3), v.box, sim.t)[3]
            big = max(big, abs(roll - pose[1]))
    assert np.degrees(big) > 0.4
    compare('Roll in regular waves from the side', 'the roll equation alone', big / r.response(H, T) - 1.0, 0.05)


@pytest.mark.parametrize('name', ['survey_boat', 'supply_vessel', 'otter'])
def test_buoyancy_does_not_push_a_heeled_boat_sideways(name):
    """Calm water has no force to the side. Only the damping and the added mass act on a hull that heels and heaves."""
    v = load_vehicle(name, windage=None)
    v.dl, v.coupling = np.zeros(6), np.zeros((6, 6))
    R = Simulator(v, attitude=(0.5, 0.0, 0.0)).R
    ocean = Ocean()
    for deeper in (0.0, 0.3 * v.draft, -0.3 * v.draft):
        a = np.array([v.acceleration(0.0, np.zeros(6), np.array([0.0, 0.0, z]), R, ocean) for z in (deeper, 0.0)])
        force = R @ ((v.mass_matrix @ (a[0] - a[1]))[:3])
        assert abs(force[1]) < 1e-6 * v.weight and abs(force[0]) < 0.02 * v.weight
        assert force[2] == pytest.approx(-v.G[2, 2] * deeper, rel=0.01, abs=1e-6 * v.weight)


@pytest.mark.parametrize('name, period', [('survey_boat', 1.4), ('supply_vessel', 10.2)])
def test_boat_without_damping_keeps_its_energy(name, period, compare):
    """The boat is heeled by 29 deg, pushed down and released. It rolls, heaves and moves sideways in one plane for eight rolls."""
    first = load_vehicle(name)
    v = load_vehicle(name, windage=None, deck=None, damping_at_speed=None, center_of_flotation=0.0,
                     center_of_gravity=[0.0, 0.0, float(first.r_g[2])], added_mass=np.diag(np.diag(first.MA)).tolist())
    v.dl, v.cross_flow = np.zeros(6), lambda *a: np.zeros(6)
    gz, heel = v.righting.gz, v.righting.heel
    work = np.r_[0.0, np.cumsum(0.5 * (gz[1:] + gz[:-1]) * np.diff(heel))]
    sim = Simulator(v, dt=period / 400.0, position=(0.0, 0.0, 0.4 * v.draft), attitude=(0.5, 0.0, 0.0))
    energy = []
    for _ in range(3200):
        energy.append(0.5 * sim.nu @ v.mass_matrix @ sim.nu + 0.5 * v.G[2, 2] * sim.position[2] ** 2 + v.weight * np.interp(abs(sim.euler[0]), heel, work))
        sim.step()
    compare('Energy of a boat that rolls and heaves without damping', 'its energy at the start', np.array(energy) / energy[0] - 1.0, 1e-4)


def test_entries_and_messages(capsys, tmp_path):
    assert RollMotion.of(load_vehicle('survey_boat')).ratio(0.1) == pytest.approx(0.15, abs=0.005)  # the entry damping_ratios
    with pytest.raises(ValueError, match='roll_damping'):
        load_vehicle('survey_boat', roll_damping={'square': 1.0})
    with pytest.raises(ValueError, match='under water'):
        RollMotion.of(load_vehicle('bluerov2_heavy'))
    with pytest.raises(ValueError, match='depth'):
        RollMotion.of(load_vehicle('survey_boat', stability='linear')).vanishing
    x = report(load_vehicle('supply_vessel', roll_damping={'linear': 0.02}), wind=30.0)
    assert 0.0 < x['heel_in_wind_deg'] < 5.0 and x['waves'][2]['height_m'] < x['waves'][2]['steepest_m']
    with pytest.raises(ValueError, match='without waves'):
        report(load_vehicle('survey_boat'), wind=200.0)
    main(['roll', 'survey_boat', '--release', '25', '--save', str(tmp_path / 'd.csv')])
    main(['roll', 'survey_boat', '--decay', str(tmp_path / 'd.csv'), '--fit', str(tmp_path / 'mine.yaml')])
    main(['roll', str(tmp_path / 'mine.yaml')])
    assert 'roll period 1.42 s' in capsys.readouterr().out
