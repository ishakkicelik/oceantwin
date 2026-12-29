"""Contact with the ground, structures and other vehicles: formulas of impacts, conserved quantities and resting."""
import numpy as np
import pytest

from oceantwin_core.cli import main
from oceantwin_core.contact import Contact, Hull, Placed, Solid, between, energy, meet, solve
from oceantwin_core.frames import rotation_from_euler
from oceantwin_core.ocean import Ocean
from oceantwin_core.scenario import run_scenario
from oceantwin_core.simulator import Simulator
from oceantwin_core.vehicles import load_vehicle
from oceantwin_core.world import Solids, World

ORIGIN, LEVEL = np.zeros(3), np.eye(3)


def body(surge, sway, yaw, speed=(0.0,) * 6, position=ORIGIN, heading=0.0):
    """Surge, sway and yaw only, as in the formulas for ships: all other directions are locked."""
    inverse = np.diag([1.0 / surge, 1.0 / sway, 0.0, 0.0, 0.0, 1.0 / yaw])
    return np.array(speed, float), inverse, np.array(position, float), rotation_from_euler(0.0, 0.0, heading)


def lost(bodies, change, masses):
    out = 0.0
    for k, (b, m) in enumerate(zip(bodies, masses)):
        after = b[0] + change[6 * k:6 * k + 6]
        out += 0.5 * float(np.sum(np.array([m[0], m[1], 0, 0, 0, m[2]]) * (b[0] ** 2 - after ** 2)))
    return out


def test_energy_of_a_right_angle_collision_after_minorsky(compare):
    """V. U. Minorsky (1959): a ship hits another one amidships at a right angle, both go on together.
    Lost energy = MB (MA + dm) / (2 (MA + MB + dm)) v^2, as printed in D. Chen, Simplified Ship Collision Model, Virginia Tech, 2000, eq. 2.1."""
    MA, MB, dm, v = 40e6, 25e6, 0.4 * 40e6, 5.0
    struck, striking = (1.05 * MA, MA + dm, 1e11), (MB, 1.4 * MB, 5e10)
    bodies = [body(*struck), body(*striking, speed=(v, 0, 0, 0, 0, 0), position=(-100.0, 0.0, 0.0))]
    bodies[0] = (*bodies[0][:3], rotation_from_euler(0.0, 0.0, np.pi / 2))  # its side is across the course of the other one
    change, p, speed, _ = solve(bodies, [(np.array([-10.0, 0.0, 0.0]), np.array([1.0, 0.0, 0.0]), 0.0)], 0.0, 0.0, 0.0)
    assert speed[0] == pytest.approx(v)
    assert p[0] == pytest.approx(MB * v - MB * MB * v / (MA + MB + dm), rel=1e-9)
    compare('Energy of a collision at a right angle', 'formula of Minorsky (1959)', lost(bodies, change, (struck, striking)) / (MB * (MA + dm) / (2 * (MA + MB + dm)) * v ** 2) - 1.0, 1e-9, 'relative')


@pytest.mark.parametrize('x1', [0.0, 30.0, -70.0])
def test_energy_of_a_collision_away_from_the_middle(x1, compare):
    """The struck ship may turn: conservation of momentum and angular momentum as in the program DAMAGE, Chen (2000), eq. 2.3 and 2.4."""
    M1, M2, I1, v = 60e6, 30e6, 9e10, 3.0
    struck, striking = (45e6, M1, I1), (M2, 1.5 * M2, 4e10)
    A = np.array([[M1, 0.0, M2], [0.0, I1, M2 * x1], [1.0, x1, -1.0]])  # speed and yaw rate of the struck ship, speed of the other one
    v1, w1, v2 = np.linalg.solve(A, [M2 * v, M2 * x1 * v, 0.0])
    expected = 0.5 * M2 * (v ** 2 - v2 ** 2) - 0.5 * M1 * v1 ** 2 - 0.5 * I1 * w1 ** 2
    bodies = [body(*struck), body(*striking, speed=(v, 0, 0, 0, 0, 0), position=(x1, -120.0, 0.0), heading=np.pi / 2)]
    change, _, _, _ = solve(bodies, [(np.array([x1, -12.0, 0.0]), np.array([0.0, 1.0, 0.0]), 0.0)], 0.0, 0.0, 0.0)
    np.testing.assert_allclose([change[1], change[5], v + change[6]], [v1, w1, v2], rtol=1e-9, atol=1e-12)
    compare('Energy of a collision away from the middle', 'momentum and angular momentum, Chen (2000)', lost(bodies, change, (struck, striking)) / expected - 1.0, 1e-9, 'relative')


def test_a_rod_that_hits_with_its_end():
    """Textbook: impulse = (1 + e) v / (1 / m + a^2 / I), and the end leaves with e v."""
    m, I, a, v, e = 12.0, 3.0, 0.8, 0.7, 0.3
    b = [(np.array([0, 0, v, 0, 0, 0.0]), np.diag([1 / m] * 3 + [1 / I] * 3), ORIGIN, LEVEL)]
    change, p, _, _ = solve(b, [(np.array([a, 0.0, 0.0]), np.array([0.0, 0.0, -1.0]), 0.0)], e, 0.0, 0.0)
    nu = b[0][0] + change
    assert p[0] == pytest.approx((1 + e) * v / (1 / m + a * a / I), rel=1e-9)
    assert nu[2] - nu[4] * a == pytest.approx(-e * v, rel=1e-9)


@pytest.mark.parametrize('mu, slides', [(0.1, True), (0.6, False)])
def test_friction_slides_or_sticks(mu, slides):
    """A block hits the ground at an angle: with little friction it keeps sliding, 1 - mu (1 + e) v_n / v_t of its speed is left."""
    vt, vn, e = 1.0, 2.0, 0.0
    b = [(np.array([vt, 0, vn, 0, 0, 0.0]), np.diag([0.1] * 3 + [0.0] * 3), ORIGIN, LEVEL)]
    change, _, _, _ = solve(b, [(np.array([0.0, 0.0, 0.2]), np.array([0.0, 0.0, -1.0]), 0.0)], e, mu, 0.0)
    assert (b[0][0] + change)[0] == pytest.approx(vt - mu * vn if slides else 0.0, abs=1e-9)


def test_two_vehicles_keep_their_momentum():
    """The momentum of both with the water that they carry along is the same before and after, and no energy appears."""
    pair = []
    for name, x, nu, yaw in (('bluerov2_heavy', [0.0, 0.0, 5.0], [0.8, 0, 0, 0, 0, 0], 0.2), ('remus100', [0.24, 0.35, 5.02], [0, 0, 0, 0, 0, 0], 2.0)):
        s = Simulator(load_vehicle(name), Ocean(), dt=0.01, position=x, attitude=(0.0, 0.1, yaw), velocity=nu)
        s.contact = Contact(s.vehicle)
        pair.append((name, s))

    def momentum():
        total = np.zeros(6)
        for _, s in pair:
            h = s.vehicle.mass_matrix @ s.nu
            total[:3] += s.R @ h[:3]
            total[3:] += s.R @ h[3:] + np.cross(place[s], s.R @ h[:3])
        return total
    place = {s: s.position.copy() for _, s in pair}  # a push out of the other hull moves the places afterwards
    before, kinetic = momentum(), sum(energy(s.vehicle, s.nu) for _, s in pair)
    between(pair)
    assert pair[0][1].contact.log and pair[1][1].contact.log[0]['with'] == 'bluerov2_heavy'
    np.testing.assert_allclose(momentum(), before, atol=1e-9)
    assert sum(energy(s.vehicle, s.nu) for _, s in pair) < kinetic
    assert np.linalg.norm(pair[1][1].nu) > 0.05


def test_nearest_points_of_a_hull_and_a_solid():
    """The gap from the projections against a dense search over the surface of the hull."""
    rng = np.random.default_rng(4)
    for name in ('bluerov2_heavy', 'remus100', 'container_ship'):
        hull = Hull(load_vehicle(name))
        L = hull.reach
        solids = Solids([{'shape': 'box', 'center': [1.3 * L, 0.2 * L, 0.0], 'size': [0.4 * L, 0.7 * L, L], 'yaw': 0.5, 'pitch': 0.1},
                         {'shape': 'cylinder', 'a': [0.3 * L, -1.1 * L, -L], 'b': [0.4 * L, -1.1 * L, L], 'radius': 0.1 * L, 'top': 0.1 * L}])
        for k in (0, 1):
            R = rotation_from_euler(0.1, -0.15, rng.uniform(0, 6))
            placed = Placed(hull, np.zeros(3), R)
            low, high = hull.plan.min(0), hull.plan.max(0)
            grid = np.array([[*hull._in_plan(np.array([a, b])), z] for a in np.linspace(low[0], high[0], 60) for b in np.linspace(low[1], high[1], 15)
                             for z in np.linspace(hull.middle - hull.up, hull.middle + hull.up, 5)]) @ R.T
            solid = Solid(solids, k)
            true = min(np.linalg.norm(p - solid.nearest(p)) for p in grid) - hull.radius
            gap, touches = meet(placed, solid)
            assert not touches and gap == pytest.approx(true, abs=0.01 * L)
            assert gap < true + 0.002 * L
            np.testing.assert_allclose(solids.reaches(grid[7])[k], np.linalg.norm(grid[7] - solid.nearest(grid[7])), atol=1e-9)


def test_an_rov_stops_at_a_wall_and_a_boat_at_a_quay(compare):
    quay = {'structures': [{'type': 'quay', 'from': [5, 60], 'to': [5, -60], 'width': 20}]}
    r = run_scenario({'name': 't', 'duration': 45, 'seed': 1, 'ocean': {'seabed_depth': 10}, 'world': quay, 'vehicles': [
        {'name': 'rov', 'model': 'bluerov2_heavy', 'start': [2, 0, 5], 'mission': {'type': 'go_to', 'point': [9, 0, 5]}},
        {'name': 'boat', 'model': 'survey_boat', 'start': [-10, 20, 0], 'mission': {'type': 'follow', 'points': [[30, 20, 0]]}}]})
    front = r.vehicles['rov']['position'][:, 0].max() + 0.5 * 0.457
    assert 4.95 < front < 5.02
    assert r.vehicles['boat']['position'][:, 0].max() + 2.1 < 5.05  # the fenders stand in front of the wall
    for name in ('rov', 'boat'):
        hit = r.metrics[name]['contacts'][0]
        assert hit['with'] == 'quay' and hit['speed_m_s'] > 0.1 and hit['energy_j'] > 0.0
    assert np.abs(r.vehicles['rov']['euler'][:, :2]).max() < np.radians(15.0)
    hit, M = r.metrics['rov']['contacts'][0], r.agents['rov'].sim.vehicle.mass_matrix[0, 0]  # it hits with the middle of its front
    compare('Impulse of an ROV at a wall, whole simulation', '(1 + e) M v', hit['impulse_ns'] / (1.2 * M * hit['speed_m_s']) - 1.0, 0.03, 'relative')
    compare('Lost energy of an ROV at a wall, whole simulation', '(1 - e^2) M v^2 / 2', hit['energy_j'] / (0.48 * M * hit['speed_m_s'] ** 2) - 1.0, 0.05, 'relative')


def test_a_boat_does_not_pass_a_thin_pile():
    """The pile is much thinner than the boat and meets it between the corners of its hull."""
    pile = {'structures': [{'type': 'pier', 'from': [1.25, -0.9], 'to': [1.25, 20.0]}]}  # its first pile stands at 0, 0.1 and has a radius of 0.16 m
    r = run_scenario({'name': 't', 'duration': 25, 'seed': 1, 'ocean': {'seabed_depth': 8}, 'world': pile, 'vehicles': [
        {'name': 'boat', 'model': 'survey_boat', 'start': [-12, 0, 0], 'mission': {'type': 'follow', 'points': [[30, 0, 0]]}}]})
    p, yaw = r.vehicles['boat']['position'], r.vehicles['boat']['euler'][:, 2]
    d = np.array([0.0, 0.1]) - p[:, :2]
    along, side = d[:, 0] * np.cos(yaw) + d[:, 1] * np.sin(yaw), -d[:, 0] * np.sin(yaw) + d[:, 1] * np.cos(yaw)
    inside = (np.abs(along) < 2.1 - 0.05) & (np.abs(side) < 0.65 - 0.05)
    assert r.metrics['boat']['contacts'] and not inside.any()


def test_an_rov_lies_still_on_the_ground():
    """Heavier than water and without thrust it sinks, stops at the ground and does not slide in a weak current."""
    vehicle = load_vehicle('bluerov2_heavy')
    ocean = Ocean.from_config({'seabed_depth': 5.0, 'current': {'speed': 0.1, 'direction_to': 0}}, 0)
    s = Simulator(vehicle, ocean, dt=0.02, position=(0.0, 0.0, 4.0))
    s.contact = Contact(vehicle)
    s.pulls['ballast'] = np.array([0.0, 0.0, 30.0, 0.0, 0.0, 0.0])
    for _ in range(500):
        s.step(np.zeros(8))
    x = s.position.copy()
    for _ in range(500):
        s.step(np.zeros(8))
    assert s.position[2] == pytest.approx(5.0 - 0.127, abs=0.002)
    assert np.abs(s.position - x).max() < 1e-3 and np.abs(s.nu).max() < 1e-3


def test_ship_runs_aground_and_buoys_give_way():
    coast = {'coast': {'line': [[250, -900], [250, 900]], 'land': 'north', 'slope': 0.05, 'height': 10},
             'structures': [{'type': 'buoy', 'at': [40, 0]}]}
    r = run_scenario({'name': 't', 'duration': 90, 'dt': 0.05, 'seed': 1, 'ocean': {'seabed_depth': 20}, 'world': coast, 'vehicles': [
        {'name': 'ship', 'model': 'supply_vessel', 'start': [0, 0, 0], 'initial_speed': 3.0, 'mission': {'type': 'follow', 'points': [[900, 0, 0]], 'speed': 3}}]})
    assert {c['with'] for c in r.metrics['ship']['contacts']} == {'ground'}
    assert abs(r.vehicles['ship']['nu'][-1, 0]) < 0.05 and r.vehicles['ship']['position'][-1, 0] < 200.0


def test_nothing_changes_for_vehicles_that_touch_nothing():
    cfg = {'name': 't', 'duration': 15, 'seed': 3, 'ocean': {'seabed_depth': 12, 'waves': {'hs': 0.4, 'tp': 4}, 'current': {'speed': 0.2, 'direction_to': 90}},
           'world': {'structures': [{'type': 'quay', 'from': [14, 60], 'to': [14, -60], 'width': 20}]},
           'vehicles': [{'name': 'rov', 'model': 'bluerov2_heavy', 'start': [0, 0, 5], 'mission': {'type': 'go_to', 'point': [3, 0, 6]}},
                        {'name': 'boat', 'model': 'otter', 'start': [2, -20, 0], 'heading': 90, 'mission': {'type': 'follow', 'points': [[2, 30, 0]]}}]}
    a, b = (run_scenario({**cfg, 'contact': c}) for c in (False, True))
    for name in a.vehicles:
        for key in ('position', 'euler', 'nu', 'estimate'):
            assert np.array_equal(a.vehicles[name][key], b.vehicles[name][key], equal_nan=True)


def test_the_command_line_tells_about_a_hit(tmp_path, capsys):
    path = tmp_path / 'dive.yaml'
    path.write_text("""name: dive
duration: 12
ocean: {seabed_depth: 6}
vehicles:
  - {name: rov, model: bluerov2_heavy, start: [0, 0, 5], mission: {type: go_to, point: [0, 0, 9]}}
""")
    main(['run', str(path)])
    said = capsys.readouterr().out
    assert 'warning: rov touched ground, first at' in said and 'not valid' not in said


def test_contact_can_be_switched_off_and_checks_its_entries():
    cfg = {'name': 't', 'duration': 2, 'ocean': {'seabed_depth': 10}, 'vehicles': [{'name': 'v', 'model': 'bluerov2_heavy'}]}
    assert run_scenario({**cfg, 'contact': False}).agents['v'].sim.contact is None
    assert run_scenario({**cfg, 'contact': {'friction': 0.1}}).agents['v'].sim.contact.friction == 0.1
    with pytest.raises(ValueError, match="Did you mean 'restitution'"):
        run_scenario({**cfg, 'contact': {'restitutio': 0.1}})
    with pytest.raises(ValueError, match='restitution must be between'):
        run_scenario({**cfg, 'contact': {'restitution': 2}})
