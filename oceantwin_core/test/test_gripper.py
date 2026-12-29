"""Loose objects and the gripper, compared with formulas."""
from math import pi, sqrt, tanh

import numpy as np
import pytest

from oceantwin_core.gripper import Gripper, LooseObject, LooseObjects
from oceantwin_core.ocean import Ocean
from oceantwin_core.scenario import build_scenario, run_scenario
from oceantwin_core.simulator import Simulator
from oceantwin_core.vehicles import load_vehicle

G, RHO = 9.81, 1025.0


def thing(ocean=None, at=(0.0, 0.0, 5.0), **more):
    sea = Ocean.from_config({'seabed_depth': 20.0, **(ocean or {})}, 0)
    return LooseObject({'name': 'x', 'type': 'sphere', 'size': 0.1, 'mass': 1.0, 'at': list(at), **more}, sea)


def run(o, seconds, h=0.02, start=0.0):
    way = []
    for k in range(round(seconds / h)):
        o.step(start + k * h, h)
        way.append([*o.position, *o.velocity])
    return np.array(way)


def test_a_sphere_sinks_as_the_formula_says(compare):
    """dv/dt = g' (1 - v^2 / V^2) with added mass has the solution V tanh(g' t / V)."""
    o = thing()
    water = o.ocean.rho * pi * 0.1 ** 3 / 6.0
    pull = (1.0 - water) * G
    a, top = pull / (1.0 + 0.5 * water), sqrt(pull / (0.5 * o.ocean.rho * 0.47 * 0.25 * pi * 0.01))
    way = run(o, 3.0, h=0.005)
    t = 0.005 * np.arange(1, len(way) + 1)
    exact = top * np.tanh(a * t / top)
    compare('Speed of a sinking sphere', 'V tanh(a t / V)', float(np.abs(way[:, 5] - exact).max() / top), 0.01, 'of the final speed')
    assert way[-1, 5] == pytest.approx(top * tanh(a * 3.0 / top), rel=1e-4)


def test_a_light_box_floats_with_the_right_draft():
    o = thing(type='box', size=[0.4, 0.3, 0.2], mass=6.0, at=(0.0, 0.0, 2.0))
    way = run(o, 60.0)[-1500:]  # it still bobs a little, because only the drag calms it
    draft = 6.0 / (o.ocean.rho * 0.4 * 0.3)
    assert way[:, 2].mean() + 0.1 == pytest.approx(draft, abs=5e-4) and np.ptp(way[:, 2]) < 0.02


def test_friction_on_the_seabed(compare):
    """A weak current leaves the object where it is. In a strong one the drag of the remaining flow equals the friction."""
    size, mass = 0.1, 0.7
    pull = (mass - 1025.0 * pi * size ** 3 / 6.0) * G
    limit = sqrt(0.5 * pull / (0.5 * 1025.0 * 0.47 * 0.25 * pi * size ** 2))
    still = thing({'current': {'speed': 0.9 * limit, 'direction_to': 0, 'profile': 'uniform'}}, at=(0.0, 0.0), mass=mass)
    assert still.position[2] == pytest.approx(20.0 - 0.05)
    run(still, 20.0)
    assert np.linalg.norm(still.position - still.start) < 1e-6
    moved = thing({'current': {'speed': 2.0 * limit, 'direction_to': 0, 'profile': 'uniform'}}, at=(0.0, 0.0), mass=mass)
    u = moved.ocean.flow(moved.position, 0.0)[0][0]
    run(moved, 20.0)
    compare('Speed of an object that slides over the seabed', 'balance of drag and friction', abs(moved.velocity[0] - (u - limit)) / u, 0.01,
            'of the current')
    assert moved.position[2] == pytest.approx(20.0 - 0.05)


def test_an_object_as_heavy_as_water_follows_the_waves():
    o = thing({'waves': {'hs': 1.0, 'tp': 7.0}}, mass=1.0, at=(0.0, 0.0, 6.0))
    o.mass = o.water
    o.velocity = o.ocean.flow(o.position, 0.0)[0].copy()
    way = run(o, 14.0)
    u = np.array([o.ocean.flow(w[:3], 0.02 * (k + 1))[0] for k, w in enumerate(way)])
    assert np.abs(way[:, 3:] - u).max() < 0.02 * np.abs(u).max()


def held(mass=2.0, at=(0.31, 0.01, 0.12), velocity=(0.3, 0.0, 0.1), nu=(0.0,) * 6, **more):
    """An ROV that has just taken an object."""
    v = load_vehicle('bluerov2_heavy')
    sim = Simulator(v, Ocean.from_config({'seabed_depth': 50.0}, 0), 0.02, (0.0, 0.0, 10.0), (0.1, -0.2, 0.7), nu)
    objects = LooseObjects([{'name': 'x', 'type': 'cylinder', 'size': [0.05, 0.3], 'mass': mass, 'at': [0, 0, 10], 'heading': 30}], sim.ocean, 0.02)
    o = objects['x']
    o.position, o.velocity = sim.position + sim.R @ np.array(at), np.array(velocity)
    g = Gripper(None, sim, **more)
    g.objects = objects
    return sim, g, o


def test_taking_an_object_keeps_the_momentum_and_loses_energy(compare):
    nu = np.array([0.4, -0.1, 0.05, 0.1, 0.2, -0.3])
    sim, g, o = held(nu=nu)
    v = sim.vehicle
    r, m = sim.R.T @ (o.position - sim.position), o.mass + o.ca * o.water
    M, w = v.mass_matrix.copy(), sim.R.T @ o.velocity
    linear = (M @ nu)[:3] + m * w
    angular = (M @ nu)[3:] + m * np.cross(r, w)
    energy = 0.5 * nu @ M @ nu + 0.5 * m * w @ w
    g._take(o)
    speed = sim.nu[:3] + np.cross(sim.nu[3:], r)
    turn = g.turn @ np.diag(o.inertia) @ g.turn.T @ sim.nu[3:]
    after = M @ sim.nu
    error = max(np.abs(after[:3] + m * speed - linear).max(), np.abs(after[3:] + m * np.cross(r, speed) + turn - angular).max())
    compare('Momentum when the gripper takes an object', 'momentum of the two bodies before', float(error), 1e-9, 'N s and N m s')
    assert 0.5 * sim.nu @ v.mass_matrix @ sim.nu < energy
    # The kinetic energy of the new body is the sum of both, for any motion
    x = np.array([0.3, 0.2, -0.4, 0.5, -0.1, 0.6])
    p = x[:3] + np.cross(x[3:], r)
    both = 0.5 * x @ M @ x + 0.5 * m * p @ p + 0.5 * x[3:] @ g.turn @ np.diag(o.inertia) @ g.turn.T @ x[3:]
    assert 0.5 * x @ v.mass_matrix @ x == pytest.approx(both, rel=1e-12)


def test_weight_of_the_object_pulls_the_bow_down_and_goes_with_it():
    sim, g, o = held()
    v = sim.vehicle
    before = [np.copy(x) for x in (v.MRB, v.MA, v.Minv, v.weight, v.buoyancy, v.r_g, v.r_b, v.volume)]
    level, r = v.restoring(np.eye(3)), sim.R.T @ (o.position - sim.position)
    g._take(o)
    wet = (o.mass - v.rho * o.volume * v.g / v.g * o.rho / v.rho) * v.g
    change = level - v.restoring(np.eye(3))  # the restoring force is on the left-hand side
    assert change[2] == pytest.approx(wet) and change[4] == pytest.approx(-r[0] * wet) and change[3] == pytest.approx(r[1] * wet)
    g.open()
    g._release()
    for a, b in zip(before, (v.MRB, v.MA, v.Minv, v.weight, v.buoyancy, v.r_g, v.r_b, v.volume)):
        assert np.array_equal(a, b)
    assert o.holder is None and not sim.pulls


def test_jaws_need_the_right_width_and_place():
    sim, g, o = held()
    far = sim.position + sim.R @ (np.array(g.at) + [0.0, 0.0, 0.2])
    for place, grip, taken in ((None, 0.05, True), (far, 0.05, False), (None, 0.08, False)):
        sim, g, o = held(at=(0.30, 0.0, 0.11), velocity=(0.0, 0.0, 0.0))
        o.grip = grip
        if place is not None:
            o.position = place
        g.close()
        for _ in range(60):
            g.update()
        assert (g.held is o) == taken
        assert g.width == pytest.approx(grip if taken else 0.0, abs=1e-12)


SCENE = {'name': 'carry', 'duration': 110.0, 'seed': 3,
         'ocean': {'seabed_depth': 6.0, 'current': {'speed': 0.2, 'direction_to': 60}, 'waves': {'hs': 0.3, 'tp': 5.0}},
         'objects': [{'name': 'sample', 'type': 'cylinder', 'size': [0.05, 0.25], 'mass': 1.5, 'at': [3, 1], 'heading': 100},
                     {'name': 'stone', 'type': 'sphere', 'size': 0.2, 'mass': 9.0, 'at': [1, 4]}],
         'vehicles': [{'name': 'rov', 'model': 'bluerov2_heavy', 'start': [0, 0, 4], 'gripper': {},
                       'mission': {'type': 'carry', 'object': 'sample', 'to': [5, -2]}}]}


def test_carry_an_object_to_its_place(compare):
    r = run_scenario(SCENE)
    m = r.metrics['rov']
    assert m['carried'] and m['finish_time_s'] < 110.0 and not m['objects_lost']
    compare('Place where the ROV puts an object down, in waves and current', 'the wanted place', m['put_down_error_m'], 0.06, 'm')
    h = {k: np.array(v) for k, v in r.objects.items()}
    assert np.ptp(h['stone'][:, :3], axis=0).max() < 1e-9  # a heavy stone stays
    carried = h['sample'][:, 6] > 0.0
    assert carried.any() and not carried[0] and not carried[-1]
    p = r.vehicles['rov']['position'][:len(h['time'])]
    assert np.linalg.norm(p - h['sample'][:, :3], axis=1)[carried].max() < 0.45


def test_load_of_the_jaws_and_the_loss_of_a_heavy_object(compare):
    """An ROV that hovers holds the weight in water. More than the friction can carry falls down."""
    def hover(mass):
        cfg = {'name': 'hover', 'ocean': {'seabed_depth': 12.0}, 'objects': [{'name': 'x', 'type': 'cylinder', 'size': [0.05, 0.25], 'mass': mass, 'at': [0.3, 0, 5.11]}],
               'vehicles': [{'name': 'rov', 'model': 'bluerov2_heavy', 'start': [0, 0, 5], 'gripper': {}}]}
        a = build_scenario(cfg)[1]['rov']
        a.gripper._take(a.objects['x'])
        a.gripper.close()
        for _ in range(3000):
            a.step({'rov': a})
        return a
    a = hover(3.0)
    wet = (3.0 - a.objects['x'].water) * G
    compare('Force of the jaws of an ROV that hovers', 'weight of the object in water', abs(a.gripper.load - wet) / wet, 0.02, 'relative')
    b = hover(9.5)
    assert b.gripper.held is None and [n for _, n in b.gripper.lost] == ['x']  # once, the closed jaws do not take it again
    assert b.objects['x'].position[2] == pytest.approx(12.0 - 0.025)


@pytest.mark.parametrize('change, text', [
    ({'type': 'cone'}, 'type must be one of'), ({'size': [0.1]}, 'needs 2 sizes'), ({'mass': 0}, 'mass must be above zero'),
    ({'weight': 3}, 'unknown entries'), ({'at': [1]}, 'at needs north and east')])
def test_wrong_objects_get_a_clear_message(change, text):
    with pytest.raises(ValueError, match=text):
        build_scenario({**SCENE, 'objects': [{**SCENE['objects'][0], **change}]})


def test_wrong_missions_get_a_clear_message():
    rov = SCENE['vehicles'][0]
    for change, text in (({'gripper': None}, 'needs the entry gripper'), ({'mission': {'type': 'carry', 'object': 'box', 'to': [1, 1]}}, "'box'"),
                         ({'model': 'remus100', 'mission': None}, 'only an ROV')):
        with pytest.raises(ValueError, match=text):
            build_scenario({**SCENE, 'vehicles': [{**rov, **change}]})
