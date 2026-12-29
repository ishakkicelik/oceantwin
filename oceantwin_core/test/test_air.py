"""Drones, aircraft, landings on a boat, and vehicles that work as a team."""
from copy import deepcopy
from math import atan2, pi, radians, sqrt
from pathlib import Path

import numpy as np
import pytest

from oceantwin_core.autopilot import State, make_autopilot
from oceantwin_core.contact import between
from oceantwin_core.frames import euler_from_rotation, rotation_from_euler, rotation_from_quaternion
from oceantwin_core.gripper import LooseObject
from oceantwin_core.link import Link
from oceantwin_core.ocean import Ocean
from oceantwin_core.scenario import build_scenario, run_scenario
from oceantwin_core.simulator import Simulator
from oceantwin_core.trajectories import Flight
from oceantwin_core.vehicles import load_vehicle

DATA = Path(__file__).parent / 'data'
CALM = {'seabed_depth': 40}
SEA = {'seabed_depth': 40, 'waves': {'hs': 1.0, 'tp': 5.0, 'direction_from': 300, 'spreading': 4}, 'current': {'speed': 0.3, 'direction_to': 90},
       'wind': {'speed': 9, 'direction_from': 300, 'gust': 'natural'}}
BOAT = {'name': 'boat', 'model': 'survey_usv', 'start': [0, 0, 0], 'heading': 0, 'pad': {'at': [-3.1, 0, -2.15], 'size': [2.2, 2.2]}}


def fly(model, order, seconds, sea=None, dt=0.02, start=(0.0, 0.0, -20.0), every=None):
    """A drone with its autopilot in the wind. Returns the simulator, the autopilot, and place and distance from the reference over time."""
    v, twin = load_vehicle(model), load_vehicle(model)
    v.speed[:] = v.hover
    sim, pilot = Simulator(v, Ocean.from_config(sea or CALM, 1), dt, start), make_autopilot(twin)
    order(pilot)
    every, log = every or max(1, round(0.02 / dt)), []
    for k in range(round(seconds / dt)):
        if k % every == 0:
            v.set_command(pilot.update(State.of(sim), every * dt))
        sim.step()
        log.append([*sim.position, np.linalg.norm(sim.position - pilot.status.reference[:3])])
    return sim, pilot, np.array(log)


def test_a_tumbling_drone_moves_as_in_gazebo():
    """The same mass, rotors and constant speeds in Gazebo Sim 8 with its own MulticopterMotorModel, 3 s from a tilted start.
    Its rotors have a tenth of the speed, so their moment of inertia counts only a tenth there."""
    d = np.load(DATA / 'x500_gazebo.npz')
    flip, base = np.diag([1.0, -1.0, -1.0]), np.array([0.0, 0.0, 0.0018691])  # the origin of Gazebo is in the middle of the body
    turn = [flip @ rotation_from_quaternion(q) @ flip for q in d['quaternion']]
    v = load_vehicle('x500')
    v.rotor_inertia *= 0.1
    v.area[:] = 0.0
    sim = Simulator(v, Ocean.from_config({}), 0.02, flip @ d['position'][0] - turn[0] @ base, euler_from_rotation(turn[0]))
    v.set_command(d['command'])
    far, tilt = [], []
    for k in range(151):
        i = np.flatnonzero(np.abs(d['t'] - k * 0.02) < 1e-6)
        if len(i):
            far.append(np.linalg.norm(sim.position + sim.R @ base - flip @ d['position'][i[0]]))
            tilt.append(np.arccos(np.clip((np.trace(turn[i[0]].T @ sim.R) - 1.0) / 2.0, -1.0, 1.0)))
        sim.step()
    assert len(far) >= 10 and np.linalg.norm(d['position'][-1] - d['position'][0]) > 20.0
    assert max(far) < 0.03 and np.degrees(max(tilt)) < 0.8


def test_hover_needs_the_power_that_the_maker_measured():
    v = load_vehicle('x500')
    v.speed[:] = v.hover
    assert v.thrusts().sum() == pytest.approx(v.mass * v.g, rel=1e-9)
    minutes = v.cfg['battery']['energy'] * 60.0 / v.shaft_power()
    assert 16.5 < minutes < 19.5  # 18 minutes


def test_ground_effect():
    x, f = load_vehicle('x500'), load_vehicle('firefly')
    assert x.ground_effect(5.0) == 1.0 and x.ground_effect(0.3, share=0.0) == 1.0
    z, R = 0.3, f.radius
    assert f.ground_effect(z) == pytest.approx(1.0 / (1.0 - (R / (4.0 * z)) ** 2))  # Cheeseman and Bennett
    values = [x.ground_effect(h) for h in (0.25, 0.3, 0.5, 0.8)]
    assert all(a > b > 1.0 for a, b in zip(values, values[1:])) and 1.04 < x.ground_effect(0.29) < 1.15
    assert x.ground_effect(0.3, speed=6.0) < x.ground_effect(0.3)


def test_allocation_gives_the_wanted_thrust_and_moments():
    for name in ('x500', 'firefly'):
        v = load_vehicle(name)
        moment = np.array([0.2, -0.15, 0.03])
        n = v.allocate(1.1 * v.weight, moment)
        assert v.mix @ (v.k * n ** 2) == pytest.approx([-1.1 * v.weight, *moment], rel=1e-9)
        n = v.allocate(1.1 * v.weight, [0.3, 0.0, 5.0])  # too much yaw: roll and thrust stay
        out = v.mix @ (v.k * n ** 2)
        assert out[:3] == pytest.approx([-1.1 * v.weight, 0.3, 0.0], abs=1e-9) and 0.0 < out[3] < 5.0


def test_flight_path_is_smooth_and_keeps_its_limits():
    p = Flight([0, 0, -10, 0, 0, 0], [[60, 0, -10], [60, 30, -20, 180]], 8.0, acceleration=2.0)
    t = np.arange(0.0, p.duration, 0.01)
    x, v, a = (np.array([getattr(p(s), k)[:3] for s in t]) for k in ('eta', 'rate', 'acceleration'))
    assert np.abs(np.gradient(x, 0.01, axis=0) - v)[2:-2].max() < 0.02 and np.abs(np.gradient(v, 0.01, axis=0) - a)[2:-2].max() < 0.05
    assert np.linalg.norm(v, axis=1).max() == pytest.approx(8.0, abs=1e-6) and np.linalg.norm(a, axis=1).max() <= 2.0 + 1e-9
    assert p(p.duration + 1.0).eta[:3] == pytest.approx([60, 30, -20])


@pytest.mark.parametrize('name', ['x500', 'firefly'])
def test_drone_in_gusty_wind(name):
    wind = {**CALM, 'wind': {'speed': 8, 'direction_from': 270, 'gust': 'natural'}}
    _, pilot, log = fly(name, lambda p: p.follow([(40, 0, -20), (40, 30, -30)], 8.0), 26.0, wind)
    assert pilot.status.finished and log[:, 3].max() < 1.5 and log[-100:, 3].max() < 0.6
    slow = fly(name, lambda p: p.follow([(40, 0, -20), (40, 30, -30)], 8.0), 26.0, wind, dt=0.005)[2]
    assert np.abs(log[49::50, :3] - slow[199::200, :3]).max() < 0.25  # the time step does not matter


def test_drone_with_a_dead_rotor_falls_into_the_water():
    c = {'name': 'fall', 'duration': 15, 'dt': 0.02, 'ocean': CALM, 'vehicles': [
        {'name': 'drone', 'model': 'x500', 'start': [0, 0, -15], 'mission': {'type': 'hold'}, 'actuator_faults': [{'actuator': 0, 'loss': 1.0, 'start': 3.0}]}]}
    m = run_scenario(c).metrics['drone']
    assert 3.5 < m['down_at_s'] < 12.0


def test_landing_on_a_boat_in_waves():
    c = {'name': 'landing', 'duration': 62, 'dt': 0.02, 'seed': 3, 'ocean': SEA, 'teams': [{'members': ['boat', 'drone']}], 'vehicles': [
        {**BOAT, 'mission': {'type': 'follow', 'points': [[400, 0, 0]], 'speed': 2.0}},
        {'name': 'drone', 'model': 'x500', 'deck': 'boat', 'navigation': 'sensors', 'sensors': {'battery': True},
         'mission': {'type': 'scout', 'home': 'boat', 'corner': [10, -10], 'length': 12, 'width': 0, 'spacing': 5, 'height': 12, 'wait': 3}}]}
    r = run_scenario(c)
    m, d, b = r.metrics['drone'], r.vehicles['drone'], r.vehicles['boat']
    assert m['landing']['stays'] and m['landing']['offset_m'] < 0.8 and m['landing']['speed_m_s'] < 1.6
    assert m['take_off_s'] < m['return_s'] < m['landed_s'] and 80.0 < m['battery_left_percent'] < 100.0
    on = d['time'] > m['landed_s'] + 1.0
    legs, at = r.agents['drone'].sim.vehicle.legs, np.array(BOAT['pad']['at'])
    q = np.array([rotation_from_euler(*e).T @ (p - s) - at for p, s, e in zip(d['position'][on], b['position'][on], b['euler'][on])])
    assert np.ptp(q[:, :2], axis=0).max() < 0.05 and np.abs(q[:, 2] + legs).max() < 0.03  # it stands, it does not slide or sink in
    assert not d['command'][on].any() and np.ptp(b['position'][on][:, 2]) > 0.15


def lean(angle, seconds=3.0):
    """A drone without power on a deck that leans to starboard."""
    c = {'name': 'lean', 'dt': 0.02, 'ocean': CALM, 'vehicles': [{**BOAT, 'mission': {'type': 'hold'}}, {'name': 'drone', 'model': 'x500', 'deck': 'boat'}]}
    _, agents, _ = build_scenario(c)
    boat, drone = agents['boat'].sim, agents['drone'].sim
    boat.initial = (np.zeros(3), np.array([radians(angle), 0.0, 0.0]), np.zeros(6))
    place, _, R = agents['boat'].pad.state(np.zeros(3), rotation_from_euler(radians(angle), 0.0, 0.0), np.zeros(6))
    drone.initial = (place - R[:, 2] * drone.vehicle.legs, np.array([radians(angle), 0.0, 0.0]), np.zeros(6))
    boat.reset(), drone.reset()
    drone.vehicle.speed[:] = 0.0
    for _ in range(round(seconds / 0.02)):
        drone.step(np.zeros(4))
        between([('boat', boat), ('drone', drone)])
        boat.reset()  # the boat stays as it is
    return (R.T @ (drone.position - place))[1]


def test_a_drone_slides_from_a_steep_deck():
    assert abs(lean(8.0)) < 0.02 and lean(35.0) > 0.3


def rescue(**person):
    return {'name': 'rescue', 'duration': 95, 'dt': 0.02, 'seed': 2, 'ocean': {**SEA, 'waves': {'hs': 0.5, 'tp': 4.0, 'direction_from': 300}},
            'objects': [{'name': 'person', 'type': 'person', 'at': [70, 20, 0], **person}], 'teams': [{'name': 'team', 'members': ['boat', 'drone']}],
            'vehicles': [{**deepcopy(BOAT), 'mission': {'type': 'assist', 'of': 'drone', 'points': [[120, 0, 0]], 'distance': 10, 'speed': 3.0}},
                         {'name': 'drone', 'model': 'x500', 'deck': 'boat',
                          'mission': {'type': 'scout', 'home': 'boat', 'look_for': ['person'], 'corner': [30, 15], 'length': 60, 'width': 20, 'spacing': 20,
                                      'height': 25, 'speed': 8, 'wait': 1}}]}


def test_drone_finds_a_person_and_the_boat_comes():
    r = run_scenario(rescue())
    d, b, team = r.metrics['drone'], r.metrics['boat'], r.summary()['teams']['team']
    assert d['found_s'] < b['told_s'] < d['found_s'] + 1.0 and b['told_s'] < b['there_s'] <= d['return_s']
    k = int(b['there_s'] / 0.1)
    person = np.array(r.objects['person'][k][:3])
    assert np.linalg.norm((r.vehicles['boat']['position'][k] - person)[:2]) < 18.0
    near = [np.linalg.norm((p - q[:3])[:2]) for p, q in zip(r.vehicles['boat']['position'], r.objects['person'])]
    assert min(near) > 5.0  # it does not run over the person
    f = r.agents['drone'].task.found
    assert np.linalg.norm((f['position'] - person)[:2]) < 6.0 and 0.0 < f['velocity'][1] < 1.0
    assert team['messages_delivered'] > 0.95 and 0.0 < team['delay_mean_s'] < 0.2


def test_drone_without_a_find_comes_back():
    c = rescue(at=[300, 300, 0])
    c['duration'] = 75
    r = run_scenario(c)
    assert 'found_s' not in r.metrics['drone'] and 'told_s' not in r.metrics['boat'] and 'return_s' in r.metrics['drone']


@pytest.mark.parametrize('change, words', [
    (lambda c: c['vehicles'][1]['mission'].update(look_for=['whale']), 'whale'),
    (lambda c: c['vehicles'][1]['mission'].update(home='nobody'), 'nobody'),
    (lambda c: c['vehicles'][0].pop('pad'), 'pad'),
    (lambda c: c.pop('teams'), 'team'),
    (lambda c: c['teams'][0].update(members=['boat', 'ghost']), 'ghost'),
    (lambda c: c['vehicles'][1].update(start=[0, 0, -5]), 'start'),
    (lambda c: c['vehicles'][1].update(model='skywalker_x8', deck=None), 'land'),
    (lambda c: c['vehicles'][0]['pad'].update(size=[2.0]), 'size'),
    (lambda c: c['vehicles'].reverse(), 'before'),
    (lambda c: c['vehicles'][1]['mission'].update(camera={'probability': 2.0}), 'probability')])
def test_mistakes_in_the_scenario_are_named(change, words):
    c = rescue()
    change(c)
    with pytest.raises(ValueError, match=words):
        build_scenario(c)


def test_radio_does_not_reach_a_vehicle_under_water():
    c = {'name': 'deep', 'duration': 12, 'dt': 0.02, 'ocean': CALM, 'teams': [{'name': 'team', 'members': ['drone', 'auv']}], 'vehicles': [
        {'name': 'drone', 'model': 'x500', 'start': [0, 0, -10]}, {'name': 'auv', 'model': 'micro_auv', 'start': [0, 5, 6], 'mission': {'type': 'heading', 'heading': 0, 'depth': 6}}]}
    r = run_scenario(c)
    assert not r.agents['drone'].heard and not r.agents['auv'].heard


def test_link_gives_every_member_its_turn():
    link, sent = Link({'type': 'radio'}, 3, 1), []
    for k in range(3000):
        for j, i, m in link.step(k * 0.01, lambda i: (i, k), [np.zeros(3), np.array([50.0, 0, 0]), np.array([0, 50.0, 0])], [True, True, False]):
            sent.append((j, i))
    assert {(0, 1), (1, 0)} == set(sent)  # the third one is switched off


def test_floating_person_drifts_with_current_and_wind():
    def drift(wind, current):
        o = Ocean.from_config({'seabed_depth': 40, 'wind': {'speed': wind, 'direction_from': 270}, 'current': {'speed': current, 'direction_to': 0, 'profile': 'uniform'}}, 1)
        p = LooseObject({'name': 'p', 'type': 'person', 'at': [0, 0, 0]}, o)
        p.position[2] = p.mass / p.water * p.box[2] - p.half  # floats at rest. Dropped into the water it goes up and down for minutes
        for k in range(12000):  # the last part of the drag is slow, because it goes with the square of the speed
            p.step(k * 0.02, 0.02)
        return p.velocity, -(p.position[2] - p.half)
    v, top = drift(10.0, 0.0)
    assert 0.09 < top < 0.13 and abs(v[0]) < 1e-3 and 0.03 < v[1] < 0.15
    water, air = 0.5 * 1025.0 * (1.0 - top / 0.62), 0.5 * 1.225 * top / 0.62  # both drags with the same area and coefficient
    blow = 10.0 * Ocean.from_config({'wind': {'speed': 10.0}}, 1).wind.factor(0.5 * top)
    assert v[1] == pytest.approx(blow * sqrt(air / water) / (1.0 + sqrt(air / water)), rel=0.02)
    v, _ = drift(0.0, 0.4)
    assert v[0] == pytest.approx(0.4, abs=0.01)


def test_person_in_the_picture_of_the_drone():
    c = rescue(at=[8, 0, 0])
    c['vehicles'][1] = {'name': 'drone', 'model': 'x500', 'start': [0, 0, -12]}
    c.pop('teams'), c['vehicles'].pop(0), c.update(ocean=CALM)
    a = build_scenario(c)[1]['drone']
    boxes = a.cameras['camera'].boxes(a.sim, objects=a.objects)
    assert [b['label'] for b in boxes] == ['person'] and boxes[0]['distance'] == pytest.approx(sqrt(8 ** 2 + 12 ** 2), abs=0.4)


def test_two_swarms_in_the_air():
    for model, start, speed, least in (('x500', [0, 0, -15], 4.0, 3.0), ('skywalker_x8', [0, 0, -80], 18.0, 12.0)):
        c = {'name': 'swarm', 'duration': 30, 'dt': 0.02, 'seed': 1, 'ocean': {**CALM, 'wind': {'speed': 5, 'direction_from': 200, 'gust': 'natural'}}, 'swarms': [
            {'name': 's', 'model': model, 'count': 3, 'start': start, 'formation': {'shape': 'wedge', 'spacing': 8 if model == 'x500' else 25},
             'link': {'type': 'radio'}, 'mission': {'type': 'follow', 'points': [[900, 0, start[2]]], 'speed': speed}}]}
        m = run_scenario(c).swarm_metrics['s']
        assert m['min_distance_m'] > least and m['messages_delivered'] > 0.9
        c['swarms'][0]['link'] = {'type': 'acoustic'}
        with pytest.raises(ValueError, match='radio'):
            build_scenario(c)


def route(wind, **more):
    return {'name': 'route', 'duration': 60, 'dt': 0.02, 'seed': 1, 'ocean': {**CALM, 'wind': {'speed': wind, 'direction_from': 90, 'gust': 'natural'}}, 'vehicles': [
        {'name': 'plane', 'model': 'skywalker_x8', 'start': [0, 0, -80], 'mission': {'type': 'follow', 'points': [[400, 0, -80], [400, 400, -100]]}, **more}]}


def test_aircraft_flies_its_route_in_the_wind():
    for wind, most in ((0.0, 25.0), (6.0, 60.0)):
        r = run_scenario(route(wind))
        d = r.vehicles['plane']
        assert r.metrics['plane']['height_error_rms_m'] < 6.0 and r.agents['plane'].sim.capsized is None
        early = d['time'] < 15.0
        assert np.abs(d['position'][early, 1]).max() < most
    with pytest.raises(ValueError, match='negative'):
        c = route(0.0)
        c['vehicles'][0]['mission']['points'] = [[400, 0, 5]]
        build_scenario(c)


def test_aircraft_without_motor_glides_into_the_sea():
    r = run_scenario(route(0.0, actuator_faults=[{'actuator': 2, 'loss': 1.0, 'start': 5.0}]))
    assert 8.0 < r.metrics['plane']['down_at_s'] < 50.0


def test_aircraft_leaves_out_lanes_that_are_too_close():
    c = {'name': 'lanes', 'ocean': CALM, 'vehicles': [{'name': 'plane', 'model': 'skywalker_x8', 'start': [0, 0, -80], 'mission': {
        'type': 'scout', 'corner': [0, 0], 'length': 400, 'width': 320, 'spacing': 80, 'height': 80}}]}
    lanes = build_scenario(c)[1]['plane'].task.lanes
    east = [p[1] for p in lanes[::2]]
    assert sorted(east) == [0, 80, 160, 240, 320] and min(abs(np.diff(east))) >= 160 and all(a[1] == b[1] for a, b in zip(lanes[::2], lanes[1::2]))


def test_gyro_makes_the_boat_calmer():
    c = {'name': 'gyro', 'duration': 60, 'dt': 0.02, 'seed': 2, 'ocean': {**CALM, 'waves': {'hs': 0.8, 'tp': 4.0, 'direction_from': 90}}, 'vehicles': [
        {'name': 'boat', 'model': 'survey_usv', 'start': [0, 0, 0], 'mission': {'type': 'heading', 'heading': 0, 'speed': 1.5}}]}
    off = deepcopy(c)
    off['vehicles'][0]['gyro'] = False
    roll = [np.std(run_scenario(x).vehicles['boat']['euler'][100:, 0]) for x in (c, off)]
    assert roll[0] < 0.85 * roll[1]


def test_snake_robot_bends_on_its_way():
    c = {'name': 'snake', 'duration': 45, 'dt': 0.02, 'seed': 1, 'ocean': {'seabed_depth': 30, 'current': {'speed': 0.2, 'direction_to': 90}}, 'vehicles': [
        {'name': 'robot', 'model': 'eelume', 'start': [0, 0, 8], 'autopilot': {'shape': [[0, [0] * 8], [15, [30, 0, 30, 0, 30, 0, 30, 0]]]},
         'mission': {'type': 'follow', 'points': [[5, 0, 8, 0]]}}]}
    r = run_scenario(c)
    d = r.vehicles['robot']
    assert np.degrees(d['joints'][-1]) == pytest.approx([30, 0, 30, 0, 30, 0, 30, 0], abs=3.0)
    assert r.metrics['robot']['path_error_max_m'] < 0.8 and np.isfinite(d['command']).all()


def test_drone_swings_around_its_heading():
    sim, _, log = fly('x500', lambda p: p.go_to([5, 5, -20], yaw=pi / 2), 10.0)
    assert atan2(sim.R[1, 0], sim.R[0, 0]) == pytest.approx(pi / 2, abs=0.05) and log[-1, 3] < 0.1
