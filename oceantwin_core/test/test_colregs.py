"""Rules of the road: who gives way, the pilot in all encounters of Imazu, the judge, and vehicles on tracks."""
from math import cos, pi, radians, sin
from types import SimpleNamespace

import numpy as np
import pytest

from oceantwin_core.colregs import Avoidance, approach, judge, situation
from oceantwin_core.encounters import RANGE, SAME, TABLE, encounter, number
from oceantwin_core.frames import wrap
from oceantwin_core.guidance import LineOfSight
from oceantwin_core.scenario import load_scenario, run_scenario
from oceantwin_core.track import Track
from oceantwin_core.vehicles import load_vehicle


def v(course, speed=1.0):
    return speed * np.array([cos(radians(course)), sin(radians(course))])


@pytest.mark.parametrize('place, course, speed, role, other', [
    ((1000, 0), 180, 1.0, 'head_on', 'head_on'),
    ((1000, 50), 184, 1.0, 'head_on', 'head_on'),
    ((700, 700), -90, 1.0, 'give_way', 'stand_on'),         # comes from starboard
    ((700, -700), 90, 1.0, 'stand_on', 'give_way'),         # comes from port
    ((500, 0), 0, 0.4, 'overtaking', 'overtaken'),          # slower ship ahead
    ((-500, 100), 0, 2.0, 'overtaken', 'overtaking'),       # faster ship behind
    ((-500, 500), -45, 1.6, 'overtaken', 'overtaking'),     # 135 deg from the bow, more than 22.5 deg abaft the beam
    ((-200, 700), -60, 1.6, 'give_way', 'stand_on'),        # 106 deg from the bow: still crossing
])
def test_who_gives_way(place, course, speed, role, other):
    p, q = np.zeros(2), np.array(place, float)
    assert situation(p, v(0), q, v(course, speed)) == role
    assert situation(q, v(course, speed), p, v(0)) == other


def test_closest_approach():
    t, d = approach((0, 0), (1, 0), (100, 10), (-1, 0))
    assert (t, d) == pytest.approx((50.0, 10.0))
    assert approach((0, 0), (1, 0), (-100, 0), (-1, 0))[0] < 0.0           # they go away from each other
    assert approach((0, 0), (1, 0), (0, 30), (1, 0)) == pytest.approx((0.0, 30.0))


def test_all_ships_of_the_table_meet():
    assert len(TABLE) == 22 and number('imazu_07') == number('imazu_7') == 7
    starts = {}
    for k, ships in TABLE.items():
        starts.setdefault(tuple(sorted(ships)), []).append(k)
    assert [v for v in starts.values() if len(v) > 1] == [[a, b] for b, a in SAME.items()]  # as in the published tables
    assert number('imazu_23') is None and number('fleet') is None
    for k in TABLE:
        c = encounter(k)
        own, others = c['vehicles'][0], c['vehicles'][1:]
        time = -own['start'][0] / own['initial_speed']
        for o in others:
            assert Track.of(o['track']).at(time)[0] == pytest.approx([0.0, 0.0], abs=0.002 * RANGE * 1852)
    assert load_scenario('imazu_05')['name'] == 'imazu_05'


class Ship:
    """A point that turns with a limited rate. Enough to test the choice of the course without the model of a ship."""

    def __init__(self, vehicle, start, course, speed, path=None, avoid=None):
        self.p, self.c, self.u, self.speed = np.array(start, float), radians(course), speed, speed
        self.cfg = {} if avoid else {'track': True}
        self.sim = SimpleNamespace(vehicle=vehicle)
        self.avoid, control = avoid, vehicle.cfg['control']
        self.rate, self.lag = 0.8 * control['max_yaw_rate'], 6.0 * vehicle.size[0] / speed
        self.path = path and LineOfSight([[*q, 0] for q in path], control['lookahead'], control['acceptance_radius'])
        self.log = []

    def step(self, t, dt, others):
        self.log.append([t, *self.p, self.c, self.u])
        u, c = self.speed, self.c
        if self.path:
            c, _ = self.path.update(*self.p, 0.0 if self.avoid.said else dt)
            order = self.avoid.update(t, self.p, self.u * np.array([cos(self.c), sin(self.c)]), self.path.ahead, self.speed,
                                      {n: (o.p, o.u * np.array([cos(o.c), sin(o.c)]), o.sim.vehicle.size[0]) for n, o in others.items()})
            c, u = order or (c, u)
        self.c = wrap(self.c + np.clip(wrap(c - self.c), -self.rate * dt, self.rate * dt))
        self.u += (u - self.u) * dt / self.lag
        self.p = self.p + dt * self.u * np.array([cos(self.c), sin(self.c)])


def sail(ships, duration, dt=0.4):
    for i in range(round(duration / dt)):
        for name, s in ships.items():
            s.step(i * dt, dt, {n: o for n, o in ships.items() if n != name})
    logs = {n: np.array(s.log) for n, s in ships.items()}
    return SimpleNamespace(agents=ships, vehicles={n: {
        'time': d[:, 0], 'position': np.column_stack([d[:, 1:3], 0 * d[:, 0]]), 'euler': np.column_stack([0 * d[:, :2], d[:, 3]]),
        'nu': np.column_stack([d[:, 4], np.zeros((len(d), 5))])} for n, d in logs.items()})


def meet(k, avoid=True, model='survey_boat'):
    c, ships = encounter(k, model), {}
    for e in c['vehicles']:
        vehicle = load_vehicle(model)
        if e['name'] == 'own':
            pilot = (Avoidance(vehicle) if avoid is True else avoid)
            ships['own'] = Ship(vehicle, e['start'][:2], 0, e['initial_speed'], [e['start'][:2], e['mission']['points'][0][:2]], pilot)
        else:
            ships[e['name']] = Ship(vehicle, e['track']['start'], e['track']['course'], e['track']['speed'])
    return sail(ships, c['duration'])


@pytest.mark.parametrize('k', TABLE)
def test_encounters_of_imazu(k):
    r = meet(k)
    keep = Avoidance(load_vehicle('survey_boat')).distance
    own = r.vehicles['own']
    for name, d in r.vehicles.items():
        if name != 'own':
            assert np.linalg.norm(d['position'] - own['position'], axis=1).min() > 0.8 * keep
    meetings = judge(r)
    assert meetings and all(m['safe'] and not m['broken_rules']['own'] for m in meetings), meetings
    assert abs(own['position'][-1, 1]) < 15.0                               # back on the route


def test_two_pilots_pass_port_to_port():
    a, b = load_vehicle('survey_boat'), load_vehicle('survey_boat')
    r = sail({'a': Ship(a, (-250, 0), 0, 2.0, [(-250, 0), (600, 0)], Avoidance(a)),
              'b': Ship(b, (250, 0), 180, 2.0, [(250, 0), (-600, 0)], Avoidance(b))}, 200)
    m, = judge(r)
    assert m['roles'] == {'a': 'head_on', 'b': 'head_on'} and m['safe']
    assert m['broken_rules'] == {'a': [], 'b': []}
    i = int(np.argmin(np.linalg.norm(r.vehicles['a']['position'] - r.vehicles['b']['position'], axis=1)))
    assert r.vehicles['a']['position'][i, 1] - r.vehicles['b']['position'][i, 1] > 15.0  # each one has the other on its port side


class Port:
    """Turns to port for everybody."""
    said = None

    def update(self, t, position, velocity, path, speed, others, world=None):
        near = min(np.linalg.norm(np.array(p[:2]) - position) for p, _, _ in others.values())
        return (-1.0, speed) if near < 170.0 and t < 130.0 else None


class Blind(Port):
    def update(self, *a, **k):
        return None


def test_judge_finds_broken_rules():
    broken = {k: judge(meet(k, Port()))[0]['broken_rules']['own'] for k in (1, 2, 4)}
    assert any(b.startswith('14') for b in broken[1])
    assert any(b.startswith('15: turned') for b in broken[2])
    m = judge(meet(2, Blind()))[0]
    assert not m['safe'] and m['distance_min_m'] < 2.0
    assert any(b.startswith('8 and 16') for b in m['broken_rules']['own']) and any('close' in b for b in m['broken_rules']['own'])
    assert not judge(meet(4, Blind()))[0]['broken_rules']['ship_1']         # it only follows its track


def test_track():
    t = Track([[0, 0, 0], [10, 20, 0], [30, 20, 40]])
    for time, n, e in ((0, 0, 0), (10, 20, 0), (30, 20, 40)):
        assert t.at(time)[0] == pytest.approx([n, e])
    for time in (3.0, 9.999, 17.0):                                      # the velocity is the derivative of the place
        assert (t.at(time + 1e-4)[0] - t.at(time - 1e-4)[0]) / 2e-4 == pytest.approx(t.at(time)[1], abs=2e-3)
    assert t.at(40.0)[1] == pytest.approx([0, 0]) and t.at(40.0)[0] == pytest.approx([20, 40])
    straight = Track.of({'start': [5, 6], 'course': 90, 'speed': 3})
    assert straight.at(10.0)[0] == pytest.approx([5, 36]) and straight.at(10.0)[1] == pytest.approx([0, 3])
    for bad in ({'points': [[0, 0, 0]]}, {'points': [[0, 0, 0], [0, 1, 1]]}, {'start': [0, 0], 'course': 3}, {'points': [[0, 0, 0], [1, 1, 1]], 'color': 1}):
        with pytest.raises(ValueError):
            Track.of(bad)


def test_vehicle_on_a_track_is_seen_and_makes_waves():
    r = run_scenario({'name': 'track', 'duration': 12, 'dt': 0.05, 'vehicles': [
        {'name': 'boat', 'model': 'survey_boat', 'start': [0, 0, 0], 'mission': {'type': 'hold'}},
        {'name': 'ship', 'model': 'supply_vessel', 'track': {'start': [60, -60], 'course': 90, 'speed': 6}}]})
    d = r.vehicles['ship']
    assert d['position'][-1, :2] == pytest.approx([60, -60 + 6 * d['time'][-1]], abs=1e-6)
    assert d['nu'][-1, 0] == pytest.approx(6.0) and d['euler'][-1, 2] == pytest.approx(pi / 2)
    boat, ship = r.agents['boat'], r.agents['ship']
    assert ship.sim in boat.sensors.others and ship.sim.ocean.neighbors.hull.makes_waves
    target = boat.sensors._ais(boat.sim, {'max_range': 1000.0}, None, None)['targets'][0]
    assert target['speed'] == pytest.approx(6.0) and target['course'] == pytest.approx(pi / 2)


def test_wrong_entries():
    boat = {'name': 'a', 'model': 'survey_boat', 'start': [0, 0, 0]}
    for extra in ({'avoid': True, 'model': 'micro_auv'}, {'track': {'start': [0, 0], 'course': 0, 'speed': 1}, 'mission': {'type': 'hold'}}, {'track': {'start': [0, 0], 'course': 0, 'speed': 1}, 'model': 'micro_auv'}):
        with pytest.raises(ValueError):
            run_scenario({'name': 'x', 'duration': 1, 'vehicles': [{**boat, **extra}]})
    with pytest.raises(ValueError):
        encounter(1, 'micro_auv')


def test_avoidance_in_the_full_simulation():
    c = encounter(2, 'survey_boat')
    r = run_scenario(c, duration=150)
    m, = r.encounters
    assert m['roles']['own'] == 'give_way' and m['safe'] and not m['broken_rules']['own'] and m['turns_deg']['own'] > 15.0
    assert r.summary()['encounters'] == r.encounters
