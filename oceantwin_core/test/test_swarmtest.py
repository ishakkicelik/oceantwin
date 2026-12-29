"""The random swarm test, see swarmtest.py."""
import numpy as np
import pytest

from oceantwin_core.scenario import run_scenario
from oceantwin_core.swarm import Swarm
from oceantwin_core.swarmtest import gap, run, scenario, smallest_gap, touched


def test_gap_between_hulls():
    """Side by side, one behind the other, crossing, and at a right angle. Hulls of 4 m x 1 m with round ends."""
    size, north, east = (4.0, 1.0), [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]
    p = np.zeros((4, 3))
    q = np.array([[0.0, 3.0, 0.0], [6.0, 0.0, 0.0], [0.5, 0.5, 0.0], [0.0, 4.0, 0.0]])
    got = gap(p, np.array([north] * 4), q, np.array([north, north, east, east]), size)
    np.testing.assert_allclose(got, [2.0, 2.0, -1.0, 1.5], atol=0.1)


def test_two_failed_members_are_counted_apart():
    """Three boats side by side, 6 m apart. The first drifts through the second. Before both have failed this is a collision, afterwards not."""
    class Boat:
        def __init__(self, name):
            self.name, self.sim = name, type('S', (), {'vehicle': type('V', (), {'size': np.array([4.0, 1.0, 1.0])})()})()
    t = np.arange(0.0, 10.0, 0.5)
    tracks = {n: {'time': t, 'position': np.column_stack([0.0 * t, y + v * t, 0.0 * t]), 'euler': np.zeros((t.size, 3))}
              for n, y, v in (('a', 0.0, 1.0), ('b', 6.0, 0.0), ('c', 12.0, 0.0))}
    boats = [Boat(n) for n in 'abc']
    assert smallest_gap(boats, tracks)[0] == pytest.approx(-1.0)
    failures = [{'member': 0, 'time': 1.0}, {'member': 1, 'time': 2.0}]
    assert smallest_gap(boats, tracks, failures)[0] == pytest.approx(1.5)  # a and c at the end
    assert smallest_gap(boats, tracks, failures, failed=True)[0] == pytest.approx(-1.0)


def test_auvs_pass_a_failed_one_and_wait_at_the_end():
    """The first of three AUVs in a column stops. The others pass below it, and at the end they circle without coming closer."""
    r = run_scenario({'duration': 130, 'dt': 0.04, 'seed': 1, 'ocean': {'seabed_depth': 20},
                      'swarms': [{'name': 'auv', 'model': 'micro_auv', 'count': 3, 'start': [0, 0, 7], 'behavior': 'formation',
                                  'formation': {'shape': 'column', 'spacing': 6}, 'link': {'type': 'acoustic'}, 'failures': [{'member': 0, 'time': 20}],
                                  'mission': {'type': 'follow', 'points': [[70, 0, 7]], 'speed': 1.0}}]})
    q = r.swarms[0]
    assert smallest_gap(q.agents, r.vehicles)[0] > 1.0
    assert q.finish_time is not None and q.finish_time < 80
    a, b = r.vehicles['auv_02'], r.vehicles['auv_03']
    late = a['time'] > q.finish_time + 10
    d = np.linalg.norm(a['position'] - b['position'], axis=1)[late]
    assert 4.0 < d.min() and d.max() < 8.0


def test_free_boat_takes_a_lane_from_one_that_is_far_away():
    """In one of the random runs the last lane belonged to a boat 200 m away, while a free one waited beside it."""
    class Pilot:
        def __init__(self, to_go):
            self.status, self.held = type('S', (), {'mode': 'follow', 'finished': to_go is None, 'distance_to_go': to_go or 0.0})(), False

        def hold(self):
            self.held = True
    swarm = object.__new__(Swarm)
    swarm.lanes = [np.array([[0.0, 45.0, 0.0], [150.0, 45.0, 0.0]]), np.array([[0.0, 60.0, 0.0], [150.0, 60.0, 0.0]])]
    swarm.agents = [type('A', (), {'pilot': Pilot(x)})() for x in (150.0 + 200.0, 90.0, None)]
    swarm.alive, swarm.job = [True] * 3, [0, 1, None]
    here = np.array([0.0, 30.0])                                  # 15 m from the lane 0, 30 m from the lane 1
    assert swarm._take_over(np.array([0.0, -60.0])) is None       # 105 m are not less than half of 200 m
    assert swarm._take_over(here) == 0 and swarm.job == [None, 1, None] and swarm.agents[0].pilot.held
    assert swarm._take_over(here) is None and not swarm.agents[1].pilot.held  # the other one is already in its lane


def test_free_member_does_not_wait_at_the_end_of_a_lane():
    """The others turn there. In one of the random runs a boat hit such a one."""
    asked = []
    swarm = object.__new__(Swarm)
    swarm.lanes = [np.array([[0.0, e, 0.0], [150.0, e, 0.0]]) for e in (0.0, 15.0)]
    swarm.done, swarm.berth, swarm.safe, swarm.speed = [0], {}, 11.0, 2.0
    swarm.agents = [type('A', (), {'pilot': type('P', (), {'follow': lambda self, points, speed: asked.append(points[0])})()})() for _ in range(3)]
    for i in range(3):
        swarm._wait(i, np.array([0.0, 2.0]))
    assert np.allclose(asked, [[14.3, 0.0, 0.0], [135.7, 0.0, 0.0]]) and list(swarm.berth) == [0, 1]  # no place is left for the third one


def test_a_boat_that_gives_way_keeps_its_place():
    """In a current of 0.4 m/s it would drift 40 m in the time of this test."""
    from oceantwin_core.scenario import build_scenario
    _, agents, _ = build_scenario({'name': 'stop', 'ocean': {'seabed_depth': 20, 'current': {'speed': 0.4, 'direction_to': 90, 'profile': 'uniform'}}, 'dt': 0.04,
                                   'vehicles': [{'name': 'boat', 'model': 'survey_boat', 'start': [0, 0, 0], 'mission': {'type': 'follow', 'points': [[80, 0, 0]], 'speed': 2.0}}]})
    a, way = agents['boat'], []
    for k in range(int(100 / 0.04)):
        a.pilot.give_way = (0.0, 0.0) if a.sim.t > 10.0 else (0.0, 1.0)
        a.step(agents)
        way.append(a.sim.position[:2].copy())
    way = np.array(way)
    stop = a.pilot.halt[:2]
    assert np.linalg.norm(way[int(30 / 0.04):] - stop, axis=1).max() < 6.0  # its circle has 3 m
    a.pilot.give_way = (0.0, 1.0)
    for k in range(int(70 / 0.04)):
        a.step(agents)
    assert a.pilot.status.finished


def test_runs_differ_and_are_repeatable():
    a, b = scenario(1), scenario(2)
    assert a == scenario(1) and a['ocean'] != b['ocean']
    assert sum(s['count'] for s in a['swarms']) == 36 and all(1 <= len(s['failures']) <= s['count'] // 4 for s in a['swarms'])


def test_small_swarm_does_its_work():
    """Two boats and three AUVs, one of each fails. The other boat needs about 116 s, because it has to sail a third lane."""
    r = run((3, 2, 3, 40.0, 130))
    assert r['boat']['failed'] == r['auv']['failed'] == 1
    assert not r['boat']['collision'] and not r['auv']['collision']
    assert r['boat']['lanes_done'] == '4/4' and r['boat']['area'] > 0.97
    assert r['auv']['messages_delivered'] == pytest.approx(0.95, abs=0.05)


def test_contacts_of_the_simulator_count():
    """Member 0 fails at 10 s and member 1 at 20 s. A contact after that is one between failed members, one before is a collision."""
    from types import SimpleNamespace
    agents = [SimpleNamespace(name=n) for n in ('a', 'b', 'c')]
    failures = [{'member': 0, 'time': 10.0}, {'member': 1, 'time': 20.0}]
    for start, partner, expected in ((25.0, 'b', (False, True)), (15.0, 'b', (True, False)), (25.0, 'c', (True, False)), (25.0, 'ground', (False, False))):
        metrics = {'a': {'contacts': [{'with': partner, 'start_s': start}]}, 'b': {}, 'c': {}}
        assert touched(agents, metrics, failures) == expected
    assert touched(agents, {'a': {}, 'b': {}, 'c': {}}) == (False, False)
