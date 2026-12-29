import copy
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from oceantwin_core import fields
from oceantwin_core.agent import Agent
from oceantwin_core.mppi import PIECES, SUB, Chart, Mppi, _distance_transform, _savitzky_golay
from oceantwin_core.scenario import load_scenario, run_scenario
from oceantwin_core.vehicles import load_vehicle
from oceantwin_core.view import replay_of
from oceantwin_core.world import World

EXAMPLES = Path(__file__).resolve().parents[2] / 'examples'
POST = {'type': 'pier', 'from': [24, -1], 'to': [24, 1.5], 'width': 2}
ROUTE = {'type': 'follow', 'points': [[0, 0, 0], [60, 0, 0]]}


def scenario(planner, structures=(POST,), others=(), model='survey_boat', duration=26, **more):
    boat = {'name': 'boat', 'model': model, 'start': [0, 0, 0], 'heading': 0, 'initial_speed': 2.0, 'mission': copy.deepcopy(ROUTE), **more}
    if planner:
        boat['planner'] = planner
    return {'name': 'test', 'duration': duration, 'ocean': {'seabed_depth': 10}, 'world': {'structures': list(structures)},
            'vehicles': [boat, *others]}


def test_filter_has_the_weights_of_savitzky_and_golay():
    # Table of their paper from 1964 for a parabola through 5 and 7 points
    assert np.allclose(_savitzky_golay(5, 2) * 35, [-3, 12, 17, 12, -3])
    assert np.allclose(_savitzky_golay(7, 2) * 21, [-2, 3, 6, 7, 6, 3, -2])


def test_distance_transform_against_all_pairs():
    blocked = np.random.default_rng(1).random((23, 31)) > 0.97
    i, j = np.indices(blocked.shape)
    n, e = np.nonzero(blocked)
    assert np.allclose(_distance_transform(blocked), np.hypot(i[..., None] - n, j[..., None] - e).min(-1))


def test_chart_agrees_with_the_world():
    world = World.from_config({'structures': [POST, {'type': 'buoy', 'at': [10, -9], 'mark': 'port'}]}, 10.0, 0)
    chart = Chart(world, 30.0, 0.4, 6.0, 0.5, 0.3, 0.6)
    chart.look([5.0, 0.0, 0.0])
    p = np.random.default_rng(2).uniform([-10, -20], [35, 20], (500, 2))
    exact = np.min([world.solids.distance(np.column_stack([p, np.full(500, z)])) for z in (0.0, 0.4, -0.6)], axis=0)
    assert np.abs(chart(p) - np.minimum(exact, 6.0)).max() < 0.4 and exact.min() < 0.1 and exact.max() > 6.0


def test_shallow_water_counts_as_an_obstacle():
    world = SimpleNamespace(structures=(), terrain=True, height=lambda n, e: np.where(e > 12.0, -0.4, -8.0))
    chart = Chart(world, 30.0, 0.5, 20.0, 0.5, 0.3)
    chart.look([0.0, 0.0, 0.0])
    assert np.allclose(chart(np.array([[0.0, 0.0], [5.0, 8.0]])), [12.0, 4.0], atol=0.6)


def test_model_follows_the_first_order_delay():
    m = Mppi(load_vehicle('survey_boat'))
    plan = np.zeros((1, PIECES, 2))
    plan[..., 0], plan[..., 1] = 0.1, -0.5
    way, course, speed = m._follow(plan, np.zeros(2), 0.3, 0.0, 2.0, 2.0)
    t = m.dt * np.arange(1, PIECES * SUB + 1)
    assert np.allclose(speed[0], 1.0 + np.exp(-t / m.slowing))
    assert np.allclose(course[0], 0.3 + 0.1 * (t - m.lag * (1 - np.exp(-t / m.lag))), atol=0.03)
    assert np.allclose(np.linalg.norm(np.diff(way[0], axis=0), axis=1), speed[0, 1:] * m.dt)


def test_stays_on_a_free_route():
    m = Mppi(load_vehicle('survey_boat'))
    path = np.array([[0.0, 0.0], [200.0, 0.0]])
    said = [m.update(i * m.period, [0, 0, 0], 0.0, 0.0, 2.0, path, 2.0, {}) for i in range(40)]
    assert abs(np.mean([c for c, _ in said])) < 0.05 and np.mean([u for _, u in said]) > 1.8


def test_goes_around_a_pier_that_the_boat_would_hit():
    without, with_ = run_scenario(scenario(None)), run_scenario(scenario(True))
    assert without.metrics['boat']['contacts'][0]['with'] == 'pier' and 'contacts' not in with_.metrics['boat']
    assert with_.metrics['boat']['structure_distance_min_m'] > 1.5
    assert with_.vehicles['boat']['position'][-1, 0] > 38.0
    plans = replay_of(with_)['plans'][0]
    assert plans['vehicle'] == 'boat' and len(plans['time']) == len(plans['shape']) > 40


def test_keeps_clear_of_a_boat_that_comes_across():
    other = {'name': 'other', 'model': 'survey_boat', 'start': [28, -28, 0], 'heading': 90, 'initial_speed': 2.0,
             'mission': {'type': 'follow', 'points': [[28, -28, 0], [28, 60, 0]]}}
    without, with_ = (run_scenario(scenario(p, (), (copy.deepcopy(other),))) for p in (None, True))
    assert without.metrics['boat']['contacts'][0]['with'] == 'other' and with_.min_separation['distance_m'] > 5.0


def test_same_seed_same_way():
    a, b = (run_scenario(scenario({'samples': 100}, duration=8)).vehicles['boat']['position'] for _ in range(2))
    assert np.array_equal(a, b)


def test_a_planner_of_the_user():
    code = f"{EXAMPLES / 'own_planner.py'}:Whiskers"
    r = run_scenario(scenario({'code': code, 'clearance': 2.0}))
    assert r.metrics['boat']['structure_distance_min_m'] > 1.0 and r.plans['boat'][0][1].shape == (38, 25, 2)


@pytest.mark.parametrize('more', [{'model': 'bluerov2_heavy'}, {'avoid': True}])
def test_wrong_use_is_reported(more):
    with pytest.raises(ValueError, match='planner'):
        Agent({'name': 'x', 'model': 'survey_boat', 'planner': True, **more}, {}, 0)


def test_ready_scenario():
    cfg = load_scenario('find_a_way')
    assert cfg['vehicles'][0]['planner'] is True


def test_random_field():
    r = fields.run((3, 'otter', True))
    assert not r['hit'] and r['finish_time_s'] is not None and 1.0 <= r['way_m'] / r['straight_m'] < 1.15
