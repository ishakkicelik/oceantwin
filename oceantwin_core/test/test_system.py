"""Complete vehicles: navigation, faults, digital twin, scenarios and the viewer."""
import json
import re
from itertools import count

import numpy as np
import pytest

from oceantwin_core.acoustics import AcousticChannel
from oceantwin_core.entries import dice
from oceantwin_core.guidance import distance_to_path
from oceantwin_core.scenario import run_scenario
from oceantwin_core.trajectories import lawnmower

SEA = {'seabed_depth': 30, 'current': {'speed': 0.2, 'direction_to': 60},
       'waves': {'hs': 0.5, 'tp': 5, 'direction_from': 250}, 'wind': {'speed': 5, 'direction_from': 250}}


def scenario(duration, **vehicle):
    return {'name': 'test', 'duration': duration, 'seed': 2, 'ocean': SEA, 'vehicles': [vehicle]}


def rov(duration, **changes):
    return scenario(duration, model='bluerov2_heavy', name='v', start=[0, 0, 6], navigation='sensors',
                    sensors={'usbl': {'noise': 0.1, 'rate': 1.0}},
                    mission={'type': 'follow', 'points': [[5, 0, 6], [5, 4, 6], [0, 4, 7], [0, 0, 6]]}, **changes)


def test_thruster_failure_is_found_and_no_other():
    fault = [{'actuator': 1, 'loss': 1.0, 'start': 50}]
    r = run_scenario(rov(110, twin=True, reconfigure=True, actuator_faults=fault))
    found = r.metrics['v']['detected_faults']
    assert list(found) == ['thruster_2'] and 50 < found['thruster_2'] < 80
    assert r.metrics['v']['path_error_max_m'] < 0.4


def test_healthy_rov_gives_no_alarm_and_the_right_current():
    r = run_scenario(rov(110, twin=True))
    assert r.metrics['v']['detected_faults'] == {}
    truth = 0.2 * np.array([np.cos(np.radians(60)), np.sin(np.radians(60))])
    np.testing.assert_allclose(np.mean(r.vehicles['v']['current'][-300:], axis=0), truth, atol=0.06)


@pytest.mark.parametrize('speed, direction, points', [(0.5, 315, [[20, 0, 6], [20, 12, 6]]), (0.5, 250, [[0, 2, 15], [35, 2, 15]]),
                                                      (0.35, 60, [[0, 2, 15], [35, 2, 15]]), (0.6, 135, [[20, 0, 6], [20, 12, 6]])])
def test_strong_current_is_not_a_fault(speed, direction, points):
    """The drag of a strong current is far from the straight line of a filter. The twin must still find it."""
    r = run_scenario({'name': 'strong', 'duration': 50, 'seed': 3, 'ocean': {'seabed_depth': 25, 'current': {'speed': speed, 'direction_to': direction}},
                      'vehicles': [{'name': 'v', 'model': 'bluerov2_heavy', 'start': [0, 0, 6], 'navigation': 'sensors', 'twin': True,
                                    'mission': {'type': 'follow', 'points': points, 'speed': 0.35}}]})
    a = np.radians(direction)
    assert r.metrics['v']['detected_faults'] == {} and r.vehicles['v']['loss'][-1].max() < 0.1
    np.testing.assert_allclose(r.vehicles['v']['current'][-1], speed * np.array([np.cos(a), np.sin(a)]), atol=0.02)


@pytest.mark.parametrize('model, start, points, limit', [
    ('otter', [0, 0, 0], [[70, 0, 0], [70, 40, 0]], 4.0),
    ('remus100', [0, 0, 8], [[120, 0, 10], [120, 80, 10]], 9.0)])
def test_path_following(model, start, points, limit):
    r = run_scenario(scenario(200, model=model, name='v', start=start, navigation='sensors',
                              mission={'type': 'follow', 'points': points}))
    m = r.metrics['v']
    assert m['finish_time_s'] is not None and m['path_error_max_m'] < limit


def test_same_seed_gives_the_same_run():
    a, b = (run_scenario(rov(5)).vehicles['v']['position'] for _ in range(2))
    assert np.array_equal(a, b)
    assert not np.array_equal(a, run_scenario(rov(5), seed=9).vehicles['v']['position'])


@pytest.mark.parametrize('seed', [1, 2])
def test_lost_dvl_is_not_a_fault(seed):
    """Without the DVL the velocity is known poorly. The twin must not blame the propeller for that."""
    m = run_scenario({'duration': 200, 'seed': seed, 'ocean': {'seabed_depth': 80, 'current': {'speed': 0.1, 'direction_to': 120}},
                      'vehicles': [{'name': 'auv', 'model': 'remus100', 'start': [0, 0, 40], 'heading': 180, 'navigation': 'sensors',
                                    'twin': True, 'sensors': {'usbl': {'reference': [-200, 0, 0], 'max_range': 1500}},
                                    'sensor_faults': [{'sensor': 'dvl', 'type': 'dropout', 'start': 60}],
                                    'mission': {'type': 'follow', 'points': [[0, 0, 40], [-200, 0, 40], [-150, 200, 40]]}}]}).metrics['auv']
    assert m['detected_faults'] == {}
    assert np.linalg.norm(np.array(m['estimated_current_m_s']) - 0.1 * np.array([np.cos(np.radians(120)), np.sin(np.radians(120))])) < 0.06


def test_dvl_dropout_increases_the_drift():
    def error(faults):
        cfg = scenario(60, model='remus100', name='v', start=[0, 0, 8], navigation='sensors', sensor_faults=faults,
                       mission={'type': 'heading', 'heading': 0, 'depth': 8})
        return run_scenario(cfg).metrics['v']['navigation_error_max_m']
    assert error([{'sensor': 'dvl', 'type': 'dropout', 'start': 10}]) > 3 * error([])


def test_mistakes_in_a_scenario_are_reported():
    with pytest.raises(ValueError, match='unknown entries'):
        run_scenario(scenario(1, model='otter', heding=3))
    with pytest.raises(ValueError, match='sensor fault'):
        run_scenario(scenario(1, model='otter', sensor_faults=[{'sensor': 'dvl', 'type': 'dropout'}]))
    with pytest.raises(FileNotFoundError, match='Built-in vehicles'):
        run_scenario(scenario(1, model='submarine'))


@pytest.mark.parametrize('part, entry, text', [
    ('ocean', {'wind': {'speed': 8, 'from': 270}}, r"\['from'\] in the wind"),
    ('ocean', {'wind': 8}, 'entries with names'),
    ('ocean', {'wind': {'speed': 'fast'}}, "'speed' in the wind must be a number"),
    ('ocean', {'waves': {'hs': 1.0}}, "'tp' is missing in the waves"),
    ('ocean', {'current': {'sped': 1.0}}, "Did you mean 'speed'"),
    ('world', {'structures': [{'type': 'buoy', 'at': [50, 50], 'colour': 'red'}]}, r"\['colour'\] in the structure buoy"),
    ('world', {'structures': [{'type': 'buoy'}]}, "'at' is missing in the structure buoy"),
    ('vehicles', {'boat': {'model': 'otter'}}, 'must be a list'),
    ('vehicles', [{'name': 'boat'}], "'model' is missing in a vehicle"),
    ('vehicles', [{'name': 'boat', 'model': 'otter', 'start': [0, 0]}], 'three numbers'),
    ('vehicles', [{'name': 'boat', 'model': 'otter', 'sensors': {'gnss': {'nois': 1}}}], "Did you mean 'noise'"),
    ('vehicles', [{'name': 'boat', 'model': 'otter', 'mission': {'type': 'folow'}}], 'needs a type'),
    ('vehicles', [{'name': 'boat', 'model': 'otter', 'mission': {'type': 'follow'}}], "'points' is missing"),
    ('vehicles', [{'name': 'boat', 'model': 'otter', 'mission': {'type': 'follow', 'points': [[9, 9]]}}], 'every point needs'),
    ('vehicles', [{'name': 'boat', 'model': 'otter', 'mission': {'type': 'test', 'path': 'survey'}}], 'are for ROVs'),
    ('vehicles', [{'name': 'rov', 'model': 'bluerov2_heavy', 'mission': {'type': 'test', 'path': 'circle'}}], "path must be one of"),
    ('vehicles', [{'name': 'rov', 'model': 'bluerov2_heavy', 'mission': {'type': 'test', 'path': 'survey', 'speed': 1}}], 'its own speed'),
    ('duration', 'long', "'duration' in the scenario must be a number"),
], ids=count())  # short names: pytest on Windows does not find a test again whose name has a backslash
def test_typing_errors_give_a_clear_message(part, entry, text):
    with pytest.raises(ValueError, match=text):
        run_scenario({**scenario(1, model='otter'), part: entry})


def test_viewer_file_is_complete(tmp_path):
    from oceantwin_core.view import export_html
    r = run_scenario('fleet', duration=2)
    export_html(r, tmp_path / 'fleet.html')
    page = (tmp_path / 'fleet.html').read_text(encoding='utf-8')
    data = json.loads(re.search(r'OCEANTWIN_DATA=(.*?)</script>', page, re.S).group(1))
    assert [v['kind'] for v in data['vehicles']] == ['usv', 'auv', 'rov']
    assert not re.search(r'(src|href)="(?!data:)', page), 'the file must not need other files'


def test_acoustic_channel():
    c = AcousticChannel(max_range=1000, bit_rate=500, loss=0.0)
    arrival = c.send(0.0, [0, 0, 0], [300, 0, 0], 'a', 50)
    assert arrival == pytest.approx(0.8 + 0.2)
    assert c.send(0.0, [0, 0, 0], [300, 0, 0], 'b', 50) == pytest.approx(1.6 + 0.2)  # waits for the channel
    assert c.receive(0.9) == [] and c.receive(1.0) == ['a'] and c.receive(5.0) == ['b']
    assert c.send(9.0, [0, 0, 0], [1200, 0, 0], 'c', 50) is None


def test_geometry():
    points = lawnmower((0, 0), 100, 40, 20, 5)
    assert [p[:2] for p in points] == [(0, 0), (100, 0), (100, 20), (0, 20), (0, 40), (100, 40)]
    d = distance_to_path([(0, 0, 0), (10, 0, 0), (10, 0, 5)], [(5, 3, 0), (10, 0, 2), (12, 0, 5)], 3)
    np.testing.assert_allclose(d, [3, 0, 2])


def test_nested_seeds_give_the_numbers_of_a_flat_list():
    """Vehicles after the first get the seed [seed, number]. NumPy 2.5 refuses to nest that again, older ones made it flat."""
    expected = np.random.default_rng([7, 1, 10]).random(5)
    for seed in ([7, 1], (7, 1), np.array([7, 1])):
        np.testing.assert_array_equal(dice(seed, 10).random(5), expected)
    np.testing.assert_array_equal(dice(7).random(5), np.random.default_rng(7).random(5))
