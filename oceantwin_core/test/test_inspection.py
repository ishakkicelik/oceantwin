"""The two inspections: an ROV that measures the tension of anchor chains with its sonar, and a boat that scans a wind turbine with its lidar."""
import numpy as np
import pytest

from oceantwin_core.scenario import load_scenario, run_scenario
from oceantwin_core.view import replay_of
from oceantwin_core.world import Solids


def test_rov_finds_the_chain_with_the_slipped_anchor():
    """One chain, from a depth of 25 m to 55 m. The ROV only knows the drawing, the anchor lies 12 m nearer than there."""
    cfg = load_scenario('mooring_inspection')
    cfg['vehicles'][1]['mission'].update(lines=[1], down_to=52)
    r = run_scenario(cfg, duration=300)
    m = r.metrics['rov']
    line = m['inspected_lines'][0]
    assert line['slack']
    assert abs(line['error_percent']) < 5.0
    assert line['slip_of_anchor_m'] == pytest.approx(12.0, abs=2.0)
    assert m['distance_to_line_min_m'] > 2.0
    assert not m.get('contacts')


def test_boat_scans_the_turbine_and_keeps_clear():
    """A quarter of the way around, with the turbine stopped from the start."""
    cfg = load_scenario('turbine_inspection')
    cfg['vehicles'][0]['turbine'] = {'stop': 0}
    cfg['vehicles'][1]['start'] = [-110, 20, 0]
    r = run_scenario(cfg, duration=70)
    m = r.metrics['usv']
    assert m['scans'] > 30 and m['points'] > 5000
    assert m['distance_to_platform_min_m'] > 45.0
    assert m['lean_error_of_one_scan_deg'] < 0.8
    assert m['seen_percent']['tower'] > 30.0
    assert all(type(k) is str for k in m['seen_percent'])
    # The points of a scan lie on the platform where it was at that time
    rig, scans = r.agents['turbine'].sim, r.scans['usv', 'lidar']
    t, points = scans[-1]
    away = np.abs(Solids.of_platform(rig).distance(points))
    assert np.median(away) < 0.6 and np.mean(away < 1.5) > 0.9
    # In the replay they move with the platform
    scan = replay_of(r)['scans'][0]
    assert scan['keep'] > 10 and scan['on'] == 'turbine'


@pytest.mark.parametrize('change, words', [({'of': 'nobody'}, 'nobody'), ({'lines': [99]}, 'line')])
def test_mistakes_in_the_mission(change, words):
    cfg = load_scenario('mooring_inspection')
    cfg['vehicles'][1]['mission'].update(change)
    with pytest.raises(ValueError, match=words):
        run_scenario(cfg, duration=1)


def test_only_boats_and_rovs_inspect():
    cfg = load_scenario('turbine_inspection')
    cfg['vehicles'][1] = {'name': 'usv', 'model': 'remus100', 'start': [-190, 40, 5], 'mission': {'type': 'inspect', 'of': 'turbine'}}
    with pytest.raises(ValueError):
        run_scenario(cfg, duration=1)
