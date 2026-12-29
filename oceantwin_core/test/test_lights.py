"""Lights at night: strength, arcs and places after the COLREGs, rhythms of the sea marks, entries of a scenario."""
import numpy as np
import pytest

from oceantwin_core.lights import candela, is_on, lights, nominal, ranges, strength, structure_lights
from oceantwin_core.scenario import build_scenario, load_scenario
from oceantwin_core.vehicles import load_vehicle
from oceantwin_core.view import SCRIPTS, page, scene_of

SHIPS = ('container_ship', 'nivalis', 'artemis', 'supply_vessel', 'northern_clipper')
BOATS = ('survey_boat', 'survey_usv', 'otter')


def named(found, name):
    return [q for q in found if q.get('name') == name]


def test_strength_follows_annex_1():
    for miles, table in zip(range(1, 7), (0.9, 4.3, 12.0, 27.0, 52.0, 94.0)):  # the table in section 8, rounded there
        assert candela(miles) == pytest.approx(table, rel=0.02, abs=0.05)
    assert ranges(50.0) == (6.0, 3.0, 3.0) and ranges(49.0) == (5.0, 2.0, 2.0) and ranges(19.0) == (3.0, 2.0, 2.0) and ranges(11.0) == (2.0, 2.0, 1.0)
    assert nominal(10.0) == pytest.approx(3.43e6 * 2e-7 * 100.0 / 0.05)


@pytest.mark.parametrize('name', SHIPS + BOATS)
def test_what_others_see(name):
    """Rule 21: from every side exactly the lights that belong there."""
    found = lights(None, load_vehicle(name))
    seen = lambda a: sorted((q['name'], q['color']) for q in found if strength(q, a) > 0.0)  # noqa: E731
    small, masts = name in BOATS, len(named(found, 'masthead'))
    front = [('all round', 'white')] if small else [('masthead', 'white')] * masts
    assert seen(45.0) == sorted(front + [('side', 'green')]) == seen(112.0)
    assert seen(-45.0) == sorted(front + [('side', 'red')]) == seen(-112.0)
    assert seen(180.0) == seen(115.0) == seen(-115.0) == ([('all round', 'white')] if small else [('stern', 'white')])


@pytest.mark.parametrize('name', SHIPS)
def test_places_on_ships(name):
    v = load_vehicle(name)
    found, L = lights(None, v), v.size[0]
    masts, (green, red), (stern,) = named(found, 'masthead'), named(found, 'side'), named(found, 'stern')
    assert green['at'][1] > 0.0 and red['at'] == [green['at'][0], -green['at'][1], green['at'][2]]
    assert all(q['at'][2] < green['at'][2] for q in masts) and stern['at'][0] < -0.45 * L
    deck = {'container_ship': 6.9, 'nivalis': 4.0, 'artemis': 2.8}.get(name, 3.1)  # height of the main deck in the drawing
    low = min(-q['at'][2] for q in masts) - deck
    assert low >= min(max(6.0, v.size[1]), 12.0) - 0.05 and -green['at'][2] - deck <= 0.75 * low  # annex I, section 2 (a) and (g)
    if len(masts) == 2:  # the one behind is at least 4.5 m higher
        assert masts[1]['at'][0] < masts[0]['at'][0] and masts[0]['at'][2] - masts[1]['at'][2] >= 4.5


def test_other_states():
    ship, boat = load_vehicle('supply_vessel'), load_vehicle('survey_usv')
    for v, gap in ((ship, 2.0), (boat, 1.0)):  # rule 27: red, white, red in a vertical line
        extra = named(lights('restricted', v), 'restricted')
        assert [q['color'] for q in extra] == ['red', 'white', 'red'] and all(q['arc'] == 360.0 for q in extra)
        assert np.allclose(np.diff([q['at'] for q in extra], axis=0), [0.0, 0.0, -gap])
    fore, aft = lights('anchored', ship)  # rule 30
    assert fore['color'] == aft['color'] == 'white' and aft['at'][0] < fore['at'][0] and aft['at'][2] - fore['at'][2] >= 4.5
    assert len(lights('anchored', boat)) == 1 and lights(False, ship) == []
    with pytest.raises(ValueError):
        lights('fishing', ship)


def test_search_lights_only_in_ice():
    ship = load_vehicle('nivalis')
    assert named(lights(None, ship), 'search') == [] == named(lights('anchored', ship, True), 'search')
    two = named(lights(None, ship, True), 'search')
    assert len(two) == 2
    for q in two:
        assert np.linalg.norm(q['dir']) == pytest.approx(1.0) and q['dir'][0] > 0.9 and q['dir'][2] > 0.0  # ahead and down to the ice
        assert np.cos(np.radians(7.0)) ** q['width'] == pytest.approx(0.5)


def test_other_vehicles():
    for name in ('lauv_marie', 'micro_auv'):
        flash, = lights(None, load_vehicle(name))
        assert flash['afloat'] and is_on(flash, 0.1) and not is_on(flash, 1.0)
    assert lights(None, load_vehicle('bluerov2_heavy')) == []
    arms = named(lights(None, load_vehicle('x500')), 'arm')
    assert len(arms) == 4 and all((q['color'] == 'red') == (q['at'][0] > 0.0) for q in arms)
    rig = lights(None, load_vehicle('drilling_semi'))
    mark = named(rig, 'mark')
    assert len(mark) == 2 and [is_on(mark[0], t) for t in (0.2, 1.0, 1.7, 2.5, 3.5, 6.0, 15.2)] == [True, False, True, False, True, False, True]  # U: . . -
    turbine = lights(None, load_vehicle('oc4_semi'))
    assert {q['color'] for q in turbine} == {'yellow', 'red'}
    assert all(any(strength(q, a) > 0.0 for q in named(turbine, 'mark')) for a in range(0, 360, 5))


def test_harbor_at_night():
    cfg = load_scenario('harbor_passage')
    cfg.update(view={'sun': -30, 'moon': 0.4}, duration=1.0)
    world, agents, _ = build_scenario(cfg)
    scene = scene_of(agents, cfg, None)
    assert [len(v['lights']) for v in scene['vehicles']] == [5, 3]
    by_type = {}
    for s in scene['structures']:
        by_type.setdefault(s['type'], []).append(s['lights'])
    assert world.structures and all(len(q) == 1 for q in by_type['buoy'] + by_type['lighthouse'])
    colors = {q[0]['name']: q[0]['color'] for q in by_type['buoy']}
    assert colors.get('port', 'red') == 'red' and colors.get('starboard', 'green') == 'green'
    street = [q for q in by_type['bridge'][0] if 'over' in q]
    assert len(street) > 10
    q = street[0]  # all the light of a lamp whose strength falls with the cosine is pi times its strength
    a = np.linspace(0.0, 0.5 * np.pi, 2001)
    y = q['candela'] * np.cos(a) * np.sin(a) * 2.0 * np.pi
    assert np.sum(0.5 * (y[1:] + y[:-1]) * np.diff(a)) == pytest.approx(15e3, rel=1e-3)
    assert structure_lights('breakwater', []) == []


def test_page_has_the_lights():
    assert SCRIPTS.index('sky.js') < SCRIPTS.index('lights.js') < SCRIPTS.index('sea.js')
    text = page()
    assert 'const lights = {' in text and 'src="lights.js"' not in text and 'id="night"' in text


def test_gazebo_says_that_it_has_no_night(tmp_path):
    pytest.importorskip('PIL')
    from oceantwin_core.gazebo import _sky
    with pytest.warns(UserWarning, match='no night'):
        sun = _sky(tmp_path, {'sun': -30})[0]
    assert sun[2] > 0.0
