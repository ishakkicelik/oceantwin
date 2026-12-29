"""Coast, structures, ray casting, perception sensors and swarms."""
import numpy as np
import pytest

from oceantwin_core.agent import Agent
from oceantwin_core.scenario import run_scenario
from oceantwin_core.sensors import ned_to_geodetic
from oceantwin_core.structures import STRUCTURES, box, cylinder
from oceantwin_core.swarm import Link, give_way, offsets, tracks
from oceantwin_core.world import Solids, Terrain, World

HARBOR = {'coast': {'line': [[-200, 60], [200, 60]], 'land': 'right', 'height': 20},
          'structures': [{'type': 'bridge', 'from': [80, -60], 'to': [80, 60], 'clearance': 12},
                         {'type': 'quay', 'from': [-100, 50], 'to': [0, 50]},
                         {'type': 'breakwater', 'points': [[-150, -60], [-80, -60]], 'height': 3}]}


def test_rays_against_exact_distances():
    s = Solids([box([10, 0, 0], [2, 4, 4], yaw=0.0), cylinder([0, 20, -5], [0, 20, 5], 1.5),
                box([-10, 0, 0], [2, 2, 2], yaw=np.pi / 4)])
    d = np.array([[1, 0, 0], [0, 1, 0], [-1, 0, 0], [0, 0, 1], [0.6, 0.8, 0]], float)
    np.testing.assert_allclose(s.cast(np.zeros(3), d, 100.0), [9, 18.5, 10 - np.sqrt(2), np.inf, np.inf], atol=1e-9)
    top = s.cast(np.array([0, 20.5, -9.0]), np.array([[0, 0, 1.0]]), 100.0)  # flat end of the cylinder
    np.testing.assert_allclose(top, [4.0], atol=1e-9)
    np.testing.assert_allclose(s.distance([[5, 0, 0], [0, 15, 0], [10, 0, 0]]), [4, 3.5, -1], atol=1e-9)


def test_rays_agree_with_the_distance_function():
    """March along random rays with the distance to all structures and compare the first contact."""
    w = World.from_config({'structures': HARBOR['structures'][:2] + [{'type': 'platform', 'at': [0, 0]}]}, 20.0)
    rng = np.random.default_rng(3)
    o = np.array([40.0, -20.0, -3.0])
    d = w.solids.center[rng.integers(len(w.solids.center), size=60)] - o + 3.0 * rng.standard_normal((60, 3))
    d /= np.linalg.norm(d, axis=1)[:, None]
    r = w.solids.cast(o, d, 120.0)
    t = np.zeros(60)
    for _ in range(600):
        t = np.minimum(t + np.maximum(w.solids.distance(o + t[:, None] * d), 0.0), 121.0)
    hit = t < 119.0
    assert hit.sum() > 20
    np.testing.assert_allclose(r[hit], t[hit], atol=0.02)
    assert np.all(np.isinf(r[~hit]) | (r[~hit] > 119.0))


def test_coast():
    w = World.from_config(HARBOR, 15.0, seed=1)
    assert w.height(0.0, 150.0) > 2.0 and w.height(0.0, -140.0) < -10.0  # land to the right of the line
    assert w.height(-110.0, -60.0) > 1.5                                 # breakwater
    d = np.array([[0.0, 0.0, 1.0], [0.0, 0.6, 0.8]])
    o = np.array([0.0, -100.0, 2.0])
    p = o + w.cast(o, d, 200.0)[:, None] * d
    np.testing.assert_allclose(-p[:, 2], w.height(p[:, 0], p[:, 1]), atol=0.05)
    other = World.from_config({**HARBOR, 'coast': {**HARBOR['coast'], 'land': 'left'}}, 15.0, seed=1)
    assert other.height(0.0, 150.0) < -2.0 < 2.0 < other.height(0.0, -30.0)


def test_all_structures_can_be_built():
    line = {'from': [0, 0], 'to': [60, 0]}
    data = {'bridge': line, 'quay': line, 'port': {'from': [0, 0], 'to': [150, 0]}, 'pier': line, 'pipeline': {'points': [[0, 0], [40, 10]]}}
    w = World.from_config({'structures': [{'type': k, **data.get(k, {'at': [5, 5]})} for k in STRUCTURES]}, 20.0)
    assert len(w.structures) == len(STRUCTURES)
    with pytest.raises(ValueError, match='unknown structure'):
        World.from_config({'structures': [{'type': 'castle'}]}, 20.0)


@pytest.mark.parametrize('style', ['girder', 'cable_stayed', 'suspension'])
def test_bridge_keeps_its_clearance(style):
    """Ships pass below the middle of the bridge and touch the deck above the clearance."""
    w = World.from_config({'structures': [{'type': 'bridge', 'from': [0, -200], 'to': [0, 200], 'clearance': 30, 'width': 20, 'style': style}]}, 20.0)
    up = w.solids.cast(np.zeros(3), np.array([[0.0, 0.0, -1.0]]), 100.0)[0]
    np.testing.assert_allclose(up, 30.0, atol=0.01)
    ahead = w.solids.cast(np.array([-60.0, 0.0, -10.0]), np.array([[1.0, 0.0, 0.0]]), 200.0)[0]
    assert np.isinf(ahead)


def test_port_is_flat_and_dry():
    c = {'coast': {'line': [[-300, 20], [300, 20]], 'land': 'right', 'height': 60, 'slope': 0.3},
         'structures': [{'type': 'port', 'from': [-100, 0], 'to': [100, 0], 'width': 120}]}
    w = World.from_config(c, 15.0, seed=2)
    n, e = np.meshgrid(np.linspace(-95, 95, 30), np.linspace(3, 117, 30))
    assert w.height(n, e).max() < 3.2                       # the hill is dug away below the surface of 3.2 m
    down = w.solids.cast(np.array([-95.0, 25.0, -3.6]), np.array([[0.0, 0.0, 1.0]]), 50.0)[0]
    np.testing.assert_allclose(down, 0.4, atol=1e-6)


def test_bathymetry_file(tmp_path):
    grid = 'ncols 3\nnrows 2\nxll{0} 0\nyll{0} 0\ncellsize 10\nNODATA_value -9999\n-1 -2 -3\n-4 -5 -9999\n'
    (tmp_path / 'a.asc').write_text(grid.format('center'))
    t = Terrain.read(tmp_path / 'a.asc', origin=(0.0, 0.0))
    np.testing.assert_allclose([t(0, 0), t(10, 0), t(10, 10), t(5, 5), t(0, 10)], [-4, -1, -2, -3, -5], atol=0.02)
    assert t(0, 20) == pytest.approx(3.0, abs=0.02)  # a cell without a value is land
    (tmp_path / 'b.asc').write_text(grid.format('corner'))  # the corner of a cell is half a cell away from its middle
    t = Terrain.read(tmp_path / 'b.asc', origin=(0.0, 0.0), missing=-7.0)
    np.testing.assert_allclose([t(5, 5), t(15, 15), t(5, 25)], [-4, -2, -7], atol=0.02)


def shape(lat, lon):
    """A made-up bay at 41 N 29 E: the depth grows by 20 m for each 0.01 deg to the south."""
    return 2000.0 * (lat - 41.0) + 300.0 * (lon - 29.0)


def degrees_file(folder, kind, sign=1.0):
    step = 1.0 / 900.0  # 4 arc-seconds
    lat, lon = 40.95 + step * np.arange(91), 28.94 + step * np.arange(109)
    h = sign * shape(*np.meshgrid(lat, lon, indexing='ij'))[::-1]
    if kind == 'asc':
        head = f'ncols 109\nnrows 91\nxllcenter 28.94\nyllcenter 40.95\ncellsize {step!r}\nNODATA_value -32768\n'
        (folder / 'bay.asc').write_text(head + '\n'.join(' '.join(f'{v:.4f}' for v in row) for row in h))
        return folder / 'bay.asc'
    image = pytest.importorskip('PIL.Image')
    from PIL.TiffImagePlugin import ImageFileDirectory_v2
    tags = ImageFileDirectory_v2()
    for tag, kind_, value in ((33550, 12, (step, step, 0.0)), (33922, 12, (0.0, 0.0, 0.0, 28.94 - step / 2, lat[-1] + step / 2, 0.0)),
                              (34735, 3, (1, 1, 0, 1, 1025, 0, 1, 1)), (42113, 2, '-32768')):
        tags.tagtype[tag] = kind_
        tags[tag] = value
    image.fromarray(h.astype(np.float32)).save(folder / 'bay.tif', tiffinfo=tags)
    return folder / 'bay.tif'


@pytest.mark.parametrize('kind', ['asc', 'tif'])
def test_map_in_degrees(tmp_path, kind):
    t = Terrain.read(degrees_file(tmp_path, kind), origin=(41.0, 29.0), size=[4000, 6000])
    assert t.place == (41.0, 29.0)
    n, e = np.meshgrid(np.linspace(-1900, 1900, 9), np.linspace(-2900, 2900, 9))
    lat, lon = ned_to_geodetic((41.0, 29.0), n, e)
    np.testing.assert_allclose(t(n, e), shape(lat, lon), atol=0.05)
    assert t.origin[0] == pytest.approx(-2000) and t.origin[1] == pytest.approx(-3000)
    wide = Terrain.read(degrees_file(tmp_path, kind, -1.0), origin=(41.0, 29.0), size=4000, spacing=250, depth_positive=True)
    np.testing.assert_allclose(wide(n[:, :5] / 2, e[:, :5] / 2), shape(*ned_to_geodetic((41.0, 29.0), n[:, :5] / 2, e[:, :5] / 2)), atol=0.6)
    high = Terrain.read(degrees_file(tmp_path, kind), origin=(41.0, 29.0), size=4000, water_level=1.5)  # high tide
    assert high(100.0, 200.0) == pytest.approx(shape(*ned_to_geodetic((41.0, 29.0), 100.0, 200.0)) - 1.5, abs=0.05)
    with pytest.raises(ValueError, match='not on the map'):
        Terrain.read(degrees_file(tmp_path, kind), origin=(42.0, 29.0), size=4000)


def test_scenario_on_a_measured_map(tmp_path):
    """A boat finds the depth of the map, and the file lies beside the scenario."""
    degrees_file(tmp_path, 'asc')
    (tmp_path / 'bay.yaml').write_text(
        'name: bay\nduration: 1\nworld: {terrain: {file: bay.asc, origin: [40.98, 29.0], size: 3000}}\n'
        'vehicles: [{name: boat, model: otter, start: [0, 0, 0], heading: 0, mission: {type: hold}}]\n')
    r = run_scenario(str(tmp_path / 'bay.yaml'), duration=1.0)
    assert r.world.terrain(0.0, 0.0) == pytest.approx(-40.0, abs=0.1)
    assert r.metrics['boat']['under_keel_min_m'] == pytest.approx(40.0 - r.agents['boat'].sim.vehicle.draft, abs=0.7)


def agent(model, start, **sensors):
    clean = {k: {**v, 'noise': 0.0} if k != 'ais' else v for k, v in sensors.items()}
    return Agent({'model': model, 'start': start, 'sensors': clean}, {'seabed_depth': 15}, 0, 0.02,
                 World.from_config({'structures': [{'type': 'quay', 'from': [30, -40], 'to': [30, 40], 'land': 'left'}]}, 15.0))


def test_perception_sensors():
    a = agent('bluerov2_heavy', [0, 0, 6], sonar={'fov': 60, 'beams': 3}, multibeam={'beams': 3, 'fov': 90}, altimeter={})
    m = a.sensors.measure(a.sim)
    assert m['altimeter']['altitude'] == pytest.approx(15 - 6 - 0.127, abs=1e-6)
    np.testing.assert_allclose(m['multibeam']['ranges'] * [np.sqrt(0.5), 1, np.sqrt(0.5)], 15 - 6 - 0.127, atol=1e-6)
    bow = 0.457 / 2 + 0.02
    wall = 5.0 + 25.0 if m['sonar']['ranges'][1] < 0 else m['sonar']['ranges'][1] + bow
    assert 4.0 < wall <= 30.01
    b = agent('otter', [0, 0, 0], lidar={'channels': 1, 'beams': 4}, radar={'beams': 4}, ais={})
    b.sensors.others = [agent('survey_boat', [-20, 0, 0]).sim]
    m = b.sensors.measure(b.sim)
    assert m['ais']['targets'][0]['name'] == 'survey_boat' and m['ais']['targets'][0]['position'][0] == -20
    assert np.isinf(m['lidar']['ranges'][0, 1])  # open sea


def test_formation_shapes():
    for shape in ('column', 'line', 'wedge', 'grid', 'circle', 'school'):
        p = offsets(shape, 9, 10.0)
        d = np.linalg.norm(p[:, None] - p, axis=2) + 1e3 * np.eye(9)
        assert p.shape == (9, 3) and d.min() > 7.0, shape


def test_acoustic_link_is_slow_and_radio_is_fast():
    def age(kind):
        link, last, t = Link({'type': kind, 'loss': 0.0} if kind != 'ideal' else {'type': kind}, 6, 1), {}, 0.0
        p = [np.array([20.0 * i, 0.0, 5.0]) for i in range(6)]
        while t < 30.0:
            for j, i, message in link.step(t, lambda i: t, p, [True] * 6):
                last[j, i] = message
            t += 0.2
        return t - np.mean(list(last.values()))
    assert age('ideal') < 0.5 and age('radio') < 0.8 and 2.5 < age('acoustic') < 7.0


def swarm(**changes):
    return {'name': 's', 'duration': 90, 'dt': 0.04, 'seed': 4, 'ocean': {'seabed_depth': 20, 'current': {'speed': 0.15, 'direction_to': 90}},
            'swarms': [{'name': 'g', 'model': 'micro_auv', 'count': 4, 'start': [0, 0, 6], 'formation': {'shape': 'wedge', 'spacing': 6},
                        'mission': {'type': 'follow', 'points': [[80, 0, 6]], 'speed': 1.0}, **changes}]}


@pytest.mark.parametrize('behavior', ['formation', 'flock'])
def test_swarm_stays_together_after_a_failure(behavior):
    r = run_scenario(swarm(behavior=behavior, failures=[{'member': 2, 'time': 40}]))
    m = r.swarm_metrics['g']
    assert m['lost_members'] == 1 and m['min_distance_m'] > 1.5 and m['finish_time_s'] < 85
    if behavior == 'formation':
        assert m['formation_error_rms_m'] < 1.0


def test_coverage_finishes_without_the_lost_member():
    c = swarm(model='survey_boat', count=3, start=[-10, 15, 0], behavior='coverage', link={'type': 'radio'},
              formation={'shape': 'line', 'spacing': 10}, failures=[{'member': 0, 'time': 15}],
              mission={'type': 'survey', 'corner': [0, 0], 'length': 60, 'width': 45, 'spacing': 15, 'depth': 0, 'speed': 2.0})
    c['duration'] = 150
    m = run_scenario(c).swarm_metrics['g']
    assert m['min_distance_m'] > 8.0  # two lengths of the boat
    assert m['lanes_done'] == '4/4' and m['finish_time_s'] is not None


@pytest.mark.parametrize('courses', [(0.0, np.pi), (0.0, -np.pi / 2), (0.0, np.pi / 2), (0.0, 2.4)])
def test_two_boats_avoid_each_other(courses):
    """Both would meet at the origin after 30 s. They must stay apart and return to their course."""
    speed, rate, safe = 2.2, 0.2, 13.0
    goal = np.array(courses)
    p = -66.0 * np.column_stack([np.cos(goal), np.sin(goal)])
    course, choice, closest = goal.copy(), [(0.0, 1.0)] * 2, np.inf
    for _ in range(400):
        for i in (0, 1):
            j = 1 - i
            other = tracks(p[j], course[j], goal[j] + choice[j][0], speed * choice[j][1], rate)[None]
            choice[i] = give_way(p[i], course[i], goal[i], speed, rate, other, safe, choice[i])
        turn = (goal + [c[0] for c in choice] - course + np.pi) % (2 * np.pi) - np.pi
        course += np.clip(turn, -rate * 0.2, rate * 0.2)
        p += 0.2 * speed * np.array([c[1] for c in choice])[:, None] * np.column_stack([np.cos(course), np.sin(course)])
        closest = min(closest, float(np.linalg.norm(p[0] - p[1])))
    assert closest > 0.8 * safe
    assert choice == [(0.0, 1.0)] * 2 and np.abs(course - goal).max() < 1e-6


def test_a_boat_does_not_slip_past_one_that_is_too_close():
    """A boat of 3.6 m lies 4 m ahead. In a random run of the swarm test a boat tried to pass such a one and hit it."""
    other = np.tile([0.0, 4.0], (30, 1))[None]
    args = np.zeros(3), np.pi / 2, np.pi / 2, 2.2, 0.2, other, 11.2
    assert give_way(*args)[1] == 1.0                           # without the distance of a hit it is cheaper to pass quickly
    assert give_way(*args, touch=5.4) == (0.0, 0.0)
    assert give_way(*args, touch=5.4, waited=60.0) != (0.0, 1.0)  # waiting long is no reason to hit it


@pytest.mark.parametrize('side', [0.0, 4.0])
@pytest.mark.parametrize('ahead', [9.0, 15.0, 40.0])
def test_a_boat_goes_around_one_that_lies_in_its_way(ahead, side):
    """It may wait for a while, but not for ever. The numbers are those of the survey boat."""
    p, course, choice, waited, closest = np.zeros(2), np.pi / 2, (0.0, 1.0), 0.0, np.inf
    other = np.tile([side, ahead], (30, 1))[None]
    for _ in range(600):
        goal = np.arctan2(10.0, -p[0])
        choice = give_way(p, course, goal, 2.2, 0.245, other, 11.2, choice, 5.4, waited)
        waited = waited + 0.2 if choice[1] == 0.0 else 0.0 if choice == (0.0, 1.0) else waited
        turn = (goal + choice[0] - course + np.pi) % (2 * np.pi) - np.pi
        course += np.clip(turn, -0.049, 0.049)
        p += 0.2 * 2.2 * choice[1] * np.array([np.cos(course), np.sin(course)])
        closest = min(closest, float(np.linalg.norm(p - other[0, 0])))
    assert p[1] > ahead + 30.0 and abs(p[0]) < 1.0
    assert closest > 6.0
