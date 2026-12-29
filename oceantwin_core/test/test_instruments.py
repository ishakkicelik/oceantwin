"""The instruments for the water, sound, magnetism and the supply, and the pictures of the sonars."""
import json
from math import asin, cos, degrees, hypot, radians, sin

import numpy as np
import pytest

from oceantwin_core.agent import Agent
from oceantwin_core.echo import ImagingSonar, SideScan, flat_echo, pattern
from oceantwin_core.instruments import DEFAULTS
from oceantwin_core.magnetic import earth_field
from oceantwin_core.ocean import Ocean
from oceantwin_core.scenario import run_scenario
from oceantwin_core.structures import box
from oceantwin_core.world import Solids, World

LAYERS = {'depth': [0, 8, 12, 24], 'temperature': [25, 24.5, 18, 16.5], 'salinity': [39.0, 39.0, 39.2, 39.2]}


def agent(sensors, ocean=None, world=None, **more):
    """A vehicle at rest whose instruments have no noise."""
    quiet = {k: {n: 0.0 for n in DEFAULTS[k] if n.endswith('noise') and k not in ('sidescan', 'imaging_sonar')} for k in sensors if k in DEFAULTS}
    for k in quiet:
        if 'dropout' in DEFAULTS[k]:
            quiet[k]['dropout'] = 0.0
    sensors = {k: {**quiet.get(k, {}), **(v if isinstance(v, dict) else {})} for k, v in sensors.items()}
    cfg = {'model': 'remus100', 'start': [0, 0, 5], 'heading': 0, 'sensors': sensors, 'mission': {'type': 'heading', 'heading': 0, 'depth': 5}, **more}
    return Agent(cfg, {'seabed_depth': 20.0, **(ocean or {})}, 0, 0.02, world)


def read(a, name):
    s = a.sensors
    return getattr(s, '_' + name)(a.sim, s.settings[name], s._fault(name, a.sim.t), s.rng[name])


# ---------------------------------------------------------------- pictures

def scene():
    return World.from_config({'relief': 1.0, 'structures': [{'type': 'wreck', 'at': [10, -15], 'heading': 35}, {'type': 'platform', 'at': [30, -38]},
                                                            {'type': 'pipeline', 'points': [[-60, 12], [60, 20]]}]}, 22.0, 3)


def test_hit_is_the_same_as_cast_and_the_normals_belong_to_the_surface():
    w, rng = scene(), np.random.default_rng(0)
    for _ in range(3):
        o, d = np.array([*rng.uniform(-30, 30, 2), rng.uniform(5, 14)]), rng.standard_normal((2000, 3))
        d[:, 2] = np.abs(d[:, 2])
        d /= np.linalg.norm(d, axis=1)[:, None]
        r, n, kind = w.hit(o, d, 80.0)[:3]
        np.testing.assert_allclose(r, w.cast(o, d, 80.0), atol=1e-9)
        hit = np.flatnonzero(kind)
        assert set(kind[hit]) == {1, 2}
        np.testing.assert_allclose(np.linalg.norm(n[hit], axis=1), 1.0, atol=1e-6)
        # A neighbouring ray must meet the plane given by the normal, except at edges.
        side = np.cross(d[hit], [0.3, 0.5, 0.8])
        d2 = d[hit] + 1e-4 * side / np.linalg.norm(side, axis=1)[:, None]
        r2 = w.cast(o, d2, 90.0)
        off = np.abs(np.sum((r2[:, None] * d2 - r[hit, None] * d[hit]) * n[hit], 1))
        structure = kind[hit] == 2
        assert np.median(off[structure]) < 1e-5 and np.mean(off[structure] < 1e-3) > 0.9
        assert np.median(off[~structure]) < 0.006  # the march on the ground is exact to some mm


@pytest.mark.parametrize('height', [6.0, 12.0])
def test_flat_seabed_shows_the_law_of_lambert(height, compare):
    """Mean of the picture = strength + 20 log sin(g) - 10 log cos(g) + pattern of the beam."""
    w, o, rng = World(20.0), np.array([0.0, 0.0, 20.0 - height]), np.random.default_rng(1)
    s = {**DEFAULTS['sidescan'], 'noise': -150.0, 'max_range': 60.0, 'looks': 5000}
    p = SideScan(s).ping(w, None, o, np.eye(3), height, 0.0, rng)
    for side in ('port', 'starboard'):
        for x in np.array([1.3, 1.5, 2.0, 3.0, 4.0]) * height:
            i = np.abs(p['ranges'] - x) < 0.05 * x
            g = np.arcsin(height / p['ranges'][i])
            expected = flat_echo(g) + 10.0 * np.log10(pattern(g - radians(s['tilt']), radians(s['vertical_beam'])))
            compare('Sonar pictures of a flat seabed', 'law of Lambert and pattern of the beam', np.mean(p[side][i]) - np.mean(expected), 0.4, 'dB')
    s = {**DEFAULTS['imaging_sonar'], 'noise': -150.0, 'looks': 5000}
    p = ImagingSonar(s).ping(w, None, o, np.eye(3), height, 0.0, rng)
    for x in np.array([2.6, 3.0, 3.3]) * height:
        i = np.abs(p['ranges'] - x) < 0.05 * x
        g = np.arcsin(height / p['ranges'][i])
        expected = flat_echo(g) + 10.0 * np.log10(pattern(g - radians(s['tilt']), radians(s['vertical_beam'])))
        compare('Sonar pictures of a flat seabed', 'law of Lambert and pattern of the beam', np.mean(p['echo'][i][:, 100:156]) - np.mean(expected), 0.4, 'dB')


def test_length_of_a_shadow():
    """A wall of the height b at the horizontal distance y hides the seabed up to y H / (H - b)."""
    H, b, y = 10.0, 2.0, 15.0
    wall = Solids([box([0.0, y + 0.1, 20.0 - 0.5 * b], [30.0, 0.2, b])])
    p = SideScan({**DEFAULTS['sidescan'], 'max_range': 60.0, 'looks': 5000}).ping(World(20.0), wall, np.array([0.0, 0.0, 10.0]), np.eye(3), H, 0.0, np.random.default_rng(0))
    r, e = p['ranges'], p['starboard']
    end = hypot(H, (y + 0.2) * H / (H - b))
    seabed = flat_echo(np.arcsin(H / r[r > end + 0.5])) - 6.0
    dark = (r > hypot(H, y + 0.2) + 0.2) & (r < end - 0.3)
    assert dark.sum() > 20 and e[dark].max() < -50.0
    assert np.all(e[(r > end + 0.5)] > np.minimum(seabed, -45.0))
    face = (r > hypot(H - b, y) - 0.1) & (r < hypot(H, y))
    assert e[face].max() > flat_echo(asin(H / hypot(H, y))) + 6.0  # the wall itself is bright
    assert p['port'][dark].min() > -45.0


def test_grain_has_the_statistics_of_many_scatterers():
    """The intensity of speckle has an exponential distribution: its standard deviation is its mean."""
    s = {**DEFAULTS['sidescan'], 'noise': -150.0, 'max_range': 60.0}
    sonar, rng = SideScan(s), np.random.default_rng(2)
    i = np.array([10.0 ** (0.1 * sonar.ping(World(20.0), None, np.array([0, 0, 10.0]), np.eye(3), 10.0, 0.0, rng)['port'][200:204]) for _ in range(400)])
    assert np.all(np.abs(i.std(0) / i.mean(0) - 1.0) < 0.2)


# ---------------------------------------------------------------- water

def test_ctd_reads_the_layers():
    for z in (3.0, 10.0, 18.0):
        a = agent({'ctd': {}}, {'water': LAYERS}, start=[0, 0, z])
        m, w = read(a, 'ctd'), a.sim.ocean.water
        z = float(a.sim.position[2])
        assert m['temperature'] == pytest.approx(np.interp(z, LAYERS['depth'], LAYERS['temperature']), abs=1e-6)
        assert m['salinity'] == pytest.approx(np.interp(z, LAYERS['depth'], LAYERS['salinity']), abs=2e-3)  # from conductivity, not copied
        assert m['sound_speed'] == pytest.approx(float(w.sound_speed(z)), abs=0.01)


def test_adcp_against_the_formulas_of_the_maker():
    """Teledyne RDI, coordinate transformation: u = a (b1 - b2), v = a (b4 - b3), w = b sum, error = d (b1 + b2 - b3 - b4)."""
    a = agent({'adcp': {}}, {'current': {'speed': 0.5, 'direction_to': 70}})
    M, t = a.sensors.beams, radians(20.0)
    x, y, down = np.linalg.pinv(M)
    k = 1.0 / (2.0 * sin(t))
    np.testing.assert_allclose(y, [k, -k, 0, 0], atol=1e-12)  # beams 1 and 2 to starboard and port
    np.testing.assert_allclose(x, [0, 0, k, -k], atol=1e-12)  # beams 3 and 4 to bow and stern
    np.testing.assert_allclose(down, 1.0 / (4.0 * cos(t)), atol=1e-12)
    m = read(a, 'adcp')
    seen = np.isfinite(m['velocity'][:, 0])
    flow = a.sim.ocean.current.velocity(a.sim.position[2])[:2]
    np.testing.assert_allclose(m['velocity'][seen, :2], np.tile(flow - a.sim.nu[:2], (seen.sum(), 1)), atol=0.02)
    np.testing.assert_allclose(m['error'][seen], 0.0, atol=1e-9)


def test_adcp_loses_the_last_part_above_the_seabed():
    """The echo of the seabed through the side lobes hides the cells behind D cos(angle)."""
    for angle in (20.0, 30.0):
        a = agent({'adcp': {'beam_angle': angle, 'cell': 0.25, 'cells': 100, 'blank': 0.0}})
        m = read(a, 'adcp')
        height = 20.0 - (a.sim.position + a.sim.R @ a.sensors.mount('adcp', a.sim.vehicle))[2]
        last = m['distance'][np.isfinite(m['velocity'][:, 0])].max() + 0.125
        assert 0.0 <= height * cos(radians(angle)) - last < 0.27


def test_anemometer_gives_the_apparent_wind():
    a = agent({'anemometer': {}}, {'wind': {'speed': 8.0, 'direction_from': 90.0}}, model='otter', start=[0, 0, 0], initial_speed=2.0, mission=None)
    m = read(a, 'anemometer')
    p = a.sim.position + a.sim.R @ a.sensors.mount('anemometer', a.sim.vehicle)
    true = float(np.hypot(*a.sim.ocean.wind.at(p[0], p[1], -p[2])))
    assert m['speed'] == pytest.approx(hypot(true, a.sim.nu[0]), rel=0.03)
    assert degrees(m['direction']) == pytest.approx(degrees(np.arctan2(true, a.sim.nu[0])), abs=2.0)  # from starboard


def test_magnetometer_shows_the_earth_and_a_steel_body():
    place, moment = [36.8, 28.2], 5000.0
    b0 = earth_field(*place, 0.0, 2026.0)
    a = agent({'magnetometer': {'place': place}})
    m = read(a, 'magnetometer')
    np.testing.assert_allclose(a.sim.R @ m['field'], b0, atol=1e-6)
    assert m['total'] == pytest.approx(np.linalg.norm(b0))
    r, p = 10.0, a.sim.position
    a = agent({'magnetometer': {'place': place, 'bodies': [{'at': [p[0], p[1], p[2] + r], 'moment': [0, 0, moment]}]}})
    np.testing.assert_allclose(a.sim.R @ read(a, 'magnetometer')['field'] - b0, [0, 0, 2.0 * 100.0 * moment / r ** 3], atol=1e-6)  # on the axis
    with pytest.raises(ValueError, match='place'):
        read(agent({'magnetometer': {}}), 'magnetometer')


def test_transmissometer_and_visibility():
    m = read(agent({'transmissometer': {'path': 0.25}}, {'visibility': 8.0}), 'transmissometer')
    assert m['attenuation'] == pytest.approx(0.6) and m['transmission'] == pytest.approx(np.exp(-0.15)) and m['visibility'] == pytest.approx(8.0)


def test_hydrophone_hears_a_near_ship_louder():
    totals = []
    for distance in (None, 2000.0, 200.0):
        a = agent({'hydrophone': {}})
        if distance:
            ship = Agent({'name': 's', 'model': 'container_ship', 'start': [distance, 0, 0], 'heading': 90, 'initial_speed': 7.0}, {'seabed_depth': 20.0}, 1, 0.02)
            a.sensors.others = (ship.sim,)
        totals.append(read(a, 'hydrophone')['total'])
    assert totals[0] + 3.0 < totals[1] < totals[2] - 10.0


# ---------------------------------------------------------------- lbl and battery

def test_lbl_error_comes_from_the_assumed_sound_speed():
    places = [[100, 0, 19], [0, 80, 19], [-60, -60, 19]]
    a = agent({'lbl': {'transponders': places}}, {'water': LAYERS})
    m, p, w = read(a, 'lbl'), a.sim.position, a.sim.ocean.water
    true = np.linalg.norm(np.array(places) - p, axis=1)
    np.testing.assert_allclose(m['ranges'] / true, [1500.0 / w.mean_sound_speed(p[2], 19.0)] * 3, rtol=1e-9)
    assert np.all(m['ranges'] < 0.995 * true)  # sound is faster than 1500 m/s in warm water


def test_lbl_does_not_go_through_structures():
    world = World.from_config({'structures': [{'type': 'quay', 'from': [40, -30], 'to': [40, 30]}]}, 20.0)
    m = read(agent({'lbl': {'transponders': [[100, 0, 10], [-100, 0, 10]]}}, world=world), 'lbl')
    assert m['numbers'].tolist() == [1]


def test_navigation_with_lbl_stays_near_the_truth():
    """Without the DVL the position drifts away. Distances to three transponders keep it."""
    error = {}
    for name, sensors in (('without', {'dvl': False}), ('with', {'dvl': False, 'lbl': {'sound_speed': 1507.0, 'transponders': [[0, 60, 19], [120, -60, 19], [150, 80, 19]]}})):
        r = run_scenario({'duration': 90, 'seed': 2, 'ocean': {'seabed_depth': 20, 'temperature': 15.0, 'current': {'speed': 0.3, 'direction_to': 90}},
                          'vehicles': [{'name': 'a', 'model': 'remus100', 'start': [0, 0, 5], 'navigation': 'sensors', 'sensors': sensors,
                                        'mission': {'type': 'heading', 'heading': 0, 'depth': 5}}]})
        nav, sim = r.agents['a'].navigation, r.agents['a'].sim
        error[name] = float(np.linalg.norm(nav.position[:2] - sim.position[:2]))
    assert error['with'] < 1.0 and error['without'] > 3.0 * error['with']


def test_battery_gives_its_energy_and_then_the_vehicle_stops():
    a = agent({'battery': {'energy': 5.0, 'charge': 0.4, 'hotel_load': 15.0}}, initial_speed=1.5)
    used, t = 0.0, None
    for _ in range(9000):
        a.step({})
        if a.sensors.supply.empty:
            t = a.sim.t
            break
        used += a.sensors.power * 0.02 / 3600.0
    assert t is not None and a.sensors.empty_at == pytest.approx(t, abs=0.05)
    assert a.sensors.supply.energy == pytest.approx(used, rel=0.01)
    a.step({})
    assert np.all(a.command == 0.0)
    pack = agent({'battery': {'energy': 5.0}}).sensors.supply  # a small load gets nearly all of it
    while not pack.empty:
        pack.step(1.0, 2.0)
    assert 0.95 < pack.energy / 5.0 < 1.0


def test_battery_switches_off_when_the_load_is_too_large():
    a = agent({'battery': {'energy': 0.6}}, initial_speed=1.5)
    for _ in range(200):
        a.step({})
    assert a.sensors.supply.empty and a.sensors.supply.charge > 0.5 and np.all(a.command == 0.0)


def test_battery_of_the_bluerov():
    """The pack in the file: 14.8 V and 266.4 Wh, which is 18 Ah."""
    a = agent({'battery': {}}, model='bluerov2_heavy', mission=None)
    assert a.sensors.supply.capacity * 14.8 == pytest.approx(266.4, rel=0.01)
    a.step({})
    assert 14.0 < read(a, 'battery')['voltage'] < 17.0


# ---------------------------------------------------------------- settings and files

def test_wrong_settings_are_reported():
    with pytest.raises(ValueError, match='maximum_range'):
        agent({'sidescan': {'maximum_range': 10}})
    with pytest.raises(ValueError, match='world'):
        Ocean.from_config({'seabed_depth': 20, 'structures': []})
    Ocean.from_config({'seabed_depth': 20, 'vehicle_effects': False, 'coast_effects': False, 'temperature': 15, 'visibility': 9})
    with pytest.raises(ValueError, match='power'):
        ship = Agent({'model': 'container_ship', 'start': [0, 0, 0], 'heading': 0, 'initial_speed': 5.0, 'sensors': {'battery': True}}, {'seabed_depth': 50.0}, 0, 0.02)
        [ship.step({}) for _ in range(3)]


def test_new_sensors_do_not_change_the_noise_of_the_old_ones():
    runs = [agent(s) for s in ({}, {'ctd': {}, 'sidescan': {}})]
    for a in runs:
        a.step({})
    np.testing.assert_array_equal(runs[0].sensors.last['imu']['acceleration'], runs[1].sensors.last['imu']['acceleration'])


def test_files_of_a_run(tmp_path):
    sensors = {k: True for k in ('ctd', 'adcp', 'transmissometer', 'hydrophone', 'battery', 'sidescan', 'imaging_sonar')}
    sensors.update(magnetometer={'place': [36.8, 28.2]}, lbl={'transponders': [[0, 60, 19], [50, -60, 19]]}, imaging_sonar={'beams': 64, 'cells': 100})
    r = run_scenario({'duration': 6, 'ocean': {'seabed_depth': 20}, 'vehicles': [{'name': 'a', 'model': 'remus100', 'start': [0, 0, 8], 'sensors': sensors,
                                                                                  'mission': {'type': 'heading', 'heading': 0, 'depth': 8}}]})
    r.save(tmp_path)
    assert 'battery_left_percent' in json.loads((tmp_path / 'metrics.json').read_text())['vehicles']['a']
    for name in sensors:
        if name in ('sidescan', 'imaging_sonar'):
            assert (tmp_path / f'a_{name}.png').read_bytes()[:4] == b'\x89PNG'
            data = np.load(tmp_path / f'a_{name}.npz')
            assert len(data['time']) == len(data['port' if name == 'sidescan' else 'echo'])
        else:
            lines = (tmp_path / f'a_{name}.csv').read_text().splitlines()
            assert len(lines) > 2 and len({line.count(',') for line in lines}) == 1, name
