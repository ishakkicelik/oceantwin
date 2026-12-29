"""Floating platforms: weight and stiffness against the reports, natural periods, decay, motion in waves, contact, and own platforms."""
import json
import warnings
from math import gamma

import numpy as np
import pytest
import yaml

from oceantwin_core.cli import main
from oceantwin_core.floating import Floater, section_added_mass, short_wave_factor
from oceantwin_core.frames import quaternion_from_euler
from oceantwin_core.mooring import Mooring
from oceantwin_core.ocean import Ocean
from oceantwin_core.offshore import response, study
from oceantwin_core.scenario import load_scenario, run_scenario
from oceantwin_core.simulator import Simulator
from oceantwin_core.vehicles import available_vehicles, load_config

FOOT = 0.3048
# Heave of OC4 from the numbers of NREL/TP-5000-60601: platform, tower, nacelle and rotor, added mass of the shortest waves; water and lines (equations 4-3, 5-15)
OC4_HEAVE = 2.0 * np.pi * np.sqrt((13.473e6 + 249718.0 + 240000.0 + 110000.0 + 14.70e6) / (3.836e6 + 1.91e4))
PLATFORMS = ('oc3_hywind', 'oc4_semi', 'issc_tlp', 'drilling_semi')
COLUMNS = {'name': 'columns', 'type': 'platform', 'depth': 100.0,
           'members': [{'from': [20, 20, -12], 'to': [20, 20, 15], 'diameter': 9, 'repeat': 4}, {'from': [20, -15.5, 15], 'to': [20, 15.5, 15], 'width': 7, 'height': 6, 'repeat': 4}],
           'masses': [{'mass': 5.0e6, 'at': [0, 0, -4], 'inertia': [3e9, 3e9, 5e9]}], 'ballast': {'at': [0, 0, 15]},
           'mooring': {'lines': 4, 'first': 45, 'fairlead': {'radius': 30, 'depth': 10}, 'anchor': {'radius': 500}, 'pretension': 6e5,
                       'pieces': [{'type': 'chain', 'length': 'auto'}], 'types': {'chain': {'material': 'chain', 'nominal': 0.09}}}}


def test_displaced_water_and_heave_stiffness_as_printed(compare):
    """Buoyancy and stiffness in heave, OC3: NREL/TP-500-47535, OC4: NREL/TP-5000-60601, equations 4-2 and 4-3 in both. The volume is the buoyancy
    over 1025 kg/m3 and 9.80665 m/s2."""
    for name, volume, heave in (('oc3_hywind', 8029.21, 332941.0), ('oc4_semi', 13917.0, 3.836e6)):
        v = Floater(load_config(name))
        compare(f'Displaced water of {name}', 'report of NREL', (v.volume / volume - 1.0) * 100.0, 0.2, '%')
        compare(f'Stiffness of the water in heave, {name}', 'report of NREL', (v.stiffness()[2, 2] / heave - 1.0) * 100.0, 0.5, '%')


def test_righting_moment(compare):
    """Equation 4-3 of both reports is the moment of the water alone, without that of the weight. It must be the same for small and for larger angles."""
    for name, moment in (('oc3_hywind', -4.99918e9), ('oc4_semi', -3.776e8)):
        v = Floater(load_config(name))
        water = v.stiffness()[4, 4] - v.weight * v.r_g[2]
        compare(f'Righting moment of the water, {name}', 'report of NREL', (water / moment - 1.0) * 100.0, 1.0, '%')
    compare('Metacentric height of drilling_semi', 'report of 1971', (Floater(load_config('drilling_semi')).gm_long / (15.25 * FOOT) - 1.0) * 100.0, 1.0, '%')
    # The surface where two pieces of the columns meet, and in the middle of a piece
    for name in PLATFORMS + (COLUMNS,):
        v = Floater(name if isinstance(name, dict) else load_config(name))
        exact = v.rho * v.g * v.volume * (v.gm_long - v.r_g[2]) + v.weight * v.r_g[2]  # some files leave a part of the weight to the lines
        for step in (1e-4, 1e-3, 0.01, 0.05):
            assert v.stiffness(step)[4, 4] == pytest.approx(exact, rel=0.01)


@pytest.mark.parametrize('name, start', [('oc3_hywind', 0.02), ('oc4_semi', 0.02), ('drilling_semi', 0.02), ('columns', 0.005), ('columns', 0.06)])
def test_free_motion_has_the_natural_period(name, start):
    """The platform swings in the simulation with the periods that oceantwin platform prints."""
    v = Floater(COLUMNS if name == 'columns' else load_config(name))
    sim = Simulator(v, Ocean(seabed_depth=v.cfg['depth']), 0.05)
    sim.mooring = m = Mooring({**v.cfg['mooring'], 'model': 'static'}, sim)
    v.hold(m.pull(np.zeros(3), np.zeros(3))[2])
    T = v.periods(m.stiffness())[0]
    for k, size in ((2, 0.3), (4, start)):
        x = np.zeros(6)
        x[k] = size
        sim.initial = x[:3], x[3:], np.zeros(6)
        sim.reset()
        y = []
        for _ in range(int(2.8 * T[k] / sim.dt)):
            m.update()
            sim.step()
            y.append(sim.position[2] if k == 2 else sim.euler[1])
        y = np.array(y)
        z = np.flatnonzero(np.diff(np.sign(y)))
        t = z + y[z] / (y[z] - y[z + 1])
        assert (t[4] - t[0]) * sim.dt / 2.0 == pytest.approx(T[k], rel=0.02)


def test_added_mass_of_known_sections():
    """A square with the side s: 2 pi C^2 - s^2 with C = gamma(1/4)^2 s / (4 pi^1.5), that is 4.754 a^2 for s = 2a. A flat plate of the width 2a: pi a^2."""
    C = gamma(0.25) ** 2 / (4.0 * np.pi ** 1.5)
    assert section_added_mass(1.0, 1.0) == pytest.approx(2.0 * np.pi * C ** 2 - 1.0, rel=1e-3)
    assert section_added_mass(2.0, 0.001) * 0.002 == pytest.approx(np.pi, rel=0.01)


def test_short_waves_push_a_column_as_maccamy_and_fuchs_found():
    """The force on a column of radius a: 4 / (pi (ka)^2 |H1'(ka)|) of 2 rho V u', with Bessel functions from the tables of Abramowitz and Stegun."""
    # J1' and Y1' at ka = 1 from J0(1) = 0.7651977, J1(1) = 0.4400506, Y0(1) = 0.0882570, Y1(1) = -0.7812128
    J, Y = 0.7651977 - 0.4400506, 0.0882570 + 0.7812128
    assert abs(short_wave_factor(1.0)) == pytest.approx(2.0 / (np.pi * np.hypot(J, Y)), rel=1e-4)
    assert abs(short_wave_factor(0.01)) == pytest.approx(1.0, rel=0.01)


@pytest.mark.parametrize('name, printed', [
    ('oc3_hywind', {'surge': 125.0, 'heave': 1 / 0.032, 'pitch': 1 / 0.034}), ('oc4_semi', {'heave': OC4_HEAVE, 'pitch': 1 / 0.037}),
    ('issc_tlp', {'surge': 2 * np.pi / 0.0612, 'heave': 2 * np.pi / 3.488, 'pitch': 2 * np.pi / 3.401, 'yaw': 2 * np.pi / 0.0764}),
    ('drilling_semi', {'heave': 20.3, 'pitch': 38.5})])
def test_natural_periods(name, printed, compare):
    """OC3 and OC4: the reports of NREL. TLP: the papers named in its file. Drilling platform: SIT-OE-71-8, 1971,
    without our chains, because the model hung on soft springs in a level plane, and the report found that they changed nothing."""
    T = study({**load_config(name), 'mooring': None} if name == 'drilling_semi' else name)['natural_periods_s']
    for motion, value in printed.items():
        compare(f'Natural period in {motion}, {name}', 'printed value', (T[motion] / value - 1.0) * 100.0, 8.0, '%')


def test_free_heave_of_the_drilling_platform_dies_out_as_in_the_tank(compare):
    """Kim and Chou, SIT-OE-71-8, 1971: logarithmic decrement per cycle 0.1587 + 0.0428 per foot of amplitude. The drag was set on this test."""
    v = Floater(load_config('drilling_semi'))
    sim = Simulator(v, Ocean(), 0.1)
    sim.position = np.array([0.0, 0.0, 10.0 * FOOT])
    x = np.empty(1500)
    for k in range(len(x)):
        sim.step()
        x[k] = sim.position[2] / FOOT
    top = np.array([10.0] + [x[i] for i in range(1, len(x) - 1) if x[i - 1] < x[i] >= x[i + 1]])
    slope, start = np.polyfit(0.5 * (top[:-1] + top[1:]), np.log(top[:-1] / top[1:]), 1)
    compare('Decay of heave of drilling_semi, first part', 'tank test of 1971', (start / 0.1587 - 1.0) * 100.0, 8.0, '%')
    compare('Decay of heave of drilling_semi, part that grows with the amplitude', 'tank test of 1971', (slope / 0.0428 - 1.0) * 100.0, 8.0, '%')


@pytest.mark.parametrize('name', PLATFORMS)
def test_platform_stays_where_it_is_at_rest(name):
    """Calm water: the platform with moving lines keeps its place, so weight, water and lines are in balance."""
    r = run_scenario({'name': 'calm', 'duration': 30, 'dt': 0.05, 'ocean': {'seabed_depth': load_config(name)['depth']}, 'vehicles': [{'name': 'p', 'model': name}]})
    d = r.vehicles['p']
    assert np.ptp(d['position'], axis=0).max() < 0.05
    assert np.degrees(np.ptp(d['euler'], axis=0).max()) < 0.05


def test_tension_leg_platform_swings_up_and_down_with_its_stiff_tendons():
    """The dynamic tendons must not feed energy to the platform. Period of heave 1.8 s."""
    cfg = load_config('issc_tlp')
    sim = Simulator(Floater(cfg), Ocean(seabed_depth=cfg['depth']), 0.02)
    sim.mooring = m = Mooring({**cfg['mooring'], 'model': 'dynamic'}, sim)
    sim.vehicle.hold(m.pull(np.zeros(3), np.zeros(3))[2])
    sim.nu[2] = 0.02
    z = np.empty(1500)
    for k in range(len(z)):
        sim.step()
        m.update()
        z[k] = sim.position[2]
    z = z - z.mean()
    up = np.flatnonzero((z[:-1] < 0) & (z[1:] >= 0))
    assert np.diff(up).mean() * 0.02 == pytest.approx(2 * np.pi / 3.488, rel=0.05)
    assert np.abs(z[-300:]).max() < 1.02 * np.abs(z[:300]).max()


def test_long_waves_lift_the_platform_and_short_waves_do_not():
    x = response('drilling_semi', periods=(8.0, 22.0, 60.0), height=2.0, cycles=12, workers=3)
    assert x[0, 3] < 0.1                                # short waves are lost between the columns
    assert x[1, 3] == pytest.approx(1.36, abs=0.35)     # model test with 11 ft waves near the natural period
    assert x[2, 3] == pytest.approx(1.0, abs=0.12)      # it follows a very long wave
    with pytest.raises(ValueError, match='breaks'):
        response('drilling_semi', periods=(4.0,), height=6.0)


def test_command_line_for_the_designer(capsys):
    main(['platform', 'oc4_semi', '--wind', '11.4', '--json'])
    x = json.loads(capsys.readouterr().out)
    x = x.get('study', x)
    assert x['at_rest']['turbine_power_MW'] == pytest.approx(5.0, rel=0.06)
    assert 4.0 < x['at_rest']['offset_m'] < 15.0
    main(['platform', 'issc_tlp'])
    assert 'natural' in capsys.readouterr().out.lower()


def test_own_platform_next_to_a_scenario(tmp_path):
    """A person describes a platform in a file, puts it next to a scenario and changes its lines there."""
    mine = {'name': 'my_platform', 'type': 'platform', 'depth': 100.0,
            'members': [{'from': [20, 20, -12], 'to': [20, 20, 15], 'diameter': 9, 'repeat': 4}, {'from': [20, -20, 15], 'to': [20, 20, 15], 'width': 7, 'height': 6, 'repeat': 4},
                        {'from': [-25, 0, -13], 'to': [25, 0, -13], 'width': 50, 'height': 2, 'load': False}],
            'masses': [{'mass': 9.0e6, 'at': [0, 0, 5], 'inertia': [3e9, 3e9, 5e9]}],
            'mooring': {'lines': 4, 'first': 45, 'fairlead': {'radius': 30, 'depth': 10}, 'anchor': {'radius': 500}, 'pretension': 6e5,
                        'pieces': [{'type': 'chain', 'length': 'auto'}], 'types': {'chain': {'material': 'chain', 'nominal': 0.09}}}}
    (tmp_path / 'my_platform.yaml').write_text(yaml.safe_dump(mine), encoding='utf-8')
    (tmp_path / 's.yaml').write_text('name: s\ndescription: d\nduration: 20\ndt: 0.05\nocean: {seabed_depth: 100, waves: {hs: 2, tp: 9, direction_from: 0}, wind: {speed: 8, direction_from: 0}}\n'
                                     'vehicles:\n  - {name: p, model: my_platform.yaml, mooring: {breaks: [{line: 1, at: 5}]}}\n', encoding='utf-8')
    r = run_scenario(load_scenario(str(tmp_path / 's.yaml')))
    assert np.isfinite(r.vehicles['p']['position']).all()
    assert r.agents['p'].sim.mooring.lines[0].broken == pytest.approx(5.0, abs=0.2)
    assert study(str(tmp_path / 'my_platform.yaml'))['metacentric_height_roll_m'] > 0.0


@pytest.mark.parametrize('model, start, heading, course, dt', [('bluerov2_heavy', [-20.0, 0.0, 5.0], 0, [[-20, 0, 5], [0, 0, 5]], 0.02), ('survey_usv', [-65.0, 0.0, 0.0], 0, [[-65, 0, 0], [0, 0, 0]], 0.02)])
def test_vehicle_cannot_go_through_a_column(model, start, heading, course, dt):
    """An ROV and a boat are sent through the platform: they touch it and stay outside."""
    r = run_scenario({'name': 'touch', 'duration': 45, 'dt': dt, 'ocean': {'seabed_depth': 200}, 'contact': True,
                      'vehicles': [{'name': 'p', 'model': 'oc4_semi', 'turbine': {'stop': 0}},
                                   {'name': 'v', 'model': model, 'start': start, 'heading': heading, 'mission': {'type': 'follow', 'points': course, 'speed': 1.0}}]})
    assert r.metrics['v']['contacts'], 'no contact was seen'
    p, q = r.vehicles['v']['position'], r.vehicles['p']['position']
    radius = 3.25 if model == 'bluerov2_heavy' else 6.0
    column = q[:, :2] + (0.0 if model == 'bluerov2_heavy' else np.array([-28.87, 0.0]))
    assert np.linalg.norm(p[:, :2] - column, axis=1).min() > radius - 0.3


def test_rov_stops_at_a_chain():
    """An ROV is sent through a chain of the drilling platform. It touches the chain and the contact has the name of the line."""
    v = Floater(load_config('drilling_semi'))
    sim = Simulator(v, Ocean(seabed_depth=150.0), 0.05)
    sim.mooring = Mooring({**v.cfg['mooring'], 'model': 'static'}, sim)
    line = sim.mooring.points()[0]
    at = line[np.argmin(np.abs(line[:, 2] - 40.0))]
    along = np.array([647.7 - 42.51, 283.8 - 33.12]) / np.hypot(647.7 - 42.51, 283.8 - 33.12)
    side = np.array([-along[1], along[0]])
    start, end = ([*(at[:2] + k * side).round(2).tolist(), float(at[2])] for k in (-5.0, 5.0))
    r = run_scenario({'name': 'chain', 'duration': 30, 'dt': 0.02, 'ocean': {'seabed_depth': 150}, 'contact': True,
                      'vehicles': [{'name': 'p', 'model': 'drilling_semi'},
                                   {'name': 'v', 'model': 'rexrov2', 'start': start, 'heading': float(np.degrees(np.arctan2(side[1], side[0]))),
                                    'mission': {'type': 'follow', 'points': [start, end], 'speed': 0.6}}]})
    contacts = r.metrics['v']['contacts']
    assert any('p line 1' in str(c) for c in contacts), contacts
    before = (r.vehicles['v']['position'][:, :2] - at[:2]) @ side
    assert before.max() < 0.0  # the middle of the ROV never passes the chain


def test_warning_when_the_platform_would_turn_over():
    cfg = load_config('oc4_semi')
    cfg['masses'][0]['at'] = [0, 0, -12]
    with pytest.warns(UserWarning, match='turn over'):
        study(cfg)
    with warnings.catch_warnings():
        warnings.simplefilter('error')
        study('issc_tlp')  # its tendons hold it upright


def test_all_platforms_are_offered():
    assert set(PLATFORMS) <= set(available_vehicles())


def test_turned_platform_comes_back():
    """A lean of 5 degrees: the platform rights itself, and it does so faster than it would turn over."""
    cfg = load_config('oc4_semi')
    sim = Simulator(Floater(cfg), Ocean(seabed_depth=200.0), 0.05)
    sim.mooring = m = Mooring({**cfg['mooring'], 'model': 'static'}, sim)
    sim.quaternion = quaternion_from_euler(np.radians(5.0), 0.0, 0.0)
    x = []
    for _ in range(800):
        sim.step()
        m.update()
        x.append(np.degrees(sim.euler[0]))
    assert min(x) < -2.0 and max(x[400:]) < 5.0


def test_draft_is_the_lowest_edge():
    """Printed drafts of the four platforms, and a pontoon with a rectangular section: middle at 15 m, 6 m high, so its lower side is at 18 m."""
    for name, draft in (('oc3_hywind', 120.0), ('oc4_semi', 20.0), ('issc_tlp', 35.0), ('drilling_semi', 70.0 * FOOT)):
        assert Floater(load_config(name)).draft == pytest.approx(draft, abs=0.01)
    v = Floater({'name': 'box', 'type': 'platform', 'masses': [{'mass': 1.0e5, 'at': [0, 0, 15]}], 'ballast': {'at': [0, 0, 16]},
                 'members': [{'from': [20, -20, 15], 'to': [20, 20, 15], 'width': 7, 'height': 6, 'repeat': 4}, {'from': [20, 20, -10], 'to': [20, 20, 15], 'diameter': 8, 'repeat': 4}]})
    assert v.draft == pytest.approx(18.0) and v.size[:2] == pytest.approx([48.0, 48.0])
