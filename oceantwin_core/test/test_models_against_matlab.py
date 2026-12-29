"""The vehicle and ocean models must give the same numbers as the MATLAB sources."""
from pathlib import Path

import numpy as np
import pytest

from oceantwin_core import load_vehicle, ocean
from oceantwin_core.frames import euler_rate_matrix, rotation_from_euler
from oceantwin_core.simulator import Simulator

DATA = Path(__file__).parent / 'data'
MSS = dict(np.load(DATA / 'mss.npz'))
ROV = {'bluerov2_heavy': dict(np.load(DATA / 'wu.npz')), 'bluerov2_heavy_benzon': dict(np.load(DATA / 'benzon.npz'))}


def steady(v):
    """An ocean with a uniform current v in NED."""
    sea = ocean.Ocean()
    sea.current.mean, sea.current.vertical = np.asarray(v[:2], float), float(v[2])
    return sea


def stream(speed, direction, down=0.0):
    return steady(speed * np.array([np.cos(direction), np.sin(direction), 0.0]) + [0.0, 0.0, down])


# otter.m uses the exact tables for 80 kg with every load and turns the whole weight of the payload with the hull
OTTER_OF_MSS = {'windage': None, 'stability': 'linear', 'table_payload': [0.0, 0.0, 0.0], 'hydrodynamics': [
    {'mass': 80.0, 'center_of_gravity': MSS['tab_cg'], 'inertia': MSS['tab_I'], 'added_mass': MSS['tab_A'],
     'wave_damping': MSS['tab_B'], 'stiffness': MSS['tab_C']}]}
LEGACY = {'windage': None, 'stability': 'linear', 'table_payload': [0.0, 0.0, 0.0], 'hydrodynamics': None, 'center_of_flotation': -0.2,
          'damping_ratios': [0.3, 0.2, 0.4], 'quadratic_damping': [0.0, 0.0, 10.0]}


def relative(a, b):
    return (a - b) / np.maximum(1.0, np.abs(b))


def closed(a, b, tol=1e-10):
    assert np.max(np.abs(relative(a, b))) < tol


@pytest.mark.parametrize('name', ROV)
def test_rov_plant(name, compare):
    """Simulink plant at 200 random states, inputs, currents and coefficient sets."""
    d = ROV[name]
    closed(load_vehicle(name).K, d['rov_K'], 1e-14)
    for k in range(d['rov_x'].shape[1]):
        rov, x = load_vehicle(name), d['rov_x'][:, k]
        rov.scale_hydrodynamics(d['rov_scales'][:, k])
        R = rotation_from_euler(*x[9:])
        # In Simulink the fluid load is added outside the plant block.
        rov.tau = d['rov_tau'][:, k]
        got = rov.acceleration(0.0, x[:6], x[6:9], R, steady(d['rov_v'][:, k]))
        want = d['rov_acc'][:, k] + rov.Minv @ d['rov_fluid'][:, k]
        compare('BlueROV2 Heavy: acceleration at 200 random states', 'our Simulink model', relative(got, want), 1e-10, 'relative')
        closed(R @ x[:3], d['rov_dx'][6:9, k])
        closed(euler_rate_matrix(x[9], x[10]) @ x[3:6], d['rov_dx'][9:, k])


def test_thruster_map():
    d, curve = ROV['bluerov2_heavy'], load_vehicle('bluerov2_heavy').curve
    for k in range(d['mot_req'].shape[1]):
        pwm = curve.pwm_for(d['mot_req'][:, k])
        assert np.array_equal(pwm, d['mot_pwm'][:, k])
        closed(curve.force_at(pwm), d['mot_force'][:, k], 1e-12)
        closed(curve.power_at(pwm), d['mot_watt'][:, k], 1e-12)


def test_remus100(compare):
    """remus100.m at 200 random states with a 3-D current."""
    auv = load_vehicle('remus100')
    closed(auv.mass_matrix, MSS['rem_M'], 1e-12)
    for k in range(MSS['rem_x'].shape[1]):
        x, sea = MSS['rem_x'][:, k], stream(MSS['rem_V'][k], MSS['rem_b'][k], MSS['rem_w'][k])
        R = rotation_from_euler(*x[9:])
        auv.set_command(MSS['rem_u'][:, k])
        auv.lag.state = np.clip(auv.command, [-auv.max_angle, -auv.max_angle, -auv.max_rpm],
                                [auv.max_angle, auv.max_angle, auv.max_rpm])
        auv.actuate(0, 0.01)
        got = auv.acceleration(0.0, x[:6], x[6:9], R, sea)
        compare('REMUS 100: acceleration at 200 random states', 'remus100.m of MSS', relative(got, MSS['rem_dx'][:6, k]), 1e-10, 'relative')


@pytest.mark.parametrize('title, source, key, change', [
    ('Otter: acceleration at 200 random states', 'otter.m of MSS', 'ott', OTTER_OF_MSS),
    ('Catamaran without tables: acceleration at 200 random states', 'otter_legacy.m of MSS', 'leg', LEGACY)])
def test_otter(title, source, key, change, compare):
    """With payload and current. otter_legacy.m takes the current in the plane of the hull and only the yaw rate in its derivative."""
    closed(load_vehicle('otter', payload={'mass': 25.0, 'position': [0.0, 0.0, 0.0]}, **change).mass_matrix, MSS[f'{key}_M'], 1e-12)
    for k in range(MSS['ott_x'].shape[1]):
        usv = load_vehicle('otter', payload={'mass': MSS['ott_mp'][k], 'position': MSS['ott_rp'][:, k]}, **change)
        x, V, b = MSS['ott_x'][:, k], MSS['ott_V'][k], MSS['ott_b'][k]
        R, sea = rotation_from_euler(*x[9:]), stream(V, b)
        if key == 'leg':
            sea = steady(R @ [V * np.cos(b - x[11]), V * np.sin(b - x[11]), 0.0])
        usv.apply_shaft_speed(MSS['ott_n'][:, k])
        got = usv.acceleration(0.0, x[:6], x[6:9], R, sea)
        compare(title, source, relative(got, MSS[f'{key}_dx'][:6, k]), 1e-10, 'relative')



def test_catamaran_of_your_own():
    """The file of the Otter with other dimensions and without its tables."""
    own = {'size': [4.0, 2.0, 0.8], 'mass': 300.0, 'pontoon': {'beam': 0.4, 'offset': 0.75, 'waterplane_coefficient': 0.75, 'block_coefficient': 0.45},
           'hydrodynamics': None, 'table_payload': None, 'quadratic_damping': None}
    with pytest.raises(ValueError, match='damping_ratios above zero'):
        load_vehicle('otter', **own)
    v = load_vehicle('otter', damping_ratios=None, **own)
    assert v.draft == pytest.approx(300.0 / 1025.0 / (2.0 * 0.45 * 0.4 * 4.0))
    assert v.G[2, 2] == pytest.approx(1025.0 * 9.81 * 2.0 * 0.75 * 0.4 * 4.0)
    for i, ratio in ((2, 0.3), (3, 0.2), (4, 0.4)):
        assert v.dl[i] / (2.0 * np.sqrt(v.G[i, i] * v.mass_matrix[i, i])) == pytest.approx(ratio, rel=0.05)
    sim = Simulator(v, position=(0.0, 0.0, 0.05), attitude=(0.1, 0.05, 0.0))
    for _ in range(2000):
        sim.step([60.0, 60.0])
    speed = sim.nu[0]
    assert v.resistance(speed) == pytest.approx(2.0 * v.k_fwd * 60.0 ** 2, rel=0.03) and speed > 1.2
    assert abs(sim.position[2]) < 0.01 and abs(sim.euler[0]) < 1e-3


def test_otter_file_and_payload():
    """The rounded numbers in our file, and a payload that lies where the tables have it."""
    ours, exact = (load_vehicle('otter', payload={'mass': 25.0, 'position': [0.0, 0.0, 0.105]}, **c) for c in ({'stability': 'linear'}, OTTER_OF_MSS))
    for a, b in ((ours.MA, exact.MA), (ours.G, exact.G), (ours.dl, exact.dl)):
        np.testing.assert_allclose(a, b, atol=6e-4 * np.abs(b).max())
    assert ours.gm == pytest.approx(MSS['tab_C'][3, 3] / (80.0 * 9.81), abs=2e-3)
    # The moment that rights the boat falls by weight times height when the payload lies higher
    up = load_vehicle('otter', windage=None, stability='linear', payload={'mass': 25.0, 'position': [0.0, 0.0, -0.295]})
    a = [(v.mass_matrix @ v.acceleration(0.0, np.zeros(6), np.zeros(3), rotation_from_euler(0.01, 0.0, 0.0), ocean.Ocean()))[3] for v in (ours, up)]
    assert (a[1] - a[0]) / 0.01 == pytest.approx(25.0 * 9.81 * 0.4, rel=1e-3)
    assert ours.gm - up.gm == pytest.approx(25.0 / 80.0 * 0.4, rel=1e-6)


def test_wind_load():
    usv = load_vehicle('otter', windage={'frontal_area': 0.3, 'lateral_area': 0.6, 'height': 0.25, 'offset': 0.1})
    for gamma, want in zip(MSS['wind_g'], MSS['wind_tau'].T):
        sea = ocean.Ocean()
        sea.wind.mean = -10.0 * np.array([np.cos(gamma), -np.sin(gamma)])
        got = usv.wind_force(np.zeros(6), np.eye(3), sea)
        closed(got[[0, 1, 5]], want, 1e-9)


def test_wave_spectra():
    w = MSS['wave_w']
    for i, (h, t) in enumerate(zip(MSS['wave_hs'], MSS['wave_tp'])):
        closed(ocean.pierson_moskowitz(w, h, t), MSS['wave_pm'][:, i], 1e-12)
        closed(ocean.jonswap(w, h, t, 3.3), MSS['wave_jonswap'][:, i], 1e-12)
        closed(ocean.jonswap(w, h, t, None), MSS['wave_dnv'][:, i], 1e-12)
        for j, tp in enumerate(MSS['wave_tp']):
            want = MSS['wave_torset'][:, i, j]
            if want.any():  # MSS returns zeros outside the validity range
                closed(ocean.torsethaugen(w, h, tp), want, 1e-12)
