"""Controller, estimator, references and full closed loop against MATLAB and Simulink."""
from pathlib import Path

import numpy as np
import pytest

from oceantwin_core import load_vehicle
from oceantwin_core.controllers import TrajectoryController
from oceantwin_core.estimation import RovEkf
from oceantwin_core.frames import rotation_from_euler, wrap
from oceantwin_core.ocean import Ocean
from oceantwin_core.rovstudy import loop
from oceantwin_core.simulator import Simulator
from test_models_against_matlab import OTTER_OF_MSS
from oceantwin_core.trajectories import ManeuverTest, Reference, SmoothPath

DATA = Path(__file__).parent / 'data'
ROV = {'bluerov2_heavy': dict(np.load(DATA / 'wu.npz')), 'bluerov2_heavy_benzon': dict(np.load(DATA / 'benzon.npz'))}
MSS = dict(np.load(DATA / 'mss.npz'))
MODES = ('pid', 'pid_af', 'pid_af_gc')


@pytest.mark.parametrize('name', ROV)
def test_control_law(name):
    d = ROV[name]
    controllers = [TrajectoryController(load_vehicle(name), m) for m in MODES]
    for k in range(d['ctl_r'].shape[1]):
        x, c = d['rov_x'][:, k], controllers[int(d['ctl_mode'][k]) - 1]
        ref = Reference(d['ctl_r'][:, k], d['ctl_rd'][:, k], d['ctl_rdd'][:, k])
        ff, acc = c.feedforward(ref, rotation_from_euler(*x[9:]))
        np.testing.assert_allclose(ff, d['ctl_ff'][:, k], atol=1e-10)
        np.testing.assert_allclose(acc, d['ctl_ad'][:, k], atol=1e-11)
        tau = c.wrench(ref, x[6:], x[:6], d['ctl_z'][:, k], d['ctl_af'][:, k])
        np.testing.assert_allclose(tau - ff - c.ka * acc, d['ctl_tau'][:, k], atol=1e-10)


@pytest.mark.parametrize('name', ROV)
def test_estimator(name, compare):
    d, ekf, sea = ROV[name], RovEkf(load_vehicle(name)), Ocean()
    for k in range(d['ekf_z'].shape[1]):
        sea.current.mean = d['ekf_v'][:2, k]
        x = ekf.step(d['ekf_z'][:, k], d['ekf_tau'][:, k], sea)
        compare('Kalman filter of the ROV: state after every step', 'our MATLAB code', x - d['ekf_x'][:, k], 1e-8, 'm, m/s, rad')


@pytest.mark.parametrize('index, path', [*enumerate(
    [SmoothPath('survey'), SmoothPath('figure_eight'), SmoothPath('inspection_loop'), ManeuverTest()])])
def test_references(index, path):
    d = ROV['bluerov2_heavy']
    tol = 1e-11
    for k, t in enumerate(d['ref_t']):
        ref = path(t)
        assert np.max(np.abs(wrap(ref.eta[3:] - d['ref_r'][3:, k, index]))) < tol
        np.testing.assert_allclose(ref.eta[:3], d['ref_r'][:3, k, index], atol=tol)
        np.testing.assert_allclose(ref.rate, d['ref_rd'][:, k, index], atol=tol)
        np.testing.assert_allclose(ref.acceleration, d['ref_rdd'][:, k, index], atol=tol)


@pytest.mark.parametrize('name', ROV)
@pytest.mark.parametrize('mode', [1, 2, 3])
@pytest.mark.parametrize('route', [1, 4])
def test_closed_loop(name, mode, route, compare):
    """120 s survey and 180 s maneuvers in a 0.5 kn current, compared with Simulink."""
    d = ROV[name]
    speed, plant = 0.5 * 0.514444, load_vehicle(name)
    plant.scale_hydrodynamics(d['sim_scales'])
    x = loop(plant, name, MODES[mode - 1], 'survey' if route == 1 else 'maneuvers', speed * np.sqrt(0.5) * np.ones(2))[1][::25]
    error = x - d[f'sim_r{route}_m{mode}_state']
    error[:, 9:] = wrap(error[:, 9:])
    if (name, mode, route) == ('bluerov2_heavy', 3, 1):
        # After 87.78 s the PWM request of thruster 2 is 1461.500002. MATLAB and Python differ
        # by 5e-9 at that time and round it to different integers, so the runs separate.
        # A shift of the start position by 1e-9 m has the same effect on two runs in Python.
        assert np.max(np.abs(error[:176])) < 1e-7
        assert np.max(np.abs(error)) < 0.02
        error = error[:176]
    compare('ROV with controller in a current, runs of 120 and 180 s', 'our Simulink model', error, 1e-7, 'm, m/s, rad')


@pytest.mark.parametrize('name, key, start', [('otter', 'ott', (0, 0, 0)), ('remus100', 'rem', (0, 0, 500))])
def test_open_loop_turn(name, key, start, compare):
    """Two-minute turn with constant actuators, compared with MSS."""
    vehicle = load_vehicle(name, **(OTTER_OF_MSS if key == 'ott' else {}))
    vehicle.lag.tau = np.zeros_like(vehicle.lag.tau)
    command = MSS['ott_traj_n'] if key == 'ott' else MSS['rem_traj_u']
    vehicle.set_command(command)
    sim = Simulator(vehicle, dt=0.02, position=start)
    vehicle.set_command(command)
    vehicle.lag.state = np.array(command, float)
    want, got = MSS[f'{key}_traj'], []
    for k in range(6001):
        if k % 50 == 0:
            got.append(np.concatenate([sim.nu, sim.position, sim.euler]))
        sim.step()
    want[8] += start[2] - want[8, 0]  # deep enough to stay below the surface
    error = np.array(got).T - want
    error[9:] = wrap(error[9:])
    compare('Otter and REMUS 100: a turn of 120 s', 'MSS', error, 1e-6, 'm, m/s, rad')
