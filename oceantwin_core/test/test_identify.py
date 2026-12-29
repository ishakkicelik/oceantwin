import numpy as np
import pytest

from oceantwin_core.cli import main
from oceantwin_core.frames import euler_from_rotation, rotation_from_quaternion
from oceantwin_core.identify import FLIP, Model, Windows, compare, coriolis, fit, read
from oceantwin_core.hydrodynamics import coriolis_force
from oceantwin_core.simulator import Simulator
from oceantwin_core.vehicles import load_vehicle

SHARES = {'added_mass': [9.0, 10.0, 14.0, 0.25, 0.2, 0.3], 'buoyancy': 134.0, 'center_of_buoyancy': [0.0, 0.0, -0.02]}


def drive(seconds=80.0, seed=1, **changes):
    """A dive of a vehicle with other coefficients, with commands that move all axes."""
    vehicle = load_vehicle('bluerov2_heavy_benzon', **changes)
    sim, rng = Simulator(vehicle, dt=0.02, position=(0.0, 0.0, 40.0)), np.random.default_rng(seed)
    rows, command = [], np.zeros(8)
    for k in range(int(seconds / 0.02)):
        if k % 40 == 0:
            command = vehicle.allocate(rng.normal(size=6) * [25.0, 25.0, 30.0, 1.5, 1.5, 4.0] + [0, 0, 1.5 * (40.0 - sim.position[2]), 0, 0, 0])
        rows.append(np.r_[k * 0.02, sim.position, euler_from_rotation(rotation_from_quaternion(sim.quaternion)), sim.nu, command])
        sim.step(command)
    return np.array(rows)


def write(path, rows, names):
    np.savetxt(path, rows, delimiter=',', header=','.join(names), comments='')
    return path


NAMES = ['time', 'north', 'east', 'down', 'roll', 'pitch', 'yaw', 'u', 'v', 'w', 'p', 'q', 'r', *(f'thruster_{i}' for i in range(1, 9))]


@pytest.fixture(scope='module')
def dive(tmp_path_factory):
    return write(tmp_path_factory.mktemp('rec') / 'dive.csv', drive(**SHARES), NAMES)


def test_the_true_model_predicts_its_own_recording(dive):
    vehicle = load_vehicle('bluerov2_heavy_benzon', **SHARES)
    model = Model(vehicle)
    error, still = compare(model, model.x, Windows(vehicle, read(dive, vehicle), smooth=0))
    assert np.all(error < 0.01 * still)


def test_finds_the_coefficients_of_another_vehicle(dive):
    vehicle = load_vehicle('bluerov2_heavy_benzon')
    model, recording = Model(vehicle), read(dive, vehicle)
    test = Windows(vehicle, recording.part(0.6, 1.0))
    x = fit(model, [Windows(vehicle, recording.part(0.0, 0.6))])
    before, after = compare(model, model.x, test)[0], compare(model, x, test)[0]
    assert np.all(after < 0.35 * before)
    cfg = model.file(x, 'found')
    # The thrust is right here, so its share must be found as 1 and the masses must be the true ones.
    assert np.allclose(cfg['thrusters']['thrust_share'], 1.0, atol=0.1)
    assert np.allclose(np.array(cfg['added_mass'])[:3] + 13.5, np.array(SHARES['added_mass'])[:3] + 13.5, rtol=0.12)
    assert cfg['buoyancy'] == pytest.approx(134.0, abs=0.4) and cfg['center_of_buoyancy'][2] == pytest.approx(-0.02, abs=0.004)


def test_axes_of_ros_and_shares_of_the_pulse(tmp_path, dive):
    vehicle = load_vehicle('bluerov2_heavy_benzon')
    ours = read(dive, vehicle)
    rows = np.genfromtxt(dive, delimiter=',', skip_header=1)
    ros = rows.copy()
    ros[:, 1:4] = rows[:, 1:4] @ FLIP
    ros[:, 4:7] = [euler_from_rotation(FLIP @ R @ FLIP) for R in ours.R]
    ros[:, 7:10], ros[:, 10:13] = rows[:, 7:10] @ FLIP, rows[:, 10:13] @ FLIP
    order = [2, 1, -4, -3, 6, -5, -8, 7]
    for k, n in enumerate(order):
        i = abs(n) - 1
        ros[:, 13 + k] = [(vehicle.curve.pwm_for(np.array([np.sign(n) * f]))[0] - 1500.0) / 400.0 for f in rows[:, 13 + i]]
    path = write(tmp_path / 'ros.csv', ros, NAMES)
    other = load_vehicle('bluerov2_heavy_benzon')
    theirs = read(path, other, {'axes': 'ros', 'input': 'share', 'thruster': order})
    assert np.allclose(theirs.position, ours.position) and np.allclose(theirs.R, ours.R) and np.allclose(theirs.nu, ours.nu)
    limited = np.clip(ours.command, vehicle.curve.min_force, vehicle.curve.max_force)
    inside = np.abs(ours.command) < -vehicle.curve.min_force  # the weaker direction
    assert np.abs(theirs.command - limited)[inside].max() < 0.35  # the pulse has whole microseconds
    assert list(other.polarity) == [1, 1, -1, -1, -1, 1, 1, -1]


def test_coriolis_of_many_velocities():
    M, nu = np.random.default_rng(0).normal(size=(6, 6)), np.random.default_rng(1).normal(size=(5, 6))
    M = M + M.T
    assert np.allclose(coriolis(M, nu), [coriolis_force(M, n) for n in nu])


def test_a_gap_is_left_out_and_wrong_names_are_reported(tmp_path, dive):
    vehicle = load_vehicle('bluerov2_heavy_benzon')
    r = read(dive, vehicle)
    r.nu[2000] += 2.0
    w = Windows(vehicle, r)
    assert len(w) < w.all
    with pytest.raises(ValueError, match='no columns'):
        read(dive, vehicle, {'time': 'seconds'})


def test_command_writes_a_vehicle_that_runs(tmp_path, dive, capsys):
    out = tmp_path / 'my_rov.yaml'
    main(['identify', str(dive), '--model', 'bluerov2_heavy_benzon', '--fit', str(out), '--first', '0.3'])
    assert 'with the coefficients found' in capsys.readouterr().out
    vehicle = load_vehicle(str(out))
    sim = Simulator(vehicle, dt=0.02, position=(0.0, 0.0, 5.0))
    for _ in range(100):
        sim.step(vehicle.allocate(np.array([20.0, 0, 0, 0, 0, 0])))
    assert 0.1 < sim.nu[0] < 1.5
