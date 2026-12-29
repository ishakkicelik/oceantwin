"""The runs of the MATLAB study of the BlueROV2 with noise, one by one, and the same maneuvers with the sensors of the program."""
from pathlib import Path

import numpy as np
import pytest

from oceantwin_core import rovstudy
from oceantwin_core.frames import wrap
from oceantwin_core.trajectories import TESTS, FixedPath

DATA = dict(np.load(Path(__file__).parent / 'data' / 'rov_study.npz'))
MODES = tuple(rovstudy.CONTROLLERS)
KIND = {1: 'survey', 4: 'maneuvers'}


def test_noise():
    for k, seed in enumerate((2020101, 2020112, 2020121, 2021501, 2021526)):
        np.testing.assert_allclose(rovstudy.random_number_block(seed, 401), DATA['noise'][:, k], rtol=0, atol=1e-14)


@pytest.mark.parametrize('k', range(4))
def test_one_run(k, compare):
    """Same vehicle, same noise, same commands as in Simulink."""
    mode, seed, route, water = (int(a) for a in DATA['cases'][k])
    r = rovstudy.run((MODES[mode - 1], seed, KIND[route], 0.5 * water, 'bluerov2_heavy'))
    error = r['state'] - DATA[f'state{k + 1}']
    error[:, 9:] = wrap(error[:, 9:])
    compare('ROV with sensor noise, runs of 120 and 180 s', 'our Simulink model', error, 1e-6, 'm, m/s, rad')
    runs = DATA['runs']
    row = runs[(runs[:, :4] == (mode, seed, route, water)).all(1)][0]
    compare('ROV with sensor noise: rms error of each axis', 'table of the study', np.array([r['full'][a] for a in rovstudy.AXES]) - row[4:10], 1e-5, 'm, deg')
    assert abs(r['energy_wh'] - row[11]) < 1e-9 and abs(r['peak_thruster_n'] - row[12]) < 1e-9


def test_with_own_sensors():
    """Compensation of the weight helps with real sensors, too."""
    pid, gc = (rovstudy.run_at_sea((mode, 1, 'current')) for mode in ('pid', 'pid_af_gc'))
    assert gc['roll']['roll_deg'] < 0.3 < 1.5 < pid['roll']['roll_deg'] < 3.5
    assert gc['pitch']['pitch_deg'] < 0.8 < 1.5 < pid['pitch']['pitch_deg'] < 3.5
    assert gc['heave']['depth_m'] < pid['heave']['depth_m'] < 0.05


@pytest.mark.parametrize('name', TESTS)
def test_paths_begin_at_the_vehicle(name):
    path = FixedPath(name, [10.0, -4.0, 5.0])
    np.testing.assert_allclose(path(0.0).eta[:3], [10.0, -4.0, 5.0])
    np.testing.assert_allclose(path(path.duration + 5.0).eta, path.final, atol=1e-9)
