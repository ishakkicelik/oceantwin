"""RexROV 2: the files of the package rexrov2 of UUV Simulator, commit of the branch master."""
from math import cos, radians, sin

import numpy as np
import pytest

from oceantwin_core.scenario import build_scenario
from oceantwin_core.vehicles import load_vehicle

FLIP = np.diag([1.0, -1.0, -1.0])
# rexrov2_actuators.xacro: place, pitch and yaw of each thruster in FLU, deg
THRUSTERS = [((0.4878, 0, 0.2373), 0, 90), ((-0.8217, 0, 0.589), -75, 0), ((0.8654, -0.5322, 0.5332), -67.5, 90),
             ((0.8654, 0.5322, 0.5332), 67.5, 90), ((-0.7076, 0.5129, 0.2404), 0, 25), ((-0.7076, -0.5129, 0.2404), 0, -25)]


def test_thrusters_stand_as_in_the_package():
    v = load_vehicle('rexrov2')
    for k, (place, pitch, yaw) in enumerate(THRUSTERS):
        p, y = radians(pitch), radians(yaw)
        axis = np.array([cos(y) * cos(p), sin(y) * cos(p), -sin(p)])  # the x axis of the thruster
        np.testing.assert_allclose(v.thruster_position[k], FLIP @ place, atol=1e-12)
        np.testing.assert_allclose(v.thruster_axis[k], FLIP @ axis, atol=1e-6)
    assert np.linalg.matrix_rank(v.K) == 6  # it can move in all six directions


def test_thrust_follows_the_square_of_the_speed():
    c = load_vehicle('rexrov2').curve
    assert c.max_force == 1540.0 == -c.min_force
    assert c.force_at(1700.0) == pytest.approx(1540.0 / 4.0) and c.force_at(1300.0) == pytest.approx(-1540.0 / 4.0)
    np.testing.assert_allclose(c.force_at(c.pwm_for(np.array([600.0, -90.0]))), [600.0, -90.0], atol=5.0)  # the signal has whole numbers


def test_speed_with_full_thrust_ahead():
    """At the end the thrust of the two rear thrusters is equal to the drag 74.82 u + 748.22 u^2."""
    v = load_vehicle('rexrov2')
    force = 2.0 * 0.906308 * 1540.0
    u = (-74.82 + np.sqrt(74.82 ** 2 + 4.0 * 748.22 * force)) / (2.0 * 748.22)
    assert u == pytest.approx(1.88, abs=0.01)
    nu = np.array([u, 0, 0, 0, 0, 0.0])
    assert force == pytest.approx(float(((v.dl + v.dq * np.abs(nu)) * nu)[0]), rel=1e-9)


def test_goes_to_a_point_in_a_current():
    _, a, _ = build_scenario({'dt': 0.02, 'ocean': {'seabed_depth': 40, 'current': {'speed': 0.3, 'direction_to': 90}},
                              'vehicles': [{'name': 'r', 'model': 'rexrov2', 'start': [0, 0, 8], 'mission': {'type': 'go_to', 'point': [6, 2, 10]}}]})
    for _ in range(4000):
        a['r'].step()
    s = a['r'].sim
    assert np.linalg.norm(s.position - [6, 2, 10]) < 0.4 and np.abs(np.degrees(s.euler[:2])).max() < 2.0
