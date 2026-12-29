"""ARTEMIS 56, the motor yacht. The hydrostatics and the resistance come from the drawing of its hull."""
from math import degrees, radians

import numpy as np
import pytest

from oceantwin_core.simulator import Simulator
from oceantwin_core.vehicles import load_vehicle


def test_weight_and_stability_of_the_design():
    v = load_vehicle('artemis')
    assert v.mass == pytest.approx(776.7e3, rel=2e-3)            # weights at departure
    assert v.gm == pytest.approx(5.748 - 4.423, abs=0.02)        # KM of the drawing less KG with the free surfaces
    assert v.righting(0.01) / 0.01 == pytest.approx(v.gm, rel=0.02)
    assert 55.0 < degrees(v.righting.vanishing) < 70.0


def test_top_speed():
    s = Simulator(load_vehicle('artemis'), dt=0.05, velocity=(6, 0, 0, 0, 0, 0))
    while s.t < 250.0:
        s.step([350.0, 350.0, 0.0])
    assert s.nu[0] == pytest.approx(8.5, abs=0.06)


@pytest.mark.parametrize('angle', (20, 35))
def test_turning_circle_is_inside_the_limits_of_the_imo(angle):
    """MSC.137(76): advance below 4.5 lengths and tactical diameter below 5 lengths, for the full rudder."""
    s, L, path = Simulator(load_vehicle('artemis'), dt=0.05, velocity=(8.4, 0, 0, 0, 0, 0)), 52.5, []
    while s.t < 160.0:
        s.step([350.0, 350.0, radians(angle)])
        path.append([*s.position[:2], s.euler[2]])
    path = np.array(path)
    turned = np.degrees(np.unwrap(path[:, 2]))
    assert path[np.argmax(turned > 90.0), 0] < 4.5 * L and path[np.argmax(turned > 180.0), 1] < 5.0 * L
    assert path[np.argmax(turned > 180.0), 1] > 1.5 * L
