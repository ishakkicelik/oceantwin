"""The righting arm at large angles, see stability.py."""
import numpy as np
import pytest

from oceantwin_core import load_vehicle
from oceantwin_core.ocean import Ocean
from oceantwin_core.simulator import Simulator
from oceantwin_core.stability import arms, monohull

LENGTH, BEAM, DRAFT, DEPTH = 100.0, 20.0, 6.0, 10.0


def box(beam, depth, middle=0.0):
    return np.array([[[middle + 0.5 * beam, 0.0], [middle + 0.5 * beam, -depth], [middle - 0.5 * beam, -depth], [middle - 0.5 * beam, 0.0]]])


def test_box_like_the_wall_sided_formula(compare):
    """Vertical sides, up to the angle where the edge of the deck comes to the water."""
    heel = np.radians(np.linspace(0.0, 21.8, 30))
    bm = BEAM ** 2 / (12.0 * DRAFT)
    want = np.sin(heel) * (0.5 * DRAFT + bm + 0.5 * bm * np.tan(heel) ** 2)
    compare('Righting arm of a box, 0 to 21.8 degrees', 'wall-sided formula', arms(box(BEAM, DEPTH), [LENGTH], DRAFT, heel) - want, 1e-9, 'm')


def test_box_on_its_side_and_upside_down():
    np.testing.assert_allclose(arms(box(BEAM, DEPTH), [LENGTH], DRAFT, np.array([0.5 * np.pi, np.pi])), [0.5 * DEPTH, 0.0], atol=1e-9)


def test_two_boxes_like_the_wall_sided_formula(compare):
    """The hulls of a catamaran, until the deck of the one or the keel of the other comes to the water."""
    b, off, draft, depth = 0.25, 0.4, 0.13, 0.33
    heel = np.radians(np.linspace(0.0, 13.0, 14))
    bm = (b ** 3 / 12.0 + b * off ** 2) / (b * draft)
    want = np.sin(heel) * (0.5 * draft + bm + 0.5 * bm * np.tan(heel) ** 2)
    got = arms(np.concatenate([box(b, depth, -off), box(b, depth, off)]), [2.0, 2.0], draft, heel)
    compare('Righting arm of two boxes, 0 to 13 degrees', 'wall-sided formula', got - want, 1e-9, 'm')


def test_ship_hull_like_a_sum_over_small_cells(compare):
    """The hull of the container ship, cut into cells. The deepest cells that carry the ship are the ones under water."""
    s, dx = monohull(175.0, 25.4, 9.5, 15.4, 0.56, 0.71, 0.97)
    n = s.shape[1] // 2
    y, z = (np.arange(-300, 300) + 0.5) / 300 * 12.8, -(np.arange(360) + 0.5) / 360 * 15.4
    inside = np.array([np.abs(y)[:, None] < np.interp(-z, -q[:n, 1], q[:n, 0]) for q in s])
    _, i, j = np.nonzero(inside)
    count = int(round(np.count_nonzero(inside & (z > -9.5))))
    for heel in np.radians([10.0, 30.0, 50.0, 80.0]):
        lever, deep = np.cos(heel) * y[i] - np.sin(heel) * z[j], np.sin(heel) * y[i] + np.cos(heel) * z[j]
        under = np.argpartition(deep, len(deep) - count)[len(deep) - count:]
        compare('Righting arm of a ship hull at 10, 30, 50 and 80 degrees', 'sum over 4 million cells', arms(s, dx, 9.5, np.array([heel]))[0]
                - lever[under].mean(), 0.02, 'm')


def test_hull_has_the_numbers_of_the_vehicle():
    for midship in (None, 0.95):
        s, dx = monohull(83.0, 18.0, 5.0, 8.0, 0.65, 0.8, midship)
        assert np.ptp(s[0, :, 0]) == pytest.approx(18.0, rel=0.02)
        wide = np.ptp(s[:, :, 0], axis=1)
        assert wide @ dx == pytest.approx(0.8 * 83.0 * 18.0, rel=1e-9)
        inside = np.where(s[:, :, 1] > -5.0 - 1e-9, s[:, :, 0], np.nan)
        n = s.shape[1] // 2 - 1
        area = np.array([2.0 * np.trapezoid(q[:n + 0, 0], -q[:n + 0, 1]) for q in s[:, :n]])
        assert np.nanmax(inside) <= 9.0 + 1e-9 and area @ dx == pytest.approx(0.65 * 83.0 * 18.0 * 5.0, rel=0.01)
    with pytest.raises(ValueError, match='larger than the draft'):
        monohull(83.0, 18.0, 5.0, 4.0, 0.65, 0.8)


@pytest.mark.parametrize('name, vanishing', [('otter', 67.0), ('survey_boat', 99.8), ('supply_vessel', 54.2), ('container_ship', 56.7)])
def test_vehicles(name, vanishing):
    """Small angles have the slope GM, both sides are equal, and the values of the documentation hold."""
    v = load_vehicle(name)
    assert v.righting_arm(1e-4) == pytest.approx(1e-4 * v.gm, rel=1e-2)
    assert v.righting_arm(-0.5) == pytest.approx(-v.righting_arm(0.5)) and v.righting_arm(0.5 + 2.0 * np.pi) == pytest.approx(v.righting_arm(0.5))
    assert np.degrees(v.righting.vanishing) == pytest.approx(vanishing, abs=0.3)
    # Beyond this angle the water turns the vehicle over, on both sides.
    assert v.righting_arm(v.righting.vanishing - 0.05) > 0.0 > v.righting_arm(v.righting.vanishing + 0.05)
    assert v.righting_arm(-v.righting.vanishing - 0.05) > 0.0
    linear = load_vehicle(name, stability='linear')
    assert linear.righting_arm(0.5) == 0.5 * v.gm and linear.beyond_linear(0.5) == 0.0


def push(share, **change):
    """Heel in deg of the survey boat under a moment that grows in 20 s to a share of the largest righting moment."""
    v = load_vehicle('survey_boat', **change)
    sim = Simulator(v, Ocean(), 0.05)
    largest = v.weight * load_vehicle('survey_boat').righting.largest
    for k in range(900):
        sim.pulls['test'] = np.array([0.0, 0.0, 0.0, share * largest * min(1.0, k / 400.0), 0.0, 0.0])
        sim.step()
    return np.degrees(sim.euler[0]), sim


def test_boat_heels_until_the_arm_is_large_enough():
    heel, sim = push(0.8)
    v = sim.vehicle
    assert v.weight * v.righting_arm(np.radians(heel)) == pytest.approx(0.8 * v.weight * v.righting.largest, rel=0.02)
    assert 15.0 < heel < 45.0 and sim.capsized is None


def test_boat_capsizes_under_a_larger_moment_and_the_linear_model_does_not():
    assert push(1.2)[1].capsized is not None
    assert push(1.2, stability='linear')[1].capsized is None
