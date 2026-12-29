"""Waves that come back from walls."""
import numpy as np
import pytest
from scipy.special import hankel1

from oceantwin_core.coastal import edge
from oceantwin_core.ocean import Ocean
from oceantwin_core.reflection import BEACH, QUAY, STONES, Reflections, Wall, coefficient, opening
from oceantwin_core.vehicles import load_vehicle
from oceantwin_core.wake import Hull, Neighbors
from oceantwin_core.world import World


def sea(direction_from=180.0, period=4.0, components=1, **more):
    """One regular wave of 0.5 m amplitude, or a whole sea."""
    more.setdefault('spreading', 0)
    ocean = Ocean.from_config({'seabed_depth': 40, 'waves': {'hs': 1.0, 'tp': period, 'direction_from': direction_from, 'components': components, **more}}, 1)
    if components == 1:
        ocean.waves.a[:] = 0.5
    return ocean


def total(ocean, mirror, north, east, t):
    rows = mirror.of_the_sea(north, east, t)
    return ocean.waves.elevation(north, east, t) + sum(r[:, 0] @ np.cos(r[:, 4]) for r in rows)


def test_opening_is_the_edge_of_the_breakwater():
    s = np.linspace(-6, 6, 400)
    np.testing.assert_allclose(opening(s), edge(s), atol=3e-3)


def test_coefficients_of_the_manual():
    """Example II-7-4 of the Coastal Engineering Manual: 1.70 m, 6 s, a breakwater with a slope of 29.7 degrees."""
    c = coefficient(STONES, np.tan(np.radians(29.7)), 1.70, 56.2)
    assert c == pytest.approx(0.37, abs=0.005) and c * 1.70 == pytest.approx(0.63, abs=0.01)
    assert coefficient(BEACH, 0.05, 1.0, 40.0) < 0.02  # a flat beach swallows the waves
    assert coefficient(QUAY, None, 1.0, 40.0) == 0.9


@pytest.mark.parametrize('share', [1.0, 0.9])
def test_standing_wave_in_front_of_a_wall(share):
    ocean = sea()                                      # runs to the north
    wall = Wall([0, -4000], [0, 4000], -1.0, share)    # the water is in the south
    if wall.n[0] > 0:
        wall = Wall([0, -4000], [0, 4000], 1.0, share)
    mirror, k = Reflections([wall], ocean.waves), ocean.waves.k[0]
    t = np.linspace(0, 2 * np.pi / ocean.waves.omega[0], 200)
    for at, height in ((0.0, 1 + share), (np.pi / k, 1 + share), (0.5 * np.pi / k, 1 - share)):
        z = [total(ocean, mirror, -at - 1e-6, 3.0, x) for x in t]
        assert np.max(z) == pytest.approx(0.5 * height, abs=0.02)
    assert not mirror.of_the_sea(5.0, 0.0, 0.0)  # nothing behind the wall


def test_no_flow_through_a_perfect_wall():
    """A wall with an oblique sea of many waves: the flow of both together runs along the wall."""
    ocean = sea(200.0, 5.0, 40, spreading=4)
    a, b = np.array([0.0, -9000.0]), np.array([4000.0, 9000.0])
    wall = Wall(a, b, 1.0, 1.0)
    if wall.n[0] > 0:
        wall = Wall(a, b, -1.0, 1.0)
    near = Neighbors(load_vehicle('otter'))
    near.mirror = Reflections([wall], ocean.waves)
    at = 0.5 * (a + b) + 1e-4 * wall.n
    alone = ocean.waves.flow(np.array([*at, 1.0]), 7.0)[0]
    both = alone + near.waves(*at, 7.0, 40.0, np.zeros(2)).flow(np.array([*at, 1.0]), 7.0)[0]
    away = np.array([*wall.n, 0.0])
    toward = (ocean.waves.cn * wall.n[0] + ocean.waves.ce * wall.n[1]) < 0
    assert toward.all()
    assert abs(both @ away) < 0.03 * np.linalg.norm(alone)
    assert ocean.waves.elevation(*at, 7.0) == pytest.approx(near.elevation(*at, 7.0), abs=0.02)


def test_wall_of_finite_length(compare):
    """The reflected beam against the integral of Rayleigh and Sommerfeld over the wall."""
    ocean = sea(180.0 + 25.0)
    k = ocean.waves.k[0]
    wave = 2 * np.pi / k
    half = 4.0 * wave
    wall = Wall([0, -half], [0, half], 1.0, 1.0)
    if wall.n[0] > 0:
        wall = Wall([0, -half], [0, half], -1.0, 1.0)
    y = np.linspace(-half, half, 4001)
    cn, ce = ocean.waves.cn[0], ocean.waves.ce[0]
    source = 1j * k * cn * np.exp(1j * k * ce * y)  # slope of the incoming wave at the wall
    worst = []
    for x in (2.0 * wave, 5.0 * wave):
        for east in np.linspace(-9, 9, 19) * wave:
            r = np.hypot(x, east - y)
            exact = abs(np.trapezoid(2.0 * source * 0.25j * hankel1(0, k * r), y))
            row = Reflections([wall], ocean.waves).of_the_sea(-x, east, 0.0)
            worst.append((row[0][0, 0] / 0.5 if row else 0.0) - exact)
    compare('Wave from a short wall, rms', 'integral of Rayleigh and Sommerfeld', np.sqrt(np.mean(np.square(worst))), 0.09, 'of the wave height')


def moving(name, north, east, course, speed, depth=60.0):
    h = Hull(load_vehicle(name))
    way = np.array([np.cos(course), np.sin(course)])
    for t in np.arange(0.0, 200.0, 0.5):
        h.update(np.array([north + way[0] * speed * (t - 199.5), east + way[1] * speed * (t - 199.5), 0.0]), speed * way, np.zeros(2), course, depth, t)
    return h


def test_ship_waves_come_back_like_from_a_second_ship():
    """In front of an endless wall the waves are those of the ship and of its mirror image."""
    wall = Wall([-5000, 40], [5000, 40], 1.0, 1.0)
    if wall.n[1] > 0:
        wall = Wall([-5000, 40], [5000, 40], -1.0, 1.0)
    mirror = Reflections([wall], None)
    ship, image = moving('supply_vessel', 0, 0, 0.1, 8.0), moving('supply_vessel', 0, 80, -0.1, 8.0)
    big = 0.0
    for north in np.linspace(-500, -100, 30):
        for east in (-20.0, 5.0, 38.0):
            rows = np.array(mirror.of_a_hull(ship, north, east, 199.5)).reshape(-1, 5)
            two = [w for h in (ship, image) for w in h.waves(north, east, 199.5)]
            expected = sum(w[0] * np.cos(w[4]) for w in two)
            assert rows[:, 0] @ np.cos(rows[:, 4]) == pytest.approx(expected, abs=0.01)
            big = max(big, abs(expected))
    assert big > 0.1


def test_walls_of_a_world():
    world = World.from_config({'structures': [{'type': 'quay', 'from': [-200, 60], 'to': [200, 60], 'width': 40, 'land': 'right'}]}, 12.0)
    ocean = Ocean.from_config({'seabed_depth': 12, 'waves': {'hs': 0.5, 'tp': 3.5, 'direction_from': 270}}, 3)
    ocean.enter(world)
    assert len(ocean.reflections.walls) == 4 and len(ocean.reflections.sea) >= 1
    side = world.flat_areas[0]
    water = -1.0 if side[0].s[1] > 0 else 1.0
    front = 60.0 + water * 15.0
    behind = 60.0 - water * 70.0
    assert ocean.waves.local(0.0, front) > 0.9
    assert ocean.waves.local(0.0, behind) < (0.5 if water < 0 else 1.1)  # the sea comes from the west
    ship = {'structures': [{'type': 'breakwater', 'points': [[-150, 0], [150, 0]], 'slope': 1.5}]}
    ocean = Ocean.from_config({'seabed_depth': 12, 'waves': {'hs': 0.5, 'tp': 5.0, 'direction_from': 270}}, 3)
    ocean.enter(World.from_config(ship, 12.0))
    assert [w.kind for w in ocean.reflections.walls] == [STONES, STONES] and len(ocean.reflections.sea) == 1
    assert 0.3 < ocean.reflections.sea[0][1] < 0.6


# ---------------------------------------------------------------- again and again

def facing(a, b, water, share=1.0):
    """A wall from a to b with the water on the side of the point water."""
    w = Wall(a, b, 1.0, share)
    return w if (np.asarray(water, float) - w.a) @ w.n > 0.0 else Wall(a, b, -1.0, share)


def test_wave_in_a_corner():
    """Two endless walls at 90 degrees. The exact solution is 4 a cos(k_n n) cos(k_e e) for perfect walls."""
    ocean = sea(180.0 + 35.0, 5.0)
    w = ocean.waves
    for share in (1.0, 0.7):
        walls = [facing([0, 0], [0, -6000], [-1, -1], share), facing([0, 0], [-6000, 0], [-1, -1], share)]
        mirror = Reflections(walls, w)
        a, k, cn, ce = w.a[0], w.k[0], w.cn[0], w.ce[0]
        worst = []
        for n in np.linspace(-120.0, -0.5, 12):
            for e in np.linspace(-120.0, -0.5, 12):
                for t in (0.0, 1.3):
                    one = lambda i, j: np.cos(k * (i * cn * n + j * ce * e) - w.omega[0] * t + w.phase[0])
                    exact = a * (one(1, 1) + share * (one(-1, 1) + one(1, -1)) + share ** 2 * one(-1, -1))
                    worst.append(total(ocean, mirror, n, e, t) - exact)
        assert np.max(np.abs(worst)) < 0.03 * a, share  # of a wave of 4 a


def test_waves_in_a_channel(compare):
    """A sea runs into a channel at an angle and goes on from wall to wall, against the modes of the channel."""
    ocean = sea(180.0 + 20.0, 4.0)                 # to the north and a little to the east
    w = ocean.waves
    k, a, wide, long = w.k[0], w.a[0], 120.0, 1500.0
    walls = [facing([0, 0], [long, 0], [1, 1]), facing([0, wide], [long, wide], [1, 1])]
    # The sea itself reaches only the part of the channel that it sees through the opening.
    w.local = lambda n, e: opening(2.0 * np.sqrt(k * np.hypot(n, e) / np.pi) * np.sin(0.5 * (np.arctan2(e, n) - np.arctan2(w.ce[0], w.cn[0]))))
    mirror = Reflections(walls, w)
    ways = [way for way, _ in mirror.sea]
    assert ways[:3] == [(1,), (1, 0), (1, 0, 1)] and len(ways) >= 4
    y = (np.arange(4000) + 0.5) * wide / 4000
    inlet = np.exp(1j * k * w.ce[0] * y)
    m = np.arange(200)
    shape = np.cos(np.pi * np.outer(m, y) / wide)
    part = (shape @ inlet) / 4000 * np.where(m == 0, 1.0, 2.0)
    run = np.sqrt((k ** 2 - (np.pi * m / wide) ** 2).astype(complex))
    model, exact = [], []
    for n in np.linspace(150.0, 1100.0, 25):
        for e in np.linspace(4.0, wide - 4.0, 15):
            exact.append(a * np.exp(1j * w.phase[0]) * np.sum(part * np.exp(1j * run * n) * np.cos(np.pi * m * e / wide)))
            rows = mirror.of_the_sea(n, e, 0.0)
            sea_here = a * w.local(n, e) * np.exp(1j * (k * (w.cn[0] * n + w.ce[0] * e) + w.phase[0]))
            model.append(sea_here + sum(np.sum(r[:, 0] * np.exp(1j * r[:, 4])) for r in rows))
    model, exact = np.array(model), np.array(exact)
    print('channel', np.sqrt(np.mean(abs(model - exact) ** 2)) / a, np.mean(abs(model) ** 2) / np.mean(abs(exact) ** 2))
    assert np.mean(abs(model) ** 2) == pytest.approx(np.mean(abs(exact) ** 2), rel=0.15)
    compare('Waves in a channel, rms with the phase', 'exact modes of the channel', np.sqrt(np.mean(abs(model - exact) ** 2) / np.mean(abs(exact) ** 2)), 0.45, 'of the wave')


def test_ship_between_two_walls():
    """Endless perfect walls on both sides: the waves of the ship and of its images in both walls, up to four reflections."""
    walls = [facing([-9000, 60], [9000, 60], [0, 0]), facing([-9000, -50], [9000, -50], [0, 0])]
    mirror = Reflections(walls, None)
    assert len(mirror.ways) == 8
    ship = moving('supply_vessel', 0, 0, 0.0, 8.0)
    images = [moving('supply_vessel', 0, e, 0.0, 8.0) for e in (120, -100, -220, 220, 340, -320, -440, 440)]
    big = 0.0
    for north in np.linspace(-600, -150, 16):
        for east in (-49.0, -20.0, 5.0, 58.0):
            rows = np.array(mirror.of_a_hull(ship, north, east, 199.5)).reshape(-1, 5)
            expected = sum(w[0] * np.cos(w[4]) for h in (ship, *images) for w in h.waves(north, east, 199.5))
            assert rows[:, 0] @ np.cos(rows[:, 4]) == pytest.approx(expected, abs=0.02)
            big = max(big, abs(expected))
    assert big > 0.15
