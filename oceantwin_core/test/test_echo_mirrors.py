"""Sonar: mirrors made of facets and echoes over a second surface, against the exact echo of a plate, a cylinder and image sources."""
from math import radians

import numpy as np
import pytest

from oceantwin_core import echo
from oceantwin_core.instruments import DEFAULTS
from oceantwin_core.world import Solids, World


def world(parts, depth=None):
    w = World(depth)
    w.solids = Solids(parts)
    return w


def box(center, size, yaw=0.0):
    return {'shape': 'box', 'center': center, 'size': size, 'yaw': yaw, 'pitch': 0.0}


def rays(half, n):
    """An even bundle of rays along x, as one beam with n x n directions, and its solid angle for each ray."""
    a = (np.arange(n) + 0.5) / n * 2.0 * half - half
    y, z = np.meshgrid(a, a, indexing='ij')
    d = np.stack([np.ones_like(y), y, z], 2)
    d /= np.linalg.norm(d, axis=2)[..., None]
    up = np.array([0.0, 0.0, 1.0]) - d[..., 2:] * d
    up /= np.linalg.norm(up, axis=2)[..., None]
    step = np.full(n, 2.0 * half / n)
    return d, up, step, 2.0 * half / n * d[..., 0] ** 3


NOTHING = {'seabed': -np.inf, 'structure': -np.inf, 'vehicle': -np.inf}


@pytest.mark.parametrize('slope', [2.0, 5.0])
def test_a_plate_gives_the_echo_of_an_image_source(slope, compare):
    """Exact: the sonar sees its own image at twice the distance, so R / (2 h)^2 of the sound comes back."""
    h, R = 8.0, 0.4
    scene = echo.Scene(world([box([h + 0.5, 0, 0], [1.0, 60, 60])]), None, None, 0.0, NOTHING, {'structure': (R, slope)})
    d, up, step, weight = rays(0.5, 240)
    e = echo.energy(scene, np.zeros(3), d, up, step, weight, np.linspace(0, 20, 401)).sum()
    compare('Echo of a plate that faces the sonar', 'image source', e / (R / (2 * h) ** 2) - 1.0, 0.03, 'relative')


def test_a_cylinder_gives_the_echo_of_curved_mirrors(compare):
    """Geometrical acoustics for a cylinder with the radius a at the distance r of its wall: a / (4 r^2 (a + r))."""
    a, r, R = 1.5, 6.0, 0.5
    post = {'shape': 'cylinder', 'a': [r + a, 0, -40.0], 'b': [r + a, 0, 40.0], 'radius': a, 'top': a}
    scene = echo.Scene(world([post]), None, None, 0.0, NOTHING, {'structure': (R, 1.5)})
    d, up, step, weight = rays(0.24, 600)
    e = echo.energy(scene, np.zeros(3), d, up, step, weight, np.linspace(0, 20, 401)).sum()
    compare('Echo of a smooth cylinder', 'curved mirror', e / (R * a / (4 * r * r * (a + r))) - 1.0, 0.03, 'relative')


def picture(parts, surface, mirror, origin=(0.0, 0.0, 3.0), depth=None, seed=0, **more):
    s = {**DEFAULTS['imaging_sonar'], 'beams': 65, 'fov': 60.0, 'cells': 400, 'max_range': 20.0, 'vertical_beam': 40.0, 'tilt': 0.0, 'rays': 256, 'noise': -200.0, 'looks': 100000,
         'mirror': mirror, **more}
    o = np.array(origin, float)
    p = echo.ImagingSonar(s).ping(world(parts, depth), None, o, np.eye(3), 1e4 if depth is None else depth - o[2], 0.0, np.random.default_rng(seed), 1.0, surface)
    return p['ranges'], np.degrees(p['angles']), 10.0 ** (0.1 * p['echo'].T)


def test_ghosts_of_a_target_below_calm_water_have_the_range_of_image_sources(compare):
    """A small block 1.5 m below flat water, the sonar at 3 m. The ways are straight, once and twice over the image of the block."""
    block = [box([10.0, 0.0, 1.5], [0.12, 0.12, 0.12])]
    r, a, i = picture(block, (0.0, 1e-4), {'structure': (0.0, 5.0)})
    line = i[np.abs(a) < 2.0].sum(0)
    direct, image = np.hypot(9.94, 1.5), np.hypot(9.94, 4.5)
    peaks = [r[m][np.argmax(line[m])] for m in ((r < 10.2), (r > 10.25) & (r < 10.62), (r > 10.7))]
    compare('Range of the echo and of its two ghosts below calm water', 'image sources', np.array(peaks) - [direct, 0.5 * (direct + image), image], 0.08, 'm')
    away = i[np.abs(a) > 10.0]
    assert away.max() < 1e-3 * line.max()


def test_strength_of_the_ghosts_of_a_rough_ball_below_calm_water(compare):
    """With flat water the picture behind the mirror is as strong as the picture of the image itself: the same block above, without water."""
    size, mu = [0.3, 0.3, 0.3], {'structure': (0.0, 5.0)}
    r, a, i = picture([box([10.0, 0.0, 1.5], size)], (0.0, 1e-4), mu)
    r, a, j = picture([box([10.0, 0.0, -1.5], size)], None, mu)
    far = (r > 10.75) & (r < 11.4)
    assert j[:, far].sum() > 10.0 * j[:, r < 10.5].sum()
    compare('Strength of the ghost behind calm water', 'the image itself without water', i[:, far].sum() / j[:, far].sum() - 1.0, 0.15, 'relative')


def test_strength_of_the_way_that_goes_over_calm_water_once(compare):
    """A small plate: straight E1 ~ 1/a^4, over its image E3 ~ 1/b^4, and both mixed ways together 2 / (a b)^2 = 2 sqrt(E1 E3)."""
    many = [picture([box([10.0, 0.0, 1.5], [0.02, 0.3, 0.3])], (0.0, 1e-4), {'structure': (0.0, 5.0)}, rays=512, seed=k) for k in range(4)]
    r = many[0][0]
    line = np.mean([i.sum(0) for _, _, i in many], 0) / r ** 3  # without the gain of the receiver
    e1, e2, e3 = (line[m].sum() for m in ((r > 9.8) & (r < 10.3), (r > 10.32) & (r < 10.68), (r > 10.72) & (r < 11.3)))
    compare('Strength of the ghost with one way over calm water', 'image sources', e2 / (2.0 * np.sqrt(e1 * e3)) - 1.0, 0.1, 'relative')


def test_a_bundle_behind_a_bent_mirror_has_the_width_of_three_real_rays(compare):
    """The area between neighbouring rays after a cylinder, traced, against the formula. Any direction, any axis, flat mirrors too."""
    rng = np.random.default_rng(4)
    for case in range(12):
        axis = rng.normal(size=3)
        axis /= np.linalg.norm(axis)
        middle, a, r2 = np.array([6.0, 0.4, -0.3]), rng.uniform(0.3, 2.0), rng.uniform(1.0, 15.0)
        part = {'shape': 'cylinder', 'a': middle - 30 * axis, 'b': middle + 30 * axis, 'radius': a, 'top': a} if case else box([7, 0, 0], [1, 40, 40], 0.5)
        w, d0 = Solids([part]), middle / np.linalg.norm(middle)
        t1 = np.cross(d0, [0.0, 0.0, 1.0]) / np.linalg.norm(np.cross(d0, [0.0, 0.0, 1.0]))
        h = 1e-5
        d = np.array([d0, d0 + h * t1, d0 + h * np.cross(d0, t1), d0 - h * t1, d0 - h * np.cross(d0, t1)])
        d /= np.linalg.norm(d, axis=1)[:, None]
        r, n, bend = w.hit(np.zeros(3), d, 50.0)
        out = d - 2.0 * np.sum(d * n, 1)[:, None] * n
        q = r[:, None] * d
        # where the rays pass the plane across the middle one
        far = (r2 - np.sum((q - q[0]) * out[0], 1)) / np.sum(out * out[0], 1)
        q = q + far[:, None] * out
        area = np.linalg.norm(np.cross(q[1] - q[3], q[2] - q[4])) / (2 * h) ** 2
        compare('Width of a bundle of sound behind a mirror', 'traced rays', echo.widening(d[:1], n[:1], bend[:1], r[:1], r2)[0] / area - 1.0, 1e-4, 'relative')


def test_a_corner_flashes_from_everywhere():
    """Two walls at a right angle send the sound back to where it came from, at the range of their edge."""
    walls = [box([12.5, 0.0, 5.0], [1.0, 40.0, 40.0]), box([0.0, 8.5, 5.0], [40.0, 1.0, 40.0])]  # faces at x = 12 and y = 8
    r, a, i = picture(walls, None, {'structure': (0.8, 1.0)}, fov=100.0, beams=128)
    edge = np.hypot(12.0, 8.0)
    near = (np.abs(r - edge) < 0.3) & (np.abs(a[:, None] - np.degrees(np.arctan2(8, 12))) < 25.0)
    j = picture(walls, None, False, fov=100.0, beams=128)[2]
    assert i[near].sum() > 10.0 * j[near].sum() and i[near].max() > 30.0 * j[near].max()


def test_wind_spreads_the_ghost_and_keeps_its_energy(compare):
    """The rougher the water, the wider and weaker the ghost, but the sum stays as long as the slopes are small."""
    block = [box([10.0, 0.0, 1.5], [0.3, 0.3, 0.3])]
    top, wide, total = [], [], []
    for s in (1e-4, 0.03, 0.09):
        many = [picture(block, (0.0, s), {'structure': (0.0, 5.0)}, seed=k, beams=241) for k in range(8)]
        r, a = many[0][:2]
        ghost = np.mean([i for _, _, i in many], 0)[:, (r > 10.3) & (r < 12.5)].sum(1)
        top.append(ghost.max())
        wide.append(np.sqrt(np.sum(ghost * a ** 2) / ghost.sum()))
        total.append(ghost.sum())
    assert top[0] > 1.1 * top[1] > 1.1 * 1.3 * top[2] and 1.1 * wide[0] < wide[1] < 0.7 * wide[2]
    compare('Energy of a ghost below rough water, slope 0.03', 'calm water', total[1] / total[0] - 1.0, 0.15, 'relative')


def test_a_flash_shows_side_lobes_and_a_rough_wall_does_not():
    wall = [box([10.5, 0.0, 3.0], [1.0, 0.6, 30.0])]
    a = picture(wall, None, {'structure': (0.8, 1.0)}, strength={'structure': -40.0})
    b = picture(wall, None, False, strength={'structure': -40.0})
    off = np.abs(a[1]) > 15.0
    at = np.abs(a[0] - 10.0) < 0.2
    assert a[2][off][:, at].max() > 30.0 * b[2][off][:, at].max()


def test_without_mirrors_nothing_has_changed():
    """mirror: false gives the picture of the seabed after Lambert, the same with and without a surface."""
    a, b = (picture([], s, False, depth=8.0, tilt=20.0)[2] for s in (None, (0.0, 0.05)))
    np.testing.assert_allclose(a, b, rtol=1e-12)


def test_entries_of_the_mirror():
    assert echo._mirror({'mirror': False}) is None and echo._mirror({'mirror': {'structure': [0.5, 3]}}) == {'structure': (0.5, 3.0)}
    assert 1.0 < np.degrees(np.sqrt(0.5 * 0.003)) < 3.0 and radians(1) > 0
