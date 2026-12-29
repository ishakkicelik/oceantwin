"""Righting arm of a hull at every angle of heel.

A boat that heels is held by the arm GZ between its weight and its buoyancy. For small angles GZ = GM sin(heel). At larger angles the
shape of the hull decides: the side that dips into the water makes the boat stiffer, and once the edge of the deck is under water the arm
gets smaller. It is zero at the angle of vanishing stability, and beyond that it turns the boat over.

The metacentric height GM stays the one of the vehicle file, because it depends on the loading. Only the rest is calculated here. It
depends on the shape alone:

    GZ(heel) = GM sin(heel) + [ KN(heel) - KM sin(heel) ]

KN is the arm about the keel for a hull that is closed up to its deck, and KM belongs to the same hull. At every angle the hull is cut by
the waterline that keeps its displacement. The cut is exact for the polygons of its sections, and heave is free. This is the usual
calculation of statical stability. For vertical sides it gives the wall-sided formula GZ = sin(heel) (GM + BM tan^2(heel) / 2).

The hull is not a drawing of the real ship. It is a simple shape with the length, beam, draft, block and waterplane coefficient of the
vehicle file, and with vertical sides from the waterline to the deck. Entries of the file:

    depth: 8.0                    m from the keel to the deck. Up to here the hull is closed
    midship_coefficient: 0.95     optional, the hull is then fuller in the middle and finer at its ends
    stability: linear             GZ = GM heel, as in the models of MSS
    righting_form: [...]          the bracket from a drawing of the hull, every 5 deg. The command oceantwin hull prints it

Not included: forecastle and deckhouses, openings through which water runs into the hull, trim while it heels, and the change of the arm
between the crest and the trough of a wave.
"""
from functools import lru_cache
from math import pi

import numpy as np

STEP = pi / 72.0  # 2.5 deg
HEEL = STEP * np.arange(73)


def cut(y, z, level):
    """Area and first moment in y of the parts of closed polygons below horizontal lines.

    y, z: (..., points), z is down. level: (...), depth of the lines.
    """
    a, ya = z - level[..., None], y
    b, yb = np.roll(a, -1, -1), np.roll(y, -1, -1)
    span = np.where(a == b, 1.0, a - b)
    cross = ya + (yb - ya) * a / span
    ya, yb = np.where(a > 0.0, ya, cross), np.where(b > 0.0, yb, cross)
    d = np.where((a > 0.0) | (b > 0.0), yb - ya, 0.0)
    a, b = np.maximum(a, 0.0), np.maximum(b, 0.0)
    # The part along the line adds nothing, because the distance from the line is zero there
    return np.sum(0.5 * (a + b) * d, -1), np.sum(d * (a * (2.0 * ya + yb) + b * (ya + 2.0 * yb)), -1) / 6.0


def arms(sections, spacing, draft, heel=HEEL):
    """The arm KN in m for each heel.

    sections: (n, points, 2), y to starboard and z down from the keel, closed polygons. spacing: (n,) length of each piece in m.
    """
    s = np.asarray(sections, float)
    turned = cut(s[..., 0], s[..., 1], np.full(len(s), -1e6))[0] < 0.0
    s = np.where(turned[:, None, None], s[:, ::-1], s)
    volume = cut(s[..., 0], s[..., 1], np.full(len(s), -float(draft)))[0] @ spacing
    c, w = np.cos(heel)[:, None, None], np.sin(heel)[:, None, None]
    y, z = c * s[..., 0] - w * s[..., 1], w * s[..., 0] + c * s[..., 1]  # starboard goes down
    high, low = z.max((1, 2)), z.min((1, 2))
    for _ in range(36):
        level = 0.5 * (low + high)
        more = cut(y, z, np.repeat(level[:, None], len(s), 1))[0] @ spacing > volume
        low, high = np.where(more, level, low), np.where(more, high, level)
    area, moment = cut(y, z, np.repeat(0.5 * (low + high)[:, None], len(s), 1))
    return (moment @ spacing) / (area @ spacing)


def monohull(length, beam, draft, depth, block, waterplane, midship=None, stations=20, points=16):
    """Sections and spacing of a hull with these main dimensions. Both ends are equal, so one half is enough."""
    if depth <= draft:
        raise ValueError(f'the depth of {depth:g} m must be larger than the draft of {draft:g} m')
    x = (np.arange(stations) + 0.5) / stations
    wide = 1.0 - x ** (waterplane / (1.0 - waterplane))
    wide *= 0.5 * beam * waterplane / wide.mean()
    full = np.full(stations, block / waterplane)  # area of a section over width times draft
    if midship is not None:
        ends = x * x
        full = midship - (midship - full) * ends / (wide @ ends / wide.sum())
        if full.min() <= 0.05:
            raise ValueError('the midship coefficient does not fit to the block and waterplane coefficients')
    down = 1.0 - np.linspace(0.0, 1.0, points) ** 2  # from the keel to the waterline
    half = np.hstack([wide[:, None] * (1.0 - down ** (full / (1.0 - full))[:, None]), wide[:, None]])
    z = np.repeat(np.append(draft * (down - 1.0), -depth)[None], stations, 0)
    return np.dstack([np.hstack([half, -half[:, ::-1]]), np.hstack([z, z[:, ::-1]])]), np.full(stations, length / stations)


@lru_cache(maxsize=64)
def form_arm(length, beam, draft, depth, block, waterplane, midship=None, offset=None):
    """KN - KM sin(heel) in m at HEEL. offset: distance of the two equal hulls of a catamaran from its middle."""
    s, dx = monohull(length, beam, draft, depth, block, waterplane, midship)
    if offset is not None:
        s, dx = np.concatenate([s - [offset, 0.0], s + [offset, 0.0]]), np.concatenate([dx, dx])
    small = 0.002
    km = arms(s, dx, draft, np.array([small]))[0] / np.sin(small)
    return arms(s, dx, draft) - km * np.sin(HEEL)


def _finer(gz, first, times):
    """The curve at more angles, with a cubic between two values. It is odd about 0 and 180 deg. first: its slope at 0 deg."""
    f = np.concatenate([-gz[2:0:-1], gz, -gz[-2:-4:-1]])
    slope = (8.0 * (f[3:-1] - f[1:-3]) - (f[4:] - f[:-4])) / 12.0
    slope[0] = first * STEP
    f, s = f[2:-2], np.arange(times) / times
    a, b, m, n = f[:-1, None], f[1:, None], slope[:-1, None], slope[1:, None]
    out = a + s * (m + s * (3.0 * (b - a) - 2.0 * m - n + s * (2.0 * (a - b) + m + n)))
    return np.append(out.ravel(), f[-1])


class Righting:
    """GZ in m for an angle of heel in rad. gm: metacentric height in m. shape: the arguments of form_arm.

    drawn: KN - KM sin(heel) every 5 deg from 0 to 180 deg from the drawing of the hull, see hullform.py. It takes the place of shape."""

    FINE = 10

    def __init__(self, gm, drawn=None, **shape):
        if drawn is None:
            form = form_arm(**shape)
        else:
            f = np.asarray(drawn, float)
            if f.shape != (37,):
                raise ValueError(f'righting_form needs 37 numbers, one every 5 deg from 0 to 180 deg, got {f.size}')
            f, form = np.concatenate([-f[1:2], f, -f[-2:-1]]), np.zeros(HEEL.size)
            form[::2], form[1::2] = f[1:-1], (9.0 * (f[1:-2] + f[2:-1]) - f[:-3] - f[3:]) / 16.0
        self.gz = _finer(gm * np.sin(HEEL) + form, gm, self.FINE)
        self.heel = STEP / self.FINE * np.arange(self.gz.size)
        self.table = [float(x) for x in self.gz] + [0.0]
        over = np.flatnonzero(self.gz[1:] <= 0.0)  # at 180 deg at the latest
        self.vanishing = float(self.heel[over[0]]) if gm > 0.0 else 0.0
        self.largest = float(self.gz.max())

    def __call__(self, heel):
        heel = (heel + pi) % (2.0 * pi) - pi
        a = abs(heel) * self.FINE / STEP
        i = int(a)
        arm = self.table[i] + (a - i) * (self.table[i + 1] - self.table[i])
        return arm if heel >= 0.0 else -arm
