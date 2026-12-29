"""Wind behind buildings and large ships.

Close to a building the air turns back, farther away it is slower than the free wind.

Calm zone    Its length is Lr = 1.8 W / ((L/H)^0.3 (1 + 0.24 W/H)) for a building with the width W across the wind, the
             length L along the wind and the height H (Fackrell 1984, for L/H from 0.3 to 3). It has the shape of an
             ellipsoid. With the length d of the zone at a point and the distance x from the lee wall, the wind is
             -(1 - x/d)^2 of the wind at the roof inside, and 1 - (d/x)^1.5 of the free wind behind it (Roeckle 1990, as
             given by Bagal, Pardyjak and Brown 2004 and by Bernard, Lindberg and Oswald 2023).
Far wake     The deficit of Taylor and Salmon (1993), with the numbers of Pardyjak, Brown and Bagal (2004). Their formula is
             for a narrow building. Here a wide building is a row of narrow ones, so the deficit falls with 1/x behind a
             long wall and with x^-1.5 far behind a house. Their deficit goes to zero at the ground, but in the wind tunnel
             the wind near the ground is reduced as much as higher up. So below the height of the largest deficit the
             reduction keeps its value.
Any angle    A building across the wind at an angle has the width l w / Lb and the length l w / Wb, where Lb and Wb are
             the sizes of the box around it in the direction of the wind (Nelson et al. 2008).

The formulas come from models that make the air flow around the building consistent afterwards. This step is missing here,
so the wind that turns back is limited to 0.27 of the wind at the roof, the strongest value in the wind tunnel (Snyder and
Lawson 1994). It was measured at 0.1 H. Closer to the water it falls like the free wind. Where the wakes of several
buildings overlap, the calmer one counts. The gusts keep their size.

Not included: the stronger wind at the corners of a building, the air in front of it, hills, and thin parts such as the legs of
cranes and bridge decks.
"""
from math import cos, floor, pi, sin, sqrt

import numpy as np

DRAG, SPREAD, BACK = 0.4, 0.5, 0.27
THIN = 2.0  # m, parts of this size and below let the wind pass


def _below(x):
    """Part of a normal distribution below x, error under 1e-6 (Abramowitz and Stegun 7.1.26)."""
    y = np.abs(x) / sqrt(2.0)
    t = 1.0 / (1.0 + 0.3275911 * y)
    p = t * (0.254829592 + t * (-0.284496736 + t * (1.421413741 + t * (-1.453152027 + t * 1.061405429))))
    half = 0.5 * p * np.exp(-y * y)
    return np.where(x < 0.0, half, 1.0 - half)


class Blocks:
    """Boxes that stand in the wind. Rows: north, east, yaw, length, width, height."""

    REACH = 60.0  # heights behind a building, the wind is within 2 % of the free wind there

    def __init__(self, rows, wind):
        r = np.asarray(rows, float).reshape(-1, 6)
        self.wind = wind
        self.north, self.east = r[:, 0], r[:, 1]
        a = np.arctan2(wind.toward[1], wind.toward[0]) - r[:, 2]
        self.half, self.H = 0.5 * r[:, 3:5], np.maximum(r[:, 5], 0.1)
        c, s = np.cos(a), np.sin(a)
        c, s = np.where(np.abs(c) < 1e-6, 1e-6, c), np.where(np.abs(s) < 1e-6, 1e-6, s)
        self.c, self.s = c, s
        l, w = r[:, 3], r[:, 4]
        self.Wb, self.Lb = l * np.abs(s) + w * np.abs(c), l * np.abs(c) + w * np.abs(s)
        self.W, L = l * w / self.Lb, l * w / self.Wb
        self.Lr = 1.8 * self.W / (np.clip(L / self.H, 0.3, 3.0) ** 0.3 * (1.0 + 0.24 * self.W / self.H))
        self.x0 = r[:, 0] * wind.toward[0] + r[:, 1] * wind.toward[1]   # in the axes of the wind
        self.y0 = r[:, 1] * wind.toward[0] - r[:, 0] * wind.toward[1]
        height = np.log((self.H + wind.roughness) / wind.roughness) / (2.0 * 0.4 ** 2)
        self.ca = np.sqrt(height)
        self.ag, self.push = 0.8 * self.ca ** 1.5, 0.6 * height * DRAG
        self.low = (1.5 * self.ag) ** (-2.0 / 3.0)  # where the deficit is largest
        self.roof = wind.factor(self.H)
        self.data = np.stack([self.x0, self.y0, self.c, self.s, self.half[:, 0], self.half[:, 1], self.H, self.Wb, self.W, self.Lr,
                              self.push, self.ca, self.ag, self.low, self.roof])
        self.end = self.x0 + 0.5 * self.Lb + np.maximum(self.REACH * self.H, 12.0 * self.Lr)

    def part(self, north, east, z):
        """Wind at points at the height z, as part of the free wind at this height. Negative where the air turns back."""
        d = self.wind.toward
        x, y = north * d[0] + east * d[1], east * d[0] - north * d[1]
        data = self.data
        if np.ndim(x) == 0:  # only the buildings whose wake can reach the point
            side = 0.5 * self.Wb + 2.0 * np.sqrt(self.H * np.abs(x - self.x0))
            near = (x > self.x0 - 0.5 * self.Lb) & (x < self.end) & (np.abs(y - self.y0) < side)
            if not near.any():
                return 1.0
            return float(self._part(x, y, z, data[:, near]))
        x, y = np.broadcast_arrays(np.asarray(x, float), np.asarray(y, float))
        if x.size < 1000:
            return self._part(x, y, z, data)
        out = np.ones(x.shape)
        for i in range(self.H.size):  # a map: for each building only the points that its wake can reach
            near = (x > self.x0[i] - 0.5 * self.Lb[i]) & (x < self.end[i]) & (np.abs(y - self.y0[i]) < 0.5 * self.Wb[i] + 2.0 * np.sqrt(self.H[i] * np.abs(x - self.x0[i])))
            if near.any():
                out[near] = np.minimum(out[near], self._part(x[near], y[near], z, data[:, i:i + 1]))
        return out

    def _part(self, x, y, z, data):
        x0, y0, c, s, half, half_w, H, Wb, W, Lr, push, ca, ag, low, top = data
        x, y = np.asarray(x)[..., None] - x0, np.asarray(y)[..., None] - y0
        # Distance from the lee wall along the wind. Beside the building it counts from the corner.
        inside = np.clip(y, -0.49999 * Wb, 0.49999 * Wb)
        px, py = -inside * s, inside * c  # the point on the line across the wind through the middle, in the axes of the box
        way = np.minimum((np.copysign(half, c) - px) / c, (np.copysign(half_w, s) - py) / s)
        x = x - way
        behind = x > 1e-3
        x = np.where(behind, x, 1.0)
        roof = top / self.wind.factor(np.maximum(0.1 * H, z))
        # Far wake
        q = np.sqrt(x / H)
        zeta = np.maximum(z / H / q, low)
        deep = np.minimum(push / (x / H) * ca * zeta * np.exp(-ag * zeta ** 1.5), 1.0)
        wide = SPREAD * q * H
        across = _below((y + 0.5 * W) / wide) - _below((y - 0.5 * W) / wide)
        far = np.maximum(1.0 - deep * across * top / self.wind.factor(np.maximum(zeta * q * H, z)), 0.0)
        # Calm zone and the wake right behind it
        shape = np.maximum(1.0 - (z / H) ** 2, 0.0) * np.maximum(1.0 - (2.0 * y / Wb) ** 2, 0.0)
        zone = np.maximum(Lr * np.sqrt(shape), 1e-9)
        near = np.where(x < zone, -np.minimum((1.0 - x / zone) ** 2, BACK) * roof, 1.0 - (zone / x) ** 1.5)
        return np.where(behind, np.minimum(near, far), 1.0).min(-1)


def buildings(world):
    """The parts of a world that are large enough to stop the wind, as rows for Blocks.

    Parts that touch, such as the containers of a stack, are one building with their mean height. The height counts from the
    ground, on a quay from the water.
    """
    rows = []
    for s in world.structures:
        parts = []
        for p in s['parts']:
            if p.get('visual') or abs(p.get('pitch', 0.0)) > 0.02:
                continue
            if p['shape'] == 'box':
                l, w, h = p['size']
                n, e, down = p['center']
                parts.append([n, e, p['yaw'], l, w, -down - 0.5 * h, -down + 0.5 * h, l * w])
            else:
                a, b, r = np.asarray(p['a']), np.asarray(p['b']), p['radius']
                if np.hypot(*(b - a)[:2]) < 0.05 * abs(b[2] - a[2]):
                    parts.append([a[0], a[1], np.nan, 2 * r, 2 * r, -max(a[2], b[2]), -min(a[2], b[2]), pi * r * r])
        if not parts:
            continue
        q = np.array(parts)
        # Thin parts let the wind pass, and wide flat ones are ground.
        q = q[(np.min(q[:, 3:5], 1) > THIN) & (q[:, 6] > np.maximum(1.5, 0.15 * np.min(q[:, 3:5], 1)))]
        if not len(q):
            continue
        boxes = q[~np.isnan(q[:, 2])]
        yaw = float(boxes[np.argmax(boxes[:, 7]), 2]) if len(boxes) else 0.0
        q[np.isnan(q[:, 2]), 2] = yaw
        rows += _joined(q, yaw, world)
    return rows


def _ground(world, n, e):
    """Height of the ground below a building, and the part of it that is a steep wall above the water (a quay)."""
    for site, length, width, height in world.flat_areas:
        d = np.array([n, e]) - np.asarray(site.o[:2], float)
        if -1.0 < d @ site.d[:2] < length + 1.0 and -1.0 < d @ site.s[:2] < width + 1.0:
            return height, height
    return max(float(world.height(n, e)), 0.0), 0.0


def _joined(q, yaw, world):
    c, s = cos(yaw), sin(yaw)
    x, y = q[:, 0] * c + q[:, 1] * s, q[:, 1] * c - q[:, 0] * s
    turn = q[:, 2] - yaw
    hx = 0.5 * (q[:, 3] * np.abs(np.cos(turn)) + q[:, 4] * np.abs(np.sin(turn)))
    hy = 0.5 * (q[:, 3] * np.abs(np.sin(turn)) + q[:, 4] * np.abs(np.cos(turn)))
    near = (np.abs(x[:, None] - x) < hx[:, None] + hx + 0.5) & (np.abs(y[:, None] - y) < hy[:, None] + hy + 0.5)
    near &= (q[:, 5][:, None] < q[:, 6] + 0.5) & (q[:, 5] < q[:, 6][:, None] + 0.5)
    label = np.arange(len(q))
    while True:
        new = np.where(near, label[None], len(q)).min(1)
        if (new == label).all():
            break
        label = new

    def block(i):
        x0, x1, y0, y1 = (x[i] - hx[i]).min(), (x[i] + hx[i]).max(), (y[i] - hy[i]).min(), (y[i] + hy[i]).max()
        bottom = q[i, 5].min()
        floor = q[i, 7][q[i, 5] < bottom + 0.5].sum()
        height = bottom + min(np.sum(q[i, 7] * (q[i, 6] - q[i, 5])) / floor, q[i, 6].max() - bottom)
        mx, my = 0.5 * (x0 + x1), 0.5 * (y0 + y1)
        north, east = mx * c - my * s, mx * s + my * c
        solid = floor / ((x1 - x0) * (y1 - y0))
        ground, wall = _ground(world, north, east)
        return [north, east, yaw, x1 - x0, y1 - y0, height - ground + wall], solid, bottom - ground < 0.35 * (height - ground)

    out = []
    for k in np.unique(label):
        i = np.flatnonzero(label == k)
        row, solid, stands = block(i)
        if solid > 0.45:
            out += [row] if stands else []
        else:  # a frame, so every part counts on its own
            for j in i:
                row, _, stands = block(np.array([j]))
                out += [row] if stands else []
    return out


class Shelter:
    """Calm places behind the buildings of a world and behind other ships.

    A vehicle asks for its wind several times in every step. The values behind buildings are kept at the corners of
    squares of one meter. The ships are looked at again every 0.2 s.
    """

    def __init__(self, wind, rows=()):
        self.wind, self.still, self.moving = wind, Blocks(rows, wind) if len(rows) else None, None
        self.cells, self.recent, self.looked = {}, {}, None

    def ships(self, t, rows):
        """Set the ships that stand in the wind. rows is a function that returns them as rows for Blocks."""
        if self.looked is None or not 0.0 <= t - self.looked < 0.199:
            r = rows()
            self.looked, self.moving = (t, Blocks(r, self.wind)) if len(r) else (None, None)
            self.recent.clear()

    def __bool__(self):
        return self.still is not None or self.moving is not None

    def part(self, north, east, z):
        """Wind at a place as part of the free wind. For arrays of places without the cells."""
        if np.ndim(north):
            out = 1.0
            for b in (self.still, self.moving):
                if b is not None:
                    out = np.minimum(out, b.part(north, east, z))
            return out
        out = 1.0
        if self.still is not None:
            i, j = floor(north), floor(east)
            f = self.cells.get((i, j, z))
            if f is None:
                if len(self.cells) > 200000:
                    self.cells.clear()
                f = self.still.part(np.array([i, i + 1.0, i, i + 1.0]), np.array([j, j, j + 1.0, j + 1.0]), z).tolist()
                self.cells[i, j, z] = f
            a, b = north - i, east - j
            out = (f[0] * (1.0 - a) + f[1] * a) * (1.0 - b) + (f[2] * (1.0 - a) + f[3] * a) * b
        if self.moving is not None:
            key = round(2.0 * north), round(2.0 * east), z
            f = self.recent.get(key)
            if f is None:
                f = self.recent[key] = float(self.moving.part(north, east, z))
            out = min(out, f)
        return out


__all__ = ['Shelter', 'Blocks', 'buildings']
