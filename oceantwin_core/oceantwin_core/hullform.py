"""Main dimensions, hydrostatics and ice angles of a ship from the drawing of its hull.

The drawing is a closed surface of triangles, for example an STL file. Every naval design program and every CAD program can write one.
Axes of the file: x forward, y to one side, z up. The draft is measured from the lowest point.

All values are integrals over the wetted surface S with the outward normal n. The plane of the water adds nothing to them, because the
distance from it is zero there (divergence theorem with F = (0, 0, z - T)):

    volume           integral of (z - T) nz dS
    waterplane area  - integral of nz dS, and the same with x, x^2 and y^2 for its center and its moments of inertia

    oceantwin hull my_ship.stl --draft 6.5

prints the entries for a vehicle file.
"""
from math import atan2, degrees

import numpy as np

# Seven points on a triangle, exact up to the fifth degree (Radon 1948)
_A, _B = (6.0 - 15.0 ** 0.5) / 21.0, (6.0 + 15.0 ** 0.5) / 21.0
_POINTS = np.array([[1 / 3, 1 / 3, 1 / 3], [_A, _A, 1 - 2 * _A], [_A, 1 - 2 * _A, _A], [1 - 2 * _A, _A, _A],
                    [_B, _B, 1 - 2 * _B], [_B, 1 - 2 * _B, _B], [1 - 2 * _B, _B, _B]])
_WEIGHTS = np.array([0.225] + 3 * [(155.0 - 15.0 ** 0.5) / 1200.0] + 3 * [(155.0 + 15.0 ** 0.5) / 1200.0])

BELOW = 0.03  # ice presses on the hull a little below the water. The angles are taken this part of the draft below it


def read_stl(path):
    """Triangles (n, 3, 3) of an STL file, binary or text."""
    with open(path, 'rb') as f:
        data = f.read()
    count = int.from_bytes(data[80:84], 'little') if len(data) >= 84 else -1
    if len(data) == 84 + 50 * count:
        rows = np.frombuffer(data, np.uint8, offset=84).reshape(count, 50)
        return np.frombuffer(rows[:, 12:48].tobytes(), '<f4').reshape(count, 3, 3).astype(float)
    try:
        lines = [line.split() for line in data.decode('ascii').splitlines()]
        return np.array([[float(v) for v in x[1:4]] for x in lines if x and x[0] == 'vertex']).reshape(-1, 3, 3)
    except (UnicodeDecodeError, ValueError):
        raise ValueError(f'{path} is not an STL file') from None


def write_stl(path, triangles):
    t = np.asarray(triangles, '<f4')
    n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1), 1e-12)[:, None]
    rows = np.zeros((len(t), 50), np.uint8)
    rows[:, :48] = np.frombuffer(np.concatenate([n[:, None].astype('<f4'), t], 1).tobytes(), np.uint8).reshape(len(t), 48)
    with open(path, 'wb') as f:
        f.write(b'oceantwin'.ljust(80) + len(t).to_bytes(4, 'little') + rows.tobytes())


def _below(t, level):
    """The parts of the triangles below a level, as triangles again."""
    under = t[:, :, 2] <= level
    count = under.sum(1)
    out = [t[count == 3]]
    for k in (1, 2):
        s, u = t[count == k], under[count == k]
        first = np.argmax(u if k == 1 else ~u, 1)  # the corner that is alone on its side
        i = np.arange(len(s))
        a, b, c = s[i, first], s[i, (first + 1) % 3], s[i, (first + 2) % 3]
        ab = a + (b - a) * ((level - a[:, 2]) / (b[:, 2] - a[:, 2]))[:, None]
        ac = a + (c - a) * ((level - a[:, 2]) / (c[:, 2] - a[:, 2]))[:, None]
        out += [np.stack([a, ab, ac], 1)] if k == 1 else [np.stack([ab, b, c], 1), np.stack([ab, c, ac], 1)]
    return np.concatenate(out)


def _cut(t, axis, level):
    """Where a plane cuts the triangles: both ends of every piece, and the unit normal of its triangle."""
    d = t[:, :, axis] - level
    d = np.where(d == 0.0, 1e-12, d)
    s, d = t[(d.min(1) < 0.0) & (d.max(1) > 0.0)], d[(d.min(1) < 0.0) & (d.max(1) > 0.0)]
    alone = np.argmax(np.sign(d) == -np.sign(np.sign(d).sum(1))[:, None], 1)
    i = np.arange(len(s))
    a, da = s[i, alone], d[i, alone]
    ends = [a + (s[i, (alone + k) % 3] - a) * (da / (da - d[i, (alone + k) % 3]))[:, None] for k in (1, 2)]
    n = np.cross(s[:, 1] - s[:, 0], s[:, 2] - s[:, 0])
    return np.stack(ends, 1), n / np.maximum(np.linalg.norm(n, axis=1), 1e-30)[:, None]


class Hullform:
    """A hull at a draft. triangles: (n, 3, 3) in m with x forward and z up."""

    def __init__(self, triangles, draft):
        t = np.asarray(triangles, float).copy()
        t[:, :, 2] -= t[:, :, 2].min()
        self.triangles, self.draft = t, T = t, float(draft)
        if not 0.0 < T < t[:, :, 2].max():
            raise ValueError(f'the draft must be between 0 and the height of the hull, {t[:, :, 2].max():.2f} m')
        wet = _below(t, T)
        normal = 0.5 * np.cross(wet[:, 1] - wet[:, 0], wet[:, 2] - wet[:, 0])  # its length is the area
        p = np.einsum('qk,nkd->nqd', _POINTS, wet)
        x, y, z = np.moveaxis(p, 2, 0)
        w = normal[:, 2:] * _WEIGHTS
        self.volume = float((w * (z - T)).sum())
        if self.volume < 0.0:  # all triangles are turned inside out
            self.__init__(t[:, ::-1], draft)
            return
        self.wetted_surface = float(np.linalg.norm(normal, axis=1).sum())
        self.waterplane = -float(w.sum())
        self.buoyancy = np.array([(w * x * (z - T)).sum(), 0.0, 0.5 * (w * (z * z - T * T)).sum()]) / self.volume
        self.flotation = -float((w * x).sum()) / self.waterplane
        self.bm = -float((w * y * y).sum()) / self.volume
        self.bm_long = (-float((w * x * x).sum()) - self.waterplane * self.flotation ** 2) / self.volume
        self.edge, _ = _cut(t, 2, T)
        self.contact, self.contact_normal = _cut(t, 2, (1.0 - BELOW) * T)
        self.aft, self.fore = float(self.edge[:, :, 0].min()), float(self.edge[:, :, 0].max())
        self.length, self.beam = self.fore - self.aft, float(np.ptp(self.edge[:, :, 1]))
        self.middle = 0.5 * (self.fore + self.aft)
        self.stations = np.linspace(self.aft, self.fore, 102)[1:-1]
        self.sections = np.array([self.section(wet, s) for s in self.stations])

    @staticmethod
    def section(wet, x):
        """Area of a cross section below the water."""
        ends, n = _cut(wet, 0, x)
        across = np.hypot(n[:, 1], n[:, 2])
        length = np.linalg.norm(ends[:, 1] - ends[:, 0], axis=1)
        return float((ends[:, :, 1].mean(1) * n[:, 1] / np.maximum(across, 1e-12) * length).sum())

    @property
    def block(self):
        return self.volume / (self.length * self.beam * self.draft)

    @property
    def waterplane_coefficient(self):
        return self.waterplane / (self.length * self.beam)

    @property
    def midship(self):
        return float(self.sections.max()) / (self.beam * self.draft)

    def outline(self, points=41):
        """Half of the waterline from the stern to the bow: x from the middle, half of the beam, and the angle of the hull there.

        The angle is the one between the hull and the water in degrees. 90 is a vertical side."""
        x = self.aft + self.length * 0.5 * (1.0 - np.cos(np.linspace(0.0, np.pi, points)))
        a = self.edge.reshape(-1, 3)
        a = a[a[:, 1] >= 0.0]
        a = a[np.argsort(a[:, 0])]
        m, n = self.contact.mean(1), self.contact_normal
        m, n = m[m[:, 1] > 0.0], n[m[:, 1] > 0.0]
        order = np.argsort(m[:, 0])
        slope = np.degrees(np.arctan2(np.hypot(n[:, 0], n[:, 1]), np.abs(n[:, 2])))[order]
        return np.column_stack([x - self.middle, np.interp(x, a[:, 0], a[:, 1]), np.interp(x, m[order, 0], slope)])

    def arms(self, angles):
        """KN - KM sin(heel) in m for angles of heel in degrees, see stability.py. The surface must be closed by the deck.

        The hull heels at a fixed trim, and it rises or sinks until it has its volume again."""
        t, out = self.triangles, []
        km = self.buoyancy[2] + self.bm
        for a in np.radians(np.asarray(angles, float)):
            c, s = np.cos(a), np.sin(a)
            y, z = t[:, :, 1] * c + t[:, :, 2] * s, t[:, :, 2] * c - t[:, :, 1] * s
            turned = np.stack([t[:, :, 0], y, z], 2)
            low, high = float(z.min()) + 1e-6, float(z.max()) - 1e-6
            level = float(np.clip(self.draft * c, low, high))
            for _ in range(40):
                volume, area, moment = self._cut_volume(turned, level)
                if abs(volume - self.volume) < 1e-7 * self.volume:
                    break
                low, high = (level, high) if volume < self.volume else (low, level)
                guess = level + (self.volume - volume) / max(area, 1e-9)
                level = guess if low < guess < high else 0.5 * (low + high)
            out.append(moment / volume - km * s)
        return np.array(out)

    @staticmethod
    def _cut_volume(t, level):
        """Volume below a level, area of the water there and the moment of the volume in y."""
        wet = _below(t, level)
        p = np.einsum('qk,nkd->nqd', _POINTS, wet)
        nz = 0.5 * np.cross(wet[:, 1] - wet[:, 0], wet[:, 2] - wet[:, 0])[:, 2:] * _WEIGHTS
        lift = nz * (p[:, :, 2] - level)
        return float(lift.sum()), -float(nz.sum()), float((lift * p[:, :, 1]).sum())

    def ice_angles(self):
        """Stem angle at the center line and entrance angle of the waterline at a quarter of the beam, in degrees."""
        m, n = self.contact.mean(1), self.contact_normal
        bow = m[:, 0] > self.fore - 0.4 * self.length
        stem = n[bow][np.argsort(-m[bow][:, 0])[:6]]
        quarter = n[bow][np.argsort(np.abs(np.abs(m[bow][:, 1]) - 0.25 * self.beam))[:6]]
        return degrees(np.mean([atan2(abs(a[0]), abs(a[2])) for a in stem])), degrees(np.mean([atan2(abs(a[0]), abs(a[1])) for a in quarter]))

    def lengths(self):
        """Length of the bow, from the stem to the full beam, and of the parallel sides, both at the waterline."""
        o = self.outline(401)
        full = o[o[:, 1] > 0.995 * o[:, 1].max(), 0]
        return self.fore - self.middle - float(full.max()), float(np.ptp(full))


def entries(hull, closed=True):
    """The entries of a vehicle file that the drawing gives. closed: the surface has a deck, so the righting arm can be computed too."""
    bow, parallel = hull.lengths()
    stem, entrance = hull.ice_angles()
    o, box = hull.outline(25), hull.length * hull.beam
    ahead = hull.outline(401)
    ahead = ahead[ahead[:, 0] > hull.fore - hull.middle - bow]
    out = {
        'size': [round(hull.length, 2), round(hull.beam, 2), round(float(hull.triangles[:, :, 2].max()), 2)], 'draft': hull.draft,
        'displacement_m3': round(hull.volume, 2), 'block_coefficient': round(hull.block, 4), 'waterplane_coefficient': round(hull.waterplane_coefficient, 4),
        'entrance_length': round(bow, 1), 'center_of_flotation': round(hull.flotation - hull.middle, 2),
        'center_of_buoyancy_height': round(float(hull.buoyancy[2]), 3),
        'transverse_inertia_factor': round(12.0 * hull.bm * hull.volume / (hull.beam ** 2 * box), 4),
        'longitudinal_inertia_factor': round(12.0 * hull.bm_long * hull.volume / (hull.length ** 2 * box), 4)}
    if closed:
        out['righting_form'] = [round(float(a), 4) + 0.0 for a in hull.arms(np.arange(0.0, 181.0, 5.0))]
    out['resistance'] = {
        'midship_coefficient': round(hull.midship, 4), 'center_of_buoyancy': round(100.0 * float(hull.buoyancy[0] - hull.middle) / hull.length, 2),
        'transom_area': round(hull.section(_below(hull.triangles, hull.draft), hull.aft + 0.002 * hull.length), 1), 'wetted_surface': round(hull.wetted_surface, 1)}
    out['ice'] = {'stem_angle': round(stem, 1), 'entrance_angle': round(entrance, 1), 'bow_length': round(bow, 1), 'parallel_length': round(parallel, 1),
                  'bow_waterplane': round(float(((ahead[1:, 1] + ahead[:-1, 1]) * np.diff(ahead[:, 0])).sum()), 1), 'outline': np.round(o, 2).tolist()}
    return out


def is_closed(triangles):
    """True when the surface has no holes: the normals of a closed surface add up to zero, and so do their moments."""
    n = 0.5 * np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
    size = np.linalg.norm(n, axis=1).sum()
    return bool(np.all(np.abs(n.sum(0)) < 1e-4 * size))
