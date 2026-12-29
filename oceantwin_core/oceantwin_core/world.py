"""The fixed world: seabed, coast and structures.

A scenario file describes it in the entry world:

    world:
      coast: {line: [[-200, 150], [400, 170]], land: right, height: 30}
      islands: [{at: [100, 60], radius: 25, height: 8}]
      structures:
        - {type: bridge, from: [100, -80], to: [100, 150], clearance: 14}
        - {type: buoy, at: [40, 10], mark: port}

A measured map takes the place of coast and islands:

        terrain: {file: my_bay.tif, origin: [41.02, 29.01], size: 6000}

The structures are in structures.py. Coordinates are NED, so heights are negative.
"""
from math import cos, sin

import numpy as np

from .entries import check, dice
from .structures import STRUCTURES, check_structure, flat_area

SMOOTH = 5  # pieces of the smooth curve between two points of a mooring line, the same number as in the viewer


# ---------------------------------------------------------------- terrain

def _noise(n, e, scale, seed, octaves=4):
    """Smooth random field between about -1 and 1."""
    rng = dice(seed, 40)
    table = rng.uniform(-1.0, 1.0, (256, 256))
    out, weight = 0.0, 0.5
    for k in range(octaves):
        x, y = n / scale * 2 ** k + 17.3 * k, e / scale * 2 ** k + 5.1 * k
        i, j = np.floor(x).astype(int), np.floor(y).astype(int)
        f, g = x - i, y - j
        f, g = f * f * (3 - 2 * f), g * g * (3 - 2 * g)
        a, b = table[i % 256, j % 256], table[(i + 1) % 256, j % 256]
        c, d = table[i % 256, (j + 1) % 256], table[(i + 1) % 256, (j + 1) % 256]
        out = out + weight * ((a * (1 - f) + b * f) * (1 - g) + (c * (1 - f) + d * f) * g)
        weight *= 0.5
    return out


def _distance_to_line(n, e, line):
    p = np.stack([n, e], -1)[..., None, :]
    a, d = line[:-1], np.diff(line, axis=0)
    s = np.clip(np.sum((p - a) * d, -1) / np.sum(d * d, -1), 0.0, 1.0)
    return np.linalg.norm(p - (a + s[..., None] * d), axis=-1).min(-1)


def _inside(n, e, polygon):
    a, b = polygon, np.roll(polygon, -1, axis=0)
    n, e = n[..., None], e[..., None]
    cross = (a[:, 1] > e) != (b[:, 1] > e)
    with np.errstate(divide='ignore', invalid='ignore'):
        at = (b[:, 0] - a[:, 0]) * (e - a[:, 1]) / (b[:, 1] - a[:, 1]) + a[:, 0]
    return np.sum(cross & (n < at), -1) % 2 == 1


class Terrain:
    """Height of the ground above the mean water level on a regular grid."""

    def __init__(self, origin, spacing, height):
        self.origin, self.spacing = np.asarray(origin, float), float(spacing)
        self.height = np.asarray(height, float)  # first index north, second index east
        self.place = None  # latitude and longitude of the point (0, 0), if a measured map has them

    def __call__(self, north, east):
        ni, ei = self.height.shape
        x = np.clip((np.asarray(north, float) - self.origin[0]) / self.spacing, 0.0, ni - 1.001)
        y = np.clip((np.asarray(east, float) - self.origin[1]) / self.spacing, 0.0, ei - 1.001)
        i, j = np.floor(x).astype(int), np.floor(y).astype(int)
        f, g, h = x - i, y - j, self.height
        return (h[i, j] * (1 - f) + h[i + 1, j] * f) * (1 - g) + (h[i, j + 1] * (1 - f) + h[i + 1, j + 1] * f) * g

    @classmethod
    def generate(cls, depth, coast=None, islands=(), ridges=(), area=None, relief=0.0, seed=0, cells=256):
        """Terrain from a coast line, islands and breakwaters. depth is the depth far from the coast."""
        line = None if coast is None else np.asarray(coast['line'], float)
        if area is None:
            points = [] if line is None else [line]
            points += [np.asarray(i['at'], float) + [[-r, -r], [r, r]] for i in islands for r in (3 * i['radius'],)]
            points += [np.asarray(r['points'], float) for r in ridges]
            points = np.vstack(points or [[[-100.0, -100.0], [100.0, 100.0]]])
            low, high = points.min(0), points.max(0)
            margin = 0.35 * max(high - low) + 60.0
            area = [*(low - margin), *(high + margin)]
        area = np.asarray(area, float)
        spacing = max(area[2] - area[0], area[3] - area[1]) / cells
        n, e = np.meshgrid(np.arange(area[0], area[2] + spacing, spacing),
                           np.arange(area[1], area[3] + spacing, spacing), indexing='ij')
        rough = _noise(n, e, 90.0, seed)
        h = np.full(n.shape, -float(depth)) + relief * _noise(n, e, 60.0, seed + 1)

        def shore(distance, inland, slope, top, scale):
            """distance is positive on land."""
            sea = -depth * (1.0 - np.exp(np.minimum(distance, 0.0) * slope / depth))
            land = top * (1.0 - np.exp(-np.maximum(distance, 0.0) / scale)) * (1.0 + 0.7 * rough) \
                + 0.12 * np.minimum(np.maximum(distance, 0.0), 15.0)
            return np.where(inland, land, sea + 0.05 * rough * np.minimum(-np.minimum(distance, 0.0), 10.0))

        if line is not None:
            # Close the line far away on the land side and test on which side a point lies.
            d0, d1 = line[0] - line[1], line[-1] - line[-2]
            far = 1e5
            ends = [line[-1] + far * d1 / np.linalg.norm(d1), line[0] + far * d0 / np.linalg.norm(d0)]
            along = line[-1] - line[0]
            side = far * np.array([-along[1], along[0]]) / np.linalg.norm(along)
            side = side if coast.get('land', 'right') == 'right' else -side
            polygon = np.vstack([line, ends[0], ends[0] + side, ends[1] + side, ends[1]])
            inland = _inside(n, e, polygon)
            d = _distance_to_line(n, e, np.vstack([ends[1], line, ends[0]]))
            d = np.where(inland, d, -d) + 5.0 * rough * min(1.0, coast.get('roughness', 1.0))
            h = np.maximum(h, shore(d, d > 0, coast.get('slope', 0.12), coast.get('height', 25.0),
                                    coast.get('hills', 120.0)))
        for i in islands:
            d = i['radius'] * (1.0 + 0.35 * rough) - np.hypot(n - i['at'][0], e - i['at'][1])
            h = np.maximum(h, shore(d, d > 0, i.get('slope', 0.35), i.get('height', 6.0), 0.5 * i['radius']))
        for r in ridges:
            d = _distance_to_line(n, e, np.asarray(r['points'], float))
            top = r.get('height', 3.0)
            h = np.maximum(h, top - np.maximum(0.0, d - 0.5 * r.get('width', 5.0)) / r.get('slope', 1.5) + 0.4 * rough)
        out = cls(area[:2], spacing, h)
        out.area = area
        return out

    def flatten(self, site, length, width, height, slope=0.7):
        """Digs the ground below the surface of a quay or a port, with a slope around it."""
        ni, ei = self.height.shape
        n, e = np.meshgrid(self.origin[0] + self.spacing * np.arange(ni), self.origin[1] + self.spacing * np.arange(ei), indexing='ij')
        dn, de = n - site.o[0], e - site.o[1]
        x, y = dn * site.d[0] + de * site.d[1], dn * site.s[0] + de * site.s[1]
        out = np.hypot(np.maximum(np.maximum(-x, x - length), 0.0), np.maximum(np.maximum(-y, y - width), 0.0))
        out = np.maximum(out - 1.5 * self.spacing, 0.0)
        self.height = np.minimum(self.height, height - 0.6 + slope * out)

    @classmethod
    def read(cls, path, origin=None, size=None, spacing=None, missing=3.0, depth_positive=False, water_level=0.0):
        """A measured map: ESRI ASCII grid (.asc) or GeoTIFF (.tif, needs Pillow), heights in m.

        origin is the point of the map that becomes (0, 0): latitude and longitude in deg if the map is in
        degrees, east and north in m if it is in metres. Without it the middle of the map is taken. size cuts
        out a part around the origin, in m, one number or [north, east]. spacing is the distance of the points
        in m. missing is the height of cells without a value. Many depth maps leave out the land, so it is land.
        water_level is the height of the calm water in the map, in m: the tide, or the sea level if the map has another zero.
        """
        data, west, south, dx, dy = _read_tiff(path) if str(path).lower().endswith(('.tif', '.tiff')) else _read_ascii(path)
        data = np.where(np.isfinite(data), (-data if depth_positive else data) - water_level, missing)
        rows, columns = data.shape
        place = None
        if max(dx, dy) < 0.1:  # degrees
            if abs(south) > 90.0 or south + dy * (rows - 1) > 90.5:
                raise ValueError(f'{path}: the cells look like degrees, but the latitude {south} is not possible')
            if origin is None:
                origin = (south + 0.5 * dy * (rows - 1), west + 0.5 * dx * (columns - 1))
            place = lat, lon = float(origin[0]), float(origin[1])
            north, east = metres_per_degree(lat)
            south, west, dy, dx = (south - lat) * north, (west - lon) * east, dy * north, dx * east
        else:
            if origin is None:
                origin = (west + 0.5 * dx * (columns - 1), south + 0.5 * dy * (rows - 1))
            west, south = west - origin[0], south - origin[1]
        low, high = np.array([south, west]), np.array([south + dy * (rows - 1), west + dx * (columns - 1)])
        if size is not None:
            half = 0.5 * np.broadcast_to(np.asarray(size, float), 2)
            low, high = np.maximum(low, -half), np.minimum(high, half)
        if (high <= low).any():
            raise ValueError(f'{path}: the origin {tuple(origin)} is not on the map')
        if spacing is None:
            spacing = max(min(dx, dy), (high - low).max() / 1500.0)
        out = cls(low, spacing, _resample(data, (low[0] - south) / dy, (low[1] - west) / dx, spacing / dy, spacing / dx,
                                          *(int(n) + 1 for n in (high - low) / spacing + 1e-6)))
        out.place = place
        return out


def metres_per_degree(latitude):
    """Length of one degree of latitude and of longitude on the ellipsoid WGS 84."""
    a, e2 = 6378137.0, 6.69437999014e-3
    s = np.sin(np.radians(latitude))
    w = np.sqrt(1.0 - e2 * s * s)
    return float(np.radians(a * (1.0 - e2) / w ** 3)), float(np.radians(a / w * np.cos(np.radians(latitude))))


def _resample(data, i0, j0, di, dj, rows, columns):
    """Bilinear values at i0 + k di, j0 + m dj. Where the new points are wider apart, the mean of the cells is taken."""
    for axis, d in ((0, di), (1, dj)):
        n = int(d) // 2 * 2 + 1  # an odd number of cells, so nothing moves
        if n > 1:
            data = np.apply_along_axis(lambda v: np.convolve(np.pad(v, n // 2, 'edge'), np.full(n, 1.0 / n), 'valid'), axis, data)
    i = np.clip(i0 + di * np.arange(rows), 0.0, data.shape[0] - 1.0)
    j = np.clip(j0 + dj * np.arange(columns), 0.0, data.shape[1] - 1.0)
    a, b = np.minimum(i.astype(int), data.shape[0] - 2), np.minimum(j.astype(int), data.shape[1] - 2)
    f, g = (i - a)[:, None], (j - b)[None]
    return (data[a][:, b] * (1 - f) + data[a + 1][:, b] * f) * (1 - g) + (data[a][:, b + 1] * (1 - f) + data[a + 1][:, b + 1] * f) * g


def _read_ascii(path):
    """Values from south to north, position of the first cell center, and the cell size east and north."""
    head, skip = {}, 0
    with open(path, encoding='utf-8') as f:
        for line in f:
            words = line.split()
            if len(words) != 2 or not words[0][0].isalpha() or words[0].lower() == 'nan':
                break
            head[words[0].lower()] = float(words[1])
            skip += 1
    data = np.loadtxt(path, skiprows=skip, ndmin=2)
    if 'cellsize' not in head and not {'dx', 'dy'} <= set(head):
        raise ValueError(f'{path} is not an ESRI ASCII grid: the cell size is missing')
    dx, dy = head.get('dx', head.get('cellsize')), head.get('dy', head.get('cellsize'))
    data[data == head.get('nodata_value', -9999.0)] = np.nan
    west = head['xllcenter'] if 'xllcenter' in head else head.get('xllcorner', 0.0) + 0.5 * dx
    south = head['yllcenter'] if 'yllcenter' in head else head.get('yllcorner', 0.0) + 0.5 * dy
    return data[::-1], west, south, dx, dy


def _read_tiff(path):
    try:
        from PIL import Image
    except ImportError as e:
        raise ImportError('GeoTIFF maps need Pillow: pip install pillow') from e
    with Image.open(path) as image:
        tags = image.tag_v2
        if 33550 not in tags or 33922 not in tags:
            raise ValueError(f'{path} has no position. It must be a GeoTIFF with north at the top')
        dx, dy = tags[33550][:2]
        i, j, _, x, y = tags[33922][:5]
        data = np.asarray(image, dtype=float).copy()
        if 42113 in tags:
            data[data == float(str(tags[42113]).strip('\x00 '))] = np.nan
        keys = tags.get(34735, ())
        point = any(keys[k] == 1025 and keys[k + 3] == 2 for k in range(4, len(keys) - 3, 4))  # the position is the middle of a pixel
    if data.ndim != 2:
        raise ValueError(f'{path} is a picture, not a map of heights')
    half = 0.0 if point else 0.5
    return data[::-1], x + (half - i) * dx, y - (data.shape[0] - 1 - j + half) * dy, dx, dy


# ---------------------------------------------------------------- solids

class Solids:
    """Ray casting and distances for boxes and cylinders. A cone counts with its larger radius."""

    def __init__(self, parts):
        parts = [p for p in parts if not p.get('visual')]
        boxes = [p for p in parts if p['shape'] == 'box']
        tubes = [p for p in parts if p['shape'] == 'cylinder']
        self.center = np.array([p['center'] for p in boxes], float).reshape(-1, 3)
        self.half = 0.5 * np.array([p['size'] for p in boxes], float).reshape(-1, 3)
        self.R = np.array([_rotation(p['yaw'], p['pitch']) for p in boxes], float).reshape(-1, 3, 3)
        self.a = np.array([p['a'] for p in tubes], float).reshape(-1, 3)
        d = np.array([p['b'] for p in tubes], float).reshape(-1, 3) - self.a
        self.length = np.linalg.norm(d, axis=1)
        self.axis = d / self.length[:, None]
        self.radius = np.array([max(p['radius'], p['top']) for p in tubes], float)

    def __len__(self):
        return len(self.center) + len(self.a)

    @classmethod
    def of_vehicles(cls, simulators):
        """The other vehicles as boxes of their size, platforms with all their parts, and the mooring lines."""
        out, plain = cls([]), [s for s in simulators if s.vehicle.kind != 'platform']
        if plain:
            out.center = np.array([s.position for s in plain])
            out.half = 0.5 * np.array([s.vehicle.size for s in plain])
            out.R = np.array([s.R for s in plain])
        for s in simulators:
            if s.vehicle.kind == 'platform':
                out = out.joined(cls.of_platform(s))
            if s.mooring is not None:
                out = out.joined(cls.of_lines(s))
        return out

    def joined(self, other):
        """Both sets together."""
        out = Solids([])
        for n in ('center', 'half', 'R', 'a', 'length', 'axis', 'radius'):
            setattr(out, n, np.concatenate([getattr(self, n), getattr(other, n)]))
        return out

    def _tubes(self, a, b, radius):
        d = b - a
        self.length = np.linalg.norm(d, axis=1)
        keep = self.length > 1e-6
        self.a, self.length, self.radius = a[keep], self.length[keep], radius[keep]
        self.axis = d[keep] / self.length[:, None]
        return self

    @classmethod
    def of_platform(cls, sim):
        """A platform at its place, with columns, pontoons, decks, tower and blades. Made once in every time step."""
        last = getattr(sim, '_solid_platform', None)
        if last is not None and last[0] == sim.steps and np.array_equal(last[1], sim.position):
            return last[2]
        (boxes, tubes), R, p, out = sim.vehicle.shape(), sim.R, sim.position, cls([])
        if boxes:
            out.center = p + np.array([b[0] for b in boxes]) @ R.T
            out.half = np.array([b[1] for b in boxes])
            out.R = R @ np.array([b[2] for b in boxes])
        if tubes:
            out._tubes(p + np.array([t[0] for t in tubes]) @ R.T, p + np.array([t[1] for t in tubes]) @ R.T, np.array([t[2] for t in tubes], float))
        sim._solid_platform = sim.steps, p.copy(), out
        return out

    @classmethod
    def of_lines(cls, sim):
        """The mooring lines of a vehicle as thin cylinders. of tells the line of every cylinder."""
        last = getattr(sim, '_solid_lines', None)
        if last is not None and last[0] == sim.steps:
            return last[1]
        out, m = cls([]), sim.mooring
        points = m.curve(SMOOTH)
        whole = [k for k, line in enumerate(m.lines) if line.broken is None]
        parts = points.shape[1] - 1
        out.of = np.repeat(whole, parts).astype(int)
        if whole:
            a, b = points[whole, :-1].reshape(-1, 3), points[whole, 1:].reshape(-1, 3)
            out._tubes(a, b, np.concatenate([np.repeat(0.5 * m.widths(k), SMOOTH) for k in whole]))
        sim._solid_lines = sim.steps, out
        return out

    @staticmethod
    def _near(origin, directions, center, radius, max_range):
        """Pairs of a ray and a solid where the ray passes the sphere around the solid. origin: one point, or one for every ray."""
        if origin.ndim == 2:
            if not len(origin):
                return np.zeros(0, int), np.zeros(0, int)
            middle = 0.5 * (origin.min(0) + origin.max(0))
            spread = np.linalg.norm(origin - middle, axis=1).max()
            keep = np.flatnonzero(np.sum((center - middle) ** 2, 1) <= (max_range + spread + radius) ** 2)
            c, o, r = center[keep] - middle, origin - middle, radius[keep]
            far2 = np.sum(o * o, 1)[:, None] + np.sum(c * c, 1) - 2.0 * (o @ c.T)
            along = directions @ c.T - np.sum(directions * o, 1)[:, None]
            i, j = np.nonzero((far2 <= (max_range + r) ** 2) & (far2 - along ** 2 <= r ** 2 + 1e-6) & (along > -r))
            return i, keep[j]
        w = center - origin
        far2 = np.sum(w * w, 1)
        keep = np.flatnonzero(far2 <= (max_range + radius) ** 2)
        along = directions @ w[keep].T
        i, j = np.nonzero((far2[keep] - along ** 2 <= radius[keep] ** 2 + 1e-9) & (along > -radius[keep]))
        return i, keep[j]

    def _meet(self, origin, directions, max_range):
        """All meetings of rays with solids, in groups: number of the ray, distance (inf for a miss), function for the normals and
        the bends. A bend is the axis of a cylinder divided by its radius, zero for a flat surface."""
        if len(self.center):
            i, j = self._near(origin, directions, self.center, np.linalg.norm(self.half, axis=1), max_range)
            o = np.einsum('kji,kj->ki', self.R[j], (origin if origin.ndim == 1 else origin[i]) - self.center[j])
            d = np.einsum('kji,kj->ki', self.R[j], directions[i])
            d = np.where(np.abs(d) < 1e-12, 1e-12, d)
            t1, t2 = (-self.half[j] - o) / d, (self.half[j] - o) / d
            first = np.minimum(t1, t2)
            near, far = first.max(1, initial=-np.inf), np.maximum(t1, t2).min(1, initial=np.inf)

            def side(k, i=i, j=j, d=d, first=first):
                axis = np.argmax(first[k], 1)
                return -np.sign(d[k, axis])[:, None] * self.R[j[k], :, axis], 0.0
            yield i, np.where((near <= far) & (near > 0), near, np.inf), side
        if len(self.a):
            half = 0.5 * self.length
            i, j = self._near(origin, directions, self.a + half[:, None] * self.axis, np.hypot(half, self.radius), max_range)
            axis, length, radius, ray = self.axis[j], self.length[j], self.radius[j], directions[i]
            w = (origin if origin.ndim == 1 else origin[i]) - self.a[j]
            da, wa = np.sum(ray * axis, 1), np.sum(w * axis, 1)
            dp, wp = ray - da[:, None] * axis, w - wa[:, None] * axis
            A = np.maximum(np.sum(dp * dp, 1), 1e-12)
            B, C = np.sum(dp * wp, 1), np.sum(wp * wp, 1) - radius ** 2
            disc = B * B - A * C
            t = (-B - np.sqrt(np.maximum(disc, 0.0))) / A
            at = wa + t * da
            yield i, np.where((disc > 0) & (t > 0) & (at >= 0) & (at <= length), t, np.inf), \
                lambda k, t=t: ((wp[k] + t[k, None] * dp[k]) / radius[k, None], axis[k] / radius[k, None])
            with np.errstate(divide='ignore', invalid='ignore'):
                for end, sign in ((0.0, -1.0), (length, 1.0)):  # flat ends
                    t = (end - wa) / da
                    r2 = np.sum((wp + t[:, None] * dp) ** 2, 1)
                    yield i, np.where((t > 0) & (r2 <= radius ** 2), t, np.inf), lambda k, sign=sign: (sign * axis[k], 0.0)

    def cast(self, origin, directions, max_range):
        """Distance to the first surface along each unit direction, or inf."""
        best = np.full(len(directions), np.inf)
        for i, t, _ in self._meet(origin, directions, max_range):
            np.minimum.at(best, i, t)
        return np.where(best <= max_range, best, np.inf)

    def hit(self, origin, directions, max_range):
        """The same distances, the unit normals of the surfaces and their bends (see _meet), zero without a hit."""
        best, normal, bend = np.full(len(directions), np.inf), np.zeros((len(directions), 3)), np.zeros((len(directions), 3))
        for i, t, normals in self._meet(origin, directions, max_range):
            order = np.argsort(-t, kind='stable')
            nearest = np.full(len(directions), -1)
            nearest[i[order]] = order  # the last one that is written stays, and this is the nearest
            ray = np.flatnonzero(nearest >= 0)
            ray = ray[t[nearest[ray]] < np.minimum(best[ray], max_range + 1e-9)]
            if ray.size:
                best[ray], (normal[ray], bend[ray]) = t[nearest[ray]], normals(nearest[ray])
        return best, normal, bend

    def reaches(self, point):
        """Distance of one point to every solid, boxes first, zero inside."""
        q = np.maximum(np.abs(np.einsum('bji,bj->bi', self.R, point - self.center)) - self.half, 0.0)
        w = point - self.a
        along = np.sum(w * self.axis, 1)
        side = np.maximum(np.linalg.norm(w - along[:, None] * self.axis, axis=1) - self.radius, 0.0)
        end = np.maximum(np.abs(along - 0.5 * self.length) - 0.5 * self.length, 0.0)
        return np.concatenate([np.linalg.norm(q, axis=1), np.hypot(side, end)])

    def distance(self, points):
        """Distance of every point to the nearest solid, negative inside."""
        points = np.atleast_2d(np.asarray(points, float))
        best = np.full(len(points), np.inf)
        if len(self.center):
            q = np.abs(np.einsum('bji,pbj->pbi', self.R, points[:, None] - self.center)) - self.half
            best = np.minimum(best, (np.linalg.norm(np.maximum(q, 0.0), axis=2) + np.minimum(q.max(2), 0.0)).min(1))
        if len(self.a):
            w = points[:, None] - self.a
            along = np.sum(w * self.axis, 2)
            r = np.linalg.norm(w - along[..., None] * self.axis, axis=2) - self.radius
            h = np.abs(along - 0.5 * self.length) - 0.5 * self.length
            q = np.stack([r, h], 2)
            best = np.minimum(best, (np.linalg.norm(np.maximum(q, 0.0), axis=2) + np.minimum(q.max(2), 0.0)).min(1))
        return best


def _rotation(yaw, pitch=0.0):
    c, s, p, q = cos(yaw), sin(yaw), cos(pitch), sin(pitch)
    return np.array([[c * p, -s, c * q], [s * p, c, s * q], [-q, 0.0, p]])


# ---------------------------------------------------------------- the world

class World:
    """Seabed, coast and structures with ray casting and distances."""

    keys = ('coast', 'islands', 'structures', 'terrain', 'area', 'relief')

    def __init__(self, depth=None, terrain=None, structures=(), coast=None):
        self.depth, self.terrain, self.coast = depth, terrain, coast
        self.ridges = [s for s in structures if s.get('type') == 'breakwater']
        self.structures, self.wave_maps, self.flat = [], {}, None
        self.marks = []  # buoys and lighthouses, for the boxes in the pictures of the cameras
        self.natural = terrain  # the ground without breakwaters. The waves turn over this one, see refraction.py
        self.flat_areas = [a for a in map(flat_area, structures) if a is not None]
        for area in self.flat_areas if terrain is not None else ():
            terrain.flatten(*area)
        for c in structures:
            c = dict(c)
            kind = c.pop('type')
            if kind == 'breakwater':
                continue  # part of the terrain
            if kind not in STRUCTURES:
                raise ValueError(f"unknown structure '{kind}', available: {sorted([*STRUCTURES, 'breakwater'])}")
            if kind in ('buoy', 'lighthouse'):
                k = c.get('radius', 1.1) / 1.1
                size, base = ((2.2 * k, 4.35 * k), 0.0) if kind == 'buoy' else ((0.25 * c.get('height', 20.0), 1.05 * c.get('height', 20.0)),
                                                                                max(float(self.height(*c['at'])), 0.0))
                self.marks.append({'name': f"{c.get('name', kind)}_{len(self.marks)}", 'label': kind + ('_' + c.get('mark', 'special') if kind == 'buoy' else ''),
                                   'at': [float(x) for x in c['at'][:2]], 'size': size, 'base': base})
            self.structures.append({'type': kind, 'name': c.pop('name', kind), 'parts': STRUCTURES[kind](c, self.height)})
        self.solids = Solids([p for s in self.structures for p in s['parts']])
        # What stops a vehicle: all but the buoys, which swim on a chain and give way
        self.hard = [s for s in self.structures if s['type'] != 'buoy']
        self.barriers = Solids([p for s in self.hard for p in s['parts']]) if len(self.hard) < len(self.structures) else self.solids

    @classmethod
    def from_config(cls, cfg, depth=None, seed=0):
        cfg = cfg or {}
        check(cfg, cls.keys, 'world')
        structures = cfg.get('structures') or []
        for s in structures:
            check_structure(s)
        if cfg.get('coast'):
            check(cfg['coast'], ('line', 'land', 'slope', 'height', 'hills', 'roughness'), 'the coast', ('line',))
        for i in cfg.get('islands') or ():
            check(i, ('at', 'radius', 'height', 'slope', 'name'), 'an island', ('at', 'radius'))
        ridges = [s for s in structures if s.get('type') == 'breakwater']
        terrain = natural = None
        if cfg.get('terrain'):
            entry = dict(cfg['terrain'])
            unknown = set(entry) - {'file', 'origin', 'size', 'spacing', 'missing', 'depth_positive', 'water_level'}
            if unknown or 'file' not in entry:
                raise ValueError('the entry terrain needs a file' + (f' and has unknown entries {sorted(unknown)}' if unknown else ''))
            terrain = Terrain.read(entry.pop('file'), **entry)
        elif cfg.get('coast') or cfg.get('islands') or ridges or cfg.get('relief'):
            if depth is None:
                raise ValueError('a coast needs the entry seabed_depth in ocean')
            terrain = Terrain.generate(depth, cfg.get('coast'), cfg.get('islands') or (), ridges, cfg.get('area'),
                                       cfg.get('relief', 0.0), seed)
            if ridges:
                natural = Terrain.generate(depth, cfg.get('coast'), cfg.get('islands') or (), (), terrain.area, cfg.get('relief', 0.0), seed)
        world = cls(depth, terrain, structures, None if cfg.get('terrain') else cfg.get('coast'))
        world.natural = natural or terrain
        return world

    @property
    def empty(self):
        return self.terrain is None and not self.structures

    @property
    def ground(self):
        """The terrain. Without one, but with a quay or a port, a flat seabed around them."""
        if self.terrain is None and self.flat_areas and self.flat is None:
            corners = np.array([np.asarray(s.o[:2]) + x * np.asarray(s.d[:2]) + y * np.asarray(s.s[:2])
                                for s, length, width, _ in self.flat_areas for x in (0.0, length) for y in (0.0, width)])
            low, high = corners.min(0), corners.max(0)
            margin = 0.5 * max(high - low) + 60.0
            size = high - low + 2.0 * margin
            spacing = max(size) / 256
            self.flat = Terrain(low - margin, spacing, np.full(np.ceil(size / spacing).astype(int) + 1, -float(self.depth or 1e4)))
        return self.terrain or self.flat

    def wave_map(self, waves, states):
        """Local wave height near the coast, computed once for every sea state."""
        if self.ground is None or waves is None:
            return None
        key = repr(states)
        if key not in self.wave_maps:
            from .cache import kept
            from .coastal import WaveMap
            g, n = self.ground, self.natural
            parts = [key, waves.omega, waves.k, waves.a, waves.cn, waves.ce, waves.depth, g.height, g.origin, g.spacing, None if n is None else n.height,
                     [[a[0].o, a[0].d, a[0].s, *a[1:]] for a in self.flat_areas]]
            self.wave_maps[key] = kept('waves', parts, lambda: WaveMap(waves, self, states))
        return self.wave_maps[key]

    def height(self, north, east):
        """Height of the ground in m, negative below the water."""
        if self.terrain is not None:
            return self.terrain(north, east)
        return -(1e4 if self.depth is None else self.depth) + 0.0 * np.asarray(north, float)

    def clearance(self, points):
        """Distance in m to the nearest structure, negative inside."""
        return self.solids.distance(points)

    def cast(self, origin, directions, max_range, others=None, ground=True):
        """Range of every ray to the ground, a structure or another vehicle, inf without a hit."""
        origin, directions = np.asarray(origin, float), np.atleast_2d(directions)
        best = self.solids.cast(origin, directions, max_range)
        if others is not None:
            best = np.minimum(best, others.cast(origin, directions, max_range))
        if ground and (self.terrain is not None or self.depth is not None):
            best = np.minimum(best, self._ground(origin, directions, max_range))
        return best

    def hit(self, origin, directions, max_range, others=None):
        """Range, unit normal, kind (0 nothing, 1 ground, 2 structure, 3 vehicle) and bend of the first surface of every ray.
        The bend is the axis of a cylinder divided by its radius, zero for all other surfaces.
        origin: one point for all rays, or one for every ray."""
        origin, directions = np.asarray(origin, float), np.atleast_2d(directions)
        best, normal, bend = self.solids.hit(origin, directions, max_range)
        kind = np.where(np.isfinite(best), 2, 0)
        if others is not None:
            t, n, b = others.hit(origin, directions, max_range)
            near = t < best
            best, kind = np.where(near, t, best), np.where(near, 3, kind)
            normal, bend = np.where(near[:, None], n, normal), np.where(near[:, None], b, bend)
        if self.terrain is not None or self.depth is not None:
            t = self._ground(origin, directions, max_range)
            near = np.flatnonzero(t < best)
            best[near], kind[near], normal[near], bend[near] = t[near], 1, [0.0, 0.0, -1.0], 0.0
            if self.terrain is not None and near.size:
                p, e = (origin if origin.ndim == 1 else origin[near]) + t[near, None] * directions[near], 0.5 * self.terrain.spacing
                n = np.stack([(self.height(p[:, 0] - e, p[:, 1]) - self.height(p[:, 0] + e, p[:, 1])) / (2.0 * e),
                              (self.height(p[:, 0], p[:, 1] - e) - self.height(p[:, 0], p[:, 1] + e)) / (2.0 * e), np.full(near.size, -1.0)], 1)
                normal[near] = n / np.linalg.norm(n, axis=1)[:, None]
        return best, normal, kind, bend

    def _ground(self, origin, directions, max_range):
        if self.terrain is None:
            dz = directions[:, 2]
            with np.errstate(divide='ignore'):
                t = np.where(dz > 1e-9, (self.depth - origin[..., 2]) / np.maximum(dz, 1e-9), np.inf)
            return np.where((t > 0) & (t <= max_range), t, np.inf)

        out, dz = np.full(len(directions), np.inf), directions[:, 2]
        # Only the part of a ray between the highest and the lowest ground around it can meet the ground.
        g = self.terrain
        first, last = (origin, origin) if origin.ndim == 1 else (origin.min(0, initial=np.inf), origin.max(0, initial=-np.inf))
        if origin.ndim == 2 and not len(origin):
            return out
        a, b = ((np.clip((v - g.origin) / g.spacing, 0, np.array(g.height.shape) - 2)).astype(int) for v in (first[:2] - max_range, last[:2] + max_range))
        near = g.height[a[0]:b[0] + 2, a[1]:b[1] + 2]
        top, low = float(near.max()) + 1e-6, float(near.min()) - 1e-6
        with np.errstate(divide='ignore', invalid='ignore'):
            t1, t2 = (-top - origin[..., 2]) / dz, (-low - origin[..., 2]) / dz
        level = np.abs(dz) < 1e-9
        inside = (-low >= origin[..., 2]) & (origin[..., 2] >= -top)
        start = np.where(level, np.where(inside, 0.0, np.inf), np.clip(np.minimum(t1, t2), 0.0, None))
        stop = np.where(level, max_range, np.minimum(np.maximum(t1, t2), max_range))
        ray = np.flatnonzero(stop > start)
        if not ray.size:
            return out
        d, start, stop = directions[ray], start[ray], stop[ray]
        o = origin[None] if origin.ndim == 1 else origin[ray]

        def above(s):
            return -(o[:, 2, None] + s * d[:, 2, None]) - g(o[:, 0, None] + s * d[:, 0, None], o[:, 1, None] + s * d[:, 1, None])
        count = int(np.clip(1.5 * (stop - start).max() / g.spacing, 6, 97))
        s = start[:, None] + (stop - start)[:, None] * np.linspace(0.0, 1.0, count) ** 1.5
        below = above(s) < 0
        k = np.maximum(np.argmax(below, 1), 1)
        rows = np.arange(ray.size)
        lo, hi = s[rows, k - 1], s[rows, k]
        for _ in range(int(np.ceil(np.log2(max((hi - lo).max() / 0.005, 2.0))))):
            mid = 0.5 * (lo + hi)
            under = above(mid[:, None])[:, 0] < 0
            lo, hi = np.where(under, lo, mid), np.where(under, mid, hi)
        out[ray] = np.where(below.any(1) & ~below[:, 0], 0.5 * (lo + hi), np.inf)
        return out
