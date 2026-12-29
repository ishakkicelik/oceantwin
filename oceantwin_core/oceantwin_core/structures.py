"""Ready-made structures: bridges, ports, lighthouses, buoys, platforms and more.

Every structure is a list of boxes and cylinders. The sensors, the distance checks, the viewer and
the Gazebo export all use the same list. A part with visual=True is too small to matter and is only
drawn. Coordinates are NED, so heights are negative. The helper Site works with heights above the
water, x along the structure and y to its side.

Sources of the main dimensions
  suspension bridge  Bosphorus Bridge: main span 1074 m, towers 165 m, deck 33.4 m, clearance 64 m
                     (structurae.net/en/structures/bosphorus-bridge)
  quay crane         Panamax class: outreach 38 m, lift height 30 m, gauge 15 to 30 m (Liebherr data sheet 2026)
  containers         ISO 668: 12.19 m x 2.44 m x 2.59 m
  wind turbine       NREL 5 MW reference turbine (Jonkman et al. 2009)
All other dimensions are typical values chosen for the display.
"""
from math import atan2, ceil, cos, hypot, pi, radians, sin

import numpy as np

from .entries import check

SPOTS = {  # sea marks after the IALA system, region A
    'port': 'red', 'starboard': 'green', 'special': 'yellow', 'safe_water': 'white', 'danger': 'black'}


def box(center, size, yaw=0.0, material='concrete', pitch=0.0, **more):
    return {'shape': 'box', 'center': [float(x) for x in center], 'size': [float(x) for x in size],
            'yaw': float(yaw), 'pitch': float(pitch), 'material': material, **more}


def cylinder(a, b, radius, material='steel', top=None, **more):
    """Between the points a and b. top is the radius at b for a cone."""
    return {'shape': 'cylinder', 'a': [float(x) for x in a], 'b': [float(x) for x in b], 'radius': float(radius),
            'top': float(radius if top is None else top), 'material': material, **more}


class Site:
    """Local axes of a structure. Heights are above the water, or above base."""

    def __init__(self, origin, yaw, base=0.0, flip=1.0):
        self.o, self.yaw, self.base, self.flip = np.asarray(origin, float), yaw, base, flip
        self.d, self.s = np.array([cos(yaw), sin(yaw)]), flip * np.array([-sin(yaw), cos(yaw)])
        self.parts = []

    def at(self, x, y, h):
        p = self.o + x * self.d + y * self.s
        return [float(p[0]), float(p[1]), -(self.base + h)]

    def box(self, x, y, h, size, material='concrete', turn=0.0, visual=False, **more):
        """Box with its bottom at the height h."""
        more = {**more, 'visual': True} if visual else more
        self.parts.append(box(self.at(x, y, h + 0.5 * size[2]), size, self.yaw + self.flip * turn, material, **more))

    def rod(self, a, b, r, material='steel', top=None, visual=False, **more):
        more = {**more, 'visual': True} if visual else more
        self.parts.append(cylinder(self.at(*a), self.at(*b), r, material, top, **more))

    def beam(self, a, b, width, thick, material='concrete', visual=False):
        """Box between two points. width is horizontal, thick is across."""
        a, b = np.array(self.at(*a)), np.array(self.at(*b))
        d = b - a
        flat = hypot(d[0], d[1])
        yaw = atan2(d[1], d[0]) if flat > 1e-6 else self.yaw
        self.parts.append(box(0.5 * (a + b), [float(np.linalg.norm(d)), width, thick], yaw, material, atan2(-d[2], flat),
                              **({'visual': True} if visual else {})))

    def rail(self, x0, x1, y, h, tall=1.1, step=4.0, material='steel_white', bars=2):
        for k in range(1, bars + 1):
            self.box(0.5 * (x0 + x1), y, h + tall * k / bars - 0.05, [x1 - x0, 0.06, 0.06], material, visual=True)
        for x in np.linspace(x0, x1, max(2, int(abs(x1 - x0) / step) + 1)):
            self.box(x, y, h, [0.07, 0.07, tall], material, visual=True)


def _line(cfg):
    a, b = np.asarray(cfg['from'], float), np.asarray(cfg['to'], float)
    length = hypot(*(b - a))
    d = (b - a) / length
    return a, b, d, np.array([-d[1], d[0]]), length, atan2(d[1], d[0])


# ---------------------------------------------------------------- traffic and small equipment

def _car(s, x, y, h, turn, rng):
    c = f'car_{int(rng.integers(6))}'
    s.box(x, y, h + 0.28, [4.4, 1.8, 0.62], c, turn, True)
    s.box(x - 0.25 * cos(turn), y - 0.25 * sin(turn), h + 0.90, [2.3, 1.6, 0.55], 'glass', turn, True)
    s.box(x - 0.30 * cos(turn), y - 0.30 * sin(turn), h + 1.42, [1.7, 1.5, 0.07], c, turn, True)
    for k in (-1.35, 1.35):
        s.box(x + k * cos(turn), y + k * sin(turn), h, [0.62, 1.84, 0.60], 'rubber', turn, True)


def _truck(s, x, y, h, turn, rng, loaded=True):
    """Terminal tractor with a 40-foot trailer."""
    def add(u, v, z, size, m):
        s.box(x + u * cos(turn) - v * sin(turn), y + u * sin(turn) + v * cos(turn), h + z, size, m, turn, True)
    cab = ('white', 'orange', 'yellow')[int(rng.integers(3))]
    add(6.9, 0, 0.55, [2.2, 2.4, 0.5], 'steel_dark')
    add(7.3, 0, 0.95, [1.9, 2.4, 2.1], cab)
    add(8.22, 0, 1.85, [0.12, 2.1, 0.85], 'glass')
    for v in (-1.21, 1.21):
        add(7.6, v, 1.85, [0.8, 0.06, 0.8], 'glass')
    add(0, 0, 1.05, [12.4, 2.3, 0.35], 'steel_dark')
    for u in (-5.0, -3.7, 4.6, 7.4):
        add(u, 0, 0.0, [1.0, 2.44, 1.0], 'rubber')
    if loaded:
        add(-0.1, 0, 1.42, [12.19, 2.44, 2.59], f'container_{int(rng.integers(6))}')


def _light_mast(s, x, y, h, tall=28.0):
    s.rod((x, y, h), (x, y, h + tall), 0.35, 'steel', 0.16)
    s.box(x, y, h, [1.6, 1.6, 0.8], 'concrete')
    s.rod((x, y, h + tall - 0.4), (x, y, h + tall), 1.5, 'steel_dark', visual=True)
    for k in range(8):
        t = k * pi / 4
        s.box(x + 1.5 * cos(t), y + 1.5 * sin(t), h + tall - 1.0, [0.35, 0.55, 0.5], 'lamp', t, True)


# ---------------------------------------------------------------- bridges

def _road(s, x0, x1, width, top, c):
    """Road on a bridge: asphalt, lanes, walkways, railings, lights and traffic."""
    rng, L, m = np.random.default_rng(c.get('seed', 2)), x1 - x0, 0.5 * (x0 + x1)
    walk = 1.8 if width >= 10.0 else 0.6
    road = width - 2.0 * walk
    s.box(m, 0, top - 0.02, [L, road, 0.10], 'asphalt')
    lanes = max(2, int(road / 3.6))
    for y in (-1, 1):
        s.box(m, y * (0.5 * width - 0.5 * walk), top, [L, walk, 0.28], 'concrete')
        s.box(m, y * (0.5 * road - 0.12), top + 0.05, [L, 0.32, 0.80], 'steel_white')
        s.rail(x0, x1, y * (0.5 * width - 0.10), top + 0.28, 1.15, 4.0)
        s.box(m, y * (0.5 * road - 0.55), top + 0.075, [L, 0.14, 0.02], 'marking', visual=True)
    for k in range(1, lanes):
        y = -0.5 * road + k * road / lanes
        if lanes % 2 == 0 and k == lanes // 2:
            for q in (-0.15, 0.15):
                s.box(m, y + q, top + 0.075, [L, 0.12, 0.02], 'marking_yellow', visual=True)
        else:
            for x in np.arange(x0 + 4.0, x1 - 3.0, 9.0):
                s.box(x, y, top + 0.075, [3.0, 0.15, 0.02], 'marking', visual=True)
    for k in range(int((L - 4.0) / 32.0) + 1):
        for y in ((-1, 1) if width > 20 else ((-1) ** k,)):
            x, e = x0 + 3.0 + 32.0 * k, y * (0.5 * width - 0.45)
            s.rod((x, e, top + 0.2), (x, e, top + 8.6), 0.11, 'steel', 0.06, True)
            s.rod((x, e, top + 8.6), (x, e - y * 2.4, top + 9.2), 0.06, 'steel', 0.05, True)
            s.box(x, e - y * 2.5, top + 9.08, [0.32, 1.0, 0.14], 'lamp', visual=True)
    for x in np.arange(x0 + 12.0, x1 - 12.0, 13.0):  # vehicles that stand still, for the scale
        for k in range(lanes):
            u = rng.random()
            if u < c.get('traffic', 0.35):
                y, way = -0.5 * road + (k + 0.5) * road / lanes, 0.0 if k < lanes / 2 else pi
                (_truck if u < 0.10 * c.get('traffic', 0.35) else _car)(s, x + 3.0 * rng.random(), y, top + 0.08, way, rng)


def _foot(s, x, half, ground, radius, top=3.2):
    """Pile cap at the water line with piles down to the seabed and fenders."""
    deep = ground(*(s.o + x * s.d))
    n = max(1, round(half / radius))
    for k in range(-n + 1, n, 2) if n > 1 else (0,):
        y = k / n * half
        for u in (-0.55, 0.55):
            for v in (-0.5, 0.5):
                s.rod((x + u * radius, y + v * radius, min(deep, 0.0) - 2.0), (x + u * radius, y + v * radius, -1.0), 0.16 * radius, 'concrete')
    if deep < top - 0.5:
        s.box(x, 0, -1.4, [2.2 * radius, 2 * half, top + 1.4], 'concrete')
        for y in (-1, 1):
            s.rod((x, y * half, -1.4), (x, y * half, top), 1.1 * radius, 'concrete')
            for u in np.linspace(-0.8, 0.8, 5):
                s.box(x + u * 1.1 * radius, y * (half + radius * 1.1 * max(1 - u * u, 0.05) ** 0.5), -0.6, [0.35, 0.35, 2.8], 'rubber', visual=True)
        s.rail(x - radius, x + radius, half * 0.95, top, 1.1, 2.0, 'steel_yellow')
    return max(deep, top) if deep < top - 0.5 else deep - 1.0


def _approach(s, x, way, limit, c, ground):
    """Length of the viaduct from the end of the bridge to the point where the road meets the hill."""
    if 'approach' in c:
        return float(c['approach'])
    length, step = 0.0, 5.0
    while length < 320.0:
        h = float(ground(*(s.o + (x + way * length) * s.d)))
        if h >= limit:
            return length
        if h < 0.0:
            return 0.0  # water behind the end: the bridge stops at its abutment
        length += step
    return 0.0


def _bridge(c, ground):
    """Bridge from ... to. style: girder, cable_stayed or suspension.

    The road level is clearance plus thickness. Where the land rises behind an end, a viaduct leads to it.
    """
    a, _, _, _, L, yaw = _line(c)
    s = Site(a, yaw)
    clear, width, style = c.get('clearance', 14.0), c.get('width', 12.0), c.get('style', 'girder')
    if c.get('color', 'bridge_grey') not in ('bridge_grey', 'bridge_red'):
        raise ValueError("the color of a suspension bridge is bridge_grey or bridge_red")
    if style not in ('girder', 'cable_stayed', 'suspension'):
        raise ValueError(f"unknown bridge style '{style}', available: girder, cable_stayed, suspension")
    thick = c.get('thickness', {'girder': 1.8, 'cable_stayed': 2.2, 'suspension': 3.0}[style])
    top, half = clear + thick, 0.5 * width
    steel = c.get('color', 'bridge_grey') if style == 'suspension' else 'concrete'
    first, last = -_approach(s, 0.0, -1, clear + 0.5, c, ground), L + _approach(s, L, 1, clear + 0.5, c, ground)
    # Box girder with cantilevers
    whole, mid = last - first, 0.5 * (first + last)
    s.box(mid, 0, clear, [whole, 0.52 * width, thick - 0.35], steel)
    s.box(mid, 0, clear + 0.45 * (thick - 0.35), [whole, 0.74 * width, 0.55 * (thick - 0.35)], steel)
    s.box(mid, 0, top - 0.36, [whole, width, 0.34], steel)
    _road(s, first, last, width, top, c)
    towers = []
    if style != 'girder':
        towers = [f * L for f in c.get('towers', (0.26, 0.74) if style == 'cable_stayed' else (0.18, 0.82))]
        span = towers[1] - towers[0]
        tall = c.get('tower', top + (0.30 if style == 'cable_stayed' else 0.105) * span)  # height above the water
    if style == 'cable_stayed':
        r = min(1.1 + 0.0042 * L, 3.4)
        joint = top + 0.60 * (tall - top)
        out = half + 0.9 * r
        for x in towers:
            low = _foot(s, x, out + 0.3 * r, ground, 1.7 * r)
            for y in (-1, 1):
                s.beam((x, y * (out - 0.8 * r), low), (x, y * out, top), 1.9 * r, 1.35 * r)
                s.beam((x, y * out, top - 0.5), (x, y * 0.45 * r, joint), 1.7 * r, 1.15 * r)
                s.box(x, y * 0.0, joint - 1.0, [1.7 * r, 1.9 * r, 2.0], 'concrete')
            s.box(x, 0, clear - 1.1 * r, [1.5 * r, 2 * out, 1.1 * r])
            s.box(x, 0, joint, [1.6 * r, 1.5 * r, tall - joint])
            s.rod((x, 0, tall), (x, 0, tall + 3.0), 0.12, 'steel', visual=True)
            s.box(x, 0, tall + 3.0, [0.5, 0.5, 0.5], 'lamp_red', visual=True)
            m = int(np.clip(L / 26.0, 8, 22))
            reach = min(0.5 * span - 2.0, towers[0] - 1.0, L - towers[1] - 1.0)
            for k in range(1, m + 1):
                f = k / m
                for way in (-1, 1):
                    far = f * (0.5 * span - 2.0 if way == (1 if x < L / 2 else -1) else reach)
                    for y in (-1, 1):
                        s.rod((x, y * 0.5 * r, joint + (tall - joint) * (0.10 + 0.84 * f)), (x + way * far, y * (half - 0.35), top + 0.3),
                              0.075 + 0.00012 * L, 'cable', visual=True)
    elif style == 'suspension':
        r = min(1.0 + 0.0020 * L, 3.6)
        out, low_cable, thin = half + 0.55 * r, top + 3.0, 0.14 + 0.00016 * L
        for x in towers:
            low = _foot(s, x, out + 1.1 * r, ground, 2.0 * r, 5.0)
            for y in (-1, 1):  # legs in four steps, narrower to the top
                n = 5
                for k in range(n):
                    h0, h1, w = low + (tall - low) * k / n, low + (tall - low) * (k + 1) / n, 1.0 - 0.07 * k
                    s.box(x, y * out, h0, [2.0 * r * w, 1.5 * r * w, h1 - h0 + 0.02], steel)
                s.box(x, y * out, tall, [2.2 * r, 1.4 * r, 0.8 * r], steel)
                s.box(x, y * out, tall + 0.8 * r, [0.6, 0.6, 0.6], 'lamp_red', visual=True)
            for h in (clear - 2.2 * r, top + 0.52 * (tall - top), tall - 1.6 * r):
                s.box(x, 0, h, [1.5 * r, 2 * out, 1.6 * r], steel)
        for y in (-1, 1):
            e, n = y * (half + 0.10), 48
            for k in range(n):
                p, q = [(towers[0] + f * span, e, low_cable + (tall + 0.4 * r - low_cable) * (2 * f - 1) ** 2) for f in (k / n, (k + 1) / n)]
                s.rod(p, q, thin, steel)
            for x0, x1 in ((towers[0], 0.0), (towers[1], L)):
                s.rod((x0, e, tall + 0.4 * r), (x1, e, top + 1.0), thin, steel)
            m = int(span / 18.0)
            for k in range(1, m):
                f = k / m
                s.rod((towers[0] + f * span, e, top), (towers[0] + f * span, e, low_cable + (tall + 0.4 * r - low_cable) * (2 * f - 1) ** 2),
                      0.05 + 0.00005 * L, 'cable', visual=True)
    # Piers of a girder bridge, or below the side spans
    n = c.get('piers', max(1, round(L / 35.0) - 1)) if style == 'girder' else 0
    piers = [k * L / (n + 1) for k in range(1, n + 1)]
    if style == 'suspension':
        for x0, x1 in ((0.0, towers[0]), (towers[1], L)):
            m = max(0, round((x1 - x0) / 55.0) - 1)
            piers += [x0 + (x1 - x0) * k / (m + 1) for k in range(1, m + 1)]
    middle = list(piers)
    for x0, x1 in ((first, 0.0), (L, last)):  # piers of the viaducts, one of them below the end of the bridge
        if x1 > x0:
            m = max(1, round((x1 - x0) / 38.0))
            piers += [x0 + (x1 - x0) * k / m for k in range(m + 1) if x0 < 0.0 and k > 0 or x0 >= L and k < m]
    r = c.get('pier_radius', max(1.0, 0.085 * width))
    for x in piers:
        low = _foot(s, x, 0.30 * width, ground, 1.6 * r, 1.6)
        for y in (-0.22, 0.22):
            s.rod((x, y * width, low), (x, y * width, clear - 1.5 * r), r, 'concrete')
        s.box(x, 0, clear - 1.7 * r, [2.1 * r, 0.62 * width, 0.9 * r])
        s.box(x, 0, clear - 0.9 * r, [2.1 * r, 0.78 * width, 0.8 * r])
        for y in (-0.2, 0.2):
            s.box(x, y * width, clear - 0.12, [1.2, 1.2, 0.14], 'rubber', visual=True)
    for x, way in ((first, -1), (last, 1)):  # abutments where the bridge meets the land
        h = float(ground(*(s.o + x * s.d)))
        if h > -2.0:
            s.box(x + way * 2.0, 0, h - 3.0, [6.0, width + 1.0, max(top - h + 2.6, 1.0)])
            if style == 'suspension':
                s.box(x + way * 9.0, 0, h - 3.0, [16.0, width + 8.0, max(top - h, 1.0) + 5.0])
    # Marks of the passage for ships
    mid = 0.5 * (towers[0] + towers[1]) if towers else (L / 2 if n % 2 == 0 else 0.5 * (middle[n // 2] + (middle[n // 2 + 1] if n > 1 else L)))
    for y in (-1, 1):
        s.box(mid, y * (half + 0.12), clear + 0.3, [1.5, 0.12, 1.5], 'white', visual=True)
        s.box(mid, y * (half + 0.2), clear - 0.2, [0.4, 0.3, 0.4], 'lamp_white', visual=True)
    return s.parts


# ---------------------------------------------------------------- ports

def _site_of_quay(c):
    a, _, _, _, L, yaw = _line(c)
    return Site(a, yaw, c.get('height', 2.6), 1.0 if c.get('land', 'right') == 'right' else -1.0), L


def _quay(c, ground):
    """Quay wall with fenders, bollards, ladders and, with rails: gauge in m, the rails of the cranes."""
    s, L = _site_of_quay(c)
    height, width = c.get('height', 2.6), c.get('width', 25.0)
    deep = max(-ground(*(s.o + f * L * s.d)) for f in np.linspace(0, 1, 9)) + 1.0
    s.box(L / 2, width / 2, -height - deep, [L, width, deep + height])
    s.box(L / 2, 0.55, -0.9, [L, 1.3, 1.05])
    s.box(L / 2, 0.16, 0.15, [L, 0.30, 0.03], 'steel_yellow', visual=True)
    s.box(L / 2, 0.5 * (width + 1.4), 0.0, [L, width - 1.4, 0.05], 'asphalt', visual=True)
    for x in np.arange(6.0, L - 2.0, 12.0):
        for h in (-1.35,):
            s.rod((x, -0.05, h), (x, -0.95, h), 0.55, 'rubber', 0.42)
        s.box(x, -1.05, -2.45, [1.7, 0.18, 2.3], 'steel_blue')
        s.box(x, -1.17, -2.40, [1.5, 0.07, 2.2], 'rubber', visual=True)
        s.rod((x + 6.0, 0.9, 0.15), (x + 6.0, 0.9, 0.55), 0.20, 'steel_black', 0.17)
        s.rod((x + 6.0, 0.9, 0.55), (x + 6.0, 0.9, 0.78), 0.34, 'steel_black', 0.30)
        s.box(x + 6.0, 0.9, 0.15, [0.9, 0.9, 0.06], 'steel_yellow', visual=True)
    for x in np.arange(18.0, L - 2.0, 48.0):
        for q in (-0.22, 0.22):
            s.box(x + q, -0.18, -3.0, [0.06, 0.06, 3.2], 'steel_yellow', visual=True)
        for h in np.arange(-2.8, 0.1, 0.3):
            s.box(x, -0.18, h, [0.40, 0.05, 0.05], 'steel_yellow', visual=True)
    if c.get('rails'):
        for y in (3.5, 3.5 + float(c['rails'])):
            s.box(L / 2, y, 0.03, [L, 0.55, 0.05], 'concrete', visual=True)
            s.box(L / 2, y, 0.06, [L, 0.10, 0.09], 'steel', visual=True)
    return s.parts


def _crane(c, ground):
    """Ship-to-shore container crane. The point at is the water side rail, the boom points along the heading."""
    s = Site(c['at'], radians(c.get('heading', 0.0)), c.get('base', 2.6))
    m, h, reach, g = c.get('color', 'crane_blue'), c.get('lift', 30.0), c.get('reach', 38.0), c.get('gauge', 18.0)
    w, back, up = 8.6, 14.0, 24.0
    for x in (0.0, -g):
        for y in (-w, w):
            s.box(x, y, 1.9, [1.5, 1.35, h - 1.0], m)
            for k in range(-2, 3):  # wheels on the rail
                s.rod((x + 0.0, y + 1.15 * k - 0.35, 0.45), (x + 0.0, y + 1.15 * k + 0.35, 0.45), 0.42, 'steel_dark', visual=True)
            s.box(x, y, 0.75, [0.9, 5.6, 0.55], 'steel_dark')
            s.box(x, y, 1.25, [1.1, 3.6, 0.75], m)
        s.box(x, 0, 1.9, [1.3, 2 * w, 1.5], m)
        s.box(x, 0, h - 1.6, [1.4, 2 * w + 1.4, 2.0], m)
    for y in (-w, w):
        s.box(-g / 2, y, 11.0, [g, 1.1, 1.7], m)
        s.box(-g / 2, y, h - 1.4, [g, 1.0, 1.6], m)
        s.beam((-g, y, h - 1.5), (0.0, y, 12.5), 0.7, 0.7, m)
        s.rail(-g, 0.0, y + (0.6 if y > 0 else -0.6), 12.7, 1.1, 3.0, 'steel_yellow')
        s.beam((0.0, y, h + 0.3), (-2.0, y * 0.45, h + up), 0.95, 1.0, m)  # frame of the forestays
        s.beam((-g, y, h + 0.3), (-2.4, y * 0.45, h + up - 1.0), 0.55, 0.6, m)
    s.box(-2.0, 0, h + up - 0.6, [1.6, 0.9 * w + 1.4, 1.3], m)
    s.box(-2.0, 0, h + 0.55 * up, [1.0, 1.42 * w, 0.8], m)
    for y in (-2.9, 2.9):  # boom and girder: two boxes with walkways
        s.box(0.5 * (reach - g - back), y, h + 0.5, [reach + g + back, 1.0, 2.0], m)
        s.rail(-g - back, reach, y + (1.35 if y > 0 else -1.35), h + 1.0, 1.1, 4.0, 'steel_yellow')
        s.box(0.5 * (reach - g - back), y + (0.95 if y > 0 else -0.95), h + 0.9, [reach + g + back, 0.9, 0.07], 'steel_dark', visual=True)
        for x in (0.52 * reach, 0.93 * reach):
            s.beam((-2.0, y * 1.3, h + up), (x, y, h + 2.5), 0.32, 0.32, m)
        s.beam((-2.4, y * 1.3, h + up), (-g - back + 3.0, y, h + 2.5), 0.32, 0.32, m)
    for x in np.arange(-g - back + 1.0, reach + 1.0, 8.0):
        s.box(x, 0, h + 0.7, [0.6, 5.8, 0.8], m, visual=True)
    # Machinery house, cabin, trolley with spreader and a container
    s.box(-g - 4.0, 0, h + 2.7, [13.0, 7.0, 4.6], 'cladding_white')
    s.box(-g - 4.0, 0, h + 7.3, [13.4, 7.4, 0.25], 'steel_dark', visual=True)
    t, low = c.get('trolley', 0.62) * reach, c.get('hook', 12.0)
    s.box(t, 0, h + 0.3, [6.0, 5.0, 0.8], 'steel_dark')
    s.box(t - 4.6, 1.2, h - 2.6, [2.2, 2.3, 2.5], 'white')
    s.box(t - 3.45, 1.2, h - 2.4, [0.10, 2.1, 1.7], 'glass', visual=True)
    for x in (-1.0, 1.0):
        for y in (-2.0, 2.0):
            s.rod((t + x, y, h + 0.3), (t + x * 0.7, y, low + 3.6), 0.035, 'steel_black', visual=True)
    s.box(t, 0, low + 2.8, [1.6, 5.0, 0.8], 'steel_yellow')
    s.box(t, 0, low + 2.6, [2.3, 12.1, 0.35], 'steel_yellow')
    if c.get('loaded', True):
        s.box(t, 0, low, [12.19, 2.44, 2.59], f"container_{c.get('seed', 1) % 6}", pi / 2)
    # Stairs on one leg, lights, warning lamps
    for k in range(int((h - 3.0) / 3.0)):
        x0, x1 = (-g - 1.2, -g + 1.6) if k % 2 else (-g + 1.6, -g - 1.2)
        s.beam((x0, w + 1.5, 2.0 + 3.0 * k), (x1, w + 1.5, 5.0 + 3.0 * k), 0.8, 0.12, 'steel_dark', visual=True)
        s.box(x1, w + 1.3, 5.0 + 3.0 * k - 0.06, [1.1, 1.4, 0.08], 'steel_dark', visual=True)
        s.beam((x0, w + 1.9, 3.0 + 3.0 * k), (x1, w + 1.9, 6.0 + 3.0 * k), 0.05, 0.05, 'steel_yellow', visual=True)
    for x in (4.0, 0.5 * reach, 0.9 * reach, -g + 1.0):
        for y in (-3.4, 3.4):
            s.box(x, y, h + 0.1, [0.7, 0.5, 0.35], 'lamp', visual=True)
    for x, z in ((reach - 0.3, h + 2.6), (-2.0, h + up + 0.8), (-g - back + 0.3, h + 2.6)):
        s.box(x, 0, z, [0.45, 0.45, 0.45], 'lamp_red', visual=True)
    return s.parts


def _stack(s, x, y, h, bays, rows, tiers, rng, gap=0.38):
    """Block of 40-foot containers, x along the containers."""
    for i in range(bays):
        for j in range(rows):
            for k in range(int(rng.integers(max(0, tiers - 3), tiers + 1))):
                s.box(x + 6.1 + i * 12.8, y + 1.22 + j * (2.44 + gap), h + 2.6 * k, [12.19, 2.44, 2.59], f'container_{int(rng.integers(6))}')


def _containers(c, ground):
    """Stacks of 40-foot containers."""
    s = Site(c['at'], radians(c.get('heading', 0.0)), c.get('base', 2.6))
    _stack(s, 0.0, 0.0, 0.0, c.get('bays', 4), c.get('rows', 5), c.get('tiers', 4), np.random.default_rng(c.get('seed', 1)))
    return s.parts


def _yard_crane(s, x, y, span, rng, lane=5.0):
    """Rubber-tyred gantry crane over a block. y is the first leg, the span goes to larger y."""
    m, h = 'crane_yellow', 19.0
    for e in (0.0, span):
        for u in (-4.2, 4.2):
            s.box(x + u, y + e, 1.7, [0.9, 0.7, h - 1.7], m)
            for q in (-0.9, 0.9):
                s.rod((x + u + q, y + e - 0.35, 0.8), (x + u + q, y + e + 0.35, 0.8), 0.8, 'rubber', visual=True)
        s.box(x, y + e, 1.5, [11.0, 0.8, 1.0], m)
        s.box(x, y + e, h - 1.2, [9.3, 0.8, 1.0], m)
    for u in (-3.6, 3.6):
        s.box(x + u, y + 0.5 * span, h, [0.9, span + 2.6, 1.7], m)
    s.box(x, y - 0.2, 2.6, [5.0, 1.6, 2.4], 'white')
    t = y + span * rng.uniform(0.25, 0.75)
    s.box(x, t, h + 1.7, [8.0, 3.6, 1.1], 'steel_dark')
    s.box(x + 2.2, t + 2.6, h - 2.7, [2.0, 1.8, 2.4], 'glass')
    low = rng.uniform(11.0, 15.0)
    for u in (-1.6, 1.6):
        for q in (-0.8, 0.8):
            s.rod((x + u, t + q, h), (x + u, t + q, low), 0.03, 'steel_black', visual=True)
    s.box(x, t, low - 0.4, [12.1, 1.6, 0.45], 'steel_yellow')


def _warehouse(c, ground):
    """Hall with a flat gable roof, gates and skylights. at is the center."""
    p = c['at']
    s = Site(p, radians(c.get('heading', 0.0)), c.get('base', max(float(ground(*p)), 0.0)))
    _hall(s, 0.0, 0.0, 0.0, *c.get('size', (60.0, 28.0, 10.0)), c.get('color', 'cladding_white'))
    return s.parts


def _hall(s, x, y, h, long, wide, tall, m='cladding_white'):
    s.box(x, y, h - 1.0, [long, wide, tall + 1.0], m)
    s.box(x, y, h, [long + 0.3, wide + 0.3, 1.0], 'concrete')
    rise = 0.09 * wide
    for q in (-1, 1):
        s.beam((x, y + q * (0.5 * wide + 0.6), h + tall), (x, y, h + tall + rise), long + 1.0, 0.22, 'cladding_grey')
        n = max(1, int(long / 14.0))
        for k in range(n):
            u = x - 0.5 * long + (k + 0.5) * long / n
            s.box(u, y + q * (0.5 * wide + 0.02), h, [5.0, 0.16, 5.2], 'cladding_blue', visual=True)
            s.box(u, y + q * (0.5 * wide + 0.02), h + 5.2, [5.6, 0.30, 0.35], 'steel_dark', visual=True)
            s.box(u + 5.0, y + q * (0.5 * wide + 0.02), h + 0.0, [1.1, 0.14, 2.2], 'steel_dark', visual=True)
            s.beam((u, y + q * 0.40 * wide, h + tall + 0.2 * rise + 0.12), (u, y + q * 0.12 * wide, h + tall + 0.76 * rise + 0.12), 1.4, 0.12, 'glass', visual=True)
    for e in (-1, 1):
        s.box(x + e * (0.5 * long - 0.3), y, h + tall, [0.5, 0.55 * wide, 0.55 * rise], m)


def _tanks(c, ground):
    """Group of storage tanks with a wall around them. at is the first tank."""
    p = c['at']
    s = Site(p, radians(c.get('heading', 0.0)), c.get('base', max(float(ground(*p)), 0.0)))
    r, h, nx, ny = c.get('radius', 11.0), c.get('height', 14.0), c.get('along', 3), c.get('across', 2)
    step = 2.7 * r
    for i in range(nx):
        for j in range(ny):
            x, y = i * step, j * step
            s.rod((x, y, -1.0), (x, y, h), r, 'white')
            s.rod((x, y, h), (x, y, h + 0.11 * r), r, 'white', 0.15 * r)
            for q in (0.33, 0.66, 1.0):
                s.rod((x, y, q * h - 0.12), (x, y, q * h + 0.12), 1.012 * r, 'steel', visual=True)
            for k in range(14):  # spiral stairs
                t = 0.4 + 0.16 * k
                s.box(x + (r + 0.45) * cos(t), y + (r + 0.45) * sin(t), h * (k + 1) / 14.5, [0.9, 0.16 * r + 0.3, 0.10], 'steel_yellow', t + s.flip * 0.0, True)
            s.rod((x, y - r, 1.0), (x, y - r - 0.4 * step, 1.0), 0.22, 'steel', visual=True)
    a, b = 0.5 * (nx - 1) * step, 0.5 * (ny - 1) * step
    for e in (-1, 1):
        s.box(a, b + e * (b + 1.45 * r), -1.0, [2 * a + 2.9 * r + 0.4, 0.4, 2.4], 'concrete')
        s.box(a + e * (a + 1.45 * r), b, -1.0, [0.4, 2 * b + 2.9 * r, 2.4], 'concrete')
    return s.parts


def _port(c, ground):
    """Complete container terminal along the line from ... to: quay, cranes, yard, trucks, halls and lights."""
    c = {'height': 3.2, 'width': 150.0, **c}
    s, L = _site_of_quay(c)
    rng, gauge, W = np.random.default_rng(c.get('seed', 1)), 18.0, c['width']
    parts = _quay({**c, 'rails': gauge}, ground)
    n = c.get('cranes', max(1, int(L / 95.0)))
    for k in range(n):
        x = (k + 0.5) * L / n + rng.uniform(-6.0, 6.0)
        up = k % 2 == 0
        parts += _crane({'at': s.at(x, 3.5, 0.0)[:2], 'heading': np.degrees(atan2(*(-s.s)[::-1])), 'base': c['height'], 'gauge': gauge, 'seed': k + 1,
                         'trolley': 0.35 + 0.12 * k % 0.5, 'hook': 9.0 + 5.0 * up, 'color': c.get('color', 'crane_blue')}, ground)
    for y in (26.0, 30.0, 34.0):  # lanes behind the cranes
        for x in np.arange(3.0, L - 3.0, 8.0):
            s.box(x, y, 0.055, [3.5, 0.15, 0.02], 'marking', visual=True)
    for x in np.arange(18.0, L - 18.0, 37.0):
        _truck(s, x + rng.uniform(-6, 6), float(rng.choice([28.0, 32.0])), 0.06, 0.0 if rng.random() < 0.5 else pi, rng, rng.random() < 0.75)
    # Blocks of six rows with a truck lane below the yard cranes
    y, k = 40.0, 0
    while y + 25.0 < W - 44.0 or k == 0:
        x = 8.0
        while x + 40.0 < L - 6.0:
            bays = min(6, int((L - 8.0 - x) / 12.8))
            _stack(s, x, y + 1.6, 0.05, bays, 6, 5, rng)
            s.box(x + 6.4 * bays, y + 20.8, 0.055, [12.8 * bays, 0.15, 0.02], 'marking_yellow', visual=True)
            _yard_crane(s, x + rng.uniform(8.0, 12.8 * bays - 8.0), y - 0.4, 24.4, rng)
            if rng.random() < 0.8:
                _truck(s, x + rng.uniform(8.0, 12.8 * bays - 9.0), y + 22.2, 0.06, 0.0, rng)
            x += 12.8 * bays + 14.0
        y, k = y + 30.0, k + 1
    for x in np.arange(24.0, L, 78.0):
        for q in (37.5, W - 42.0):
            _light_mast(s, x, q, 0.0)
    # Halls, office and fence at the land side
    x = 34.0
    while x + 34.0 < L:
        long = min(62.0, L - x - 2.0)
        if x < 40.0 and L > 110.0:
            s.box(x - 6.0, W - 20.0, 0.0, [34.0, 14.0, 16.0], 'office')
            s.box(x - 6.0, W - 20.0, 16.0, [35.0, 15.0, 0.5], 'concrete')
            for q in range(3):
                s.box(x - 16.0 + 8.0 * q, W - 20.0, 16.5, [3.0, 2.4, 1.4], 'steel', visual=True)
            for q in range(9):
                _car(s, x - 18.0 + 3.2 * q, W - 33.0, 0.05, pi / 2, rng)
            x += 48.0
            continue
        _hall(s, x + 0.5 * long - 28.0, W - 20.0, 0.0, long, 24.0, 10.5, ('cladding_white', 'cladding_grey', 'cladding_blue')[int(rng.integers(3))])
        x += long + 14.0
    s.rail(0.0, L, W - 0.5, 0.0, 2.4, 3.0, 'steel', 4)
    return parts + s.parts


def _pier(c, ground):
    a, b, d, side, L, yaw = _line(c)
    height, width = c.get('height', 1.8), c.get('width', 3.0)
    out = [box([*(0.5 * (a + b)), -height - 0.12], [L, width, 0.24], yaw, 'wood')]
    for x in np.arange(1.0, L, c.get('spacing', 5.0)):
        for s in (-1, 1):
            p = a + x * d + s * side * (0.5 * width - 0.25)
            out.append(cylinder([*p, -ground(*p) + 1.0], [*p, -height - (0.9 if s > 0 else 0.0)], 0.16, 'wood_dark'))
        out.append(box([*(a + x * d), -height + 0.12], [0.25, width, 0.25], yaw, 'wood_dark'))
    return out


def _buoy(c, ground):
    """Light buoy. The shape of the top mark follows the IALA rules: can to port, cone to starboard."""
    p, mark = c['at'], c.get('mark', 'special')
    color, k_ = SPOTS[mark], c.get('radius', 1.1) / 1.1
    s, flat = Site(p, 0.0), {'floating': True}
    r = 1.1 * k_

    def rod(a, b, radius, m=color, top=None, **more):
        s.rod(a, b, radius, m, top, **flat, **more)
    rod((0, 0, -0.75 * k_), (0, 0, -0.30 * k_), 0.62 * r, color, r)
    rod((0, 0, -0.30 * k_), (0, 0, 0.42 * k_), r)
    rod((0, 0, 0.42 * k_), (0, 0, 0.62 * k_), r, color, 0.82 * r)
    rod((0, 0, 0.05 * k_), (0, 0, 0.22 * k_), 1.05 * r, 'rubber')
    rod((0, 0, 0.62 * k_), (0, 0, 0.66 * k_), 0.80 * r, 'steel_dark')
    for q in range(4):
        t = pi / 4 + q * pi / 2
        a, b = [(f * r * cos(t), f * r * sin(t), h * k_) for f, h in ((0.62, 0.62), (0.26, 3.0))]
        rod(a, b, 0.055 * k_)
        u = t + pi / 2
        for f, h in ((0.5, 1.4), (0.38, 2.2)):
            rod((f * r * cos(t), f * r * sin(t), h * k_), (f * r * cos(u), f * r * sin(u), h * k_), 0.03 * k_, visual=True)
        s.box(0.44 * r * cos(q * pi / 2), 0.44 * r * sin(q * pi / 2), 1.45 * k_, [0.06, 0.62 * k_, 0.52 * k_], 'solar', q * pi / 2, True, **flat)
        rod((0.90 * r * cos(t), 0.90 * r * sin(t), 0.5 * k_), (0.90 * r * cos(t), 0.90 * r * sin(t), 0.85 * k_), 0.05 * k_, 'steel', visual=True)
    rod((0, 0, 2.95 * k_), (0, 0, 3.05 * k_), 0.44 * r, 'steel_dark')
    rod((0, 0, 3.05 * k_), (0, 0, 3.40 * k_), 0.11 * k_, 'lamp_' + color)
    rod((0, 0, 3.40 * k_), (0, 0, 3.46 * k_), 0.15 * k_, 'steel_dark')
    rod((0.22 * r, 0, 3.05 * k_), (0.22 * r, 0, 4.0 * k_), 0.025 * k_, 'steel', visual=True)
    if mark == 'danger':
        for h in (4.1, 4.7):
            rod((0, 0, h * k_), (0, 0, (h + 0.45) * k_), 0.24 * k_, 'black')
    elif mark == 'special':
        for t in (pi / 4, -pi / 4):
            s.box(0, 0, 3.75 * k_, [0.9 * k_, 0.10 * k_, 0.10 * k_], color, t, **flat)
    else:
        rod((0, 0, 3.75 * k_), (0, 0, 4.35 * k_), 0.30 * k_, color, {'port': 0.30, 'starboard': 0.03}.get(mark, 0.18) * k_)
    s.rod((0, 0, float(ground(*p))), (0, 0, -0.7), 0.03, 'steel_black', visual=True)
    return s.parts


def _lighthouse(c, ground):
    """Round tower with gallery, lantern and a small house. height is the height of the light above the ground."""
    p, h = c['at'], c.get('height', 20.0)
    s = Site(p, radians(c.get('heading', 0.0)), max(float(ground(*p)), 0.0))
    r, body = 0.125 * h, 0.84 * h
    first, second = c.get('colors', ('white', 'red'))
    s.rod((0, 0, -3.0), (0, 0, 0.5), 1.75 * r, 'concrete')
    s.rod((0, 0, 0.5), (0, 0, 1.0), 1.45 * r, 'concrete')
    n = c.get('bands', 5)
    width = lambda f: r * (1.0 - 0.40 * f ** 0.85)  # noqa: E731
    for k in range(n):
        a, b = k / n, (k + 1) / n
        s.rod((0, 0, 1.0 + a * (body - 1.0)), (0, 0, 1.0 + b * (body - 1.0)), width(a), first if k % 2 == 0 else second, width(b))
    s.box(r * 0.98, 0, 1.0, [0.25, 1.1, 2.2], 'wood_dark', visual=True)
    s.box(r * 1.02, 0, 3.2, [0.45, 1.5, 0.25], 'concrete', visual=True)
    for k in range(1, n):
        f = (k + 0.45) / n
        t = 1.9 * k
        s.box(width(f) * cos(t), width(f) * sin(t), 1.0 + f * (body - 1.0), [0.12, 0.65, 1.1], 'glass', t, True)
    e = width(1.0)
    s.rod((0, 0, body - 0.5), (0, 0, body), e, first, 1.55 * e)
    s.rod((0, 0, body), (0, 0, body + 0.22), 1.60 * e, 'steel_black')
    for k in range(18):
        t = k * pi / 9
        s.rod((1.52 * e * cos(t), 1.52 * e * sin(t), body), (1.52 * e * cos(t), 1.52 * e * sin(t), body + 1.3), 0.035, 'steel_black', visual=True)
        for q in (0.75, 1.3):
            u = t + pi / 9
            s.rod((1.52 * e * cos(t), 1.52 * e * sin(t), body + q), (1.52 * e * cos(u), 1.52 * e * sin(u), body + q), 0.03, 'steel_black', visual=True)
    top = body + 0.22
    s.rod((0, 0, top), (0, 0, top + 0.7), 0.86 * e, first)
    s.rod((0, 0, top + 0.8), (0, 0, top + 2.3), 0.40 * e, 'lamp')
    for k in range(10):
        t = k * pi / 5
        s.rod((0.80 * e * cos(t), 0.80 * e * sin(t), top + 0.7), (0.80 * e * cos(t), 0.80 * e * sin(t), top + 2.5), 0.045, second, visual=True)
    s.rod((0, 0, top + 2.5), (0, 0, top + 2.65), 1.02 * e, second)
    s.rod((0, 0, top + 2.65), (0, 0, top + 3.7), 0.98 * e, second, 0.12 * e)
    s.rod((0, 0, top + 3.7), (0, 0, top + 4.0), 0.16 * e, second, visual=True)
    s.rod((0, 0, top + 4.0), (0, 0, top + 5.2), 0.03, 'steel_black', visual=True)
    if c.get('house', True) and ground(*p) > 1.0:
        x = -1.75 * r - 5.0
        h = float(ground(*(s.o + x * s.d))) - s.base
        if h > -s.base + 0.8:
            s.box(x, 0, h - 1.5, [7.0, 9.0, 5.0], 'house_2')
    return s.parts


def _wind_turbine(c, ground):
    """Main dimensions of the NREL 5 MW reference turbine (Jonkman et al. 2009) on a monopile."""
    p, hub, yaw = c['at'], c.get('hub_height', 90.0), radians(c.get('heading', 0.0))
    out = [cylinder([*p, -ground(*p) + 3.0], [*p, -6.0], 3.0, 'steel_dark'), cylinder([*p, 2.0], [*p, -10.0], 3.2, 'yellow'),
           cylinder([*p, -10.0], [*p, -10.4], 4.6, 'steel_yellow'),
           cylinder([*p, -10.0], [*p, 2.4 - hub], 3.0, 'white', 1.94),
           box([p[0] - 2.0 * cos(yaw), p[1] - 2.0 * sin(yaw), -hub], [14.0, 5.0, 5.0], yaw, 'white')]
    nose = [p[0] + 6.5 * cos(yaw), p[1] + 6.5 * sin(yaw), -hub]
    out.append({'shape': 'rotor', 'center': nose, 'radius': c.get('rotor', 126.0) / 2, 'yaw': yaw,
                'rpm': c.get('rpm', 9.0), 'material': 'white', 'visual': True})
    return out


def _platform(c, ground):
    """Steel jacket with two decks."""
    p, s, h, yaw = np.asarray(c['at'], float), c.get('size', 26.0), c.get('deck_height', 16.0), radians(c.get('heading', 0.0))
    deep = -ground(*p) + 1.0
    R = np.array([[cos(yaw), -sin(yaw)], [sin(yaw), cos(yaw)]])

    def corner(k, z):
        w = 0.36 * s + 0.09 * (z + h)
        return np.array([*(p + R @ np.array([[1, 1], [-1, 1], [-1, -1], [1, -1]][k % 4]) * w), z])

    out = [cylinder(corner(k, deep), corner(k, -h), 0.62, 'yellow') for k in range(4)]
    levels = np.linspace(deep - 1.0, 3.0 - h, max(3, ceil((deep + h) / 13.0) + 1))
    for k in range(4):
        for z in levels:
            out.append(cylinder(corner(k, z), corner(k + 1, z), 0.3, 'yellow'))
        for z0, z1 in zip(levels, levels[1:]):
            out.append(cylinder(corner(k, z0), corner(k + 1, z1), 0.26, 'yellow'))
    out += [box([*p, -h - 0.5], [s, s, 1.0], yaw, 'steel'), box([*p, -h - 6.5], [s, s, 0.8], yaw, 'steel')]
    for k in range(4):
        q = p + R @ np.array([[1, 1], [-1, 1], [-1, -1], [1, -1]][k]) * 0.44 * s
        out.append(cylinder([*q, -h], [*q, -h - 6.5], 0.4, 'steel'))
    for x, y, a, b, z, t, m in [(-.2, -.25, .4, .35, 1.0, 5.0, 'white'), (.25, .2, .3, .45, 1.0, 4.6, 'steel_dark'),
                                (-.2, -.2, .5, .5, 6.9, 5.5, 'white'), (.3, -.25, .2, .3, 6.9, 3.5, 'orange'),
                                (-.22, .3, .45, .2, 6.9, 3.0, 'steel')]:
        out.append(box([*(p + R @ np.array([x, y]) * s), -h - z - t / 2], [a * s, b * s, t], yaw, m))
    q = p + R @ np.array([0.33, 0.33]) * s
    out += [cylinder([*q, -h - 6.9], [*q, -h - 14.0], 0.8, 'yellow'),
            cylinder([*q, -h - 13.5], [*(q + R @ np.array([0.8, 0.15]) * s), -h - 21.0], 0.35, 'yellow', 0.18)]
    return out


def _pipeline(c, ground):
    r, points = 0.5 * c.get('diameter', 0.6), [np.asarray(p, float) for p in c['points']]
    out = []
    for a, b in zip(points, points[1:]):
        n = max(1, ceil(hypot(*(b - a)) / 8.0))
        q = [a + (b - a) * k / n for k in range(n + 1)]
        q = [[*x, -ground(*x) - 0.75 * r] for x in q]
        out += [cylinder(u, v, r, 'pipe') for u, v in zip(q, q[1:])]
    return out


def _wreck(c, ground):
    """A sunken coaster that lies on its bilge, broken behind the hold. The shape is free, not a real ship."""
    L, B, yaw, heel = c.get('length', 38.0), c.get('beam', 7.5), radians(c.get('heading', 0.0)), radians(c.get('heel', 25.0))
    p, D, rng = np.asarray(c['at'], float), 0.5 * c.get('beam', 7.5), np.random.default_rng(c.get('seed', 1))
    out = []
    # The after part lies turned and a little apart, as after a break on the seabed.
    f = np.array([cos(yaw), sin(yaw)])
    fore = [p + 0.02 * L * f, yaw]
    stern = [p - 0.03 * L * f, yaw + radians(9.0)]

    def add(part, x, y, z, size, material='wreck'):
        """x to the bow, y to starboard, z above the keel. The boxes are turned by the heel about the long axis."""
        (q, a), y1, z1 = part, y * cos(heel) - z * sin(heel), y * sin(heel) + z * cos(heel)
        at = q + x * np.array([cos(a), sin(a)]) + y1 * np.array([-sin(a), cos(a)])
        low = -ground(*at) + 0.05 * B - 0.5 * B * sin(abs(heel))  # the bilge has sunk in a little
        out.append(box([*at, low - z1], [size[1], size[0], size[2]], a + 0.5 * pi, material, heel))

    n, dx = 12, L / 12.0
    for k in range(n):
        x = -0.5 * L + (k + 0.5) * dx
        s = 2.0 * x / L
        half = 0.5 * B * (1.0 - max(s, 0.0) ** 3 * 0.85) * (1.0 - 0.25 * max(-s, 0.0) ** 4)
        part = fore if x > -0.18 * L else stern
        add(part, x, 0.0, 0.12, [dx, 1.7 * half, 0.24])
        for side in (-1, 1):
            tall = D * (1.0 + 0.35 * max(s - 0.4, 0.0)) * (0.55 if side > 0 and k in (6, 7) else 1.0)  # a torn plate
            add(part, x, side * half, 0.5 * tall, [dx, 0.16, tall])
        if not 3 < k < 9:
            add(part, x, 0.0, D, [dx, 2.0 * half, 0.14])
    for x in (-0.12, 0.05, 0.24):
        add(fore, x * L, 0.0, 0.45 * D, [0.14, 0.92 * B, 0.9 * D])
    add(stern, -0.33 * L, 0.0, D + 1.3, [0.20 * L, 0.72 * B, 2.6])
    add(stern, -0.31 * L, 0.0, D + 3.6, [0.11 * L, 0.5 * B, 2.0])
    add(stern, -0.40 * L, 0.0, D + 3.5, [1.3, 1.3, 1.9])
    # The mast has fallen to the low side, and some cargo lies around.
    side = np.array([-sin(yaw), cos(yaw)]) * (-1.0 if heel > 0 else 1.0)
    a, b = p + 0.1 * L * f + 0.7 * B * side, p + 0.2 * L * f + 2.0 * B * side
    out.append(cylinder([*a, -ground(*a) - 0.9], [*b, -ground(*b) - 0.15], 0.17, 'wreck'))
    for _ in range(int(c.get('debris', 9))):
        q = p + f * rng.uniform(-0.6, 0.6) * L + side * rng.uniform(0.8, 2.4) * B
        size = rng.uniform([0.6, 0.5, 0.4], [2.2, 1.4, 1.1])
        out.append(box([*q, -ground(*q) - 0.35 * size[2]], size, rng.uniform(0, pi), 'wreck'))
    return out


def _net_pen(c, ground):
    """Circular fish cage: a floating ring and a net with a bottom ring."""
    p, r, deep = c['at'], c.get('radius', 12.5), c.get('depth', 12.0)
    ring = [[p[0] + r * cos(2 * pi * k / 32), p[1] + r * sin(2 * pi * k / 32)] for k in range(33)]
    out = [cylinder([*a, -0.1], [*b, -0.1], 0.22, 'steel_black', floating=True) for a, b in zip(ring, ring[1:])]
    out += [cylinder([*a, -1.1], [*b, -1.1], 0.06, 'steel_black', floating=True, visual=True) for a, b in zip(ring, ring[1:])]
    out += [cylinder([*a, -0.1], [*a, -1.1], 0.05, 'steel_black', floating=True, visual=True) for a in ring[:-1:2]]
    out.append(cylinder([*p, 0.0], [*p, deep], r - 0.3, 'net'))
    return out


def _town(c, ground):
    """Houses on the land around a point."""
    p, r, rng = np.asarray(c['at'], float), c.get('radius', 60.0), np.random.default_rng(c.get('seed', 3))
    out = []
    for _ in range(4 * c.get('count', 25)):
        q = p + r * np.sqrt(rng.random()) * np.array([cos(t := rng.uniform(0, 2 * pi)), sin(t)])
        h = float(ground(*q))
        if h < 1.5 or any(hypot(*(q - np.array(o['center'][:2]))) < 16.0 for o in out):
            continue
        s, floors = rng.uniform(8, 14, 2), int(rng.integers(1, 5))
        out.append(box([*q, -h - 1.5 * floors + 0.8], [*s, 3.0 * floors + 1.6], float(rng.integers(4)) * 0.35, f'house_{int(rng.integers(4))}'))
        if len(out) >= c.get('count', 25):
            break
    return out


STRUCTURES = {'bridge': _bridge, 'port': _port, 'quay': _quay, 'pier': _pier, 'buoy': _buoy, 'lighthouse': _lighthouse,
              'wind_turbine': _wind_turbine, 'platform': _platform, 'pipeline': _pipeline, 'wreck': _wreck, 'net_pen': _net_pen,
              'crane': _crane, 'containers': _containers, 'warehouse': _warehouse, 'tanks': _tanks, 'town': _town}


def flat_area(c):
    """Area that a quay or a port needs flat: site, length, width and height, or None."""
    if c.get('type') not in ('quay', 'port'):
        return None
    c = {**({'height': 3.2, 'width': 150.0} if c['type'] == 'port' else {'height': 2.6, 'width': 25.0}), **c}
    return (*_site_of_quay(c), c['width'], c['height'])


# What the scene editor offers for every type: how it is placed, the settings with their defaults, and the
# values that differ from the defaults for a new one. Settings are (name, default or choices, unit, meaning).
_TURN = ('heading', 0.0, 'deg', 'Direction, clockwise from north')
_SEED = ('seed', 1, '', 'Another number gives another arrangement')
CATALOG = {
    'buoy': ('Sea marks', 'point', [('mark', list(SPOTS), '', 'Meaning after IALA, region A'), ('radius', 1.1, 'm', 'Radius of the float')], {}),
    'lighthouse': ('Sea marks', 'point', [('height', 20.0, 'm', 'Height of the light above the ground'), ('house', True, '', 'Small house beside the tower'), _TURN], {}),
    'breakwater': ('Coast', 'points', [('height', 3.0, 'm', 'Crest above the water'), ('width', 5.0, 'm', 'Width of the crest'), ('slope', 1.5, '', 'Horizontal over vertical')], {'width': 7, 'height': 4}),
    'town': ('Coast', 'point', [('radius', 60.0, 'm', 'Size'), ('count', 25, '', 'Number of houses'), _SEED], {}),
    'bridge': ('Harbor', 'line', [('style', ['girder', 'cable_stayed', 'suspension'], '', 'Type of bridge'), ('clearance', 14.0, 'm', 'Free height below the deck'), ('width', 12.0, 'm', 'Width of the deck'),
                                  ('tower', None, 'm', 'Height of the towers, empty for automatic'), ('piers', None, '', 'Number of piers of a girder bridge, empty for automatic'), ('traffic', 0.35, '', 'Share of the road with cars, 0 for none'),
                                  ('color', ['bridge_grey', 'bridge_red'], '', 'Color of a suspension bridge')],
               {'style': 'cable_stayed', 'clearance': 40, 'width': 20}),
    'port': ('Harbor', 'line', [('width', 150.0, 'm', 'From the quay to the fence'), ('land', ['right', 'left'], '', 'Side of the land, seen from the first point'), ('cranes', None, '', 'Number of quay cranes, empty for automatic'),
                                ('height', 3.2, 'm', 'Quay above the water'), ('color', ['crane_blue', 'crane_red', 'crane_yellow', 'crane_white'], '', 'Color of the cranes'), _SEED], {}),
    'quay': ('Harbor', 'line', [('width', 25.0, 'm', 'Width'), ('land', ['right', 'left'], '', 'Side of the land, seen from the first point'), ('height', 2.6, 'm', 'Above the water'), ('rails', None, 'm', 'Gauge of crane rails, empty for none')], {}),
    'pier': ('Harbor', 'line', [('width', 3.0, 'm', 'Width'), ('height', 1.8, 'm', 'Above the water'), ('spacing', 5.0, 'm', 'Distance of the piles')], {}),
    'crane': ('Harbor', 'point', [_TURN, ('lift', 30.0, 'm', 'Lift height'), ('reach', 38.0, 'm', 'Outreach over the water'), ('gauge', 18.0, 'm', 'Distance of the rails'), ('base', 2.6, 'm', 'Height of the rails above the water'),
                                  ('color', ['crane_blue', 'crane_red', 'crane_yellow', 'crane_white'], '', 'Color')], {}),
    'containers': ('Harbor', 'point', [_TURN, ('bays', 4, '', 'Containers in a row'), ('rows', 5, '', 'Rows'), ('tiers', 4, '', 'Highest stack'), ('base', 2.6, 'm', 'Ground above the water'), _SEED], {}),
    'warehouse': ('Harbor', 'point', [_TURN, ('color', ['cladding_white', 'cladding_grey', 'cladding_blue'], '', 'Color')], {}),
    'tanks': ('Harbor', 'point', [_TURN, ('radius', 11.0, 'm', 'Radius of a tank'), ('height', 14.0, 'm', 'Height'), ('along', 3, '', 'Tanks along'), ('across', 2, '', 'Tanks across')], {}),
    'wind_turbine': ('Offshore', 'point', [('hub_height', 90.0, 'm', 'Height of the hub'), ('rotor', 126.0, 'm', 'Rotor diameter'), ('rpm', 9.0, 'rpm', 'Speed of the rotor'), _TURN], {}),
    'platform': ('Offshore', 'point', [('size', 26.0, 'm', 'Side of the deck'), ('deck_height', 16.0, 'm', 'Deck above the water'), _TURN], {}),
    'net_pen': ('Offshore', 'point', [('radius', 12.5, 'm', 'Radius'), ('depth', 12.0, 'm', 'Depth of the net')], {}),
    'pipeline': ('Offshore', 'points', [('diameter', 0.6, 'm', 'Diameter')], {}),
    'wreck': ('Offshore', 'point', [('length', 38.0, 'm', 'Length of the ship'), ('beam', 7.5, 'm', 'Width'), ('heel', 25.0, 'deg', 'How far it leans over'), ('debris', 9, '', 'Pieces around it'), _TURN, _SEED], {}),
}
_MORE = {'lighthouse': ('bands', 'colors'), 'bridge': ('pier_radius', 'thickness', 'towers'), 'crane': ('hook', 'loaded', 'trolley'),
         'warehouse': ('base', 'size'), 'tanks': ('base',)}  # entries that the editor does not show
_PLACE = {'point': ('at',), 'line': ('from', 'to'), 'points': ('points',)}


def check_structure(entry):
    """Raises a ValueError when an entry of the list of structures has a wrong type, a wrong name or no place."""
    kind = entry.get('type') if isinstance(entry, dict) else None
    if kind not in CATALOG:
        raise ValueError(f"unknown structure '{kind}', available: {sorted(CATALOG)}")
    place = _PLACE[CATALOG[kind][1]]
    check(entry, ('type', 'name', 'seed', *place, *(v[0] for v in CATALOG[kind][2]), *_MORE.get(kind, ())), f'the structure {kind}', place)
