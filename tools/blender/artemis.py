"""Hull form of ARTEMIS 56, a motor yacht of 56 m. Our own preliminary design.

The hull is given by curves over the length and not by a table: the half breadth at the water, the keel, the flat of the keel, the fullness
of the sections, the deck edge and the sheer. A section below the water is a part of a superellipse
    y = flat + (water - flat) (1 - (1 - t)^n)^(1/n),   t from 0 at the keel to 1 at the water.
x goes forward from the transom, z up from the keel, y is the half breadth, in m. No Blender is needed here:

    python artemis.py artemis.stl      writes the closed hull for "oceantwin hull artemis.stl --draft 3.15"
"""
import math
import sys

LWL, DECK_STEM, T, HALF_WATER, HALF_DECK = 52.5, 53.35, 3.15, 5.05, 5.1
BULB_AFT, BULB_TIP, BULB_Z, BULB_WIDTH, BULB_HEIGHT = 48.40, 53.35, 1.45, .78, .98
FULLNESS = [(0, 4.05), (4, 3.90), (8, 3.65), (12, 3.32), (16, 2.96), (20, 2.56), (24, 2.13), (26.25, 1.90), (30.45, 1.81), (34, 1.71), (38, 1.57), (42, 1.39), (45, 1.25), (48, 1.12), (50.5, 1.04), (52.5, 1.)]


def between(x, table):
    for (a, p), (b, q) in zip(table, table[1:]):
        if x <= b:
            return p + (q - p) * max(x - a, 0) / (b - a)
    return table[-1][1]


def water(x):
    if x < 26.25:
        return HALF_WATER - (HALF_WATER - 4.35) * ((26.25 - x) / 26.25) ** 2.2
    if x <= 30.45:
        return HALF_WATER
    return max(HALF_WATER * (1 - (1 - (LWL - min(x, LWL)) / (LWL - 30.45)) ** 1.35), .02)


def keel(x):
    if x < 24:
        s = (24 - x) / 24
        return 2.5 * s * s * (3 - 2 * s)
    return 0. if x <= 38 else T * min((x - 38) / (LWL - 38), 1) ** 3.2


def flat(x):
    if x < 6:
        return 1.55 - .55 * x / 6
    if x < 24:
        return .42 + .63 * ((24 - x) / 18) ** 1.3
    return .42 if x <= 38 else .42 * (1 - min((x - 38) / (LWL - 38), 1)) ** 1.4


def deck(x):
    return HALF_DECK if x <= 23.35 else max(HALF_DECK * (1 - (1 - (DECK_STEM - min(x, DECK_STEM)) / 30) ** 2.6), .02)


def sheer(x):
    return 5.66 + 1.29 * max((x - 18) / (DECK_STEM - 18), 0) ** 2


def bulb(x):
    t = (2 * x - BULB_TIP - BULB_AFT) / (BULB_TIP - BULB_AFT)
    return math.sqrt(max(1 - t * t, 0))


def side(x, z):
    """Half breadth of the hull below the water."""
    k, y = keel(x), 0.
    if z > k and T - k > 1e-9:
        n = between(x, FULLNESS)
        y = min(flat(x) + (water(x) - flat(x)) * (1 - (1 - min((z - k) / (T - k), 1)) ** n) ** (1 / n), water(x))
    s = bulb(x)
    d = abs(z - BULB_Z) / (BULB_HEIGHT * s) if s > 1e-6 else 2
    return max(y, BULB_WIDTH * s * math.sqrt(1 - d * d)) if d < 1 else y


def section(x, low=26, high=8):
    """Points (x, y, z) from the keel to the edge of the deck. The stem above the water leans forward."""
    k, s = keel(x), bulb(x)
    bottom = min(k, BULB_Z - BULB_HEIGHT * s) if s > 1e-6 else k
    n = between(x, FULLNESS)
    out = [(x, 0., bottom)]
    if s > 1e-6:
        rise = [bottom + (T - bottom) * (1 - math.cos(math.pi / 2 * i / low)) if i < low else T for i in range(low + 1)]
    else:
        rise = [k + (T - k) * (1 - math.cos(math.pi / 2 * i / low) ** (2 / n)) if i < low else T for i in range(low + 1)]
        out.append((x, flat(x), bottom))
    for z in rise[1 if s <= 1e-6 else 0:]:
        out.append((x, side(x, z), z))
    top = x * DECK_STEM / LWL
    for i in range(1, high + 1):
        e = i / high
        X = x + (top - x) * e
        out.append((X, water(x) + (deck(top) - water(x)) * e ** .85, T + (sheer(top) - T) * e))
    return out


def stations(m=90):
    fore = [LWL * (.5 - .5 * math.cos(math.pi * i / m)) for i in range(m + 1)]
    return fore


def triangles():
    """The closed hull with its deck, both sides."""
    out = []

    def quad(a, b, c, d):  # starboard, seen from outside against the clock, and its mirror
        for t in ((a, b, c), (a, c, d)):
            out.append(t)
            out.append(tuple((p[0], -p[1], p[2]) for p in reversed(t)))

    rows = [section(x) for x in stations()]
    for p, q in zip(rows, rows[1:]):
        for i in range(len(p) - 1):
            quad(p[i], p[i + 1], q[i + 1], q[i])
        quad(p[-1], (p[-1][0], 0, p[-1][2]), (q[-1][0], 0, q[-1][2]), q[-1])  # deck
    for row, turn in ((rows[0], 1), (rows[-1], -1)):  # transom, and the bow where the bulb goes on
        for a, b in zip(row, row[1:]):
            c, d = (b[0], 0, b[2]), (a[0], 0, a[2])
            quad(*((a, d, c, b) if turn > 0 else (a, b, c, d)))
    # the bulb before the stem
    tip = [LWL + (BULB_TIP - LWL) * math.sin(math.pi / 2 * i / 12) for i in range(13)]
    ring = [[(x, BULB_WIDTH * bulb(x) * math.sin(math.pi * j / 24), BULB_Z - BULB_HEIGHT * bulb(x) * math.cos(math.pi * j / 24)) for j in range(25)] for x in tip]
    for p, q in zip(ring, ring[1:]):
        for i in range(24):
            quad(p[i], p[i + 1], q[i + 1], q[i])
    for a, b in zip(ring[0], ring[0][1:]):
        quad(a, (a[0], 0, a[2]), (b[0], 0, b[2]), b)
    return out


if __name__ == '__main__':
    from oceantwin_core.hullform import write_stl
    write_stl(sys.argv[1], triangles())
