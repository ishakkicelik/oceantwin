"""OceanTwin Engraved: the lettering of the instruments, drawn like the routed letters on ship's nameplates.

Every letter is a line that a round cutter follows, so all strokes have the same width and round ends.
    python tools/font/make_font.py
"""
from pathlib import Path

import numpy as np
from fontTools.fontBuilder import FontBuilder
from fontTools.pens.ttGlyphPen import TTGlyphPen
from shapely.geometry import LineString, Point
from shapely.ops import unary_union

OUT = Path(__file__).parents[2] / 'oceantwin_core/oceantwin_core/viewer/oceantwin.woff'
CAP, X, D, UNIT, STROKE = 7.0, 4.9, -2.0, 100, 0.92   # heights in cutter units, font units per unit, stroke width


def arc(cx, cy, rx, ry, a, b, n=22):
    t = np.radians(np.linspace(a, b, n))
    return [(cx + rx * np.cos(q), cy + ry * np.sin(q)) for q in t]


def ring(x0, x1, y0, y1, r):
    """Closed line with straight sides and round corners."""
    r = min(r, (x1 - x0) / 2, (y1 - y0) / 2)
    p = arc(x1 - r, y1 - r, r, r, 0, 90, 12) + arc(x0 + r, y1 - r, r, r, 90, 180, 12) + arc(x0 + r, y0 + r, r, r, 180, 270, 12) + arc(x1 - r, y0 + r, r, r, 270, 360, 12)
    return p + p[:1]


def glyphs():
    c, m = CAP, CAP / 2
    g = {}
    # Capitals: narrow, with flat sides, as on a nameplate
    g['A'] = 4.6, [[(0, 0), (2.3, c), (4.6, 0)], [(.82, 2.3), (3.78, 2.3)]]
    g['B'] = 4.2, [[(0, 0), (0, c), *arc(2.4, c - 1.65, 1.55, 1.65, 90, -90), (0, c - 3.3)], [(2.4, c - 3.3), *arc(2.35, 1.85, 1.85, 1.85, 90, -90), (0, 0)]]
    g['C'] = 4.3, [arc(2.15, c - 2.15, 2.15, 2.15, 25, 180) + arc(2.15, 2.15, 2.15, 2.15, 180, 335)]
    g['D'] = 4.4, [[(0, 0), (0, c), *arc(1.9, c - 2.5, 2.5, 2.5, 90, 0), *arc(1.9, 2.5, 2.5, 2.5, 0, -90), (0, 0)]]
    g['E'] = 3.7, [[(3.7, c), (0, c), (0, 0), (3.7, 0)], [(0, m + .2), (3.1, m + .2)]]
    g['F'] = 3.6, [[(3.6, c), (0, c), (0, 0)], [(0, m), (3.0, m)]]
    g['G'] = 4.4, [arc(2.2, c - 2.2, 2.2, 2.2, 30, 180) + arc(2.2, 2.2, 2.2, 2.2, 180, 360) + [(4.4, 3.1), (2.6, 3.1)]]
    g['H'] = 4.4, [[(0, 0), (0, c)], [(4.4, 0), (4.4, c)], [(0, m + .1), (4.4, m + .1)]]
    g['I'] = 0.0, [[(0, 0), (0, c)]]
    g['J'] = 3.2, [[(3.2, c), (3.2, 1.6), *arc(1.6, 1.6, 1.6, 1.6, 0, -160)]]
    g['K'] = 4.2, [[(0, 0), (0, c)], [(4.0, c), (0, 2.5)], [(1.45, 3.95), (4.2, 0)]]
    g['L'] = 3.5, [[(0, c), (0, 0), (3.5, 0)]]
    g['M'] = 5.4, [[(0, 0), (0, c), (2.7, 1.7), (5.4, c), (5.4, 0)]]
    g['N'] = 4.5, [[(0, 0), (0, c), (4.5, 0), (4.5, c)]]
    g['O'] = 4.5, [ring(0, 4.5, 0, c, 2.25)]
    g['P'] = 4.1, [[(0, 0), (0, c), *arc(2.15, c - 1.95, 1.95, 1.95, 90, -90), (0, c - 3.9)]]
    g['Q'] = 4.5, [ring(0, 4.5, 0, c, 2.25), [(2.7, 1.8), (4.7, -.45)]]
    g['R'] = 4.2, [[(0, 0), (0, c), *arc(2.2, c - 1.85, 1.85, 1.85, 90, -90), (0, c - 3.7)], [(2.2, c - 3.7), (4.2, 0)]]
    g['S'] = 4.0, [arc(2.0, c - 1.8, 1.95, 1.8, 28, 180, 18) + arc(2.0, c - 1.8, 1.95, 1.72, 180, 268, 10) + arc(2.0, 1.83, 2.0, 1.85, 88, -152, 30)]
    g['T'] = 4.4, [[(0, c), (4.4, c)], [(2.2, c), (2.2, 0)]]
    g['U'] = 4.4, [[(0, c), *arc(2.2, 2.2, 2.2, 2.2, 180, 360), (4.4, c)]]
    g['V'] = 4.6, [[(0, c), (2.3, 0), (4.6, c)]]
    g['W'] = 6.6, [[(0, c), (1.6, 0), (3.3, 5.6), (5.0, 0), (6.6, c)]]
    g['X'] = 4.4, [[(0, 0), (4.4, c)], [(0, c), (4.4, 0)]]
    g['Y'] = 4.4, [[(0, c), (2.2, 3.1), (4.4, c)], [(2.2, 3.1), (2.2, 0)]]
    g['Z'] = 4.2, [[(0, c), (4.2, c), (0, 0), (4.2, 0)]]
    # Small letters
    x, r = X, 1.85
    bowl = ring(0, 3.7, 0, x, r)
    g['a'] = 3.6, [ring(0, 3.6, 0, x, r), [(3.6, x), (3.6, 0)]]
    g['b'] = 3.7, [bowl, [(0, c), (0, 0)]]
    g['c'] = 3.4, [arc(1.85, x - r, r, r, 35, 180) + arc(1.85, r, r, r, 180, 325)]
    g['d'] = 3.7, [bowl, [(3.7, c), (3.7, 0)]]
    g['e'] = 3.7, [[(0, 2.55), (3.7, 2.55), *arc(1.85, x - r, r, r, 0, 180), *arc(1.85, r, r, r, 180, 325)]]
    g['f'] = 2.5, [[*arc(2.3, c - 1.4, 1.4, 1.4, 80, 180), (.9, 0)], [(0, x - .1), (2.3, x - .1)]]
    g['g'] = 3.7, [bowl, [(3.7, x), (3.7, D + 1.7), *arc(2.0, D + 1.7, 1.7, 1.7, 0, -140)]]
    g['h'] = 3.6, [[(0, c), (0, 0)], [(0, x - 1.8), *arc(1.8, x - 1.8, 1.8, 1.8, 180, 0), (3.6, 0)]]
    g['i'] = 0.0, [[(0, x), (0, 0)], [(0, c - .15), (0, c - .14)]]
    g['j'] = 1.3, [[(1.3, x), (1.3, D + 1.2), *arc(.1, D + 1.2, 1.2, 1.2, 0, -100)], [(1.3, c - .15), (1.3, c - .14)]]
    g['k'] = 3.3, [[(0, c), (0, 0)], [(3.1, x), (0, 1.8)], [(1.15, 2.95), (3.3, 0)]]
    g['l'] = 1.0, [[(0, c), (0, 1.0), *arc(1.0, 1.0, 1.0, 1.0, 180, 265)]]
    g['m'] = 5.8, [[(0, x), (0, 0)], [(0, x - 1.45), *arc(1.45, x - 1.45, 1.45, 1.45, 180, 0), (2.9, 0)], [(2.9, x - 1.45), *arc(4.35, x - 1.45, 1.45, 1.45, 180, 0), (5.8, 0)]]
    g['n'] = 3.6, [[(0, x), (0, 0)], [(0, x - 1.8), *arc(1.8, x - 1.8, 1.8, 1.8, 180, 0), (3.6, 0)]]
    g['o'] = 3.7, [bowl]
    g['p'] = 3.7, [bowl, [(0, x), (0, D)]]
    g['q'] = 3.7, [bowl, [(3.7, x), (3.7, D)]]
    g['r'] = 2.3, [[(0, x), (0, 0)], [(0, x - 1.7), *arc(1.7, x - 1.7, 1.7, 1.7, 180, 68)]]
    g['s'] = 3.2, [arc(1.6, x - 1.28, 1.5, 1.28, 28, 180, 16) + arc(1.6, x - 1.28, 1.5, 1.2, 180, 268, 8) + arc(1.6, 1.21, 1.6, 1.22, 88, -152, 26)]
    g['t'] = 2.5, [[(.9, c - .7), (.9, 1.3), *arc(2.2, 1.3, 1.3, 1.3, 180, 280)], [(0, x - .1), (2.4, x - .1)]]
    g['u'] = 3.6, [[(0, x), *arc(1.8, 1.8, 1.8, 1.8, 180, 360), (3.6, x)], [(3.6, x), (3.6, 0)]]
    g['v'] = 3.6, [[(0, x), (1.8, 0), (3.6, x)]]
    g['w'] = 5.4, [[(0, x), (1.35, 0), (2.7, 3.9), (4.05, 0), (5.4, x)]]
    g['x'] = 3.5, [[(0, 0), (3.5, x)], [(0, x), (3.5, 0)]]
    g['y'] = 3.6, [[(0, x), (1.85, 0)], [(3.6, x), (1.3, -1.45), *arc(.35, -1.0, 1.05, 1.0, -30, -95, 8)]]
    g['z'] = 3.3, [[(0, x), (3.3, x), (0, 0), (3.3, 0)]]
    # Figures: all of the same width, the zero with a slash like on instruments
    g['0'] = 4.0, [ring(0, 4.0, 0, c, 2.0)]
    g['1'] = 4.0, [[(.7, c - 1.5), (2.2, c), (2.2, 0)]]
    g['2'] = 4.0, [[*arc(2.0, c - 2.0, 2.0, 2.0, 165, -28, 26), (0, 0), (4.0, 0)]]
    g['3'] = 4.0, [[(.2, c), (3.8, c), (1.75, c - 2.75), *arc(1.85, 2.13, 2.12, 2.13, 90, -145, 30)]]
    g['4'] = 4.0, [[(2.8, c), (0, 1.9), (4.0, 1.9)], [(3.0, 3.6), (3.0, 0)]]
    g['5'] = 4.0, [[(3.6, c), (.45, c), (.15, 3.5), *arc(1.85, 2.2, 2.12, 2.2, 128, -145, 30)]]
    g['6'] = 4.0, [[(3.2, c), *arc(4.6, 2.2, 4.6, 5.2, 118, 176, 12), (0, 2.1)], ring(0, 4.0, 0, 4.1, 2.0)]
    g['7'] = 4.0, [[(0, c), (4.0, c), (1.4, 0)]]
    g['8'] = 4.0, [ring(.25, 3.75, c - 3.2, c, 1.6), ring(0, 4.0, 0, c - 3.2, 1.9)]
    g['9'] = 4.0, [[(.8, 0), *arc(-.6, 4.8, 4.6, 5.2, -62, -4, 12), (4.0, 4.9)], ring(0, 4.0, c - 4.1, c, 2.0)]
    dot = [(0, 0), (0, .01)]
    s = lambda q, a, b: [(u + a, v + b) for u, v in q]
    g['.'] = 0.0, [dot]
    g[','] = .3, [[(.3, .1), (0, -1.2)]]
    g[':'] = 0.0, [dot, s(dot, 0, 3.7)]
    g[';'] = .3, [[(.3, .1), (0, -1.2)], s(dot, .3, 3.7)]
    g['-'] = 2.4, [[(0, 2.7), (2.4, 2.7)]]
    g['\u2212'] = 3.4, [[(0, 3.2), (3.4, 3.2)]]
    g['\u2013'] = 3.6, [[(0, 2.7), (3.6, 2.7)]]
    g['+'] = 3.4, [[(0, 3.2), (3.4, 3.2)], [(1.7, 1.5), (1.7, 4.9)]]
    g['='] = 3.4, [[(0, 2.3), (3.4, 2.3)], [(0, 4.1), (3.4, 4.1)]]
    g['/'] = 3.2, [[(0, -.6), (3.2, c + .4)]]
    g['\\'] = 3.2, [[(0, c + .4), (3.2, -.6)]]
    g['|'] = 0.0, [[(0, -1.2), (0, c + .8)]]
    g['_'] = 4.0, [[(0, -1.0), (4.0, -1.0)]]
    g['('] = 1.5, [arc(4.2, 3.2, 4.2, 5.0, 130, 230)]
    g[')'] = 1.5, [arc(-2.7, 3.2, 4.2, 5.0, 50, -50)]
    g['['] = 1.4, [[(1.4, c + .7), (0, c + .7), (0, -1.0), (1.4, -1.0)]]
    g[']'] = 1.4, [[(0, c + .7), (1.4, c + .7), (1.4, -1.0), (0, -1.0)]]
    g['%'] = 5.8, [ring(0, 2.2, c - 2.9, c, 1.1), ring(3.6, 5.8, 0, 2.9, 1.1), [(.9, 0), (4.9, c)]]
    g['\u00b0'] = 1.8, [ring(0, 1.8, c - 1.8, c, .9)]
    g["'"] = 0.0, [[(0, c), (0, c - 1.6)]]
    g['\u2019'] = .4, [[(.4, c), (0, c - 1.5)]]
    g['"'] = 1.5, [[(0, c), (0, c - 1.6)], [(1.5, c), (1.5, c - 1.6)]]
    g['!'] = 0.0, [dot, [(0, c), (0, 2.1)]]
    g['?'] = 3.6, [[*arc(1.8, c - 1.8, 1.8, 1.8, 165, -60, 24), (1.8, 2.9), (1.8, 2.1)], s(dot, 1.8, 0)]
    g['*'] = 2.8, [[(1.4, c), (1.4, c - 2.9)], [(.15, c - .75), (2.65, c - 2.15)], [(2.65, c - .75), (.15, c - 2.15)]]
    g['#'] = 4.4, [[(1.0, 0), (1.8, c)], [(2.8, 0), (3.6, c)], [(0, 2.3), (4.2, 2.3)], [(.3, 4.7), (4.5, 4.7)]]
    g['&'] = 4.8, [[(4.7, 0), (1.05, 4.5), *arc(2.05, c - 1.35, 1.35, 1.35, 215, -35, 24), (.75, 3.0), *arc(1.75, 1.65, 1.75, 1.65, 125, 290, 18), (4.6, 3.1)]]
    g['<'] = 3.0, [[(3.0, 5.4), (0, 3.2), (3.0, 1.0)]]
    g['>'] = 3.0, [[(0, 5.4), (3.0, 3.2), (0, 1.0)]]
    g['\u00d7'] = 2.8, [[(0, 1.8), (2.8, 4.6)], [(0, 4.6), (2.8, 1.8)]]
    g['\u00b7'] = 0.0, [s(dot, 0, 3.0)]
    g['\u25b6'] = 3.8, [[(0, .6), (0, 6.2), (3.8, 3.4), (0, .6)]]
    g['\u2016'] = 2.0, [[(0, .6), (0, 6.2)], [(2.0, .6), (2.0, 6.2)]]
    # Turkish letters
    w, q = g['c'], [[(1.85, 0), (1.85, -.55), *arc(1.6, -1.35, .85, .8, 75, -120, 12)]]
    g['\u00e7'], g['\u00c7'] = (w[0], w[1] + q), (g['C'][0], g['C'][1] + [s(k, .3, 0) for k in q])
    g['\u015f'], g['\u015e'] = (3.2, g['s'][1] + [s(q[0], -.25, 0)]), (4.0, g['S'][1] + [s(q[0], .15, 0)])
    g['\u0131'], g['\u0130'] = (0.0, [[(0, x), (0, 0)]]), (0.0, g['I'][1] + [s(dot, 0, c + 1.7)])
    breve = arc(1.85, c + .5, 1.3, 1.3, 200, 340, 12)
    g['\u011f'], g['\u011e'] = (3.7, g['g'][1] + [breve]), (4.4, g['G'][1] + [s(breve, .35, 2.2)])
    for small, big in ('\u00f6\u00d6', '\u00fc\u00dc'):
        base = {'\u00f6': 'o', '\u00fc': 'u'}[small]
        g[small] = g[base][0], g[base][1] + [s(dot, .95, c - .15), s(dot, 2.75, c - .15)]
        g[big] = g[base.upper()][0], g[base.upper()][1] + [s(dot, 1.3, c + 1.7), s(dot, 3.1, c + 1.7)]
    return g


def outline(lines, width):
    parts = []
    for p in lines:
        p = [q for i, q in enumerate(p) if i == 0 or np.hypot(q[0] - p[i - 1][0], q[1] - p[i - 1][1]) > 1e-3]
        parts.append(Point(p[0]).buffer(width / 2 * 1.12, 10) if len(p) < 2 or LineString(p).length < .05
                     else LineString(p).buffer(width / 2, quad_segs=8))
    shape = unary_union(parts).simplify(.012)
    return list(shape.geoms) if hasattr(shape, 'geoms') else [shape]


def main():
    order, cmap, table, widths = ['.notdef', 'space'], {32: 'space', 160: 'space'}, {}, {'.notdef': (500, 0), 'space': (300, 0)}
    side = 0.78 + STROKE / 2
    for ch, (w, lines) in glyphs().items():
        name = f'uni{ord(ch):04X}'
        order.append(name)
        cmap[ord(ch)] = name
        pen = TTGlyphPen(None)
        shift = side + (1.0 if ch in "I|" else 0)
        full = w + 2 * shift
        if ch.isdigit():
            full = 4.0 + 2 * side
        for poly in outline(lines, STROKE):
            for k, line in enumerate([poly.exterior, *poly.interiors]):
                p = list(line.coords)[:-1]
                area = sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(p, p[1:] + p[:1]))
                if (area > 0) == (k == 0):
                    p.reverse()  # outer lines run clockwise in TrueType
                q = [(round((u + shift) * UNIT), round(v * UNIT)) for u, v in p]
                pen.moveTo(q[0])
                for u in q[1:]:
                    pen.lineTo(u)
                pen.closePath()
        table[name] = pen.glyph()
        widths[name] = (round(full * UNIT), 0)
    empty = TTGlyphPen(None).glyph()
    fb = FontBuilder(1000, isTTF=True)
    fb.setupGlyphOrder(order)
    fb.setupCharacterMap(cmap)
    fb.setupGlyf({'.notdef': empty, 'space': empty, **table})
    fb.setupHorizontalMetrics({n: (w, fb.font['glyf'][n].xMin if hasattr(fb.font['glyf'][n], 'xMin') else 0) for n, (w, _) in widths.items()})
    fb.setupHorizontalHeader(ascent=900, descent=-260)
    fb.setupNameTable({'familyName': 'OceanTwin Engraved', 'styleName': 'Regular'})
    fb.setupOS2(sTypoAscender=900, sTypoDescender=-260, usWinAscent=1000, usWinDescent=300, sCapHeight=700, sxHeight=490)
    fb.setupPost()
    fb.font.flavor = 'woff'
    OUT.parent.mkdir(exist_ok=True)
    fb.save(OUT)
    print(OUT, OUT.stat().st_size, 'bytes,', len(order), 'glyphs')


if __name__ == '__main__':
    main()
