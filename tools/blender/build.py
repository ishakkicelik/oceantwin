"""Builds the vehicle models of the viewer, RViz and Gazebo.

    blender -b --factory-startup -P build.py -- [--render FOLDER] [name ...]

All shapes are made here from dimensions, there are no imported meshes. The commercial vehicles were
drawn by eye from the photographs and dimensions on the pages of their makers. They are pictures of
the vehicles for the display, not drawings, and the physics does not use them.
Axes: x forward, y starboard, z down, origin as in the vehicle files (for ships on the still water).
"""
import json
import math
import pathlib
import random
import struct
import sys

import bpy
from mathutils import Matrix, Vector

sys.path.insert(0, str(pathlib.Path(__file__).parent))
import shapes  # noqa: E402
from shapes import (MOVING, PARTS, PALETTE, add, airfoil, ball, basis, fin, hull, lathe, loft, plate, propeller, pydata, rail,  # noqa: E402,F401
                    reset, rod, slab, stick, text, thruster, tube, turned, upright)

OUT = pathlib.Path(__file__).resolve().parents[2] / 'oceantwin_core' / 'oceantwin_core' / 'viewer' / 'models'
MARKS = []  # lamps and the eye of the onboard camera
PALETTE.update({
    'rov_blue': ((.085, .32, .78), 0, .38), 'prop_blue': ((.012, .06, .25), 0, .3), 'otter_orange': ((.82, .17, .012), 0, .4),
    'deck_white': ((.70, .71, .70), 0, .5), 'antenna_white': ((.74, .72, .66), 0, .4), 'remus_yellow': ((.84, .58, .012), 0, .3),
    'remus_orange': ((.80, .10, .012), 0, .42), 'wire_red': ((.55, .02, .015), 0, .5), 'wire_blue': ((.03, .22, .60), 0, .5), 'wire_white': ((.7, .7, .68), 0, .5),
    'hull_orange': ((.74, .115, .010), 0, .34), 'hull_blue': ((.010, .050, .145), 0, .34), 'hull_teal': ((.008, .115, .135), 0, .3),
    'super_white': ((.74, .75, .74), 0, .36), 'hatch': ((.17, .055, .04), 0, .6), 'chain': ((.06, .055, .05), .6, .6), 'boat_orange': ((.80, .16, .01), 0, .4),
    'ice_red': ((.42, .014, .020), 0, .38), 'ice_dark': ((.040, .032, .034), 0, .55), 'ice_deck': ((.115, .150, .135), 0, .7), 'ice_teal': ((.030, .20, .23), 0, .4),
    'floe_snow': ((.80, .84, .87), 0, .75), 'floe_side': ((.34, .60, .68), 0, .28), 'floe_under': ((.20, .42, .47), 0, .4),
    'funnel_blue': ((.012, .075, .25), 0, .36), 'glow': ((1., .86, .62), 0, .4, 1.6)})


def soft(points, r, n=5):
    """Polygon with rounded corners. r is one radius or one for each corner."""
    out, m = [], len(points)
    for i, p in enumerate(points):
        a, b, p = Vector(points[i - 1]), Vector(points[(i + 1) % m]), Vector(p)
        u, v = (a - p), (b - p)
        q = min(r[i] if isinstance(r, (list, tuple)) else r, .49 * u.length, .49 * v.length)
        if q < 1e-6:
            out.append(tuple(p))
            continue
        s, e = p + u.normalized() * q, p + v.normalized() * q
        for k in range(n + 1):
            t = k / n
            out.append(tuple((1 - t) ** 2 * s + 2 * t * (1 - t) * p + t * t * e))
    return out


def ring(x, y, r, n=32):
    return [(x + r * math.cos(2 * math.pi * k / n), y + r * math.sin(2 * math.pi * k / n)) for k in range(n)]


def level(z):
    """Horizontal plane at the depth z: first axis x, second axis y."""
    return Matrix.Translation((0, 0, z))


def across(x):
    """Cross section plane: first axis y, second axis z."""
    return Matrix(((0, 0, 1, x), (1, 0, 0, 0), (0, 1, 0, 0), (0, 0, 0, 1)))


def lamp(o):
    MARKS.append((Vector(o), {'lamp': 1}))


def eye(o, **k):
    MARKS.append((Vector(o), {'eye': 1, **k}))


def turning(parts, origin, axis, command, gain=1.):
    MOVING.append({'parts': parts, 'origin': Vector(origin), 'extras': {'turn': command, 'axis': list(axis), 'gain': gain}})


def smooth(a, b, x):
    t = min(max((x - a) / (b - a), 0), 1)
    return t * t * (3 - 2 * t)


# ---------------------------------------------------------------- BlueROV2 Heavy
def light(o, s=1):
    """Small dive light that points forward."""
    o = Vector(o)
    lathe(o, (1, 0, 0), [(-.030, 0), (-.030, .013), (-.026, .0165), (.004, .0165), (.006, .0195), (.020, .0195), (.022, .0185), (.022, .015)], 'hdpe_black', 32)
    for x in (-.018, -.012, -.006):
        lathe(o, (1, 0, 0), [(x - .0014, .0165), (x - .0014, .0178), (x + .0014, .0178), (x + .0014, .0165)], 'hdpe_black', 32)
    lathe(o, (1, 0, 0), [(.0165, .0065), (.0205, .015), (.0215, .0175), (.0235, .0175), (.0235, .015)], 'aluminium', 32)
    lathe(o, (1, 0, 0), [(.0168, 0), (.0168, .0066)], 'led', 16)
    for k in range(6):
        t = math.pi * k / 3
        rod(o + Vector((.0225, .0168 * math.cos(t), .0168 * math.sin(t))), o + Vector((.0245, .0168 * math.cos(t), .0168 * math.sin(t))), .0014, 'steel', 8)
    lathe(o, (1, 0, 0), [(-.046, 0), (-.046, .0060), (-.044, .0072), (-.030, .0072)], 'wire_blue', 16)
    slab(o + Vector((-.008, -s * .018, .004)), (.018, .014, .018), 'hdpe_black', .003)


def bluerov2_heavy():
    bluerov2(True)


def bluerov2(heavy=False):
    """With six thrusters, or with eight as the Heavy."""
    top, black = -.127, 'hdpe_black'
    for s in (-1, 1):
        # Side plates, a little wider at the bottom
        side = Matrix.Translation((0, s * .1605, 0)) @ Matrix.Rotation(-s * .06, 4, 'X') @ upright(0)
        outline = soft([(-.2285, top), (.2285, top), (.2285, -.062), (.186, .020), (.200, .120), (-.200, .120), (-.186, .020), (-.2285, -.062)], [.016, .016, .03, .05, .018, .018, .05, .03])
        holes = [soft([(.012, -.026), (.158, -.026), (.150, .030), (.164, .092), (.012, .092)], .014), soft([(-.012, -.026), (-.158, -.026), (-.150, .030), (-.164, .092), (-.012, .092)], .014)]
        holes += [soft([(x - .035, -.108), (x + .035, -.108), (x + .035, -.098), (x - .035, -.098)], .0045) for x in (-.13, 0, .13)]
        plate(outline, holes, .0125, black, side, .0012)
        for x in (-.205, -.07, .07, .205):
            for z in (-.052,):
                rod((x, s * .1705, z), (x, s * .1735, z), .0048, 'steel', 12)
        for x in (-.17, 0, .17):
            rod((x, s * .174, .106), (x, s * .1775, .106), .0048, 'steel', 12)
        # Foam under blue covers, in two pieces
        for x, long in ((0, .436),) if heavy else ((.130, .172), (-.143, .150)):
            slab((x, s * .1035, -.0505), (long, .101, .012), black, .003)
        for x, long in ((.138, .160), (-.0815, .275)) if heavy else ((.133, .166), (-.1435, .149)):
            slab((x, s * .1030, -.0905), (long, .099, .070), 'rov_blue', .021, segments=6, taper=(.985, .93), angle=50)
        for x in (.150, .020, -.120) if heavy else (.150, -.140):
            for q in ((-.020, .020) if x != .020 else (0,)):
                for k in (-1, 0, 1):
                    slab((x + k * .0052, s * .1030 + q, -.1254), (.0022, .017, .0012), 'text_dark', .0003)
        if heavy:  # guards around the outer thrusters
            out = soft([(.206, s * .158), (.196, s * .240), (.150, s * .2870), (-.150, s * .2870), (-.196, s * .240), (-.206, s * .158)], [.004, .05, .05, .05, .05, .004], 8)
            gap = soft([(.056, s * .176), (.049, s * .200), (.062, s * .262), (-.062, s * .262), (-.049, s * .200), (-.056, s * .176)], [.006, .02, .014, .014, .02, .006])
            plate(out, [ring(.12, s * .218, .0515, 40), ring(-.12, s * .218, .0515, 40), gap], .011, black, level(-.040), .0014)
            tube([(.0, s * .172, .100), (.0, s * .255, -.02), (.0, s * .274, -.036)], .0055, black, smooth=False)
            for x in (-.12, .12):
                thruster((x, s * .218, -.045), (0, 0, 1), .0435, {(1, 1): 4, (1, -1): 5, (-1, 1): 6, (-1, -1): 7}[(1 if x > 0 else -1, s)], blade='prop_blue')
                tube([(x, s * .206, -.012), (x * .86, s * .19, .01), (x * .7, s * .15, .0), (-.10, s * .09, -.02), (-.165, s * .03, -.05)], .0030, 'cable')
        else:  # one vertical thruster between the foam blocks
            thruster((-.0094, s * .1109, -.0668), (0, 0, 1), .0435, 4 if s > 0 else 5, blade='prop_blue')
            tube([(-.0094, s * .099, -.040), (-.06, s * .085, -.03), (-.165, s * .03, -.05)], .0030, 'cable')
        for f in (-1, 1):
            o = (.15 * f, s * .103, .006) if heavy else (.137 if f > 0 else -.150, s * .0865, .0217)
            axis = (.7071 * f, -.7071 * s, 0) if heavy else (-.669 * f, .743 * s, 0)  # 48 deg
            thruster(o, axis, .0435, {(1, 1): 0, (1, -1): 1, (-1, 1): 2, (-1, -1): 3}[(f, s)], blade='prop_blue')
            rod((*o[:2], -.035 if heavy else -.022), (*o[:2], -.046), .016, black, 16)
        if heavy:
            light((.208, s * .189, -.100), s)
        light((.176, s * .150, .052) if heavy else (.205, s * .142, .060), s)
        slab((0, s * .152, .1235), (.150, .030, .010), 'aluminium', .002)  # ballast
        slab((.150, s * .150, .1225), (.050, .028, .008), 'aluminium', .002)
    for x in (.182, -.182):
        slab((x, 0, .096), (.012, .322, .022), black, .003)
    plate(soft([(-.19, -.150), (.19, -.150), (.19, .150), (-.19, .150)], .01), [soft([(x - .052, y - .055), (x + .052, y - .055), (x + .052, y + .055), (x - .052, y + .055)], .012) for x in (-.122, 0, .122) for y in (-.072, .072)], .0065, black, level(.112), .001)
    for x in (.10, -.10):  # cradle of the two tubes
        plate(soft([(-.150, -.040), (.150, -.040), (.150, -.018), (.062, .012), (.056, .070), (-.056, .070), (-.062, .012), (-.150, -.018)], .008), [ring(0, .037, .0455, 40)], .010, black, across(x), .001)
    # Electronics tube with dome
    z = -.0680
    lathe((0, 0, z), (1, 0, 0), [(-.150, .0572), (.128, .0572)], 'acrylic', 64)
    lathe((0, 0, z), (1, 0, 0), [(-.150, .0540), (.128, .0540)], 'acrylic', 64)
    lathe((.112, 0, z), (1, 0, 0), [(0, .0530), (0, .0590), (.012, .0590), (.012, .0610), (.024, .0610), (.024, .0600), (.027, .0600), (.027, .0500), (.020, .0490)], black, 64)
    lathe((-.150, 0, z), (1, 0, 0), [(-.022, 0), (-.022, .0585), (-.020, .0605), (-.008, .0605), (-.008, .0590), (.012, .0590), (.012, .0530)], black, 64)
    dome = [(.139 + .0490 * math.sin(math.pi / 2 * k / 14), .0490 * math.cos(math.pi / 2 * k / 14)) for k in range(15)]
    lathe((0, 0, z), (1, 0, 0), dome, 'acrylic', 64, angle=60)
    for k in range(6):
        t = math.pi * (k + .5) / 3
        o = Vector((.139, .0552 * math.cos(t), z + .0552 * math.sin(t)))
        rod(o, o + Vector((.0035, 0, 0)), .0030, 'steel', 6)
    slab((-.010, 0, z + .010), (.250, .086, .0025), 'plastic_dark', .0008)  # boards on their tray
    slab((.030, -.012, z + .004), (.085, .056, .0016), 'board', .0004)
    for x, y, a, b, h in ((.045, -.012, .015, .015, .003), (.012, .000, .012, .012, .002), (.062, .006, .014, .013, .013), (.062, -.012, .014, .013, .013), (-.002, -.028, .012, .006, .005)):
        slab((x, y, z + .003 - h / 2), (a, b, h), 'steel' if h > .01 else 'text_dark', .0004)
    slab((-.075, .014, z + .002), (.078, .044, .012), 'plastic_dark', .002)
    slab((-.075, .014, z - .0045), (.060, .030, .0012), 'text_white', .0003)
    rng = random.Random(4)
    for k in range(18):
        a = Vector((rng.uniform(-.12, -.04), rng.uniform(-.03, .03), z + rng.uniform(-.012, .004)))
        b = Vector((rng.uniform(-.03, .07), rng.uniform(-.035, .035), z + rng.uniform(-.006, .004)))
        m = .5 * (a + b) + Vector((rng.uniform(-.02, .02), rng.uniform(-.018, .018), rng.uniform(-.034, -.014)))
        tube([a, a.lerp(m, .6) + Vector((0, 0, -.008)), m, b.lerp(m, .5), b], .00105, rng.choice(('wire_blue', 'wire_blue', 'wire_white', 'wire_red', 'text_dark')), resolution=4)
    slab((.128, 0, z), (.004, .062, .062), 'text_dark', .001)  # camera on its tilt mount
    slab((.136, 0, z), (.010, .034, .034), 'plastic_dark', .002)
    lathe((.140, 0, z), (1, 0, 0), [(0, .0140), (.012, .0135), (.022, .0110), (.024, .0100), (.022, .0080)], 'text_dark', 32)
    lathe((.140, 0, z), (1, 0, 0), [(.021, 0), (.0235, .0040), (.0215, .0082)], 'lens', 24)
    eye((.20, 0, z))
    # Battery tube
    z = .037
    lathe((0, 0, z), (1, 0, 0), [(-.150, .0440), (.140, .0440)], 'hdpe_black', 48)
    for x, d in ((.128, 1), (-.140, -1)):
        lathe((x, 0, z), (d, 0, 0), [(-.008, .0440), (-.008, .0480), (.010, .0480), (.012, .0465), (.012, 0)], black, 48)
        for k in range(8):
            t = math.pi * (k + .5) / 4
            o = Vector((x + d * .008, .0475 * math.cos(t), z + .0475 * math.sin(t)))
            rod(o - Vector((d * .010, 0, 0)), o + Vector((d * .004, 0, 0)), .0055, black, 12)
            rod(o + Vector((d * .004, 0, 0)), o + Vector((d * .0065, 0, 0)), .0028, 'steel', 6)
    # Cable glands at the rear, tether
    for k in range(14):
        r, t = (.040, 2 * math.pi * k / 10) if k < 10 else (.017, 2 * math.pi * (k - 10) / 4 + .4)
        o = Vector((-.172, r * math.cos(t), -.068 + r * math.sin(t)))
        rod(o, o - Vector((.006, 0, 0)), .0078, 'wire_red' if k == 3 else 'wire_blue' if k % 4 == 1 else black, 6)
        rod(o - Vector((.006, 0, 0)), o - Vector((.014, 0, 0)), .0048, black, 12)
        if k % 2 == 0:
            tube([o - Vector((.010, 0, 0)), o - Vector((.036, 0, -.004)), (-.196, o.y * 1.8, o.z + .045), (-.160, o.y * 2.1, .055)], .0026, 'cable')
    tube([(-.182, .012, -.082), (-.225, .012, -.086), (-.262, .010, -.102), (-.300, .006, -.128), (-.345, .0, -.158)], .0038, 'tether')


# ---------------------------------------------------------------- Otter
def gnss(o, h, r=.072):
    x, y, z = o
    rod((x, y, z), (x, y, z - h), .013, 'steel_dark', 16)
    rod((x, y, z - .012), (x, y, z - .022), .022, 'text_dark', 16)
    lathe((x, y, z - h), (0, 0, -1), [(-.006, 0), (-.004, .026), (.010, .058), (.020, .97 * r), (.025, r), (.030, .97 * r), (.041, .70 * r), (.048, .36 * r), (.050, 0)], 'antenna_white', 40, angle=50)


def otter():
    X, Z = (lambda p: (394.5 - p) * .002853), (lambda p: (p - 335) * .002673)  # from the side view on the page of the maker
    keel = [(44, 299), (62, 311), (100, 332), (150, 352), (200, 367), (260, 378), (330, 384), (430, 385), (500, 378), (580, 357), (640, 340), (700, 326), (738, 318)]
    deck = [(44, 291), (56, 272), (66, 263), (100, 262), (200, 262), (400, 263), (640, 266), (738, 274)]

    def at(line, p):
        for (a, u), (b, v) in zip(line, line[1:]):
            if p <= b:
                return u + (v - u) * (p - a) / (b - a)
        return line[-1][1]
    bow = {}
    for s in (-1, 1):
        S = []
        stations = [44, 47, 52, 58, 66, 80, 100, 130, 170, 220, 280, 350, 430, 510, 580, 640, 690, 725, 738]
        for p in stations:
            k, d = Z(at(keel, p)), Z(at(deck, p))
            f = min(1, max(0, (p - 40) / 150)) ** .55 * (1 - .22 * smooth(480, 740, p))  # width along the length
            bow[p] = .532 - .085 * (1 - f)
            out, inn, mid = .532 - .085 * (1 - f), .532 - .085 * (1 - f) - .262 * f, .440
            sec = []
            for i in range(9):  # outer side: flat, then to the keel
                t = i / 8
                sec.append((out + (mid - out) * t ** 2.6, d + .012 + (k - d - .012) * t ** .85))
            for i in range(1, 9):
                t = i / 8
                sec.append((mid + (inn - mid) * (1 - (1 - t) ** 2.0), k + (d + .012 - k) * t ** 1.25))
            sec += [(inn + .010 * f, d), (out - .010 * f, d)]
            S.append([(X(p), s * y, z) for y, z in sec])
        loft(S, 'hdpe_black', angle=40)
        # Rubbing strip, towing eyes and lifting eyes
        for p, q in ((80, 80), (706, 690)):
            rod((X(p), s * (bow[q] + .003), Z(285)), (X(p), s * (bow[q] - .03), Z(285)), .016, 'steel', 20)
        for p in (160, 598):
            tube([(X(p) - .02, s * .43, Z(262)), (X(p) - .012, s * .43, Z(248)), (X(p) + .012, s * .43, Z(248)), (X(p) + .02, s * .43, Z(262))], .005, 'steel')
        # Orange side cover, leaning inwards
        A = [(195, 247), (300, 265), (570, 265), (570, 211), (215, 211)]
        lean = lambda z: .518 + (z - Z(265)) / (Z(211) - Z(265)) * (.335 - .518)  # noqa: E731
        P = [(X(p), s * lean(Z(q)), Z(q)) for p, q in A]
        n = Vector((0, s * .58, -.81)) * .006
        v = [Vector(p) + n for p in P] + [Vector(p) - n * 2.5 for p in P]
        m = len(P)
        pydata('cover', v, [tuple(range(m)), tuple(range(2 * m - 1, m - 1, -1))] + [(i, (i + 1) % m, m + (i + 1) % m, m + i) for i in range(m)], 'otter_orange', bevel=.004)
        slope = Matrix(((s, 0, 0), (0, -.81 * s * s * 1, s * .58), (0, -.585 * 1, -.81))) if False else None  # noqa: F841
        up = Vector((0, -s * .787, -.617)).normalized()
        right = Vector((s * 1., 0, 0)) if s > 0 else Vector((-1., 0, 0))
        right = Vector((s, 0, 0))
        text('OTTER', Vector((X(470), s * lean(Z(238)), Z(238))) + n * 1.15, .085, 'text_white', R=Matrix((right, up, right.cross(up))).transposed())
        for p in (208, 556):
            q = Vector((X(p), s * lean(Z(232)), Z(232))) + n
            slab(q + n, (.020, .020, .045), 'text_dark', .003, turned(roll=s * .9))
        # End frames of the cover
        slab((X(578), s * .425, Z(238)), (.040, .20, .090), 'plastic_dark', .006, turned(roll=s * .62))
        slab((X(200), s * .420, Z(243)), (.105, .20, .030), 'plastic_dark', .006, turned(roll=s * .62))
        for k in range(4):  # handles and latches on the deck
            x = X(250 + 95 * k)
            tube([(x - .02, s * .315, Z(209)), (x - .016, s * .315, Z(200)), (x + .016, s * .315, Z(200)), (x + .02, s * .315, Z(209))], .004, 'text_dark')
        # Thruster on a tube through the hull, with its guard
        o = Vector((X(690), s * .395, Z(392)))
        rod((X(672), s * .395, Z(392)), (X(672), s * .395, Z(192)), .013, 'steel', 20)
        lathe(o, (1, 0, 0), [(-.010, .018), (.0, .026), (.030, .0320), (.120, .0320), (.150, .024), (.165, .010), (.168, 0)], 'hdpe_black', 32, angle=45)
        propeller(o - Vector((.030, 0, 0)), (1, 0, 0), .090, .020, 2, 'otter_orange', 'otter_orange', pitch=.8, spin=0 if s < 0 else 1, rate=.28, area=.40, skew=.7, hand=s)
        for y in (-.055, .055):
            a, b, c, d = [(X(p), s * .43 + y, Z(q)) for p, q in ((582, 352), (712, 440), (744, 440), (735, 272))]
            for p, q in ((a, b), (b, c), (c, d), (b, (X(728), s * .43 + y, Z(300)))):
                rod(p, q, .0075, 'hdpe_black', 8)
        for p, q in ((712, 440), (744, 440)):
            rod((X(p), s * .43 - .055, Z(q)), (X(p), s * .43 + .055, Z(q)), .0075, 'hdpe_black', 8)
        rod((X(672), s * .395, Z(192)), (X(672), s * .395, Z(178)), .017, 'text_dark', 16)
        tube([(X(672), s * .395, Z(180)), (X(668), s * .395, Z(166)), (X(652), s * .38, Z(166)), (X(642), s * .36, Z(185)), (X(640), s * .33, Z(240)), (X(610), s * .28, Z(250))], .0065, 'cable')
    # Bridge deck between the hulls
    slab((X(395), 0, Z(214)), (1.00, .66, .012), 'deck_white', .003)
    slab((X(395), 0, Z(232)), (.98, .60, .080), 'plastic_dark', .012)
    for x in (X(300), X(480)):
        slab((x, 0, Z(210.9)), (.006, .62, .004), 'text_dark', .001)
    slab((X(395), 0, Z(210.9)), (.98, .006, .004), 'text_dark', .001)
    for p, y in ((262, 0), (540, .20), (540, -.20), (330, .22), (330, -.22)):
        rod((X(p), y, Z(211)), (X(p), y, Z(199 if y == 0 else 204)), .040 if y == 0 else .020, 'text_dark', 28)
    # Cross beams at the bow and the stern: low in the middle, up to the hulls
    for p, d in ((120, 1), (690, -1)):
        for s in (-1, 1):
            tube([(X(p), 0, Z(217)), (X(p), s * .12, Z(217)), (X(p) - d * .10, s * .36, Z(222)), (X(p) - d * .16, s * .43, Z(258))], .027, 'plastic_dark', smooth=False)
            slab((X(p) - d * .15, s * .43, Z(256)), (.10, .075, .040), 'plastic_dark', .008)
        slab((X(p), 0, Z(217)), (.10, .26, .055), 'plastic_dark', .010)
        slab((X(p) - d * .15, 0, Z(217)), (.34, .075, .045), 'plastic_dark', .008)
        gnss((X(p), 0, Z(208)), .075)
    # Mast: two leaning plates and a head with camera, lights and antennas
    for s in (-1, 1):
        P = soft([(X(362), Z(208)), (X(414), Z(208)), (X(400), Z(180)), (X(432), Z(120)), (X(402), Z(120))], .010)
        H = soft([(X(381), Z(200)), (X(400), Z(200)), (X(393), Z(184))], .004)
        M = Matrix(((1, 0, 0, 0), (0, s * .52, -1, 0), (0, 1, 0, 0), (0, 0, 0, 1)))
        M[1][3] = s * (.325 - .52 * Z(208))
        M[1][1] = s * .52
        plate(P, [H], .016, 'plastic_dark', M, .001)
        lathe((X(462), s * .215, Z(126)), (0, s, 0), [(-.02, 0), (-.02, .022), (.004, .022), (.014, .017), (.019, 0)], 'lamp_green' if s > 0 else 'lamp_red', 24)
        rod((X(468), s * .11, Z(118)), (X(468), s * .11, Z(66)), .013, 'paint_grey', 16)
    slab((X(437), 0, Z(121)), (.335, .420, .016), 'plastic_dark', .006)
    slab((X(458), 0, Z(138)), (.175, .330, .080), 'text_dark', .012)
    for y in (-.10, -.05, 0, .05, .10):
        rod((X(485), y, Z(140)), (X(498), y, Z(140)), .015, 'steel_dark', 16)
    lathe((X(425), 0, Z(104)), (1, 0, 0), [(-.05, 0), (-.05, .032), (.04, .036), (.05, .030), (.05, .022)], 'plastic_dark', 32)  # camera
    lathe((X(425), 0, Z(104)), (1, 0, 0), [(.047, 0), (.051, .012), (.048, .023)], 'lens', 24)
    for s in (-1, 1):
        tube([(X(412), s * .125, Z(118)), (X(411), s * .095, Z(92)), (X(411), s * .035, Z(60)), (X(411), 0, Z(56))], .0060, 'antenna_white')
        tube([(X(411), s * .10, Z(96)), (X(411), s * .03, Z(84)), (X(411), 0, Z(82))], .0050, 'antenna_white')
    lathe((X(323), 0, Z(208)), (0, 0, -1), [(0, .018), (.03, .017), (.05, .009), (.10, .006), (.105, 0)], 'text_dark', 16)
    rod((X(323), 0, Z(180)), (X(323), 0, Z(36)), .0022, 'text_dark', 8)
    eye((X(395), 0, Z(104)))


# ---------------------------------------------------------------- torpedo shapes
def tail(R, L, mat, tip_mat, x0, chord, span, blade, hub, prop_mat, rate, blades=3):
    for d, command, axis in (((0, 0, -1), 0, (0, 0, 1)), ((0, 0, 1), 0, (0, 0, 1)), ((0, 1, 0), 1, (0, 1, 0)), ((0, -1, 0), 1, (0, 1, 0))):
        g, d = [], Vector(d)
        o = Vector((x0, 0, 0)) + d * R * .42
        fin(o + Vector((chord * .45, 0, 0)), chord, span, chord * .62, chord * .34, d, .13, mat if d.z >= 0 or tip_mat is None else tip_mat, group=g)
        rod(o - d * .1 * span, o + d * .12 * span, chord * .10, 'steel', 12, group=g)
        turning(g, o, axis, command, 1. if command else -1.)  # to starboard and down for a positive angle
    propeller((-L / 2 - hub * 1.1, 0, 0), (-1, 0, 0), blade, hub, blades, prop_mat, prop_mat, pitch=.9, spin=2, rate=rate, area=.42, skew=.55)


def body_line(L, R, nose, aft, end, power, n=30):
    """Profile of a torpedo from the stern to the nose."""
    out = [(-L / 2, 0), (-L / 2, end * R)]
    out += [(-L / 2 + aft * t, R * (end + (1 - end) * math.sin(t * math.pi / 2) ** 1.1)) for t in (k / n for k in range(1, n + 1))]
    out += [(L / 2 - nose + nose * t, R * max(1 - t ** power, 0) ** .5) for t in (k / n for k in range(n + 1))]
    return out


def remus100():
    L, R = 1.6, .095
    X = lambda s: L * (.5 - s)  # noqa: E731  s: 0 nose, 1 tail
    P = body_line(L, R, .075, .42, .24, 3.2)
    cuts = [.030, .245, .660, .725, .740, .868]
    names = ['paint_white', 'hdpe_black', 'remus_yellow', 'remus_yellow', 'remus_yellow', 'paint_white', 'hdpe_black']
    pts = []
    for (a, r), (b, q) in zip(P, P[1:]):  # rings at the borders of the colors
        pts.append((a, r))
        for c in sorted((X(c) for c in cuts), key=lambda x: x):
            if a + 1e-6 < c < b - 1e-6:
                pts.append((c, r + (q - r) * (c - a) / (b - a)))
    pts.append(P[-1])
    mats = [names[sum(X(c) > .5 * (a[0] + b[0]) for c in cuts)] for a, b in zip(pts, pts[1:])]
    lathe((0, 0, 0), (1, 0, 0), pts, mats, 64, angle=40)
    for c in (.245, .660, .725):
        lathe((X(c), 0, 0), (1, 0, 0), [(-.002, R * .97), (-.0012, R * 1.004), (.0012, R * 1.004), (.002, R * .97)], 'text_dark', 64)
    lathe((X(.0), 0, 0), (1, 0, 0), [(-.02, .030), (.004, .030), (.007, .026), (.007, 0)], 'paint_white', 32)
    for d in (-1, 1):  # current profiler: four transducers, up and down
        for dx in (-.034, .034):
            for y in (-.034, .034):
                a = math.asin(y / R)
                n = Vector((0, math.sin(a), d * math.cos(a)))
                o = Vector((X(.205) + dx, 0, 0)) + n * (R - .003)
                lathe(o, n, [(-.004, .0300), (.0022, .0300), (.0034, .0285), (.0034, 0)], 'remus_orange', 32)
        rod((X(.205), 0, d * R * .98), (X(.205), 0, d * (R + .004)), .008, 'text_dark', 16)
    # Latches, handles, labels
    for c in (.085, .165, .675, .715):
        for s in (-1, 1):
            a = s * .42
            n = Vector((0, math.sin(a), -math.cos(a)))
            slab(Vector((X(c), 0, 0)) + n * (R + .004), (.022, .014, .010), 'steel', .002, turned(roll=a))
    for c in (.125, .695):
        slab((X(c), 0, -R - .004), (.10, .020, .006), 'text_dark', .002)
    for c in (.40, .56):
        g = lathe((X(c), 0, -R + .012), (0, 0, -1), [(0, .034), (.0130, .030), (.0145, .022), (.0145, 0)], 'text_dark', 32)
        for v in g.data.vertices:
            v.co.y *= .42
    # Sail with the navigation transducer and antennas
    S = []
    for z, k in ((-R + .010, 1), (-R - .020, 1), (-R - .052, .94), (-R - .060, .82)):
        S.append([(X(.625) + (x + .5) * .115 * k, y * k * 1.0, z) for x, y in ((a / 1., b * .55) for a, b in airfoil(1., .30, 12))])
    for q in S:
        for i, p in enumerate(q):
            q[i] = (p[0], p[1] * .115 / 1. * 1.5, p[2])
    loft(S, 'remus_orange', angle=45)
    rod((X(.655), 0, -R), (X(.655), 0, -R - .150), .0035, 'text_dark', 10)
    for s in (-1, 1):  # side-scan sonar
        a = s * 1.95
        n = Vector((0, math.sin(a), -math.cos(a)))
        slab(Vector((X(.52), 0, 0)) + n * (R + .003), (.46, .026, .012), 'text_dark', .003, turned(roll=a))
    text('REMUS 100', (X(.33), R + .001, .012), .030, 'text_dark', 1, .0008)
    text('REMUS 100', (X(.33), -R - .001, .012), .030, 'text_dark', -1, .0008)
    tail(R, L, 'hdpe_black', 'remus_orange', X(.935), .095, .100, .070, .020, 'hdpe_black', .006)
    eye((X(0) + .02, 0, 0))


def micro_auv():
    """Our own small swarm vehicle, painted like a fish."""
    L, R, n = .9, .05, 56
    line = body_line(L, R, .15, .30, .26, 2.0, 26)[1:]
    S = []
    for x, r in line:
        S.append([(x, r * math.cos(2 * math.pi * (i + .5) / n), r * math.sin(2 * math.pi * (i + .5) / n)) for i in range(n)])

    def paint(c):
        r = max(math.hypot(c.y, c.z), 1e-6)
        q = c.z / r
        if c.x > .5 * L - .030:
            return 3
        return 0 if q < -.40 else 1 if q < -.24 else 2 if q < .62 else 4
    loft(S, ['fish_back', 'hull_teal', 'fish_side', 'text_dark', 'fish_belly'], paint, angle=50)
    for x in (.175, -.115):
        lathe((x, 0, 0), (1, 0, 0), [(-.0015, R * .97), (-.001, R * 1.006), (.001, R * 1.006), (.0015, R * .97)], 'text_dark', 64)
    for s in (-1, 1):  # cameras as eyes
        d = Vector((.30, s, -.06)).normalized()
        o = Vector((.352, s * .0425, -.004))
        lathe(o, d, [(-.004, .0150), (.0035, .0150), (.0050, .0135), (.0045, .0115)], 'steel', 32)
        lathe(o, d, [(.0035, .0118), (.0065, .0060), (.0072, 0)], 'lens', 24)
        for k in range(5):  # gills: intakes of the depth and salinity sensors
            x = .262 - .011 * k
            tube([(x - .007 * math.cos(q), s * (R + .0002) * math.cos(q), (R + .0002) * math.sin(q)) for q in [-.62 + .155 * i for i in range(8)]], .0013, 'text_dark', resolution=2)
        slab((-.02, s * (R * .82), R * .60), (.20, .008, .012), 'text_dark', .002, turned(roll=s * -.95))
        text('MICRO AUV', (.045, s * (R - .0006), .002), .021, 'fish_back', s, .0016)
        fin((.215, s * R * .70, R * .60), .060, .040, .026, .034, (0, s * .8, .6), .10, 'hull_teal')
    S = []  # back fin with antenna and light
    for z, k, dx in ((-R * .86, 1, 0), (-R - .025, .80, -.016), (-R - .050, .52, -.036), (-R - .056, .36, -.044)):
        S.append([(-.02 + dx + (x + .5) * .105 * k, y * .105 * k, z) for x, y in airfoil(1., .13, 12)])
    loft(S, 'hull_teal', angle=45)
    rod((-.062, 0, -R - .050), (-.062, 0, -R - .066), .0055, 'lamp_white', 16)
    rod((-.074, 0, -R - .040), (-.092, 0, -R - .150), .0016, 'text_dark', 8)
    lathe((.075, 0, R * .94), (0, 0, 1), [(0, .026), (.005, .026), (.0065, .024), (.0065, 0)], 'text_dark', 32)
    for t in (.8, 2.37, 3.93, 5.50):
        lathe((.075 + .0115 * math.cos(t), .0115 * math.sin(t), R + .0040), (0, 0, 1), [(0, .0085), (.0022, .0085), (.0028, 0)], 'remus_orange', 20)
    tail(R, L, 'hull_teal', None, -L / 2 + .055, .058, .056, .040, .0125, 'bronze', .0045, 4)
    eye((.47, 0, 0))


def lauv_marie():
    """LAUV with the dimensions of Marie. The colors are ours."""
    L, R = 2.15, .075
    P = body_line(L, R, .16, .40, .22, 2.4)
    X = lambda s: L * (.5 - s)  # noqa: E731  s: 0 nose, 1 tail
    cuts, names = [.070, .205, .225, .640, .660, .845], ['hdpe_black', 'plastic_dark', 'steel', 'hull_orange', 'steel', 'plastic_dark', 'hdpe_black']
    pts = []
    for (a, r), (b, q) in zip(P, P[1:]):
        pts.append((a, r))
        for c in sorted(X(c) for c in cuts):
            if a + 1e-6 < c < b - 1e-6:
                pts.append((c, r + (q - r) * (c - a) / (b - a)))
    pts.append(P[-1])
    lathe((0, 0, 0), (1, 0, 0), pts, [names[sum(X(c) > .5 * (a[0] + b[0]) for c in cuts)] for a, b in zip(pts, pts[1:])], 64, angle=40)
    for c in (.070, .845):
        lathe((X(c), 0, 0), (1, 0, 0), [(-.002, R * .97), (-.0012, R * 1.005), (.0012, R * 1.005), (.002, R * .97)], 'text_dark', 64)
    for y in (-.026, .026):  # acoustic log
        for dx in (-.026, .026):
            lathe((X(.16) + dx, y, R * .88), (0, 0, 1), [(-.004, .021), (.0045, .021), (.0060, .019), (.0060, 0)], 'remus_orange', 32)
    for s in (-1, 1):  # side-scan sonar and lettering
        slab((X(.43), s * R * .80, R * .62), (.46, .020, .012), 'text_dark', .003, turned(roll=-s * .66))
        text('LAUV', (X(.33), s * (R + .0006), .004), .042, 'text_white', s, .0010)
    lathe((X(.145), 0, -R + .010), (0, 0, -1), [(0, .026), (.024, .026), (.034, .018), (.036, 0)], 'hdpe_black', 32)  # acoustic modem
    S = [[(X(.60) + dx + (x + .5) * .15 * k, y * .15 * k, z) for x, y in airfoil(1., .20, 12)] for z, k, dx in ((-R * .84, 1, 0), (-R - .05, .80, -.012), (-R - .17, .58, -.040), (-R - .182, .46, -.044))]
    loft(S, 'hdpe_black', angle=45)  # mast with antennas and light
    rod((X(.60) - .045, 0, -R - .170), (X(.60) - .045, 0, -R - .200), .0085, 'lamp_white', 16)
    tail(R, L, 'hdpe_black', None, -L / 2 + .135, .080, .100, .070, .021, 'plastic_dark', .006, 3)
    eye((X(0) + .02, 0, 0))


def eelume():
    """Snake robot of nine links with the dimensions of the model of MSS. The colors are ours. Every piece belongs to a link, see snake.py."""
    long, R = [.8395, .084, 1.276, .084, 1.618, .084, 1.276, .084, .6045], .1
    ducts = {3: (.3645, .4745, 0), 5: (.8665, .7565, 4), 7: (.9115, .8015, 8)}
    back = [.0]
    for a in long[:-1]:
        back.append(back[-1] + a)
    x0 = -back[4] - .5 * long[4]  # the origin is the middle of the fifth link
    for i, a in enumerate(long):
        g, o = [], Vector((x0 + back[i], 0, 0))
        at = lambda x, y=0., z=0.: o + Vector((x, y, z))  # noqa: E731
        if i % 2:  # a joint between two bending links
            lathe(o, (1, 0, 0), [(-.030, .050), (-.030, .068), (.114, .068), (.114, .050)], 'plastic_dark', 40, group=g)
            for x in (.010, .042, .074):
                lathe(at(x), (1, 0, 0), [(-.010, .066), (-.006, .080), (.006, .080), (.010, .066)], 'rubber', 40, group=g)
        else:
            nose, stern = i == 8, i == 0
            line = [(.0, .0), (.0, R * .72), (.018, R * .97), (.026, R)] if not stern else [(0, 0)] + [(.14 * (1 - math.cos(q)), R * math.sin(q) ** .8) for q in [math.pi / 2 * k / 12 for k in range(1, 13)]]
            line += [(a - .026, R), (a - .018, R * .97), (a, R * .72), (a, 0)] if not nose else [(a - .16 + .16 * math.sin(q), R * max(math.cos(q), 0) ** .7) for q in [math.pi / 2 * k / 12 for k in range(13)]]
            lathe(o, (1, 0, 0), line, 'remus_yellow' if i in (2, 6) else 'hull_orange' if i == 4 else 'hdpe_black', 56, group=g, angle=40)
            for x in (.05, a - .05) if not (nose or stern) else ():
                lathe(at(x), (1, 0, 0), [(-.012, R * .98), (-.010, R * 1.006), (.010, R * 1.006), (.012, R * .98)], 'hdpe_black', 56, group=g)
        if i == 4:
            for s in (-1, 1):
                text('SNAKE ROBOT', at(.40, s * (R + .0006), .004), .060, 'text_white', s, .0012, group=g)
        if i + 1 in ducts:
            along, across_, first = ducts[i + 1]
            for k, s in enumerate((-1, 1)):  # beside the body, and above or below it
                q = at(along, s * .174)
                slab(at(along, s * .110), (.050, .050, .016), 'hdpe_black', .004, group=g)
                d = {3: (.7071, 0, .7071 * s), 5: (1, 0, 0), 7: (.7071, 0, -.7071 * s)}[i + 1]
                shell(q, d, .052, g)
                propeller(q, d, .044, .012, 3, 'plastic_dark', 'steel', pitch=1., spin=8 + first + k, rate=.35, area=.7, link=i, joint=[back[i] + x0, 0, 0])
                top = (1 if s < 0 else -1) * (1 if i + 1 != 7 else -1)
                q = at(across_, 0, top * .09)
                shell(q, (0, 1, 0), .050, g)
                propeller(q, (0, 1, 0), .042, .012, 3, 'plastic_dark', 'steel', pitch=1., spin=8 + first + 2 + k, rate=.35 * (1 if s < 0 else -1), area=.7, link=i, joint=[back[i] + x0, 0, 0])
        if i == 8:  # camera and lights
            for s in (-1, 1):
                lathe(at(a - .055, s * .050, -.030), (1, 0, 0), [(-.03, .016), (.022, .016), (.026, .013), (.024, 0)], 'led', 24, group=g)
            lathe(at(a - .012), (1, 0, 0), [(-.02, .030), (.010, .030), (.016, .024), (.014, 0)], 'lens', 32, group=g)
        MOVING.append({'parts': g, 'origin': o, 'extras': {'link': i}})
    eye((x0 + back[8] + long[8] + .02, 0, 0), link=8)


def shell(o, axis, r, group):
    """Ring around a propeller and the three arms of its motor."""
    a, b, d = basis(axis)
    lathe(o, axis, [(-.62 * r, .90 * r), (-.60 * r, 1.02 * r), (-.2 * r, 1.12 * r), (.4 * r, 1.08 * r), (.62 * r, .98 * r), (.60 * r, .90 * r), (-.62 * r, .90 * r)], 'hdpe_black', 40, group=group, angle=45)
    lathe(o, axis, [(.16 * r, 0), (.16 * r, .28 * r), (.55 * r, .28 * r), (.72 * r, .14 * r), (.74 * r, 0)], 'hdpe_black', 24, group=group)
    for q in range(3):
        t = 2 * math.pi * q / 3 + .5
        e = a * math.cos(t) + b * math.sin(t)
        slab(o + e * .6 * r + d * .42 * r, (.66 * r, .07 * r, .24 * r), 'hdpe_black', .01 * r, Matrix((e, d.cross(e), d)).transposed(), group=group)


# ---------------------------------------------------------------- aircraft
def skywalker_x8():
    """Flying wing with the span, the mean chord and the wing area of the Skywalker X8. The outline was drawn from these numbers."""
    white, half = 'super_white', 1.05
    front = lambda y: .250 - .50 * (y - .15) if y > .15 else .250 + .085 * (1 - (y / .15) ** 2)  # noqa: E731
    chord = lambda y: .455 - .235 * (y - .15) / .9 if y > .15 else .455 + .085 * (1 - (y / .15) ** 2)  # noqa: E731
    thick = lambda y: .085 + .055 * max(1 - y / .32, 0) ** 1.4  # noqa: E731
    lift = lambda y: -.035 * max(y - .15, 0) / .9  # noqa: E731

    def ribs(y0, y1, a, b, n=8, gap=0.):
        """Sections between two stations, from the part a to the part b of the chord."""
        S = []
        for k in range(n + 1):
            y = y0 + (y1 - y0) * k / n
            c, full = chord(abs(y)), airfoil(1., thick(abs(y)), 22)
            top = [(min(max(-x, a), b), h) for x, h in full]
            ring_ = []
            for (x, h), (u, _) in zip(full, top):
                q = 1 + -u  # the thickness belongs to the place that is left
                w = 5 * thick(abs(y)) * (.2969 * math.sqrt(max(u, 0)) - .1260 * u - .3516 * u * u + .2843 * u ** 3 - .1036 * u ** 4)
                ring_.append((front(abs(y)) - (u + (gap if u == a and a > 0 else 0)) * c, y, lift(abs(y)) + (-1 if h >= 0 else 1) * max(w, .0012 / c) * c))
            S.append(ring_)
        return S
    for s in (-1, 1):
        for y0, y1, b in ((0, .34, 1.), (.34, .94, .76), (.94, half - .012, 1.)):
            loft(ribs(s * y0, s * y1, 0., b, 14 if y0 == 0 else 6), white, angle=40)
        g = []
        loft(ribs(s * .344, s * .936, .765, 1., 4), 'hull_orange', angle=40, group=g)
        y = .64
        hinge = front(y) - .765 * chord(y)
        line = Vector((front(.936) - .765 * chord(.936) - front(.344) + .765 * chord(.344), s * .592, lift(.936) - lift(.344))).normalized() * s
        turning(g, (hinge, s * y, lift(y)), line, 0 if s > 0 else 1, 1.)
        S = []  # winglet
        for z, k, dx in ((.045, .62, -.05), (0, 1., 0), (-.09, .92, -.02), (-.165, .62, -.085), (-.175, .45, -.10)):
            c = chord(half) * k * 1.05
            S.append([(front(half) + .01 + dx + x * c, s * half + y * c, lift(half) + z) for x, y in airfoil(1., .055, 14)])
        loft(S, 'hull_orange', angle=45)
    # Body: a raised middle with hatch, camera and motor
    S = []
    for x, w, up, low in ((.415, .012, .012, .012), (.405, .038, .030, .030), (.37, .066, .052, .050), (.28, .086, .080, .066), (.12, .092, .096, .070), (-.04, .080, .090, .060), (-.14, .056, .068, .044), (-.205, .036, .044, .034)):
        S.append([(x, w * math.cos(t), -.004 - (up if math.sin(t) > 0 else low) * math.sin(t)) for t in [2 * math.pi * k / 40 for k in range(40)]])
    loft(S, white, angle=50)
    slab((.10, 0, -.0970), (.17, .084, .008), 'plastic_dark', .003, turned(pitch=-.015))
    lathe((.402, 0, .000), (1, 0, 0), [(-.01, .020), (.014, .020), (.019, .015), (.017, 0)], 'lens', 28)
    lathe((.06, 0, -.101), (0, 0, -1), [(0, .026), (.008, .026), (.012, .020), (.013, 0)], 'antenna_white', 32)  # GNSS
    rod((-.04, .03, -.09), (-.05, .03, -.20), .0022, 'text_dark', 8)
    rod((.33, -.045, -.045), (.45, -.045, -.045), .0030, 'steel', 10)  # tube of the airspeed sensor
    rod((-.200, 0, -.006), (-.245, 0, -.006), .024, 'steel', 28)
    propeller((-.262, 0, -.006), (-1, 0, 0), .178, .017, 2, 'plastic_dark', 'steel', pitch=.55, spin=2, rate=60., area=.13, skew=.05)
    eye((.43, 0, 0))


def motor(o, r, h, ring='signal_orange'):
    """Outrunner under a propeller. o: middle of the propeller."""
    o = Vector(o)
    lathe(o, (0, 0, 1), [(.004, 0), (.004, .35 * r), (.006, .80 * r), (.009, r), (.009 + .62 * h, r), (.010 + .62 * h, .93 * r)], 'steel_dark', 36)
    lathe(o, (0, 0, 1), [(.011 + .62 * h, .93 * r), (.015 + .62 * h, .93 * r), (.015 + .62 * h, .88 * r)], ring, 36)
    lathe(o, (0, 0, 1), [(.015 + .62 * h, .86 * r), (h, .86 * r), (h + .003, .60 * r), (h + .003, 0)], 'plastic_dark', 36)


def rotors(places, directions, r, hub, motor_size, color='carbon', tips=None, blades=2):
    for i, ((x, y, z), way) in enumerate(zip(places, directions)):
        propeller((x, y, z), (0, 0, -1), r, hub, blades, color, 'aluminium', pitch=.42, spin=i, rate=.045 * way, area=.085, skew=.10, hand=way)
        motor((x, y, z), *motor_size)


def x500():
    """Our picture of a drone with the axis distance, the propellers and the skids of the X500."""
    a, z = .174, -.0581
    octagon = lambda r, c: [(r, c), (c, r), (-c, r), (-r, c), (-r, -c), (-c, -r), (c, -r), (r, -c)]  # noqa: E731
    for h, r, c in ((-.018, .074, .036), (.016, .078, .038)):
        holes = [[(x + .011 * math.cos(t), y + .011 * math.sin(t)) for t in [2 * math.pi * k / 16 for k in range(16)]] for x in (-.034, .034) for y in (-.034, .034)]
        plate(octagon(r, c), holes, .002, 'carbon', level(h), .0004)
    for k in range(8):
        t = math.pi / 8 + k * math.pi / 4
        rod((.066 * math.cos(t), .066 * math.sin(t), -.017), (.066 * math.cos(t), .066 * math.sin(t), .015), .0030, 'signal_orange', 10)
    for sx in (-1, 1):
        for sy in (-1, 1):
            rod((sx * .030, sy * .030, -.001), (sx * (a + .009), sy * (a + .009), -.001), .0080, 'carbon', 24)
            for q in (.045, a):
                d = Vector((sx, sy, 0)).normalized()
                c = Vector((sx * q, sy * q, -.001))
                rod(c - .011 * d, c + .011 * d, .0108, 'plastic_dark', 24)
            lathe((sx * a, sy * a, -.001), (0, 0, -1), [(.006, 0), (.006, .017), (.012, .018), (.014, .018), (.014, 0)], 'plastic_dark', 32)
            tube([(sx * .05, sy * .05, -.011), (sx * .11, sy * .11, -.0105), (sx * .16, sy * .16, -.0125)], .0021, 'text_dark')
            lathe((sx * (a + .020), sy * (a + .020), -.001), Vector((sx, sy, 0)), [(-.004, .0070), (.002, .0070), (.004, .004), (.004, 0)], 'lamp_red' if sx > 0 else 'lamp_green', 16)
    rotors([(a, a, z), (-a, -a, z), (a, -a, z), (-a, a, z)], [1, 1, -1, -1], .127, .0062, (.0142, .040))
    for s in (-1, 1):  # landing gear
        lathe((0, s * .040, .017), (0, s * .38, 1), [(-.004, .012), (.016, .012), (.020, .010), (.020, 0)], 'plastic_dark', 24)
        rod((0, s * .042, .020), (0, s * .130, .214), .0055, 'carbon', 20)
        rod((-.125, s * .132, .2215), (.125, s * .132, .2215), .0050, 'carbon', 20)
        lathe((0, s * .132, .2215), (1, 0, 0), [(-.013, 0), (-.013, .0085), (.013, .0085), (.013, 0)], 'plastic_dark', 20)
        for x in (-.095, .095):
            lathe((x, s * .132, .2212), (1, 0, 0), [(-.032, .004), (-.031, .0075), (.031, .0075), (.032, .004)], 'rubber', 20)
    slab((-.004, 0, .042), (.138, .044, .034), 'fairing_blue', .005)  # battery
    for x in (-.040, .034):
        slab((x, 0, .042), (.016, .0475, .0375), 'text_dark', .004)
    slab((.010, 0, -.031), (.052, .036, .022), 'super_white', .005)  # flight controller
    slab((-.047, 0, -.0285), (.026, .040, .016), 'plastic_dark', .003)
    rod((-.055, -.030, -.019), (-.055, -.030, -.116), .0028, 'carbon', 12)
    lathe((-.055, -.030, -.116), (0, 0, -1), [(-.002, 0), (-.002, .026), (.006, .027), (.012, .023), (.015, .012), (.0155, 0)], 'antenna_white', 36)
    for s in (-1, 1):
        rod((-.066, s * .018, -.026), (-.092, s * .040, -.105), .0024, 'text_dark', 10)
    rod((.066, 0, .018), (.066, 0, .040), .009, 'plastic_dark', 24)  # camera
    for s in (-1, 1):
        slab((.066, s * .0215, .052), (.012, .004, .030), 'plastic_dark', .0015)
    ball((.066, 0, .056), .0185, 'plastic_dark', 28)
    lathe((.066, 0, .056), (.35, 0, 1), [(.012, .0125), (.021, .0125), (.022, .0105)], 'steel_dark', 28)
    lathe((.066, 0, .056), (.35, 0, 1), [(.0215, .0105), (.0225, .006), (.0228, 0)], 'lens', 28)
    eye((.10, 0, .05))


def firefly():
    """Our picture of a drone with six rotors, with the arms and propellers of the Firefly."""
    z = -.0363
    P = [(.1862, -.1075), (0, -.2150), (-.1862, -.1075), (-.1862, .1075), (0, .2150), (.1862, .1075)]
    for h, r in ((-.010, .056), (.016, .060)):
        plate([(r * math.cos(math.pi * k / 6), r * math.sin(math.pi * k / 6)) for k in range(12)], [], .0022, 'carbon', level(h), .0005)
    for i, (x, y) in enumerate(P):
        d = Vector((x, y, 0)).normalized()
        R = turned(yaw=math.atan2(y, x))
        slab(d * .128 + Vector((0, 0, .002)), (.176, .013, .010), 'carbon', .002, R)
        slab(d * .205 + Vector((0, 0, .001)), (.040, .018, .012), 'signal_orange' if i in (0, 5) else 'plastic_dark', .003, R)
        rod(d * .046 + Vector((0, 0, -.010)), d * .046 + Vector((0, 0, .016)), .003, 'aluminium', 10)
        lathe(d * .226 + Vector((0, 0, .002)), d, [(-.002, .0045), (.003, .0045), (.005, 0)], 'lamp_red' if i in (0, 5) else 'lamp_white', 14)
    rotors([(x, y, z) for x, y in P], [1, -1, 1, -1, 1, -1], .10, .0056, (.0125, .030), 'plastic_dark')
    loft([[(x * k, y * k * .86, h) for x, y in [(.058 * math.cos(t), .058 * math.sin(t)) for t in [2 * math.pi * j / 40 for j in range(40)]]]
          for h, k in ((-.011, 1.), (-.028, .97), (-.040, .82), (-.046, .55), (-.048, .10))], 'super_white', angle=45)
    lathe((-.012, 0, -.046), (0, 0, -1), [(0, .019), (.006, .019), (.010, .014), (.011, 0)], 'antenna_white', 32)
    slab((0, 0, .032), (.108, .042, .028), 'fairing_blue', .005)
    slab((0, 0, .032), (.018, .0450, .0310), 'text_dark', .004)
    for x in (-.10, .10):
        for y in (-.08, .08):
            tube([(.45 * x, .45 * y, .016), (.80 * x, .80 * y, .036), (x, y, .072)], .0038, 'carbon')
            ball((x, y, .0735), .0065, 'rubber', 16)
    rod((-.05, .02, -.012), (-.088, .034, -.085), .0024, 'text_dark', 10)
    slab((.058, 0, .030), (.016, .026, .022), 'plastic_dark', .003)
    lathe((.066, 0, .030), (1, 0, .25), [(0, .009), (.007, .009), (.008, .007), (.0082, 0)], 'lens', 24)
    eye((.085, 0, .035))


def survey_usv():
    """Our picture of a 9 m survey vessel with the length, beam and draft of surveyUSV.m. Its deck and superstructure are our own."""
    L, B, T, D = 9.0, 2.6, .491, 1.35
    half = lambda s: ((1.22 - .12 * (1 - s / .5) ** 2 if s < .5 else 1.22 * max(1 - ((s - .5) / .5) ** 2.1, 0) ** .95) + .003,  # noqa: E731
                      (1.30 - .06 * (1 - s / .5) ** 2 if s < .5 else 1.30 * max(1 - ((s - .5) / .5) ** 3.0, 0) ** .75) + .006)
    keel = lambda s: T * (1 - .22 * (1 - s) ** 3 - .80 * smooth(.74, 1.02, s) ** 1.6)  # noqa: E731
    deck = lambda s: D - T + .22 * s ** 2.4  # noqa: E731
    full = lambda s: .66 - .56 * smooth(.32, 1, s)  # noqa: E731
    rake = lambda s, h: .30 * max(h, 0) * smooth(.75, 1, s) - .50 * max(-h, 0) ** 1.4 * smooth(.72, 1, s)  # noqa: E731
    body = hull(L, half, keel, deck, full, rake, ['antifouling', 'text_white', 'hull_blue', 'super_white'], [.03, .09, .62], stations=80, girth=22)
    bulwark(L, half, deck, rake, 'super_white', .0, 1., .10, .05, 70)
    deck_strip(L, half, deck, rake, 'deck_grey', .008, .97, .06, .006, 50)
    for s in (-1, 1):
        tube([(L * (q - .5) + rake(q, .92), s * (half(q)[1] + .006), -deck(q) + .07) for q in [k / 50 for k in range(51)]], .040, 'rubber')
        stick(text('SURVEY USV', (.35, s * 1.28, -.34), .30, 'text_white', s, .016), body, s, .004)
        for q in (.08, .40, .82):
            x, y, z = L * (q - .5), s * (half(q)[1] - .13), -deck(q)
            for d in (-.08, .08):
                rod((x + d, y, z), (x + d, y, z - .09), .020, 'steel', 12)
            rod((x - .14, y, z - .09), (x + .14, y, z - .09), .022, 'steel', 12)
        rail([(L * (q - .5) + rake(q, 1), s * max(half(q)[1] - .04, .04), -deck(q) - .09) for q in (.62, .68, .74, .80, .86, .92, .965, .99)], .55, 'steel', .017, .8, 2)
        rail([(L * (q - .5), s * (half(q)[1] - .04), -deck(q) - .09) for q in (.02, .10, .18)], .55, 'steel', .017, .8, 2)
    P = [(-1.7, .82), (1.25, .82), (1.95, .42), (1.95, -.42), (1.25, -.82), (-1.7, -.82)]  # low house
    loft([[(x * k + dx, y * k, z) for x, y in soft(P, .14, 5)] for z, k, dx in ((-.84, 1., -.15), (-1.50, .93, -.22), (-1.56, .89, -.22))], 'super_white', angle=30)
    for s in (-1, 1):
        windows(-1.55 if s > 0 else .95, .95 if s > 0 else -1.55, s * .800, s * .800, -1.24, .22, 5, 'window', .24, 'text_dark')
    windows(1.70, 1.70, .34, -.34, -1.26, .22, 2, 'window', .16, 'text_dark')
    for k in range(5):
        for y in (-.36, .36):
            slab((-1.45 + .56 * k, y, -1.572), (.53, .66, .016), 'solar', .003)
    slab((-3.55, 0, -.93), (.95, 1.30, .22), 'deck_white', .04)  # hatch over the drives
    slab((-2.55, 0, -.92), (.70, .70, .16), 'plastic_dark', .03)  # winch
    lathe((-2.55, -.34, -1.12), (0, 1, 0), [(0, .20), (.03, .20), (.03, .12), (.65, .12), (.65, .20), (.68, .20)], 'hull_orange', 32)
    for s in (-1, 1):  # frame at the stern for towed instruments
        tube([(-4.15, s * .85, -.86), (-4.30, s * .80, -1.9), (-4.42, s * .62, -2.12)], .045, 'hull_orange', smooth=False)
    rod((-4.42, -.64, -2.12), (-4.42, .64, -2.12), .045, 'hull_orange', 20)
    for s in (-1, 1):  # mast
        tube([(-1.25, s * .42, -1.54), (-1.05, s * .28, -2.5), (-1.02, s * .20, -3.0)], .040, 'aluminium', smooth=False)
        tube([(-.20, s * .30, -1.56), (-.78, s * .27, -2.35), (-1.02, s * .20, -2.8)], .030, 'aluminium', smooth=False)
        rod((-1.02, s * .16, -2.62), (-1.02, s * .92, -2.62), .028, 'aluminium', 12)
        gnss((-1.02, s * .88, -2.62), .08, .09)
        rod((-1.10, s * .56, -2.62), (-1.10, s * .56, -4.0), .009, 'text_dark', 8)
        lathe((-.94, s * .42, -2.62), (.5, s, 0), [(-.03, 0), (-.03, .036), (.03, .036), (.05, .024), (.054, 0)], 'lamp_green' if s > 0 else 'lamp_red', 20)
    slab((-1.02, 0, -3.02), (.52, .56, .03), 'aluminium', .01)
    radar((-1.02, 0, -3.25), 1.1)
    rod((-1.02, 0, -3.50), (-1.02, 0, -3.80), .024, 'aluminium', 12)
    rod((-1.02, 0, -3.80), (-1.02, 0, -3.92), .022, 'lamp_white', 12)
    slab((-.62, 0, -2.80), (.20, .20, .17), 'super_white', .028)
    lathe((-.52, 0, -2.80), (1, 0, 0), [(0, .068), (.060, .068), (.068, .056), (.060, .048)], 'text_dark', 24)
    lathe((-.52, 0, -2.80), (1, 0, 0), [(.056, 0), (.062, .028), (.058, .050)], 'lens', 24)
    rod((-.90, 0, -2.80), (-.70, 0, -2.80), .030, 'aluminium', 12)
    # Bow tunnel, sonar, two drives that turn
    for s in (-1, 1):
        lathe((3.2, s * .40, .28), (0, s, 0), [(-.10, .100), (.020, .104), (.030, .116), (.020, .130), (-.03, .134)], 'text_white', 32)
        lathe((3.2, s * .39, .28), (0, s, 0), [(0, 0), (0, .100)], 'text_dark', 24)
        slab((-4.36, s * .65, -.42), (.36, .46, .62), 'plastic_dark', .06)
    slab((.6, 0, .50), (.60, .44, .08), 'text_dark', .025)
    for k, s in enumerate((-1, 1)):
        g, o = [], Vector((-4.62, s * .65, 0))
        rod(o + Vector((0, 0, -.30)), o + Vector((0, 0, .30)), .070, 'plastic_dark', 24, group=g)
        slab(o + Vector((0, 0, .22)), (.32, .055, .46), 'plastic_dark', .022, group=g)
        lathe(o + Vector((0, 0, .45)), (1, 0, 0), [(-.22, .045), (-.17, .075), (.0, .088), (.18, .082), (.27, .050), (.30, 0)], 'plastic_dark', 32, group=g, angle=45)
        slab(o + Vector((-.02, 0, .60)), (.26, .016, .22), 'plastic_dark', .005, group=g)
        turning(g, o, (0, 0, 1), 3 + k, 1.)
        propeller(o + Vector((-.27, 0, .45)), (-1, 0, 0), .170, .045, 4, 'bronze', 'bronze', pitch=1., spin=1 + k, rate=.012, area=.6, yaw=3 + k, pivot=list(o))
    eye((-.42, 0, -2.80))


# ---------------------------------------------------------------- ships
def deck_strip(L, half, deck, rake, mat, s0, s1, inset, lift=.0, n=28, z=None, floor=None):
    """Deck surface between two stations."""
    v, f = [], []
    for j in range(n + 1):
        s = s0 + (s1 - s0) * j / n
        d = max(half(s)[1] - inset, .004)
        x, h = L * (s - .5) + rake(s, 1.), -(deck(s) + lift) if z is None else z
        v += [(x, -d, h), (x, d, h)]
    f = [(2 * j, 2 * j + 1, 2 * j + 3, 2 * j + 2) for j in range(n)]
    m = pydata('deck', v, f, mat)
    if m.data.polygons[0].normal.z > 0:
        m.data.flip_normals()
    return m


def bulwark(L, half, deck, rake, mat, s0, s1, h, t, n=30, out=0., flare=0.):
    """Wall along the edge of the deck on both sides."""
    for q in (-1, 1):
        S = []
        for j in range(n + 1):
            s = s0 + (s1 - s0) * j / n
            d = half(s)[1] + out
            x, z = L * (s - .5) + rake(s, 1.), -deck(s)
            S.append([(x, q * d, z + .02 * h), (x + flare * h, q * (d + .02 * t), z - h), (x + flare * h, q * max(d - t, 0), z - h), (x, q * max(d - t, 0), z + .02 * h)])
        loft(S, mat, angle=40)


def windows(x0, x1, y0, y1, z, h, n, mat='window', gap=.28, frame=None):
    """Row of windows on a wall between two points."""
    a, b = Vector((x0, y0, z)), Vector((x1, y1, z))
    d = (b - a).normalized()
    out = Vector((d.y, -d.x, 0))
    w = (b - a).length / n
    for k in range(n):
        c = a.lerp(b, (k + .5) / n)
        R = Matrix((d, out, d.cross(out))).transposed()
        if frame:
            slab(c, (w * (1 - gap) + .12 * h, .05 * h, 1.14 * h), frame, .008 * h, R)
        slab(c, (w * (1 - gap), .09 * h, h), mat, .02 * h, R)


def radar(o, w, mat='super_white', command=None):
    rod(o, Vector(o) - Vector((0, 0, .22 * w)), .07 * w, mat, 16)
    slab(Vector(o) - Vector((0, 0, .26 * w)), (.09 * w, w, .10 * w), mat, .03 * w)


def survey_boat():
    """Our own 4.2 m survey monohull."""
    L, B, T = 4.2, 1.3, .28
    half = lambda s: ((.60 - .09 * (1 - s / .5) ** 2 if s < .5 else .60 * max(1 - ((s - .5) / .5) ** 2.3, 0) ** .92) + .002,  # noqa: E731
                      (.65 - .05 * (1 - s / .5) ** 2 if s < .5 else .65 * max(1 - ((s - .5) / .5) ** 3.2, 0) ** .72) + .004)
    keel = lambda s: T * (1 - .30 * (1 - s) ** 3 - .75 * smooth(.72, 1.02, s) ** 1.6)  # noqa: E731
    deck = lambda s: .36 + .14 * s ** 2.2  # noqa: E731
    full = lambda s: .62 - .52 * smooth(.35, 1, s)  # noqa: E731
    rake = lambda s, h: .16 * max(h, 0) * smooth(.75, 1, s) - .24 * max(-h, 0) ** 1.4 * smooth(.72, 1, s)  # noqa: E731
    shell = hull(L, half, keel, deck, full, rake, ['antifouling', 'text_white', 'hull_teal', 'super_white'], [.015, .055, .295], stations=72, girth=20)
    bulwark(L, half, deck, rake, 'super_white', .0, 1., .055, .030, 60)
    deck_strip(L, half, deck, rake, 'deck_grey', .012, .965, .035, .004, 40)
    for s in (-1, 1):  # rubber fender, lettering
        tube([(L * (q - .5) + rake(q, .92), s * (half(q)[1] + .004), -deck(q) + .035) for q in [k / 40 for k in range(41)]], .022, 'rubber')
        stick(text('SURVEY', (.42, s * .640, -.172), .17, 'text_white', s, .010), shell, s, .0025)
        for q in (.10, .47, .84):
            x, y, z = L * (q - .5), s * (half(q)[1] - .075), -deck(q)
            for d in (-.04, .04):
                rod((x + d, y, z), (x + d, y, z - .045), .010, 'steel', 12)
            rod((x - .075, y, z - .045), (x + .075, y, z - .045), .011, 'steel', 12)
        rail([(L * (q - .5) + rake(q, 1), s * max(half(q)[1] - .02, .02), -deck(q) - .05) for q in (.68, .74, .80, .86, .92, .965, .99)], .22, 'steel', .010, .40, 2)
    # Low cabin with solar panels
    P = [(-.98, .40), (.62, .40), (.98, .20), (.98, -.20), (.62, -.40), (-.98, -.40)]
    S = [[(x * k + dx, y * k, z) for x, y in soft(P, .06, 4)] for z, k, dx in ((-.36, 1., -.08), (-.62, .93, -.12), (-.645, .90, -.12))]
    loft(S, 'super_white', angle=30)
    slab((-.14, 0, -.649), (1.50, .60, .008), 'text_dark', .002)
    for k in range(5):
        for y in (-.15, .15):
            slab((-.74 + .30 * k, y, -.655), (.285, .285, .008), 'solar', .002)
            for q in (-.07, .07):
                slab((-.74 + .30 * k + q, y, -.6597), (.003, .28, .0012), 'steel', .0003)
    for s in (-1, 1):
        windows(-.70 if s > 0 else .40, .40 if s > 0 else -.70, s * .392, s * .392, -.51, .10, 5, 'window', .22, 'text_dark')
    windows(.905, .905, .17, -.17, -.52, .10, 2, 'window', .16, 'text_dark')
    slab((-1.22, 0, -.40), (.26, .50, .10), 'deck_white', .02)  # hatches
    slab((1.25, 0, -.455), (.34, .34, .035), 'deck_white', .015)
    # Mast with radar, lidar, camera and antennas
    for s in (-1, 1):
        tube([(-.62, s * .27, -.62), (-.56, s * .17, -1.15), (-.55, s * .12, -1.42)], .024, 'aluminium', smooth=False)
        tube([(-.12, s * .20, -.64), (-.42, s * .17, -1.10), (-.55, s * .13, -1.32)], .018, 'aluminium', smooth=False)
        rod((-.55, s * .10, -1.24), (-.55, s * .50, -1.24), .016, 'aluminium', 12)
        gnss((-.55, s * .48, -1.24), .05, .062)
        rod((-.60, s * .32, -1.24), (-.60, s * .32, -2.02), .006, 'text_dark', 8)
        lathe((-.50, s * .24, -1.24), (.5, s, 0), [(-.02, 0), (-.02, .022), (.02, .022), (.032, .014), (.034, 0)], 'lamp_green' if s > 0 else 'lamp_red', 20)
    slab((-.55, 0, -1.43), (.30, .32, .018), 'aluminium', .006)
    lathe((-.55, 0, -1.44), (0, 0, -1), [(0, .16), (.03, .20), (.09, .205), (.13, .19), (.155, .12), (.16, 0)], 'super_white', 40, angle=50)
    rod((-.55, 0, -1.60), (-.55, 0, -1.70), .020, 'aluminium', 12)
    lathe((-.55, 0, -1.70), (0, 0, -1), [(0, .046), (.022, .052), (.024, .050)], 'text_dark', 32)
    lathe((-.55, 0, -1.70), (0, 0, -1), [(.024, .049), (.066, .049)], 'lens', 32)
    lathe((-.55, 0, -1.70), (0, 0, -1), [(.066, .050), (.086, .052), (.092, .044), (.092, 0)], 'text_dark', 32)
    rod((-.55, 0, -1.79), (-.55, 0, -1.86), .012, 'lamp_white', 12)
    slab((-.32, 0, -1.31), (.10, .10, .085), 'super_white', .014)
    lathe((-.27, 0, -1.31), (1, 0, 0), [(0, .034), (.030, .034), (.034, .028), (.030, .024)], 'text_dark', 24)
    lathe((-.27, 0, -1.31), (1, 0, 0), [(.028, 0), (.031, .014), (.029, .025)], 'lens', 24)
    rod((-.45, 0, -1.31), (-.36, 0, -1.31), .015, 'aluminium', 12)
    # Bow tunnel, sonar, stern drive
    for s in (-1, 1):
        y = .235
        lathe((1.55, s * (y - .02), .150), (0, s, 0), [(-.06, .060), (.030, .062), (.034, .070), (.030, .078), (.0, .080)], 'text_white', 32)
        lathe((1.55, s * (y - .03), .150), (0, s, 0), [(0, 0), (0, .060)], 'text_dark', 24)
        for a in (-.03, 0, .03):
            slab((1.55 + a, s * (y + .006), .150), (.004, .006, .110), 'steel', .001)
    slab((-.10, 0, .285), (.30, .24, .05), 'text_dark', .014)
    g, o = [], Vector((-2.05, 0, .10))
    rod((-2.05, 0, -.12), (-2.05, 0, .28), .045, 'plastic_dark', 24, group=g)
    slab((-2.05, 0, .16), (.20, .035, .30), 'plastic_dark', .015, group=g)
    lathe((-2.05, 0, .30), (1, 0, 0), [(-.15, .030), (-.12, .050), (.0, .060), (.12, .056), (.18, .034), (.20, 0)], 'plastic_dark', 32, group=g, angle=45)
    lathe((-2.05, 0, .30), (1, 0, 0), [(-.235, .118), (-.240, .126), (-.225, .138), (-.150, .140), (-.095, .128), (-.090, .122), (-.150, .116), (-.235, .118)], 'plastic_dark', 48, group=g, angle=45)
    slab((-2.05 - .165, 0, .30), (.050, .010, .250), 'plastic_dark', .003, group=g)
    turning(g, (-2.05, 0, 0), (0, 0, 1), 2, 1.)
    propeller((-2.05 - .185, 0, .30), (-1, 0, 0), .110, .030, 4, 'bronze', 'bronze', pitch=1., spin=1, rate=.012, area=.6, yaw=2, pivot=[-2.05, 0, 0])
    slab((-2.02, 0, -.20), (.20, .42, .30), 'super_white', .04)
    eye((-.20, 0, -1.31))


def person(o, mat='boat_orange', h=1.75):
    """A small figure that shows the scale of the ship."""
    o = Vector(o)
    rod(o, o - Vector((0, 0, .85 * h * .55)), .13, 'text_dark', 8)
    lathe(o - Vector((0, 0, .45 * h)), (0, 0, -1), [(0, .14), (.10, .19), (.42, .23), (.52, .16), (.56, .07)], mat, 10)
    ball(o - Vector((0, 0, h - .12)), .115, 'paint_white', 10)


def block(x0, x1, w0, w1, z0, z1, mat='super_white', front=0., back=0., r=.25, crown=0.):
    """Deckhouse from the depth z0 up to z1. front and back lean the walls."""
    S = []
    for z, k in ((z0, 0), (z1, 1)):
        a, b = x0 + back * k, x1 - front * k
        w = w0 + (w1 - w0) * k
        S.append([(x, y, z) for x, y in soft([(a, -w / 2), *([(b - 1.2 * crown, -w / 2)] if crown else []), (b, -w / 2 + crown), (b, w / 2 - crown), *([(b - 1.2 * crown, w / 2)] if crown else []), (a, w / 2)], r, 3)])
    o = loft(S, mat, angle=30)
    o['fine'] = .30 * abs(z1 - z0)
    return o


def lifeboat(o, s, l=7.5):
    x, y, z = o
    S = []
    for k in range(17):
        t = k / 16
        w = max(1 - abs(2 * t - 1) ** 3.2, .02) ** .6
        S.append([(x + l * (t - .5), y + 1.25 * w * math.cos(a) * (1 if abs(math.cos(a)) < .9 else 1), z - (1.25 if math.sin(a) > 0 else 1.0) * w ** .7 * math.sin(a)) for a in [2 * math.pi * i / 20 for i in range(20)]])
    loft(S, 'boat_orange', angle=60)
    slab((x + .5, y, z - 1.35), (2.2, 1.1, .5), 'boat_orange', .2)
    for q in (-.32, .32):
        tube([(x + q * l, y - s * 2.1, z + 1.9), (x + q * l, y - s * 1.7, z - 2.2), (x + q * l, y, z - 2.5), (x + q * l, y, z - 1.1)], .13, 'super_white', smooth=False)


def supply_vessel():
    """Offshore supply vessel, 83 m x 18 m, draft 5 m."""
    L, T = 83., 5.
    half = lambda s: ((8.6 + .4 * min(s / .2, 1) if s < .58 else 9. * max(1 - ((s - .58) / .42) ** 2.0, 0) ** .95) + .02,  # noqa: E731
                      (9.0 if s < .66 else 9. * max(1 - ((s - .66) / .34) ** 2.8, 0) ** .62) + .05)
    keel = lambda s: T * (1 - .55 * (1 - smooth(-.10, .24, s)) - .06 * smooth(.9, 1, s))  # noqa: E731
    main, fore = 3.0, 8.6
    deck = lambda s: main + (fore - main + 1.2 * smooth(.7, 1, s)) * smooth(.605, .635, s)  # noqa: E731
    full = lambda s: .93 - .55 * smooth(.55, 1, s)  # noqa: E731
    rake = lambda s, h: 3.0 * max(h, 0) * smooth(.8, 1, s) - 3.5 * max(-h, 0) * smooth(.82, 1, s) * (1 - max(-h, 0)) * 2  # noqa: E731
    shell = hull(L, half, keel, deck, full, rake, ['antifouling', 'text_white', 'hull_orange'], [.25, .65], stations=150, girth=24)
    lathe((37.6, 0, 2.9), (1, 0, 0), [(-8, .2), (-6, 1.0), (-2, 1.75), (1.4, 1.85), (3.4, 1.45), (4.5, .75), (4.9, 0)], 'antifouling', 32, angle=60)
    X = lambda s: L * (s - .5)  # noqa: E731
    # Work deck with wood sheathing, cargo rails and deck cargo
    deck_strip(L, half, deck, rake, 'wood_deck', .012, .60, 1.7, .10, 10)
    deck_strip(L, half, deck, rake, 'deck_green', .012, .60, .35, .06, 10)
    deck_strip(L, half, deck, rake, 'deck_green', .64, .985, .30, .06, 30)
    bulwark(L, half, deck, rake, 'hull_orange', .0, .60, 1.4, .25, 12)
    bulwark(L, half, deck, rake, 'hull_orange', .64, 1., 1.3, .25, 50, flare=.12)
    for s in (-1, 1):
        rod((X(.02), s * 7.3, -main - 2.5), (X(.60), s * 7.3, -main - 2.5), .22, 'signal_yellow', 12)
        for k in range(17):
            x = X(.02) + k * 2.98
            slab((x, s * 7.55, -main - 1.25), (.35, .55, 2.5), 'hull_orange', .06)
        for k in range(9):
            slab((X(.05) + 5.4 * k, s * 8.99, -main + .9), (2.2, .06, .5), 'text_dark', .02)
        tube([(X(q), s * (half(q)[1] + .04), -2.55) for q in [.0, .1, .2, .3, .4, .5, .6]], .22, 'rubber')
        stick(text('OCEANTWIN SUPPORTER', (X(.77), s * 9, -6.6), 1.35, 'text_white', s, .2), shell, s, .03)
        for q, z in ((.93, 1.6),):
            lathe((X(q), s * half(q)[0] * .80, 1.8), (0, s, 0), [(-.5, 0), (.3, 1.0), (.4, 1.15), (.3, 1.25)], 'text_dark', 32)
    for x, y, k in ((-30, -3.4, 0), (-30, 0, 4), (-30, 3.4, 2), (-22, -3.4, 5), (-22, 3.4, 1), (-14.5, -3.4, 3), (-14.5, -.4, 4)):
        slab((x, y, -main - 1.42), (6.06, 2.44, 2.59), f'container_{k}', .05)
        for q in range(12):
            for e in (-1, 1):
                slab((x - 2.7 + q * .49, y + e * 1.235, -main - 1.42), (.16, .05, 2.3), f'container_{k}', .02)
    for k in range(6):
        rod((-9.6 + .0, 1.2 + k * .72, -main - .45), (3.6, 1.2 + k * .72, -main - .45), .33, 'steel_dark', 16)
    for k in range(5):
        rod((-9.6, 1.56 + k * .72, -main - 1.05), (3.6, 1.56 + k * .72, -main - 1.05), .33, 'steel_dark', 16)
    slab((1.0, -3.8, -main - 1.2), (4.2, 4.0, 2.2), 'signal_yellow', .1)
    for x, y in ((-34, 5.2), (-6, -5.6), (6, 5.4)):
        person((x, y, -main - .1))
    # Crane on the starboard side
    rod((5.5, 6.6, -main), (5.5, 6.6, -12.6), .75, 'signal_yellow', 24)
    slab((5.2, 6.6, -13.3), (2.4, 1.9, 1.7), 'signal_yellow', .2)
    slab((-3.2, 6.6, -14.3), (16.5, .8, .95), 'signal_yellow', .1, turned(pitch=.10))
    rod((4.4, 6.6, -12.2), (-.6, 6.6, -13.7), .22, 'steel', 12)
    rod((-11.0, 6.6, -13.9), (-11.0, 6.6, -7.2), .05, 'text_dark', 6)
    slab((-11.0, 6.6, -6.9), (.5, .5, .8), 'signal_red', .1)
    # Superstructure in the bow
    f = fore
    block(9.5, 29.0, 15.9, 15.7, -f + .3, -f - 2.9, crown=2.6, front=.4)
    block(10.5, 27.5, 15.3, 15.0, -f - 2.9, -f - 5.8, crown=2.6, front=.5)
    block(11.5, 26.0, 14.6, 14.3, -f - 5.8, -f - 8.7, crown=2.4, front=.6)
    block(11.6, 24.6, 14.2, 17.0, -f - 8.7, -f - 12.0, crown=3.2, front=-.9, back=-.3)
    slab((17.8, 0, -f - 12.1), (15.6, 17.8, .28), 'super_white', .1)
    for z, x0, x1, w, n in ((-f - 1.6, 10.4, 25.6, 15.84, 9), (-f - 4.5, 11.6, 24.2, 15.18, 8), (-f - 7.4, 12.6, 22.8, 14.48, 7)):
        for s in (-1, 1):
            windows(x0 if s > 0 else x1, x1 if s > 0 else x0, s * w / 2, s * w / 2, z, .95, n, 'window', .52, 'paint_grey')
    for z, x, w in ((-f - 1.6, 28.83, 10.0), (-f - 4.5, 27.25, 9.4), (-f - 7.4, 25.7, 9.0)):
        windows(x, x, w / 2, -w / 2, z, .95, 7, 'window', .5, 'paint_grey')
    # Bridge windows all around
    z = -f - 10.55
    for s in (-1, 1):
        a, b = (11.8, s * 7.82), (21.0, s * 7.82)
        p, q = (a, b) if s > 0 else (b, a)
        windows(p[0], q[0], p[1], q[1], z, 1.45, 8, 'window', .10)
        a, b = (21.45, s * 7.62), (24.85, s * 4.80)
        p, q = (a, b) if s > 0 else (b, a)
        windows(p[0], q[0], p[1], q[1], z, 1.45, 3, 'window', .10)
    windows(25.22, 25.22, 4.4, -4.4, z, 1.45, 7, 'window', .10)
    windows(11.35, 11.35, -6.6, 6.6, z, 1.45, 9, 'window', .10)
    for q in (-f - 2.9, -f - 5.8, -f - 8.7):  # deck edges and railings
        x0, x1, w = {-f - 2.9: (9.7, 28.3, 15.5), -f - 5.8: (10.7, 26.6, 14.8), -f - 8.7: (11.7, 25.0, 14.1)}[q]
        rail([(x0, -w / 2, q), (x1 - 2, -w / 2, q), (x1, -w / 2 + 2.4, q), (x1, w / 2 - 2.4, q), (x1 - 2, w / 2, q), (x0, w / 2, q), (x0, -w / 2, q)], 1.05, 'super_white', .045, 1.8, 3)
    rail([(10.4, -8.4, -f - 12.2), (22, -8.4, -f - 12.2), (25, -5, -f - 12.2), (25, 5, -f - 12.2), (22, 8.4, -f - 12.2), (10.4, 8.4, -f - 12.2), (10.4, -8.4, -f - 12.2)], 1.05, 'super_white', .045, 1.8, 3)
    for s in (-1, 1):  # funnels, rescue boat, fire monitors
        block(6.2, 9.8, 2.6, 2.2, -main, -f - 9.0, 'hull_orange', .3, .3, .35)
        for o in PARTS[-1:]:
            for v in o.data.vertices:
                v.co.y += s * 6.6
        for d in (-.5, .5):
            rod((7.8 + d, s * 6.6, -f - 8.8), (7.6 + d, s * 6.6, -f - 10.4), .30, 'steel_dark', 16)
        rod((21.0, s * 6.6, -f - 12.2), (21.0, s * 6.6, -f - 13.4), .16, 'signal_red', 12)
        rod((21.0, s * 6.6, -f - 13.4), (22.3, s * 6.8, -f - 13.9), .15, 'signal_red', 12, .10)
        lathe((12.6, s * 6.4, -f - 12.2), (0, 0, -1), [(0, .5), (.5, .55), (.9, .95), (1.6, .95), (2.2, .62), (2.45, 0)], 'super_white', 32, angle=50)
        lathe((10.6, s * 8.9, -f - 1.2), (0, 0, -1), [(-.5, .30), (.5, .30)], 'super_white', 20)
        slab((X(.545), s * 6.4, -main - 3.1), (4.6, 1.7, .9), 'boat_orange', .35, segments=5)
        for d in (-1.4, 1.4):
            rod((X(.545) + d, s * 6.4, -main), (X(.545) + d, s * 6.4, -main - 2.7), .12, 'super_white', 8)
    block(14.5, 17.0, 2.6, 1.6, -f - 12.2, -f - 17.0, 'super_white', .5, .5, .3)  # mast
    slab((15.7, 0, -f - 15.2), (2.6, 5.4, .2), 'super_white', .05)
    slab((15.7, 0, -f - 17.0), (2.2, 3.4, .2), 'super_white', .05)
    radar((16.4, 1.5, -f - 15.3), 3.2)
    radar((16.4, -1.5, -f - 17.1), 2.4)
    for x, y, h in ((15.2, 0, 4.5), (15.4, 2.4, 3.0), (15.4, -2.4, 3.2), (12.6, 3.2, 5.0), (12.6, -3.2, 5.0)):
        z = -f - (17 if abs(y) < 2 else 15.2 if abs(y) < 3 else 12.2)
        rod((x, y, z), (x, y, z - h), .05, 'super_white', 8, .02)
    slab((35.2, 0, -f - 1.55), (2.6, 3.0, 1.1), 'deck_green', .2)  # windlass
    for s in (-1, 1):
        rod((35.0, s * .5, -f - 2.2), (35.0, s * 2.0, -f - 2.2), .62, 'steel_dark', 20)
        slab((X(.955), s * (half(.955)[0] * .92 + .35), -5.0), (1.3, .5, 1.6), 'chain', .15)
    # Azimuth thrusters
    for y, k in ((7.0, 2), (-7.0, 3)):
        g = []
        rod((-39.5, y * .75, 1.8), (-39.5, y * .75, 3.9), .85, 'antifouling', 24, group=g)
        lathe((-39.5, y * .75, 3.9), (1, 0, 0), [(-1.5, .45), (-1.2, .62), (1.0, .70), (1.7, .45), (1.9, 0)], 'antifouling', 32, group=g, angle=45)
        lathe((-39.5, y * .75, 3.9), (1, 0, 0), [(-2.6, 1.42), (-2.65, 1.50), (-2.4, 1.66), (-1.7, 1.70), (-1.2, 1.55), (-1.15, 1.46), (-1.8, 1.40), (-2.6, 1.42)], 'antifouling', 48, group=g, angle=45)
        turning(g, (-39.5, y * .75, 0), (0, 0, 1), k + 2, 1.)
        propeller((-39.5 - 1.9, y * .75, 3.9), (-1, 0, 0), 1.36, .36, 4, 'bronze', 'bronze', spin=k, rate=.1047, area=.6, yaw=k + 2, pivot=[-39.5, y * .75, 0])
    eye((25.6, 0, -f - 11.0))


def container_ship():
    """Container ship of 175 m x 25.4 m, draft 8.5 m, with six rows of holds and a house aft."""
    L, T, B = 175., 8.5, 25.4
    half = lambda s: ((12.7 * (.30 + .70 * smooth(-.05, .30, s)) if s < .45 else 12.7 * max(1 - ((s - .45) / .55) ** 2.4, 0) ** 1.05) + .03,  # noqa: E731
                      (12.7 * (.80 + .20 * smooth(-.05, .18, s)) if s < .62 else 12.7 * max(1 - ((s - .62) / .38) ** 2.9, 0) ** .72) + .08)
    keel = lambda s: T * (.10 + .90 * smooth(-.02, .17, s)) if s < .2 else T  # noqa: E731
    main = 6.9
    deck = lambda s: main + 3.6 * smooth(.905, .925, s) + .8 * smooth(.9, 1, s)  # noqa: E731
    full = lambda s: .95 - .72 * smooth(.50, 1, s) - .62 * (1 - smooth(.0, .30, s))  # noqa: E731
    rake = lambda s, h: 7.0 * max(h, 0) ** 1.1 * smooth(.86, 1, s) - 1.6 * math.sin(math.pi * max(-h, 0)) * smooth(.88, 1, s)  # noqa: E731
    shell = hull(L, half, keel, deck, full, rake, ['antifouling', 'text_white', 'hull_blue'], [.35, .85], stations=170, girth=26)
    lathe((84.5, 0, 5.0), (1, 0, 0), [(-14, .3), (-10, 1.5), (-4, 2.9), (0, 3.1), (3.2, 2.7), (5.4, 1.7), (6.6, .7), (6.9, 0)], 'antifouling', 40, angle=60)
    X = lambda s: L * (s - .5)  # noqa: E731
    deck_strip(L, half, deck, rake, 'deck_red', .004, .905, .15, .06, 40)
    deck_strip(L, half, deck, rake, 'deck_red', .926, .990, .25, .06, 20)
    bulwark(L, half, deck, rake, 'hull_blue', .92, 1., 1.5, .3, 40, flare=.35)
    for s in (-1, 1):
        rail([(X(q) + rake(q, 1), s * (half(q)[1] - .2), -deck(q)) for q in [.004, .05, .1, .15, .3, .5, .62, .7, .78, .84, .88, .905]], 1.1, 'super_white', .05, 3.6, 3)
        stick(text('OCEANTWIN LINE', (X(.50), s * 12.78, -3.9), 4.2, 'text_white', s, .05), shell, s, .04)
        stick(text('HORIZON', (X(.945) + 1.5, s * 9, -8.2), 1.6, 'text_white', s, .05), shell, s, .05)
        slab((X(.93) + 2.4, s * (half(.93)[0] * .80 + 1.5), -5.6), (1.7, .7, 2.4), 'chain', .2)
        rod((X(.93) + 2.4, s * (half(.93)[0] * .80 + 1.4), -7.6), (X(.93) + 2.4, s * (half(.93)[0] * .80 + 1.0), -4.6), .22, 'chain', 12)
        for k in range(18):  # draft marks
            slab((X(.50), s * 12.76, 3.0 - .5 * k + .5), (.45, .04, .16), 'text_white', .01)
    # Hatch covers, lashing bridges and container stacks
    rng, x, bay = random.Random(11), X(.255), 0
    lines = [.30, .20, .16, .14, .12, .08]
    while x < X(.895):
        free = 2 * (half((x + 13) / L + .5)[1] - .55)
        rows = min(10, int(free / 2.50))
        slab((x + 6.1, 0, -main - .85), (12.4, min(rows * 2.5, 23.0), 1.7), 'hatch', .12)
        most = 5 if .3 < (x / L + .5) < .8 else 4
        stack = [max(1, most - (rng.random() < .35) - (rng.random() < .15) - (1 if abs(j - (rows - 1) / 2) > rows / 2 - 1 and rng.random() < .3 else 0)) for j in range(rows)]
        for j in range(rows):
            for k in range(stack[j]):
                c = rng.choices(range(6), lines)[0]
                y, z = (j - (rows - 1) / 2) * 2.50, -main - 1.75 - 1.30 - 2.60 * k
                if 0 < j < rows - 1 and k < stack[j] - 1 and k < min(stack[j - 1], stack[j + 1]) and 0 < bay < 10:
                    continue
                slab((x + 6.1, y, z), (12.19, 2.44, 2.59), f'container_{c}', 0, segments=1)
                for s in ([-1] if j == 0 else []) + ([1] if j == rows - 1 else []):
                    v, f = [], []
                    for q in range(20):
                        for d, e in ((0, .004), (.10, .06), (.32, .06), (.42, .004)):
                            v += [(x + .30 + q * .585 + d, y + s * (1.22 + e), z - 1.16), (x + .30 + q * .585 + d, y + s * (1.22 + e), z + 1.16)]
                    f = [(2 * q, 2 * q + 1, 2 * q + 3, 2 * q + 2) for q in range(79)]
                    o = pydata('slab', v, f, f'container_{c}', angle=20)
                    if o.data.polygons[20].normal.y * s < 0:
                        o.data.flip_normals()
        if rows > 6:
            for y in [(-rows / 2 + q) * 2.5 for q in range(rows + 1)]:
                rod((x + 12.75, y, -main), (x + 12.75, y, -main - 7.2), .09, 'deck_red', 6)
            for h in (3.4, 6.0):
                slab((x + 12.75, 0, -main - h), (.55, rows * 2.5 + .3, .10), 'deck_red', .02)
        x, bay = x + 13.25, bay + 1
    # House
    h0, x0, x1 = -main, X(.125), X(.205)
    for k in range(6):
        w = 23.6 if k < 1 else 19.6
        block(x0, x1, w, w, h0 - 2.9 * k, h0 - 2.9 * (k + 1), r=.35)
        slab(((x0 + x1) / 2, 0, h0 - 2.9 * (k + 1)), (x1 - x0 + 1.6, w + 1.5, .16), 'super_white', .04)
        if k:
            for s in (-1, 1):
                windows(x0 + 1.4 if s > 0 else x1 - 1.0, x1 - 1.0 if s > 0 else x0 + 1.4, s * w / 2, s * w / 2, h0 - 2.9 * k - 1.6, .85, 6, 'window', .62, 'paint_grey')
                rail([(x0 - .6, s * (w / 2 + .6), h0 - 2.9 * (k + 1) - .08), (x1 + .6, s * (w / 2 + .6), h0 - 2.9 * (k + 1) - .08)], 1.05, 'super_white', .045, 2.4, 3)
            windows(x1, x1, w / 2 - .8, -w / 2 + .8, h0 - 2.9 * k - 1.6, .85, 10, 'window', .55, 'paint_grey')
    z = h0 - 17.4
    block(x0 + 3.0, x1 + .8, 18.6, 18.6, z, z - 3.0, front=-.5, r=.3)
    slab((x1 - 2.2, 0, z - .25), (5.2, 26.6, .30), 'super_white', .06)  # bridge wings
    for s in (-1, 1):
        slab((x1 - 2.2, s * 13.2, z - .85), (5.2, .14, 1.15), 'super_white', .03)
        slab((x1 + .35, s * 11.3, z - .85), (.14, 4.0, 1.15), 'super_white', .03)
        slab((x1 - 4.7, s * 11.3, z - .85), (.14, 4.0, 1.15), 'super_white', .03)
        lathe((x1 - .2, s * 13.3, z - 1.2), (.6, s, 0), [(-.2, 0), (-.2, .28), (.2, .28), (.34, .16), (.36, 0)], 'lamp_green' if s > 0 else 'lamp_red', 20)
        windows(x0 + 3.6 if s > 0 else x1 + .4, x1 + .4 if s > 0 else x0 + 3.6, s * 9.34, s * 9.34, z - 1.75, 1.35, 6, 'window', .12)
        lifeboat(((x0 + x1) / 2 - 1.5, s * 12.1, h0 - 5.6), s)
    windows(x1 + 1.12, x1 + 1.12, 9.0, -9.0, z - 1.75, 1.35, 13, 'window', .10)
    slab(((x0 + x1) / 2 + 2.0, 0, z - 3.1), (12.6, 19.8, .24), 'super_white', .06)
    rail([(x0 + 2.6, -9.6, z - 3.2), (x1 + 1.2, -9.6, z - 3.2), (x1 + 1.2, 9.6, z - 3.2), (x0 + 2.6, 9.6, z - 3.2), (x0 + 2.6, -9.6, z - 3.2)], 1.05, 'super_white', .045, 2.4, 3)
    block(x1 - 6.0, x1 - 3.6, 2.4, 1.2, z - 3.2, z - 10.0, 'super_white', .6, .6, .25)
    for h, w in ((6.2, 5.0), (8.6, 3.4)):
        slab((x1 - 4.4, 0, z - h), (2.6, w, .18), 'super_white', .04)
    radar((x1 - 3.6, 1.2, z - 6.3), 3.6)
    radar((x1 - 3.8, -.6, z - 8.7), 2.6)
    for y, h in ((0, 5.0), (2.0, 2.6), (-2.0, 2.6)):
        rod((x1 - 4.6, y, z - (10 if y == 0 else 6.3)), (x1 - 4.6, y, z - (10 if y == 0 else 6.3) - h), .06, 'super_white', 8, .02)
    for y in (-6.5, 6.5):
        lathe((x1 - 7.0, y, z - 3.2), (0, 0, -1), [(0, .45), (.7, .5), (1.1, .9), (1.8, .95), (2.4, .62), (2.65, 0)], 'super_white', 32, angle=50)
    # Funnel
    block(x0 - 8.6, x0 - 1.8, 7.6, 6.4, h0, h0 - 14.0, 'super_white', .4, .4, .8)
    block(x0 - 8.4, x0 - 2.3, 6.4, 5.8, h0 - 14.0, h0 - 20.5, 'funnel_blue', .3, .8, .9)
    slab((x0 - 5.2, 0, h0 - 17.3), (6.45, 6.35, 1.4), 'text_white', .5)
    for a, y in ((-6.4, 1.1), (-6.4, -1.1), (-4.2, 1.1), (-4.2, -1.1)):
        rod((x0 + a, y, h0 - 20.2), (x0 + a - .35, y, h0 - 22.6), .42, 'steel_dark', 16)
    # Mooring decks
    for q, ys in ((.955, (-2.6, 2.6)), (.045, (-6, 0, 6))):
        for y in ys:
            slab((X(q), y, -deck(q) - .5), (2.4, 2.2, .9), 'deck_green', .15)
            rod((X(q), y - 1.0, -deck(q) - 1.1), (X(q), y + 1.0, -deck(q) - 1.1), .7, 'steel_dark', 20)
    rod((X(.965), 0, -deck(.96)), (X(.965), 0, -deck(.96) - 11.0), .30, 'super_white', 12, .16)
    slab((X(.965), 0, -deck(.96) - 8.0), (.5, 2.6, .2), 'super_white', .05)
    # Rudder and propeller
    g = []
    S = [[(-.5 * L + .3 + (x + .32) * c, y * c, z) for x, y in airfoil(1., .17, 14)] for z, c in ((-.2, 5.6), (3.5, 5.2), (7.9, 4.6))]
    loft(S, 'antifouling', group=g, angle=45)
    turning(g, (-.5 * L - .6, 0, 0), (0, 0, 1), 0, -1.)
    lathe((X(.045), 0, 5.0), (-1, 0, 0), [(-9, 0), (-8, .5), (-3, .95), (0, .80)], 'antifouling', 32)
    propeller((X(.045) - .5, 0, 5.0), (-1, 0, 0), 3.2665, .62, 5, 'bronze', 'bronze', spin=1, rate=.1047, area=.72, skew=.55)
    eye((x1 + 1.5, 0, z - 2.0))


# ---------------------------------------------------------------- shading by the surroundings and export
def patch(net, nu, nv):
    """Points of a cubic surface from its 4 x n control points, with the weights 1, 1/3, 1/3, 1 across and equal knots along the ship."""
    m = len(net[0])
    knots = [0.] * 4 + [i / (m - 3) for i in range(1, m - 3)] + [1.] * 4

    def along(t):
        N = [1. if knots[i] <= t < knots[i + 1] or (t >= 1. and i == m - 1) else 0. for i in range(m + 3)]
        for d in range(1, 4):
            N = [(N[i] * (t - knots[i]) / (knots[i + d] - knots[i]) if knots[i + d] > knots[i] else 0.) +
                 (N[i + 1] * (knots[i + d + 1] - t) / (knots[i + d + 1] - knots[i + 1]) if knots[i + d + 1] > knots[i + 1] else 0.) for i in range(m + 3 - d)]
        return N

    rows = []
    for j in range(nv + 1):
        t = j / nv
        A = [w * b for w, b in zip((1, 1 / 3, 1 / 3, 1), ((1 - t) ** 3, 3 * t * (1 - t) ** 2, 3 * t * t * (1 - t), t ** 3))]
        rows.append([[sum(a * b * net[r][c][k] for r, a in enumerate(A) for c, b in enumerate(N)) / sum(A) for k in range(3)] for N in (along(i / nu) for i in range(nu + 1))])
    return rows


def rexrov2():
    """Own drawing of a work-class ROV with the places of the thrusters, the size and the frame of RexROV 2: float on top, two side plates, a skid."""
    import bmesh  # noqa: F401
    black, metal = 'hdpe_black', 'aluminium'
    r = .125
    ducts = [(-.8217, 0., 1, (.258819, 0, -.965926)), (.8654, .5322, 2, (0, -.382683, -.923880)), (.8654, -.5322, 3, (0, -.382683, .923880))]
    outline = soft([(-1.28, -.74), (1.10, -.74), (1.28, -.50), (1.28, .50), (1.10, .74), (-1.28, .74)], [.10, .12, .16, .16, .12, .10])
    plate(outline, [ring(x, y, .185, 40) for x, y, _, _ in ducts], .30, 'signal_yellow', level(-.63), .025)
    plate(soft([(-1.26, -.72), (1.09, -.72), (1.26, -.49), (1.26, .49), (1.09, .72), (-1.26, .72)], .10), [ring(x, y, .185, 40) for x, y, _, _ in ducts], .08, black, level(-.44), .008)
    for x, y, n, axis in ducts:
        z = -.589 if n == 1 else -.5332
        thruster((x, y, z), axis, r * 1.12, n, blade='bronze', rate=1.6)
        lathe((x, y, -.79), (0, 0, 1), [(0, .185), (0, .205), (.02, .205), (.02, .185)], black, 40)
        for k in range(4):  # grid above the duct
            t = math.pi * k / 4 + .4
            rod((x + .19 * math.cos(t), y + .19 * math.sin(t), -.792), (x - .19 * math.cos(t), y - .19 * math.sin(t), -.792), .006, 'steel', 8)
    thruster((.4878, 0, -.2373), (0, -1, 0), r * 1.12, 0, blade='bronze', rate=1.6)
    for s, n in ((-1, 4), (1, 5)):
        thruster((-.7076, s * .5129, -.2404), (.906308, s * .422618, 0), r * 1.12, n, blade='bronze', rate=1.6)
        rod((-.7076, s * .5129, -.38), (-.7076, s * .5129, -.43), .05, black, 16)
        rod((.4878, s * .10, -.36), (.4878, s * .10, -.43), .03, black, 16)
        # Side plates with openings
        side = soft([(-1.26, -.42), (1.05, -.42), (1.20, -.10), (1.24, .70), (-1.26, .70)], [.02, .05, .06, .03, .03])
        holes = [soft([(-1.12, -.33), (-.30, -.33), (-.30, .10), (-1.12, .10)], .06), soft([(-.18, -.33), (.92, -.33), (1.02, -.05), (1.02, .10), (-.18, .10)], .06),
                 soft([(-1.12, .22), (-.30, .22), (-.30, .58), (-1.12, .58)], .06), soft([(-.18, .22), (1.06, .22), (1.09, .58), (-.18, .58)], .06)]
        plate(side, holes, .05, metal, upright(s * .69), .004)
        slab((-.02, s * .69, .735), (2.52, .11, .07), black, .02)
        for x in (-1.0, -.24, .55, 1.1):
            rod((x, s * .72, .66), (x, s * .735, .66), .016, 'steel', 12)
            rod((x, s * .72, -.40), (x, s * .735, -.40), .016, 'steel', 12)
        text('OCEANTWIN', (.02, s * .7415, -.63), .15, 'text_dark', side=s)
        slab((-.9, s * .742, -.63), (.34, .004, .16), 'text_white', .001)  # draft marks for the crew
        # Pressure housings
        rod((-.85, s * .33, .10), (.10, s * .33, .10), .125, 'anodized_blue' if s > 0 else 'steel', 40)
        for x in (-.85, .10):
            rod((x - .02, s * .33, .10), (x + .03, s * .33, .10), .140, 'steel_dark', 40)
        for x in (-.62, -.14):
            slab((x, s * .33, .235), (.05, .30, .03), black, .005)
        # Lamps and cameras
        for q, y in enumerate((.55, .30)):
            lathe((1.24, s * y, -.42), (1, 0, 0), [(-.10, 0), (-.10, .045), (.05, .055), (.07, .060), (.07, .050)], black, 28)
            lathe((1.24, s * y, -.42), (1, 0, 0), [(.052, 0), (.052, .050)], 'led', 24)
            rod((1.20, s * y, -.42), (1.20, s * y, -.47), .012, 'steel', 10)
            lamp((1.33, s * y, -.42))
        rod((1.12, s * .12, .02), (1.30, s * .12, .02), .045, 'steel_dark', 28)
        lathe((1.30, s * .12, .02), (1, 0, 0), [(0, .043), (.004, .034), (-.004, 0)], 'lens', 28)
        # Arms, folded in front
        y = .50 * s
        rod((1.02, y, .40), (1.02, y, .18), .070, 'steel_dark', 24)
        ball((1.02, y, .16), .078, 'signal_orange', 24)
        rod((1.02, y, .16), (1.34, y - .05 * s, .06), .050, 'signal_orange', 20, top=.042)
        ball((1.34, y - .05 * s, .06), .060, 'steel_dark', 24)
        rod((1.34, y - .05 * s, .06), (1.22, y - .16 * s, .40), .042, 'signal_orange', 20, top=.034)
        rod((1.22, y - .16 * s, .40), (1.20, y - .18 * s, .47), .036, 'steel', 20)
        for f in (-1, 1):
            slab((1.195, y - .18 * s + .028 * f, .54), (.03, .014, .15), 'steel', .004, turned(0, 0, -.10 * f))
        tube([(1.02, y, .30), (.92, y - .02 * s, .20), (.70, y - .06 * s, .26), (.42, y - .08 * s, .30)], .014, 'cable')
    # Bars between the side plates
    for x, z in ((1.10, -.36), (-1.20, -.36), (1.16, .64), (-1.20, .64), (-.24, .64), (.50, .64), (1.10, .10)):
        rod((x, -.68, z), (x, .68, z), .028, metal, 16)
    plate(soft([(-1.22, -.66), (1.18, -.66), (1.18, .66), (-1.22, .66)], .04), [soft([(a, b), (a + .5, b), (a + .5, b + .52), (a, b + .52)], .05) for a in (-1.10, -.52, .06, .60) for b in (-.58, .06)], .03, black, level(.67), .003)
    # Motor and pump, oil tank, valves
    rod((-.10, 0, .38), (.38, 0, .38), .135, 'signal_red', 40)
    for k in range(12):
        t = 2 * math.pi * k / 12
        slab((.10, .140 * math.cos(t), .38 + .140 * math.sin(t)), (.34, .012, .012), 'signal_red', .002, turned(0, 0, t))
    rod((.38, 0, .38), (.52, 0, .38), .085, 'steel_dark', 32)
    rod((-.70, 0, .42), (-.22, 0, .42), .150, 'paint_white', 40)
    slab((.62, -.22, .36), (.26, .34, .26), 'steel', .012)
    for k in range(5):
        rod((.76, -.34 + .06 * k, .36), (.80, -.34 + .06 * k, .36), .018, 'steel_dark', 12)
        tube([(.80, -.34 + .06 * k, .36), (.90, -.30 + .08 * k, .30), (.86, -.20 + .10 * k, .14), (.70, -.10 + .08 * k, .04)], .010, 'cable')
    slab((.62, .22, .36), (.24, .28, .24), 'plastic_dark', .015)
    # Pan and tilt unit, sonar, lifting point, echo sounder and Doppler log
    rod((1.14, 0, -.40), (1.14, 0, -.28), .055, 'steel_dark', 28)
    slab((1.16, 0, -.23), (.14, .20, .12), black, .02)
    rod((1.16, 0, -.23), (1.29, 0, -.23), .040, 'steel_dark', 28)
    lathe((1.29, 0, -.23), (1, 0, 0), [(0, .038), (.004, .030), (-.004, 0)], 'lens', 28)
    eye((1.32, 0, -.23))
    rod((1.05, 0, -.78), (1.05, 0, -.86), .045, black, 28)
    rod((1.05, 0, -.86), (1.05, 0, -.95), .055, 'plastic_dark', 32, top=.050)
    tube([(-.05, -.14, -.77), (-.05, -.14, -.90), (-.05, 0, -.97), (-.05, .14, -.90), (-.05, .14, -.77)], .024, 'steel')
    tube([(-.08, 0, -.94), (-.10, 0, -1.02), (-.20, .01, -1.12), (-.30, .02, -1.20)], .017, 'tether')
    rod((-.45, 0, .60), (-.45, 0, .70), .10, 'plastic_dark', 32)
    for k in range(4):
        t = math.pi / 2 * k + math.pi / 4
        rod((-.45 + .05 * math.cos(t), .05 * math.sin(t), .69), (-.45 + .05 * math.cos(t), .05 * math.sin(t), .705), .028, 'copper', 20)


def artemis():
    """Motor yacht of 56 m, our own design. The hull and the plan of the houses come from artemis.py."""
    import artemis as form
    import bmesh
    draft, middle = 2.95, 26.25
    at = lambda x, y, z: (x - middle, y, draft - z)  # noqa: E731
    navy, white, glass = 'paint_navy', 'super_white', 'window'
    # Hull in three colors
    rows = [[at(*q) for q in form.section(x, 18, 8)] for x in form.stations(64)]
    V, F, M = [], [], []
    for s in (1, -1):
        n, w = len(V), len(rows[0])
        V += [(x, s * y, z) for row in rows for x, y, z in row]
        F += [[n + j * w + i, n + j * w + i + 1, n + (j + 1) * w + i + 1, n + (j + 1) * w + i] for j in range(len(rows) - 1) for i in range(w - 1)]
    M = [0 if sum(V[q][2] for q in f) / 4 < -.22 else 1 for f in F]
    shell = pydata('hull', V, F, [navy, 'antifouling', white], M, angle=42)
    b = bmesh.new()
    b.from_mesh(shell.data)
    for level in (-.22, -.36):
        bmesh.ops.bisect_plane(b, geom=b.verts[:] + b.edges[:] + b.faces[:], plane_co=(0, 0, level), plane_no=(0, 0, 1))
    for f in b.faces:
        z = f.calc_center_median().z
        f.material_index = 1 if z > -.22 else 2 if z > -.36 else 0
    b.to_mesh(shell.data)
    b.free()
    end = rows[0]
    pydata('transom', [(x, s * y, z) for x, y, z in end for s in (1, -1)], [[2 * i, 2 * i + 1, 2 * i + 3, 2 * i + 2] for i in range(len(end) - 1)], navy, angle=30)
    tip = [form.LWL + (form.BULB_TIP - form.LWL) * math.sin(math.pi / 2 * i / 10) for i in range(11)]
    loft([[at(x, form.BULB_WIDTH * form.bulb(x) * math.sin(2 * math.pi * j / 32), form.BULB_Z - max(form.BULB_HEIGHT * form.bulb(x), .001) * math.cos(2 * math.pi * j / 32)) for j in range(32)] for x in tip], 'antifouling', angle=60)

    # Decks and bulwark
    def strip(half, x0, x1, z, mat, n=40):
        v = []
        for i in range(n + 1):
            x = x0 + (x1 - x0) * i / n
            v += [at(x, -half(x), z(x)), at(x, half(x), z(x))]
        o = pydata('deck', v, [(2 * i, 2 * i + 1, 2 * i + 3, 2 * i + 2) for i in range(n)], mat)
        if o.data.polygons[0].normal.z > 0:
            o.data.flip_normals()

    strip(lambda x: form.deck(x) - .04, 0, 53.25, lambda x: form.sheer(x) + .01, 'wood_deck')
    for s in (1, -1):
        wall = []
        for i in range(61):
            x = 1.2 + (53.2 - 1.2) * i / 60
            y, z, h = form.deck(x), form.sheer(x), .95 + .25 * smooth(30, 50, x)
            wall.append([at(x, s * y, z - .03), at(x + .012 * i / 10, s * (y - .03), z + h), at(x + .012 * i / 10, s * max(y - .15, .004), z + h), at(x, s * max(y - .13, .002), z - .03)])
        loft(wall, navy, angle=40)
        tube([at(1.2 + 52 * i / 40, s * max(form.deck(1.2 + 52 * i / 40) - .09, .01), form.sheer(1.2 + 52 * i / 40) + .97 + .25 * smooth(30, 50, 1.2 + 52 * i / 40)) for i in range(41)], .06, 'wood_deck', smooth=False)
        for k in range(11):  # port lights
            x = 9.5 + 3.05 * k
            y = form.water(x) + (form.deck(x) - form.water(x)) * .62
            a = math.atan2(form.deck(x + 1) - form.deck(x), 1)
            slab(at(x, s * y, 4.75), (1.15, .05, .42), glass, .10, turned(-s * a, 0, -s * math.atan2(form.deck(x) - form.water(x), form.sheer(x) - 3.15)))
        stick(text('ARTEMIS', at(42.5, s * 5.2, 5.45), .60, 'text_white', s, .1), shell, s, .03)

    # Three houses. Their sides follow the edge of the deck
    def outline(x0, x1, inset, nose, n=26):
        half = lambda x: max(form.deck(x) - inset, .35)  # noqa: E731
        a = [(x0 + (x1 - x0) * (1 - (1 - i / n) ** 1.6), 0) for i in range(n + 1)]
        a = [(x, half(x) * (1 - max((x - x1 + nose) / nose, 0) ** 3) ** (1 / 2.2)) for x, _ in a]
        a[-1] = (a[-1][0], .02)
        return a + [(x, -y) for x, y in reversed(a)]

    def tier(x0, x1, z0, z1, inset, lean=.15, front=1.4, back=.4, nose=6., mat=white):
        loft([[at(x, y, z0) for x, y in outline(x0 - back, x1 + front, inset, nose)], [at(x, y, z1) for x, y in outline(x0, x1, inset + lean, nose)]], mat, angle=35)

    def bands(x0, x1, z0, z1, inset, lean, front, nose, low, high):
        """The dark glass around a house."""
        k = [(low - z0) / (z1 - z0), (high - z0) / (z1 - z0)]
        loft([[at(x, y, z) for x, y in outline(x0 + 2.2, x1 + front * (1 - q) + .05, inset + lean * q - .035, nose)] for z, q in zip((low, high), k)], glass, angle=35)

    def roof(x0, x1, z, inset, nose, thick=.22):
        loft([[at(x, y, h) for x, y in outline(x0, x1, inset + e, nose)] for h, e in ((z - thick, .12), (z - .5 * thick, 0), (z, .06))], white, angle=35)

    tier(5.2, 41.5, 5.66, 8.7, .95, .10, 1.9, .3, 8.)
    bands(5.2, 41.5, 5.66, 8.7, .95, .10, 1.9, 8., 7.0, 8.25)
    roof(1.6, 42.6, 8.92, .35, 9.)
    tier(12., 37.5, 8.9, 11.45, 1.7, .25, 1.8, .3, 7.)
    bands(12., 37.5, 8.9, 11.45, 1.7, .25, 1.8, 7., 9.75, 11.0)
    roof(7.0, 38.6, 11.67, 1.25, 7.5)
    tier(19., 31., 11.65, 13.95, 2.5, .3, 1.5, .3, 5.)
    bands(19., 31., 11.65, 13.95, 2.5, .3, 1.5, 5., 12.45, 13.6)
    roof(14.5, 32., 14.25, 2.2, 5.5, .28)
    strip(lambda x: max(form.deck(x) - .55, .3), 2.2, 11.6, lambda x: 8.93, 'wood_deck', 8)
    strip(lambda x: max(form.deck(x) - 1.45, .3), 7.6, 18.6, lambda x: 11.68, 'wood_deck', 8)
    for s in (1, -1):  # posts and rails of the open decks
        for x in (2.4, 7.0):
            rod(at(x, s * 4.4, 5.6), at(x + .3, s * 4.45, 8.8), .09, white, 12)
        for x in (9.2,):
            rod(at(x, s * 3.4, 8.8), at(x + .3, s * 3.5, 11.6), .08, white, 12)
        for x in (15.4,):
            rod(at(x, s * 2.5, 11.6), at(x + .3, s * 2.6, 14.1), .08, white, 12)
        rail([at(x, s * (form.deck(x) - .55), 8.93) for x in (2.0, 6., 10., 14., 18., 22., 26.)], .95, 'steel', .028, 1.6, 3)
        rail([at(x, s * (form.deck(x) - 1.45), 11.68) for x in (7.4, 11., 15., 19.)], .95, 'steel', .028, 1.6, 3)
    rail([at(2.0, y, 8.93) for y in (-4.55, 0, 4.55)], .95, 'steel', .028, 1.5, 3)
    rail([at(7.4, y, 11.68) for y in (-3.65, 0, 3.65)], .95, 'steel', .028, 1.5, 3)
    # Bathing platform with steps, sofas, a tender on the foredeck
    slab(at(-1.25, 0, 3.32), (2.7, 6.6, .22), white, .08)
    slab(at(-1.25, 0, 3.44), (2.5, 6.3, .03), 'wood_deck', .01)
    slab(at(-.04, 0, 4.45), (.10, 5.0, 1.75), white, .04)
    for s in (1, -1):
        for k in range(5):
            slab(at(.1 + .30 * k, s * 3.35, 3.62 + .44 * k), (.42, 1.2, .10), 'wood_deck', .02)
    for x, w, z in ((3.6, 5., 5.9), (4.2, 5., 9.15), (9.6, 4., 11.9)):
        slab(at(x, 0, z), (1.0, w, .42), 'paint_cream', .10)
        slab(at(x - .45, 0, z + .32), (.22, w, .5), 'paint_cream', .08)
    slab(at(45.6, 0, 6.85), (2.2, 2.6, .40), 'paint_cream', .12)
    # Mast, domes, radar, lights
    S = [[at(23.7 - 1.4 * q + (1.5 - .95 * q) * math.cos(a), (.95 - .65 * q) * math.sin(a), 14.2 + 2.7 * q) for a in [2 * math.pi * i / 24 for i in range(24)]] for q in (0, .33, .66, 1)]
    loft(S, white, angle=50)
    for s in (1, -1):
        slab(at(22.9, s * 1.0, 15.7), (.7, 1.6, .12), white, .05)
        ball(at(22.9, s * 1.65, 16.25), .50, white, 24)
        ball(at(20.4, s * 1.2, 14.75), .42, white, 24)
        slab(at(31., s * (form.deck(31.) - 1.27), 11.56), (.30, .10, .20), 'lamp_green' if s > 0 else 'lamp_red', .03)
    radar(at(24.6, 0, 16.0), 2.4)
    rod(at(22.3, 0, 16.9), at(22.0, 0, 19.2), .035, white, 8)
    ball(at(22.15, 0, 18.0), .09, 'lamp_white', 10)
    for k in (.5, -.5):
        rod(at(22.6, k, 16.8), at(22.4, k * 1.1, 18.4), .02, 'text_dark', 6)
    # Shafts, brackets, propellers, rudders, fins and keels against roll
    for k, (s, name) in enumerate(((1, 'S'), (-1, 'P'))):
        y = 2.42 * s
        rod(at(5.5, y, 1.32), at(12.5, y - .55 * s, 2.2), .10, 'steel', 20)
        rod(at(5.6, y, 1.33), at(6.5, y - .07 * s, 1.44), .20, 'antifouling', 20)
        for q in (-1, 1):
            rod(at(6.0, y, 1.38), at(6.6, y + q * .55, 2.5), .07, 'antifouling', 10)
        propeller(at(5.2, y, 1.30), (-1, 0, 0), .8, .17, 5, 'bronze', 'bronze', spin=k, rate=.1047, area=.72, hand=s)
        g = []
        loft([[at(2.8 + c / 2 - c * (.5 - .5 * math.cos(math.pi * i / 10)) + .12 * (z - 1.5), y + e * .11 * c * (math.sin(math.pi * (i / 10) ** .6)), z) for e, i in [(1, i) for i in range(11)] + [(-1, 10 - i) for i in range(1, 10)]] for z, c in ((.62, 1.75), (1.5, 2.05), (2.36, 2.2))], 'antifouling', angle=40, group=g)
        rod(at(2.9, y, 2.2), at(2.9, y, 2.75), .13, 'steel_dark', 14, group=g)
        turning(g, at(2.9, y, 0), (0, 0, 1), 2, -1.)
        fin(at(22.2, s * (form.side(21.4, 1.1) - .15), 1.10), 1.7, 1.95, 1.3, .2, (0, s * .98, .2), .14, 'antifouling')
        loft([[at(x, s * (form.side(x, .95) - .05), .97), at(x, s * (form.side(x, .95) + .55), .72), at(x, s * (form.side(x, .95) - .05), .90)] for x in [15.75 + 1.05 * i for i in range(16)]], 'antifouling', angle=30)
    person(at(4.6, 2.6, 5.66), 'paint_navy')
    person(at(10.5, -2., 8.93), 'paint_white')
    lamp(at(38.0, 0, 11.9))
    eye(at(38.4, 0, 12.2))


def nivalis():
    """Icebreaking research vessel of 125 m, our own design. nivalis.json holds the control points of the hull and the corner points of the superstructure."""
    D = json.loads((pathlib.Path(__file__).parent / 'nivalis.json').read_text())
    # Hull, dark below the ice belt
    V, F, M = [], [], []
    for k, net in enumerate(D['hull']):
        deck = k > 15
        for s in (1, -1):
            g, n = patch(net, 26, 14 if not deck else 4), len(V)
            w = len(g[0])
            V += [(x, s * y, z) for row in g for x, y, z in row]
            for j in range(len(g) - 1):
                for i in range(w - 1):
                    f = [n + j * w + i, n + j * w + i + 1, n + (j + 1) * w + i + 1, n + (j + 1) * w + i]
                    F.append(f if s > 0 else f[::-1])
                    M.append(2 if deck else 0 if sum(V[q][2] for q in f) / 4 > -.55 else 1)
    shell = pydata('hull', V, F, ['ice_dark', 'ice_red', 'ice_deck'], M, angle=40)
    import bmesh
    b = bmesh.new()  # a straight line between the two paints
    b.from_mesh(shell.data)
    bmesh.ops.bisect_plane(b, geom=b.verts[:] + b.edges[:] + b.faces[:], plane_co=(0, 0, -.55), plane_no=(0, 0, 1))
    for f in b.faces:
        if f.material_index < 2:
            f.material_index = 0 if f.calc_center_median().z > -.55 else 1
    b.to_mesh(shell.data)
    b.free()
    for net in D['bulwark']:
        for s in (1, -1):
            for t in (0., .14):
                g = patch(net, 26, 2)
                w = len(g[0])
                V = [(x, s * (y - t), z) for row in g for x, y, z in row]
                pydata('bulwark', V, [[j * w + i, j * w + i + 1, (j + 1) * w + i + 1, (j + 1) * w + i] for j in range(len(g) - 1) for i in range(w - 1)], 'ice_red', angle=40)
    look = {'RED': 'ice_red', 'WHITE': 'super_white', 'GLASS': 'window', 'DECK': 'steel_dark', 'MARK': 'signal_yellow', 'STEEL': 'steel_dark', 'MISSION': 'ice_teal', 'YELLOW': 'signal_yellow', 'APP': 'ice_dark'}
    for name, quads in D['panels'].items():
        if name.startswith(('APP Propeller', 'APP Rudder P', 'APP Rudder S')):
            continue
        n = [v for q in quads for v in q]
        pydata('panels', n, [[4 * i + j for j in range(4)] for i in range(len(quads))], 'ice_deck' if name.endswith('roof') else look[name.split()[0]], angle=20)
    for name, x, y, z, a, b, c in D['balls']:
        ball((x, y, z), a, 'signal_yellow' if 'Crane' in name else 'super_white' if 'WHITE' in name else 'ice_dark', 32, 1.)
        for v in PARTS[-1].data.vertices:
            v.co.y, v.co.z = y + (v.co.y - y) * b / a, z + (v.co.z - z) * c / a
    # Rudders and propellers move
    for k, y in (('S', 6.5), ('P', -6.5)):
        g = []
        q = D['panels'][f'APP Rudder {k}']
        pydata('rudder', [v for f in q for v in f], [[4 * i + j for j in range(4)] for i in range(len(q))], 'ice_dark', group=g, angle=25)
        rod((-56.4, y, 4.3), (-56.4, y, 2.2), .24, 'steel_dark', 16, group=g)
        turning(g, (-56.4, y, 0), (0, 0, 1), 2, -1.)
        propeller((-54.3, y, 5.7), (-1, 0, 0), 2.1, .52, 4, 'bronze', 'bronze', spin=0 if k == 'S' else 1, rate=.1047, area=.62, hand=1 if k == 'S' else -1)
    # Things of a ship that the drawing does not have
    for s in (-1, 1):
        stick(text('NIVALIS', (44.0, s * 12, -4.6), 1.9, 'text_white', s, .2), shell, s, .05)
        stick(text('OCEANTWIN', (-6.0, s * 12.5, -2.4), 1.7, 'text_white', s, .2), shell, s, .05)
        lifeboat((8.0, s * 11.6, -11.0), s)
        slab((46.0, s * 3.0, -7.6), (3.0, 1.6, 1.3), 'steel_dark', .15)
        for x in (-46., -20., 16., 34.):
            rod((x, s * (7.2 if x < -40 else 10.6), -4.0), (x, s * (7.2 if x < -40 else 10.6), -4.8), .22, 'steel_dark', 12)
    radar((14.6, 0, -24.7), 3.4)
    for x, y in ((-41., 3.), (-36., -4.), (-12.4, 9.8)):
        person((x, y, -4.0))
    lamp((27.8, 0, -17.6))
    eye((28.6, 0, -19.4))


def ice_floes():
    """Pieces of broken ice for the viewer, each one a node of its own: 1 across, .25 thick, the still water at z = 0 lies .025 below the top of the ice.
    Broken edges, a layer of snow, blue sides. The viewer puts copies of them where a ship broke the ice."""
    import bmesh
    from mathutils import noise
    pick = random.Random(5)
    for k in range(9):
        small = k > 5
        n = pick.choice((5, 6, 6, 7)) if not small else 5
        turn_, r = pick.random() * 6.3, []
        for i in range(n):  # an irregular polygon with straight sides
            t = turn_ + 2 * math.pi * (i + pick.uniform(-.26, .26)) / n
            q = .54 * pick.uniform(.86, 1.06)
            r.append((q * math.cos(t) * (1.12 if k % 2 else 1.), q * math.sin(t)))
        side = []
        for i in range(n):
            a, b = Vector(r[i]), Vector(r[(i + 1) % n])
            m = 1 if small else 2
            for j in range(m):
                side.append(a + (b - a) * j / m)
        o = Vector((3. * k, 0, 0))
        levels = [(-.052, .93, 2), (-.028, .985, 2), (-.024, 1., 1), (.10, 1.01, 1), (.225, .89, 1)]
        V, F, M = [], [], []
        for z, f, _ in levels:
            for p in side:
                w = noise.noise(Vector((p.x * 7 + 11 * k, p.y * 7, z * 9))) * (.045 if z > -.03 else .020)
                rough = noise.noise(Vector((p.x * 23 + 5 * k, p.y * 23, z * 31))) * .022
                g = f + (w + rough) / .5
                V.append(o + Vector((p.x * g, p.y * g, z + (.012 * noise.noise(Vector((p.x * 9, p.y * 9, 3. + k))) if z < 0 else .02 * rough / .022))))
        c = len(side)
        for a in range(len(levels) - 1):
            for i in range(c):
                F.append([a * c + i, a * c + (i + 1) % c, (a + 1) * c + (i + 1) % c, (a + 1) * c + i])
                M.append(0 if levels[a][2] == 2 and levels[a + 1][2] == 2 else 1)
        for a, first, mat, z in ((0, True, 0, -.054), (len(levels) - 1, False, 2, .230)):  # top and bottom with a ring inside, so that they are not flat
            ring_ = []
            for p in side:
                ring_.append(len(V))
                h = .022 * noise.noise(Vector((p.x * 3 + 2 * k, p.y * 3, 1.)))
                V.append(o + Vector((p.x * .5, p.y * .5, z + h)))
            m = len(V)
            V.append(o + Vector((0, 0, z + .012 * pick.uniform(-1, 1))))
            for i in range(c):
                F.append([a * c + i, ring_[i], ring_[(i + 1) % c], a * c + (i + 1) % c])
                F.append([ring_[i], m, ring_[(i + 1) % c]])
                M += [mat, mat]
        g = []
        pydata('floe', V, F, ['floe_snow', 'floe_side', 'floe_under'], M, group=g, angle=42)
        MOVING.append({'parts': g, 'origin': o, 'extras': {'link': k}})


def cycles(samples):
    scene = bpy.context.scene
    scene.render.engine = 'CYCLES'
    scene.cycles.samples, scene.cycles.use_denoising = samples, True
    try:
        p = bpy.context.preferences.addons['cycles'].preferences
        p.compute_device_type = 'OPTIX'
        p.get_devices()
        for d in p.devices:
            d.use = d.type == 'OPTIX'
        scene.cycles.device = 'GPU'
    except Exception as e:  # no such card: the processor does it
        print('no GPU', e)
    return scene


def occlusion(objects, reach):
    """Bakes how much of the sky each corner sees into a vertex color."""
    scene = cycles(48)
    scene.world = bpy.data.worlds.new('sky')
    scene.world.light_settings.distance = reach
    scene.render.bake.target = 'VERTEX_COLORS'
    bpy.ops.object.select_all(action='DESELECT')
    for o in objects:
        c = o.data.color_attributes.new('ao', 'FLOAT_COLOR', 'CORNER')
        o.data.color_attributes.active_color = c
        o.data.color_attributes.render_color_index = 0
        o.select_set(True)
    bpy.context.view_layer.objects.active = objects[0]
    bpy.ops.object.bake(type='AO')


def refine(o, size):
    """Splits long edges, so that the shading has enough points."""
    import bmesh
    b = bmesh.new()
    b.from_mesh(o.data)
    for _ in range(4):
        e = [e for e in b.edges if e.calc_length() > size]
        if not e:
            break
        bmesh.ops.subdivide_edges(b, edges=e, cuts=1)
    b.to_mesh(o.data)
    b.free()


def joined(objects, name):
    bpy.ops.object.select_all(action='DESELECT')
    for o in objects:
        o.select_set(True)
    bpy.context.view_layer.objects.active = objects[0]
    if len(objects) > 1:
        bpy.ops.object.join()
    o = bpy.context.view_layer.objects.active
    o.name = o.data.name = name
    return o


def compact(path):
    """Writes the vertex colors with one byte per channel and packs the file again."""
    data = path.read_bytes()
    size = struct.unpack('<I', data[12:16])[0]
    doc, blob, out, views = json.loads(data[20:20 + size]), data[28 + size:], bytearray(), []
    colors = {q['attributes']['COLOR_0'] for m in doc['meshes'] for q in m['primitives'] if 'COLOR_0' in q['attributes']}
    for i, a in enumerate(doc['accessors']):
        v = doc['bufferViews'][a['bufferView']]
        raw = blob[v.get('byteOffset', 0) + a.get('byteOffset', 0):][:v['byteLength']]
        view = {k: x for k, x in v.items() if k == 'target'}
        if i in colors:
            kind, most = {5126: ('f', 1.), 5123: ('H', 65535.), 5121: ('B', 255.)}[a['componentType']]
            n = 3 if a['type'] == 'VEC3' else 4
            x = struct.unpack(f"<{a['count'] * n}{kind}", raw[:a['count'] * n * struct.calcsize(kind)])
            raw = bytes(b for k in range(a['count']) for b in (*(min(255, max(0, round(255 * x[n * k + j] / most))) for j in range(3)), 255))
            a.update(componentType=5121, type='VEC4', normalized=True)
            a.pop('min', None), a.pop('max', None)
        a['bufferView'] = len(views)
        a.pop('byteOffset', None)
        view.update(buffer=0, byteOffset=len(out), byteLength=len(raw))
        views.append(view)
        out += raw + bytes(-len(raw) % 4)
    doc['bufferViews'], doc['buffers'] = views, [{'byteLength': len(out)}]
    text_ = json.dumps(doc, separators=(',', ':')).encode()
    text_ += b' ' * (-len(text_) % 4)
    path.write_bytes(struct.pack('<4sIIII', b'glTF', 2, 28 + len(text_) + len(out), len(text_), 0x4E4F534A) + text_ + struct.pack('<II', len(out), 0x004E4942) + bytes(out))


def export(name, size):
    reach = .28 * min(max(size), 2.2 * size[1], 14.)
    pieces = [o for o in PARTS] + [o for m in MOVING for o in m['parts']]
    for o in pieces:
        bpy.context.collection.objects.link(o)
        if o.get('fine'):
            refine(o, max(o['fine'], .7))
        elif name != 'ice_floes' and (max(size) < 30 or not o.data.name.startswith('slab')) and (max(size) < 100 or len(o.data.polygons) > 600):
            refine(o, max(size) / (8 if max(size) < 1 else 24 if max(size) < 30 else 20))
    final = [joined(list(PARTS), name)] if PARTS else []  # a robot with joints has only moving pieces
    for k, m in enumerate(MOVING):
        o = joined(m['parts'], f'{name}_moving_{k}')
        o.data.transform(Matrix.Translation(-m['origin']))
        o.location = m['origin']
        for q, v in m['extras'].items():
            if v is not None:
                o[q] = v
        final.append(o)
    occlusion(final, reach)
    for k, (p, extras) in enumerate(MARKS):
        o = bpy.data.objects.new(f'{name}_mark_{k}', None)
        bpy.context.collection.objects.link(o)
        o.location = p
        for q, v in extras.items():
            o[q] = v
        final.append(o)
    for o in final:  # to the axes of Blender
        p = o.location.copy()
        if o.type == 'MESH':
            o.data.transform(shapes.FLIP)
        o.location = shapes.FLIP @ p
    OUT.mkdir(parents=True, exist_ok=True)
    path = OUT / f'{name}.glb'
    bpy.ops.object.select_all(action='SELECT')
    bpy.ops.export_scene.gltf(filepath=str(path), export_format='GLB', export_yup=True, export_extras=True, export_animations=False, export_texcoords=False,
                              export_vertex_color='ACTIVE', export_cameras=False, export_lights=False, use_selection=True)
    compact(path)
    n = sum(len(o.data.polygons) for o in final if o.type == 'MESH')
    print(f'MODEL {name}: {n} faces, {path.stat().st_size / 1e6:.2f} MB', flush=True)
    return final


def render(name, size, folder, views=((38, 16), (205, 24))):
    """Pictures of the model on a plain background."""
    scene = cycles(32)
    w = bpy.data.worlds.new('w')
    scene.world = w
    w.use_nodes = True
    next(n for n in w.node_tree.nodes if n.type == 'BACKGROUND').inputs[0].default_value = (.62, .70, .80, 1)
    sun = bpy.data.objects.new('sun', bpy.data.lights.new('sun', 'SUN'))
    sun.data.energy, sun.data.angle = 3.2, .03
    sun.rotation_euler = (.75, .15, .9)
    scene.collection.objects.link(sun)
    c = bpy.data.objects.new('camera', bpy.data.cameras.new('camera'))
    scene.collection.objects.link(c)
    scene.camera, c.data.lens = c, 60
    L = max(size)
    c.data.clip_end = 40 * L
    scene.render.resolution_x, scene.render.resolution_y = 1100, 640
    scene.view_settings.view_transform = 'AgX'
    pts = [o.matrix_world @ Vector(q) for o in scene.objects if o.type == 'MESH' for q in o.bound_box]
    mid = Vector([(min(p[i] for p in pts) + max(p[i] for p in pts)) / 2 for i in range(3)])
    far = max((p - mid).length for p in pts)
    for k, (az, el) in enumerate(views):
        a, e = math.radians(az), math.radians(el)
        d = Vector((math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)))
        c.location = mid + d * far * 3.0
        c.rotation_euler = (-d).to_track_quat('-Z', 'Y').to_euler()
        scene.render.filepath = f'{folder}/{name}_{k}.png'
        bpy.ops.render.render(write_still=True)


SIZES = {'artemis': (56., 10.2, 7.), 'rexrov2': (2.6, 1.5, 1.6), 'bluerov2_heavy': (.457, .575, .254), 'bluerov2': (.457, .338, .254), 'lauv_marie': (2.15, .15, .15), 'eelume': (5.95, .4, .2),
         'skywalker_x8': (.82, 2.1, .22), 'x500': (.60, .60, .33), 'firefly': (.60, .66, .16), 'survey_usv': (9., 2.6, 2.), 'otter': (2.0, 1.08, 1.06), 'remus100': (1.6, .19, .19), 'micro_auv': (.9, .1, .1), 'survey_boat': (4.2, 1.3, .85),
         'supply_vessel': (83., 18., 9.), 'nivalis': (125., 25., 21.), 'ice_floes': (1., 1., .3), 'container_ship': (175., 25.4, 24.)}

if __name__ == '__main__':
    args = sys.argv[sys.argv.index('--') + 1:] if '--' in sys.argv else []
    folder = None
    if '--render' in args:
        k = args.index('--render')
        folder = args[k + 1]
        args = args[:k] + args[k + 2:]
    for name in args or SIZES:
        reset()
        MARKS.clear()
        globals()[name]()
        export(name, SIZES[name])
        if folder:
            render(name, SIZES[name], folder)
