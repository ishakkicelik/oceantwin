"""Small modelling kit for Blender. Positions are in body axes: x forward, y starboard, z down (m)."""
import math

import bmesh
import bpy
from mathutils import Matrix, Vector
from mathutils.bvhtree import BVHTree

PARTS, MOVING, MATERIALS = [], [], {}
FLIP = Matrix.Rotation(math.pi, 4, 'X')  # body axes (x, y, z) to Blender axes (x, -y, -z)

PALETTE = {  # linear base color, metallic, roughness, emission
    'hdpe_black': ((.016, .017, .019), 0, .55), 'rubber': ((.012, .012, .013), 0, .8), 'plastic_dark': ((.035, .038, .042), 0, .42),
    'fairing_blue': ((.008, .135, .40), 0, .32), 'anodized_blue': ((.012, .075, .26), .9, .3), 'aluminium': ((.62, .64, .67), 1, .32),
    'steel': ((.42, .43, .45), 1, .28), 'carbon': ((.022, .024, .027), .15, .34), 'steel_dark': ((.10, .105, .115), .8, .42), 'galvanized': ((.38, .40, .42), .85, .5),
    'signal_yellow': ((.80, .40, .006), 0, .36), 'signal_orange': ((.80, .13, .006), 0, .36), 'signal_red': ((.52, .018, .012), 0, .36),
    'paint_white': ((.76, .77, .76), 0, .34), 'paint_cream': ((.72, .69, .60), 0, .38), 'paint_navy': ((.012, .035, .085), 0, .33),
    'paint_grey': ((.23, .25, .27), 0, .42), 'antifouling': ((.23, .022, .015), 0, .62), 'deck_green': ((.035, .12, .075), 0, .7),
    'deck_grey': ((.12, .13, .135), 0, .75), 'deck_red': ((.24, .05, .035), 0, .7), 'wood_deck': ((.26, .15, .07), 0, .7),
    'fish_back': ((.010, .055, .085), .25, .3), 'fish_side': ((.60, .66, .68), .95, .24), 'fish_belly': ((.80, .82, .80), .3, .32),
    'copper': ((.62, .30, .12), 1, .3), 'bronze': ((.55, .33, .10), 1, .32), 'board': ((.012, .11, .05), 0, .5), 'lens': ((.004, .005, .007), 0, .06),
    'window': ((.008, .014, .02), .2, .08), 'solar': ((.006, .012, .05), .3, .16), 'tether': ((.85, .42, .01), 0, .55), 'cable': ((.02, .02, .022), 0, .6),
    'text_white': ((.85, .86, .85), 0, .45), 'text_dark': ((.02, .022, .025), 0, .5), 'led': ((1., .95, .82), 0, .3, 8.), 'lamp_red': ((.7, .02, .01), 0, .3, 3.),
    'lamp_green': ((.01, .6, .10), 0, .3, 3.), 'lamp_white': ((1., 1., .95), 0, .3, 3.), 'acrylic': ((.75, .85, .88), 0, .04),
    'container_0': ((.30, .045, .03), 0, .5), 'container_1': ((.02, .09, .22), 0, .5), 'container_2': ((.05, .19, .11), 0, .5),
    'container_3': ((.55, .17, .03), 0, .5), 'container_4': ((.45, .47, .48), 0, .5), 'container_5': ((.10, .24, .36), 0, .5)}


def material(name):
    if name not in MATERIALS:
        color, metal, rough, *glow = PALETTE[name]
        m = bpy.data.materials.new(name)
        m.use_nodes = True
        n = next(x for x in m.node_tree.nodes if x.type == 'BSDF_PRINCIPLED')
        n.inputs['Base Color'].default_value = (*color, 1)
        n.inputs['Metallic'].default_value, n.inputs['Roughness'].default_value = metal, rough
        if glow:
            n.inputs['Emission Color'].default_value, n.inputs['Emission Strength'].default_value = (*color, 1), glow[0]
        if name == 'acrylic':
            n.inputs['Alpha'].default_value = .16
            m.surface_render_method = 'BLENDED'
        MATERIALS[name] = m
    return MATERIALS[name]


def reset():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    PARTS.clear(), MOVING.clear(), MATERIALS.clear()


def add(mesh, mats, bevel=0., segments=2, angle=35, group=None):
    """Take a mesh into the model. group is a list for the parts of a moving piece."""
    o = bpy.data.objects.new(mesh.name, mesh)  # linked to the scene at the export, thousands of parts are slow there
    for m in ([mats] if isinstance(mats, str) else mats):
        mesh.materials.append(material(m))
    if bevel:
        b = bmesh.new()
        b.from_mesh(mesh)
        edges = [e for e in b.edges if len(e.link_faces) == 2 and e.calc_face_angle(0) > math.radians(30)]
        bmesh.ops.bevel(b, geom=edges, offset=bevel, segments=segments, profile=.5, affect='EDGES', clamp_overlap=True)
        b.to_mesh(mesh)
        b.free()
    for p in mesh.polygons:
        p.use_smooth = True
    mesh.set_sharp_from_angle(angle=math.radians(angle))
    (PARTS if group is None else group).append(o)
    return o


def pydata(name, verts, faces, mats, index=None, **k):
    m = bpy.data.meshes.new(name)
    m.from_pydata([tuple(v) for v in verts], [], faces)
    if index:
        m.polygons.foreach_set('material_index', index)
    b = bmesh.new()
    b.from_mesh(m)
    bmesh.ops.remove_doubles(b, verts=b.verts, dist=1e-6)
    bmesh.ops.recalc_face_normals(b, faces=b.faces)
    b.to_mesh(m)
    b.free()
    return add(m, mats, **k)


def turned(yaw=0., pitch=0., roll=0.):
    return Matrix.Rotation(yaw, 3, 'Z') @ Matrix.Rotation(pitch, 3, 'Y') @ Matrix.Rotation(roll, 3, 'X')


def slab(o, s, mat, r=.002, R=None, taper=(1, 1), shift=0., **k):
    """Box with rounded edges. taper scales the top (small z), shift moves it forward."""
    R, o = R or Matrix.Identity(3), Vector(o)
    v = []
    for x in (-.5, .5):
        for y in (-.5, .5):
            for z in (-.5, .5):
                f = taper if z < 0 else (1, 1)
                v.append(o + R @ Vector((x * s[0] * f[0] + (shift if z < 0 else 0), y * s[1] * f[1], z * s[2])))
    f = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
    return pydata('slab', v, f, mat, bevel=min(r, .45 * min(s)), segments=k.pop('segments', 3), **k)


def basis(d):
    d = Vector(d).normalized()
    a = (Vector((0, 0, 1)) if abs(d.z) < .9 else Vector((1, 0, 0))).cross(d).normalized()
    return a, d.cross(a), d


def lathe(o, axis, profile, mats, n=40, angle=32, **k):
    """Solid of revolution. profile: (distance along the axis, radius). mats: one name or one per segment."""
    a, b, d = basis(axis)
    o, v, f, index = Vector(o), [], [], []
    names = [mats] if isinstance(mats, str) else list(dict.fromkeys(mats))
    for z, r in profile:
        for i in range(n):
            t = 2 * math.pi * i / n
            v.append(o + d * z + (a * math.cos(t) + b * math.sin(t)) * max(r, 1e-7))
    for j in range(len(profile) - 1):
        for i in range(n):
            f.append((j * n + i, j * n + (i + 1) % n, (j + 1) * n + (i + 1) % n, (j + 1) * n + i))
            index.append(0 if isinstance(mats, str) else names.index(mats[j]))
    m = bpy.data.meshes.new('lathe')
    m.from_pydata(v, [], f)
    m.polygons.foreach_set('material_index', index)
    b_ = bmesh.new()
    b_.from_mesh(m)
    bmesh.ops.remove_doubles(b_, verts=b_.verts, dist=2e-6)
    bmesh.ops.recalc_face_normals(b_, faces=b_.faces)
    b_.to_mesh(m)
    b_.free()
    return add(m, names, angle=angle, **k)


def rod(a, b, r, mat, n=20, top=None, edge=.12, **k):
    d = Vector(b) - Vector(a)
    L, q = d.length, r if top is None else top
    e, g = min(edge * r, .3 * L), min(edge * q, .3 * L)
    return lathe(a, d, [(0, 0), (0, r - e), (e, r), (L - g, q), (L, q - g), (L, 0)], mat, n, **k)


def ball(o, r, mat, n=24, squash=1., **k):
    p = [(-r * squash * math.cos(math.pi * i / (n // 2)), r * math.sin(math.pi * i / (n // 2))) for i in range(n // 2 + 1)]
    return lathe(o, (0, 0, 1), p, mat, n, **k)


def tube(points, r, mat, smooth=True, resolution=6, **k):
    c = bpy.data.curves.new('tube', 'CURVE')
    c.dimensions, c.bevel_depth, c.bevel_resolution, c.use_fill_caps = '3D', r, 3, True
    if smooth:
        s = c.splines.new('NURBS')
        s.points.add(len(points) - 1)
        s.use_endpoint_u, s.order_u, s.resolution_u = True, min(4, len(points)), resolution
    else:
        s = c.splines.new('POLY')
        s.points.add(len(points) - 1)
    for p, q in zip(s.points, points):
        p.co = (*q, 1)
    return _curve(c, mat, Matrix.Identity(4), **k)


def _curve(c, mat, M, **k):
    o = bpy.data.objects.new('curve', c)
    bpy.context.collection.objects.link(o)
    m = bpy.data.meshes.new_from_object(o.evaluated_get(bpy.context.evaluated_depsgraph_get()))
    bpy.data.objects.remove(o)
    m.transform(M)
    m.materials.clear()
    return add(m, mat, **k)


def rounded(x0, x1, z0, z1, r, n=6):
    out = []
    for cx, cz, a in ((x1 - r, z1 - r, 0), (x0 + r, z1 - r, 1), (x0 + r, z0 + r, 2), (x1 - r, z0 + r, 3)):
        out += [(cx + r * math.cos((a + i / n) * math.pi / 2), cz + r * math.sin((a + i / n) * math.pi / 2)) for i in range(n + 1)]
    return out


def plate(outline, holes, t, mat, place, bevel=.001, **k):
    """Flat plate with holes. The outline is in the plane of the first two axes of place (4x4 matrix)."""
    c = bpy.data.curves.new('plate', 'CURVE')
    c.dimensions, c.fill_mode, c.extrude, c.bevel_depth, c.bevel_resolution = '2D', 'BOTH', t / 2 - bevel, bevel, 1
    for ring in (outline, *holes):
        s = c.splines.new('POLY')
        s.points.add(len(ring) - 1)
        s.use_cyclic_u = True
        for p, q in zip(s.points, ring):
            p.co = (q[0], q[1], 0, 1)
    return _curve(c, mat, place, **k)


def upright(y):
    """Plane of the ship's side: first axis x, second axis z."""
    return Matrix(((1, 0, 0, 0), (0, 0, -1, y), (0, 1, 0, 0), (0, 0, 0, 1)))


def text(string, o, size, mat, side=1, thick=.0006, R=None, **k):
    """Lettering on the side (side=1 starboard, -1 port) or in any plane given by R."""
    c = bpy.data.curves.new('text', 'FONT')
    c.body, c.size, c.extrude, c.align_x, c.align_y = string, size, thick, 'CENTER', 'CENTER'
    c.space_character = 1.08
    if R is None:  # reading direction, up, outwards
        R = Matrix(((side, 0, 0), (0, 0, side), (0, -1, 0)))
    return _curve(c, mat, Matrix.Translation(o) @ R.to_4x4(), **k)


def loft(sections, mats, choose=None, caps=True, closed=True, angle=35, **k):
    """Surface through sections with the same number of points. choose(center) gives the material index."""
    n, v, f = len(sections[0]), [p for s in sections for p in s], []
    for j in range(len(sections) - 1):
        for i in range(n if closed else n - 1):
            f.append((j * n + i, j * n + (i + 1) % n, (j + 1) * n + (i + 1) % n, (j + 1) * n + i))
    if caps:
        f += [tuple(range(n - 1, -1, -1)), tuple(range((len(sections) - 1) * n, len(sections) * n))]
    index = [choose(sum((Vector(v[i]) for i in q), Vector()) / len(q)) for q in f] if choose else None
    return pydata('loft', v, f, mats, index, angle=angle, **k)


def airfoil(chord, thick, n=14):
    pts = []
    for i in range(2 * n):
        t = math.pi * i / n
        x = .5 * (1 + math.cos(t))
        q = 1 - x
        y = 5 * thick * (.2969 * math.sqrt(max(q, 0)) - .1260 * q - .3516 * q * q + .2843 * q ** 3 - .1036 * q ** 4)
        pts.append((chord * (x - 1), chord * y * (1 if t <= math.pi else -1)))
    return pts


def fin(root, chord, span, tip, sweep, direction, thick, mat, **k):
    """Fin with a rounded tip. The leading edge is at root, the span goes along direction."""
    d = Vector(direction).normalized()
    side = Vector((1, 0, 0)).cross(d)
    S = []
    for s, w in ((0, 1), (.3, 1), (.6, 1), (.85, 1), (.95, .97), (.985, .9), (1, .74)):
        c = (chord + (tip - chord) * s)
        o = Vector(root) + d * span * s - Vector((sweep * s + (1 - w) * c * .5, 0, 0))
        S.append([o + Vector((x, 0, 0)) + side * y for x, y in airfoil(c * w, thick * (w if s < 1 else .35))])
    return loft(S, mat, **k)


def propeller(o, axis, r, hub, blades, mat, hub_mat, pitch=.9, spin=None, area=.62, skew=.5, hand=1, **k):
    """A moving piece: it turns about axis with the command number spin (see build.export)."""
    g, (a, b, d), o = [], basis(axis), Vector(o)
    lathe(o, axis, [(-1.0 * hub, 0), (-1.0 * hub, .8 * hub), (-.8 * hub, hub), (.8 * hub, hub), (1.3 * hub, .78 * hub), (1.75 * hub, .35 * hub), (1.85 * hub, 0)], hub_mat, 28, group=g)
    for q in range(blades):
        S = []
        for i in range(9):
            s = i / 8
            R = hub * .85 + (r - hub * .85) * s
            w = area * 2 * math.pi * r / blades * .62 * math.sin(math.pi * (.2 + .74 * s)) ** .7 * (1 if i < 8 else .45)
            twist = math.atan2(pitch * r / math.pi, R)
            t0 = 2 * math.pi * q / blades + hand * skew * s * s
            ring = []
            for x, h in airfoil(1., .09 * (1 - .6 * s), 7):
                along, up = (x + .5) * w, h * w + .02 * w * (1 - (2 * x + 1) ** 2)
                y, z = along * math.cos(twist) - up * math.sin(twist), along * math.sin(twist) + up * math.cos(twist)
                t = t0 + hand * y / R
                ring.append(o + a * R * math.cos(t) + b * R * math.sin(t) + d * z)
            S.append(ring)
        loft(S, mat, group=g, angle=50)
    MOVING.append({'parts': g, 'origin': o, 'extras': {'spin': spin, 'axis': list(Vector(axis).normalized()), **k}})


def thruster(o, axis, r, spin, body='hdpe_black', blade='fairing_blue', rate=2.2, stem=None):
    """Ducted thruster in the style of small ROV thrusters."""
    L = 1.32 * r
    a, b, d = basis(axis)
    o = Vector(o)
    lathe(o, axis, [(-.5 * L, .9 * r), (-.52 * L, .98 * r), (-.46 * L, 1.09 * r), (-.25 * L, 1.14 * r), (.2 * L, 1.1 * r), (.46 * L, 1.02 * r), (.5 * L, .97 * r),
                    (.5 * L, .91 * r), (.1 * L, .875 * r), (-.3 * L, .872 * r), (-.5 * L, .9 * r)], body, 40, angle=45)
    lathe(o, axis, [(-.42 * L, 0), (-.42 * L, .12 * r), (-.34 * L, .24 * r), (-.2 * L, .27 * r)], body, 28)
    lathe(o, axis, [(.06 * L, 0), (.06 * L, .33 * r), (.38 * L, .33 * r), (.52 * L, .26 * r), (.6 * L, .13 * r), (.62 * L, 0)], body, 28)
    for q in range(3):
        t = 2 * math.pi * q / 3 + .5
        e = a * math.cos(t) + b * math.sin(t)
        slab(o + e * .6 * r + d * .36 * L, (.62 * r, .07 * r, .26 * L), body, .01 * r, Matrix((e, d.cross(e), d)).transposed())
        for z in (.3, -.36):
            rod(o + e * 1.0 * r + d * z * L, o + e * 1.12 * r + d * z * L, .05 * r, 'steel', 10)
    for q in range(5):
        t = 2 * math.pi * q / 5
        e = a * math.cos(t) + b * math.sin(t)
        tube([o + e * .1 * r - d * .47 * L, o + e * .5 * r - d * .52 * L, o + e * .95 * r - d * .47 * L], .022 * r, body, resolution=2)
    propeller(o - d * .1 * L, axis, .85 * r, .2 * r, 3, blade, blade, pitch=1.0, spin=spin, rate=rate, area=.75)
    if stem is not None:
        rod(o + d * .22 * L + a * .3 * r, stem, .09 * r, body, 14)


def stick(o, body, side, lift):
    """Presses lettering onto the side of a hull. side: 1 starboard, -1 port."""
    m = body.data
    b = bmesh.new()  # only the outer faces of the letters
    b.from_mesh(o.data)
    bmesh.ops.delete(b, geom=[f for f in b.faces if f.normal.y * side < .7], context='FACES')
    b.to_mesh(o.data)
    b.free()
    tree = BVHTree.FromPolygons([v.co for v in m.vertices], [p.vertices[:] for p in m.polygons])
    for v in o.data.vertices:
        hit = tree.ray_cast(Vector((v.co.x, side * 1e3, v.co.z)), Vector((0, -side, 0)))
        if hit[0] is not None:
            v.co.y = hit[0].y + side * lift
    return o


def rail(points, h, mat, r=.018, spacing=1.5, bars=2):
    """Handrail along a line of deck points."""
    for q in range(1, bars + 1):
        tube([(x, y, z - h * q / bars) for x, y, z in points], r, mat, smooth=False)
    for p, q in zip(points, points[1:]):
        a, b = Vector(p), Vector(q)
        n = max(1, round((b - a).length / spacing))
        for i in range(n + 1):
            c = a.lerp(b, i / n)
            rod(c, c - Vector((0, 0, h)), r, mat, 6, edge=0)


def hull(L, half, keel, deck, full, rake, mats, levels, stations=64, girth=22, bow_power=2.2, stern=.75):
    """Monohull from functions of the station s (0 stern, 1 bow).

    half(s): (half beam at the waterline, at the deck); keel(s), deck(s): distances from the
    waterline; full(s): 0 sharp V to 1 box; rake(s, h): shift forward at the relative height h
    (-1 keel, 1 deck). levels: heights (positive up) that separate the materials.
    """
    S = []
    for j in range(stations + 1):
        s = 1 - (1 - j / stations) ** 1.35
        w, d = half(s)
        k, D, q = keel(s), deck(s), full(s)
        side = []
        for i in range(girth):
            t = i / (girth - 1) * math.pi / 2
            e = 1.05 - .8 * q
            y, z = w * math.sin(t) ** e, -k * math.cos(t) ** (1.15 - .75 * q)
            side.append((y, z))
        marks = [0, *(h for h in levels if h > 0), D]  # points on the borders of the colors
        for a, b in zip(marks, marks[1:]):
            m = 7 if b == D else 1
            for i in range(1, m + 1):
                f = (a + (b - a) * i / m) / D
                side.append((w + (d - w) * f ** 1.5, D * f))
        ring = []
        for y, z in side:
            h = z / D if z > 0 else z / max(k, 1e-6)
            ring.append((L * (s - .5) + rake(s, h), y, -z))
        S.append(ring + [(x, -y, z) for x, y, z in reversed(ring[1:])] if ring[0][1] < 1e-9 else ring + [(x, -y, z) for x, y, z in reversed(ring)])

    def choose(c):
        return sum(-c.z > q for q in levels)
    for ring in (S[0], S[-1]):  # stern and bow plates in the colors of the sides
        m = len(ring)
        k = [(i, i + 1, m - i - 1, m - i) if i else (0, 1, m - 1) for i in range((m - 1) // 2)]
        c = [choose(sum((Vector(ring[j]) for j in f), Vector()) / len(f)) for f in k]
        pydata('stern', ring, k, mats, c)
    return loft(S, mats, choose, caps=False, closed=True, angle=28)
